#include "udp_policy.h"
#include <boost/system/error_code.hpp>
#include <cstring>
#include <cmath>

namespace {
uint64_t nowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

template <size_t DOF>
PolicyUDPHandler<DOF>::PolicyUDPHandler(const Config& config, bool send_active, int policy_recv_port,
                                       std::vector<std::string> send_fields)
    : send_active(send_active), send_socket(io_context),
      policy_endpoint(boost::asio::ip::make_address(config.policy_network.policy_host), config.policy_network.policy_send),
      send_fields(std::move(send_fields)) {
    if (!validateFields(this->send_fields, TeleopData<DOF>()))
        throw std::runtime_error("invalid policy data_routing");
    const auto make_stream = [&](const ActionStreamConfig& cfg, int port) {
        if (cfg.name.empty()) return std::unique_ptr<Stream>();
        if (!validateFields(cfg.fields, ActionData())) throw std::runtime_error("invalid action fields");
        const double duration = config.slow_down_factor * 1e9 / cfg.uninterp_hz;
        if (!std::isfinite(duration) || duration < 1 || duration > 1e12)
            throw std::runtime_error("invalid action period");
        const auto period = static_cast<uint64_t>(duration);
        return std::unique_ptr<Stream>(new Stream(io_context, cfg, port, period));
    };
    base_stream = make_stream(config.policy.base, policy_recv_port);
    res_stream = make_stream(config.policy.res, policy_recv_port+1);
    if (send_active) {
        send_socket.open(boost::asio::ip::udp::v4());
        send_socket.non_blocking(true);
    }
    try {
        for (auto* s : {base_stream.get(), res_stream.get()})
            if (s) s->recv_thread = std::thread([this,s] { receiveLoop(*s); });
        if (send_active) send_thread = std::thread(&PolicyUDPHandler::sendLoop, this);
    } catch (...) { stop(); throw; }
}

template <size_t DOF>
PolicyUDPHandler<DOF>::~PolicyUDPHandler() { stop(); }

template <size_t DOF>
void PolicyUDPHandler<DOF>::stop() {
    stop_threads = true;
    for (auto* s : {base_stream.get(), res_stream.get()})
        if (s && s->recv_thread.joinable()) s->recv_thread.join();
    if (send_thread.joinable()) send_thread.join();
}

template <size_t DOF>
void PolicyUDPHandler<DOF>::receiveLoop(Stream& s) {
    boost::asio::ip::udp::endpoint sender;
    std::vector<uint8_t> packet(s.packet_size+1);
    uint64_t newest_sent_ns = 0;
    while (!stop_threads) {
        boost::system::error_code ec;
        const auto len = s.socket.receive_from(boost::asio::buffer(packet), sender, 0, ec);
        if (ec == boost::asio::error::would_block || ec == boost::asio::error::try_again) {
            std::this_thread::sleep_for(std::chrono::microseconds(100));
            continue;
        }
        const size_t header_size = sizeof(uint64_t);
        if (ec || len <= header_size || len > s.packet_size ||
            (len - header_size) % s.action_bytes) continue;
        const size_t count = (len - header_size) / s.action_bytes;
        if (count > static_cast<size_t>(s.config.horizon)) continue;

        auto& chunk = s.buffer.writeSlot();
        chunk.received_ns = nowNs();
        std::memcpy(&chunk.sent_ns, packet.data(), header_size);
        chunk.count = count;
        bool valid = chunk.sent_ns > newest_sent_ns;
        for (size_t h=0; valid && h<count; ++h) {
            auto& action = chunk.actions[h];
            valid = decode(s.config.fields, packet.data()+header_size+h*s.action_bytes, s.action_bytes, action);
            for (const auto& name : s.config.fields) {
                const auto f = field(static_cast<const ActionData&>(action), name);
                const auto values = static_cast<const double*>(f.ptr);
                for (size_t i=0; i<f.bytes/sizeof(double); ++i) valid = valid && std::isfinite(values[i]);
            }
        }
        if (valid && chunk.sent_ns > newest_sent_ns) {
            newest_sent_ns = chunk.sent_ns;
            s.buffer.publish();
        }
    }
}

template <size_t DOF>
void PolicyUDPHandler<DOF>::update(Stream& s, uint64_t now) {
    const auto* next = s.buffer.read();
    if (next && now >= pause_until_ns && next->received_ns >= pause_until_ns)
        s.player.accept(*next, now);
}

template <size_t DOF>
boost::optional<PolicyReceivedData> PolicyUDPHandler<DOF>::getLatestPolicyReceived() {
    const auto now = nowNs();
    PolicyReceivedData out;
    if (base_stream) {
        update(*base_stream, now);
        auto& player = base_stream->player;
        if ((out.have_base = player.active())) {
            out.base = player.sample(now);
            out.action_sent_ns = player.sent();
            out.action_accepted_ns = player.accepted();
        }
    }
    if (res_stream) {
        update(*res_stream, now);
        auto& player = res_stream->player;
        if ((out.have_res = player.active())) {
            out.res = player.sample(now);
            out.res_action_sent_ns = player.sent();
            out.res_action_accepted_ns = player.accepted();
        }
    }
    if (!out.have_base && !out.have_res) return boost::none;
    return out;
}

template <size_t DOF>
void PolicyUDPHandler<DOF>::clearQueueAndPause(std::chrono::milliseconds duration) {
    clearQueue();
    pause_until_ns = nowNs() + std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
}
template <size_t DOF>
void PolicyUDPHandler<DOF>::clearQueueAndPause() { clearQueueAndPause(default_pause); }
template <size_t DOF>
void PolicyUDPHandler<DOF>::clearQueue() {
    for (auto* s : {base_stream.get(), res_stream.get()}) if (s) {
        s->player.clear();
        s->buffer.read();
    }
}

template <size_t DOF>
void PolicyUDPHandler<DOF>::send(TeleopData<DOF>& state) {
    const auto now = nowNs();
    state.time_to_chunk_end = base_stream ? base_stream->player.remaining(now) : 0;
    state.res_time_to_chunk_end = res_stream ? res_stream->player.remaining(now) : 0;
    if (send_active) {
        outgoing_state.writeSlot() = state;
        outgoing_state.publish();
    }
}

template <size_t DOF>
void PolicyUDPHandler<DOF>::sendLoop() {
    std::vector<uint8_t> packet;
    packet.reserve(encodedSize(send_fields, TeleopData<DOF>()));
    while (!stop_threads) {
        const auto* state = outgoing_state.read();
        if (!state) {
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            continue;
        }
        if (!encode(send_fields, *state, packet)) continue;
        boost::system::error_code ec;
        send_socket.send_to(boost::asio::buffer(packet), policy_endpoint, 0, ec);
    }
}

template class PolicyUDPHandler<4>;
template class PolicyUDPHandler<7>;
