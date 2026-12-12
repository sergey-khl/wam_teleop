#pragma once
#include <cstdint>
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>
#include <boost/asio.hpp>
#include <boost/optional.hpp>
#include "../utils/data_packets.h"
#include "../utils/config_loader.h"
#include "latest_value.h"
#include "action_chunk.h"

struct PolicyReceivedData {
    ActionData base, res;
    bool have_base = false, have_res = false;
    uint64_t action_sent_ns = 0, action_accepted_ns = 0;
    uint64_t res_action_sent_ns = 0, res_action_accepted_ns = 0;
};

template <size_t DOF>
class PolicyUDPHandler {
public:
    PolicyUDPHandler(const Config& config, bool send_active, int policy_recv_port,
                     std::vector<std::string> send_fields);
    ~PolicyUDPHandler();
    void stop();
    boost::optional<PolicyReceivedData> getLatestPolicyReceived();
    void clearQueueAndPause(std::chrono::milliseconds duration);
    void clearQueueAndPause();
    void clearQueue();
    void send(TeleopData<DOF>& state);
private:
    struct Stream {
        ActionStreamConfig config;
        size_t action_bytes, packet_size;
        boost::asio::ip::udp::socket socket;
        std::thread recv_thread;
        LatestValue<ActionChunk> buffer;
        ChunkPlayer player;
        Stream(boost::asio::io_context& io, const ActionStreamConfig& cfg, int port,
               uint64_t segment_ns)
            : config(cfg), action_bytes(encodedSize(cfg.fields, ActionData())),
              packet_size(std::min<size_t>(65507, sizeof(uint64_t) + cfg.horizon*action_bytes)), socket(io),
              buffer(ActionChunk(cfg.horizon)),
              player(cfg.horizon, segment_ns, cfg.interpolate, cfg.fields) {
            if (!action_bytes || action_bytes > 65507 - sizeof(uint64_t) || !segment_ns) throw std::runtime_error("Invalid action packet size or period");
            socket.open(boost::asio::ip::udp::v4());
            socket.bind(boost::asio::ip::udp::endpoint(boost::asio::ip::udp::v4(), port));
            socket.non_blocking(true);
        }
    };
    bool send_active;
    std::atomic<bool> stop_threads{false};
    boost::asio::io_context io_context;
    std::unique_ptr<Stream> base_stream, res_stream;
    boost::asio::ip::udp::socket send_socket;
    boost::asio::ip::udp::endpoint policy_endpoint;
    std::thread send_thread;
    LatestValue<TeleopData<DOF>> outgoing_state;
    std::vector<std::string> send_fields;
    // Only the controller thread reads/writes cancellation and active players.
    uint64_t pause_until_ns = 0;
    // Keep the previous default DMP cancellation pause independent of capacity.
    const std::chrono::milliseconds default_pause{800};
    void receiveLoop(Stream& s);
    void sendLoop();
    void update(Stream& s, uint64_t now);
};
