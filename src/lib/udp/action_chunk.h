#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>
#include <cmath>
#include "../utils/data_packets.h"

struct ActionChunk {
    std::vector<ActionData> actions;
    uint64_t sent_ns = 0;
    uint64_t received_ns = 0;
    size_t count = 0;
    explicit ActionChunk(size_t horizon = 0) : actions(horizon) {}
};

// Controller-owned trajectory; only the controller changes its phase.
class ChunkPlayer {
    ActionChunk chunk_;
    uint64_t start_ns_ = 0;
    uint64_t accepted_ns_ = 0;
    uint64_t last_sent_ns_ = 0;
    bool active_ = false;
    const uint64_t segment_ns_;
    const bool interpolate_;
    const std::vector<std::string> fields_;

    static double cubic(double a, double b, double c, double d, double t) {
        return 0.5 * (2*b + (-a+c)*t + (2*a-5*b+4*c-d)*t*t + (-a+3*b-3*c+d)*t*t*t);
    }
public:
    ChunkPlayer(size_t horizon, uint64_t segment_ns, bool interpolate,
                const std::vector<std::string>& fields)
        : chunk_(horizon), segment_ns_(segment_ns), interpolate_(interpolate), fields_(fields) {}

    bool accept(const ActionChunk& next, uint64_t now) {
        if (!next.sent_ns || next.sent_ns <= last_sent_ns_ ||
            !next.count || next.count > next.actions.size() ||
            next.count > chunk_.actions.size()) return false;
        // Copy only the valid points into the preallocated active chunk.
        std::copy_n(next.actions.begin(), next.count, chunk_.actions.begin());
        chunk_.count = next.count;
        chunk_.sent_ns = next.sent_ns;
        start_ns_ = now;
        accepted_ns_ = now;
        last_sent_ns_ = next.sent_ns;
        active_ = true;
        return true;
    }
    bool active() const { return active_; }
    uint64_t sent() const { return active_ ? chunk_.sent_ns : 0; }
    uint64_t accepted() const { return active_ ? accepted_ns_ : 0; }
    void clear() { active_ = false; }
    uint64_t remaining(uint64_t now) const {
        if (!active_) return 0;
        const uint64_t duration = chunk_.count * segment_ns_;
        const uint64_t elapsed = now >= start_ns_ ? now - start_ns_ : 0;
        return elapsed < duration ? duration - elapsed : 0;
    }
    ActionData sample(uint64_t now) const {
        const auto& a = chunk_.actions;
        const uint64_t elapsed = now >= start_ns_ ? now - start_ns_ : 0;
        const size_t i = std::min<size_t>(elapsed / segment_ns_, chunk_.count-1);
        if (!interpolate_ || i == chunk_.count-1) return a[i];
        const double t = double(elapsed % segment_ns_) / segment_ns_;
        ActionData out = a[i];
        for (const auto& name : fields_) {
            const auto p0 = field(a[i ? i-1 : 0], name);
            const auto p1 = field(a[i], name);
            const auto p2 = field(a[i+1], name);
            const auto p3 = field(a[std::min(i+2, chunk_.count-1)], name);
            const auto result = field(out, name);
            const auto x0 = static_cast<const double*>(p0.ptr);
            const auto x1 = static_cast<const double*>(p1.ptr);
            const auto x2 = static_cast<const double*>(p2.ptr);
            const auto x3 = static_cast<const double*>(p3.ptr);
            auto dst = static_cast<double*>(result.ptr);
            for (size_t k=0; k<result.bytes/sizeof(double); ++k)
                dst[k] = cubic(x0[k], x1[k], x2[k], x3[k], t);
        }
        return out;
    }
};
