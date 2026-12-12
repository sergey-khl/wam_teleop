#pragma once
#include <vector>
#include <map>
#include <algorithm>
#include <cmath>
#include <string>
#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include <iostream>

struct PolicyNetworkConfig {
    std::string policy_host;
    int policy_send;
    int policy_leader_recv;
    int policy_follower_recv;
};

// Which fields of the shared TeleopData are packed into the packet sent to the
// policy. Names must match a field in src/lib/utils/data_packets.h.
struct PolicyDataRoutingConfig {
    std::vector<std::string> policy_send_wam;
};

struct PolicyGains {
    std::vector<double> kp = std::vector<double>(7, 0.0);
    std::vector<double> ki = std::vector<double>(7, 0.0);
    std::vector<double> kd = std::vector<double>(7, 0.0);
    std::vector<double> control_signal_limit = std::vector<double>(7, 0.0);
    std::vector<double> integrator_limit = std::vector<double>(7, 0.0);
    std::vector<double> clip = std::vector<double>(7, 0.0);
};

struct ActionStreamConfig {
    std::string name;
    std::vector<std::string> fields; // wire order, as listed in YAML
    std::map<std::string, PolicyGains> gains;
    int horizon = 0;
    double uninterp_hz = 0.0;
    bool interpolate = false;

    bool has(const std::string& field) const {
        return std::find(fields.begin(), fields.end(), field) != fields.end();
    }
    PolicyGains controller(const std::string& field) const {
        const auto it = gains.find(field);
        return it == gains.end() ? PolicyGains{} : it->second;
    }
    PolicyGains positionController() const {
        return controller(has("delta_jp") ? "delta_jp" : "jp");
    }
};

struct PolicyConfig {
    ActionStreamConfig base, res;
    bool on_leader;
    bool on_follower;
    bool auto_load = false;

    PolicyGains torqueController() const {
        return res.has("ext_torque") ? res.controller("ext_torque") : base.controller("ext_torque");
    }
};

struct PolicyFileConfig {
    PolicyNetworkConfig network;
    PolicyDataRoutingConfig data_routing;
    PolicyConfig policy;
    double interp_hz;
    int slow_down_factor;
};

namespace YAML {

template<> struct convert<PolicyGains> {
    static bool decode(const Node& node, PolicyGains& c) {
        const auto read = [&](const char* key) {
            const auto v = node[key].as<std::vector<double>>();
            if (v.size() != 7 || !std::all_of(v.begin(), v.end(), [](double x) {
                    return std::isfinite(x) && x >= 0.0;
                })) throw std::runtime_error(std::string("Invalid policy gain: ") + key);
            return v;
        };
        c.kp = read("kp");
        c.ki = read("ki");
        c.kd = read("kd");
        c.control_signal_limit = read("control_signal_limit");
        c.integrator_limit = read("integrator_limit");
        c.clip = read("clip");
        return true;
    }
};

template<> struct convert<ActionStreamConfig> {
    static bool decode(const Node& node, ActionStreamConfig& c) {
        c.horizon = node["horizon"].as<int>();
        c.uninterp_hz = node["uninterp_hz"].as<double>();
        c.interpolate = node["interpolate"].as<bool>();
        if (c.horizon < 1 || c.horizon > 1000 || !std::isfinite(c.uninterp_hz) ||
            c.uninterp_hz <= 0.0 || !node["fields"].IsMap()) return false;
        for (const auto& field : node["fields"]) {
            const auto name = field.first.as<std::string>();
            if (c.has(name)) return false;
            c.fields.push_back(name);
            if (name == "jp" || name == "delta_jp" || name == "ext_torque")
                c.gains.emplace(name, field.second.as<PolicyGains>());
            else if (name != "gripper_cmd" && name != "res_confidence") return false;
        }
        return !c.fields.empty() && !(c.has("jp") && c.has("delta_jp"));
    }
};

template<> struct convert<PolicyConfig> {
    static bool decode(const Node& node, PolicyConfig& c) {
        c.on_leader = node["on_leader"].as<bool>();
        c.on_follower = node["on_follower"].as<bool>();
        if (node["auto_load"]) c.auto_load = node["auto_load"].as<bool>();
        const auto types = node["types"];
        if (!types.IsSequence() || types.size() > 2) return false;
        const auto load = [&](size_t i, ActionStreamConfig& stream) {
            if (i >= types.size() || types[i].IsNull()) return;
            const auto name = types[i].as<std::string>();
            if (name != "dmp" && name != "diffusion" && name != "cr" && name != "rlpd")
                throw std::runtime_error("Unsupported policy: " + name);
            stream = node["action"][name].as<ActionStreamConfig>();
            stream.name = name;
        };
        load(0, c.base);
        load(1, c.res);
        if (c.base.has("res_confidence")) return false;
        // One existing torque tracking PID; do not silently share it between streams.
        if (c.base.has("ext_torque") && c.res.has("ext_torque")) return false;
        return !(c.on_leader && c.on_follower);
    }
};

} // namespace YAML

inline PolicyFileConfig load_policy_file_config(const std::string& file) {
    // A routing list is required and must not be empty.
    const auto require_list = [](const YAML::Node& node, const char* key) {
        std::vector<std::string> fields = node[key].as<std::vector<std::string>>();
        if (fields.empty()) {
            throw std::runtime_error(std::string("data_routing.") + key + " must not be empty");
        }
        return fields;
    };

    try {
        YAML::Node policy = YAML::LoadFile(file);

        PolicyFileConfig c;
        c.network.policy_host = policy["network"]["policy_host"].as<std::string>();
        c.network.policy_send = policy["network"]["policy_send"].as<int>();
        c.network.policy_leader_recv = policy["network"]["policy_leader_recv"].as<int>();
        c.network.policy_follower_recv = policy["network"]["policy_follower_recv"].as<int>();
        c.interp_hz = policy["interp_hz"].as<double>();
        c.slow_down_factor = policy["slow_down_factor"].as<int>();
        c.policy = policy["policy"].as<PolicyConfig>();
        c.data_routing.policy_send_wam = require_list(policy["data_routing"], "policy_send_wam");

        return c;
    } catch (const YAML::Exception& e) {
        std::cerr << "Error loading policy config (" << file << "): " << e.what() << std::endl;
        throw;
    }
}
