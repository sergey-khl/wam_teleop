#include "utils.h"
#include <barrett/systems.h>
#include <barrett/units.h>
#include <barrett/systems/pid_controller.h>

using namespace barrett;
namespace fs = boost::filesystem;

namespace {
void print_values(const char* name, const std::vector<double>& values) {
    printf("      %s: [", name);
    for (size_t i = 0; i < values.size(); ++i)
        printf("%s%g", i ? ", " : "", values[i]);
    printf("]\n");
}

void print_policy_fields(const ActionStreamConfig& stream) {
    printf("%s [", stream.name.empty() ? "none" : stream.name.c_str());
    for (size_t i = 0; i < stream.fields.size(); ++i)
        printf("%s%s", i ? ", " : "", stream.fields[i].c_str());
    printf("]");
}

void print_policy_banner(const PolicyConfig& policy, bool active) {
    printf("  Policy fields (base | res): ");
    print_policy_fields(policy.base);
    printf(" | ");
    print_policy_fields(policy.res);
    printf("\n");
    printf("  Policy auto-load: %s\n", policy.auto_load ? "yes" : "no");
    printf("  Policy telemetry: %s\n", active ? "enabled" : "disabled");

    for (const auto* stream : {&policy.base, &policy.res}) {
        if (stream->name.empty()) continue;
        printf("  %s: %s | horizon=%d | Hz=%g | interpolate=%s\n",
               stream == &policy.base ? "Base" : "Res", stream->name.c_str(),
               stream->horizon, stream->uninterp_hz, stream->interpolate ? "true" : "false");
        for (const auto& name : stream->fields) {
            if (!stream->gains.count(name)) continue;
            const auto& gains = stream->gains.at(name);
            printf("    %s PID\n", name.c_str());
            print_values("kp", gains.kp);
            print_values("ki", gains.ki);
            print_values("kd", gains.kd);
            print_values("control_signal_limit", gains.control_signal_limit);
            print_values("integrator_limit", gains.integrator_limit);
            print_values("clip", gains.clip);
        }
    }
}
} // namespace

void print_leader_banner(const Config& config) {
    const char* barrett_cfg = std::getenv("BARRETT_CONFIG_FILE");
    int barrett_port = read_can_port();

    std::vector<double> sync_pos  = config.leader.sync_pos;
    bool vertical = config.leader.vertical;
    bool on_leader = config.policy.on_leader;

    printf("\n========================================\n");
    printf("  LEADER \n");
    printf("========================================\n");
    printf("  Sync pos      : [");
    for (size_t i = 0; i < sync_pos.size(); ++i)
        printf("%s%.4f", i ? ", " : "", sync_pos[i]);
    printf("]\n");
    printf("  Vertical      : %s\n",   vertical ? "yes" : "no");
    printf("]\n");
    printf("  config    : %s\n", barrett_cfg ? barrett_cfg : "(BARRETT_CONFIG_FILE not set)");
    printf("  CAN port  : %d\n",   barrett_port);
    printf("  policy on leader  : %s\n",   on_leader ? "yes" : "no");
    print_policy_banner(config.policy, on_leader);
    printf("========================================\n\n");
}

void print_follower_banner(const Config& config) {
    const char* barrett_cfg = std::getenv("BARRETT_CONFIG_FILE");
    int barrett_port = read_can_port();

    std::vector<double> sync_pos  = config.follower.sync_pos;
    bool vertical = config.follower.vertical;
    bool on_follower = config.policy.on_follower;
  
    printf("\n========================================\n");
    printf("  FOLLOWER \n");
    printf("========================================\n");
    printf("  Sync pos      : [");
    for (size_t i = 0; i < sync_pos.size(); ++i)
        printf("%s%.4f", i ? ", " : "", sync_pos[i]);
    printf("]\n");
    printf("  Vertical      : %s\n",   vertical ? "yes" : "no");
    printf("  Scales        : [");
    for (size_t i = 0; i < config.sync_mapping.scales.size(); ++i)
        printf("%s%.3f", i ? ", " : "", config.sync_mapping.scales[i]);
    printf("]\n");
    printf("  Offsets       : [");
    for (size_t i = 0; i < config.sync_mapping.offsets.size(); ++i)
        printf("%s%.3f", i ? ", " : "", config.sync_mapping.offsets[i]);
    printf("]\n");
    printf("  config    : %s\n", barrett_cfg ? barrett_cfg : "(BARRETT_CONFIG_FILE not set)");
    printf("  CAN port  : %d\n",   barrett_port);
    printf("  policy on follower  : %s\n",   on_follower ? "yes" : "no");
    print_policy_banner(config.policy, on_follower);
    printf("========================================\n\n");
}

int read_can_port() {
    const char* cfg_path = std::getenv("BARRETT_CONFIG_FILE");
    std::ifstream f(cfg_path);
    std::string line;
    while (std::getline(f, line)) {
        int port;
        if (sscanf(line.c_str(), " port = %d", &port) == 1)
            return port;
    }
    return -1;
}

std::string get_teleop_config_directory() {
    //try in order of priority
    // try environment variable TELEOP_CONFIG_DIR
    const char* config_dir_env = std::getenv("TELEOP_CONFIG_DIR");
    if (config_dir_env) {
        fs::path config_path(config_dir_env);
        if (fs::exists(config_path) && fs::is_directory(config_path)) {
            return config_path.string();
        } else {
            std::cerr << "Environment variable TELEOP_CONFIG_DIR is set, but the directory doesn't exist or is "
                         "invalid.\n";
        }
    }

    // try ~/.config/teleop
    fs::path user_config_dir = fs::path(getenv("HOME")) / ".config" / "teleop";
    if (fs::exists(user_config_dir) && fs::is_directory(user_config_dir)) {
        return user_config_dir.string();
    }

    // try /etc/teleop
    fs::path system_config_dir = "/etc/teleop";
    if (fs::exists(system_config_dir) && fs::is_directory(system_config_dir)) {
        return system_config_dir.string();
    }

    std::cerr << "No valid configuration directory found.\n";
    return "";
}
