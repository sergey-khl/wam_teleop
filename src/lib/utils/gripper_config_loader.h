#pragma once
#include <string>
#include <yaml-cpp/yaml.h>
#include <iostream>

struct GripperConfig {
    bool auto_load = false;
    std::string type;
};

namespace YAML {

template<> struct convert<GripperConfig> {
    static bool decode(const Node& node, GripperConfig& c) {
        c.auto_load = node["auto_load"].as<bool>(false);
        c.type = node["type"].as<std::string>();
        return true;
    }
};

} // namespace YAML

inline GripperConfig load_gripper_file_config(const std::string& file) {
    try {
        return YAML::LoadFile(file).as<GripperConfig>();
    } catch (const YAML::Exception& e) {
        std::cerr << "Error loading gripper config (" << file << "): " << e.what() << std::endl;
        throw;
    }
}
