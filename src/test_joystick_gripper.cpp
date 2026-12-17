#include <gripper/gripper.h>
#include <haptic_wrist/handle.h>
#include <boost/optional.hpp>
#include <chrono>
#include <iostream>
#include <thread>

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: test_joystick_gripper gecko|robotiq\n";
        return 1;
    }
    haptic_wrist::Handle handle;
    const std::string type = argv[1];
    const char* position_unit = type == "gecko" ? " rev" : " mm";
    auto gripper = gripper::createGripper(type);
    if (!gripper->initialize()) return 1;

    double target = 0.0;
    bool commanded = false;
    while (true) {
        handle.poll();
        if (auto input = handle.getHandle()) {
            const bool bumper = (*input)[0];
            const bool trigger = (*input)[1];
            if (bumper != trigger) {
                target = trigger ? 1.0 : -1.0;
                commanded = true;
            }
            if ((*input)[2]) break;
        }
        if (commanded) gripper->setPosition(target);
        gripper->controlLoopCallback();
        const auto state = gripper->getLatestState();
        std::cout << "\rPosition: " << state.position << " | Raw position: " << state.raw_position
                  << position_unit << " | Target: " << target
                  << "     " << std::flush;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    gripper->stop();
    gripper->shutdown();
    std::cout << '\n';
}
