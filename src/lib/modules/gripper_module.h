#pragma once

#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

#include <gripper/gripper.h>

#include "module.h"
#include "../utils/gripper_config_loader.h"

// The hardware is owned by this module and only accessed by its worker while loaded.
template <size_t DOF>
class GripperModule : public Module<DOF> {
  public:
    GripperModule(const GripperConfig& config, TeleopState<DOF>* state)
        : config_(config), state_(state) {}

    ~GripperModule() override { this->unload(); }

    char key() const override { return 'e'; }
    const char* name() const override { return "gripper"; }

  protected:
    void onLoad() override {
        try {
            gripper_ = gripper::createGripper(config_.type);
            if (gripper_->initialize() && gripper_->isConnected()) {
                running_.store(true);
                thread_ = std::thread(&GripperModule::loop, this);
                std::cout << config_.type << " gripper module loaded" << std::endl;
                return;
            }
        } catch (const std::exception& e) {
            std::cerr << "Gripper initialization: " << e.what() << std::endl;
        }
        running_.store(false);
        gripper_.reset();
        this->loaded_.store(false);
        std::cerr << "Failed to load gripper module" << std::endl;
    }

    void onUnload() override {
        running_.store(false);
        thread_.join();
        gripper_->stop();
        gripper_->shutdown();
        gripper_.reset();
        std::cout << "gripper module unloaded" << std::endl;
    }

  private:
    void loop() {
        while (running_.load()) {
            const double cmd = state_->with_lock([](TeleopData<DOF>& st) {
                return st.gripper_cmd;
            });
            gripper_->setPosition(cmd);
            gripper_->controlLoopCallback();

            const auto feedback = gripper_->getLatestState();
            state_->with_lock([&](TeleopData<DOF>& st) {
                st.gripper_pos = feedback.position;
                st.gripper_vel = feedback.raw_velocity;
                st.gripper_torque = feedback.raw_torque;
            });
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    GripperConfig config_;
    TeleopState<DOF>* state_;
    std::unique_ptr<gripper::Gripper> gripper_;
    std::atomic<bool> running_{false};
    std::thread thread_;
};
