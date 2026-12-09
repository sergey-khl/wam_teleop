#pragma once

#include <algorithm>
#include <iostream>
#include <memory>

#include <boost/optional.hpp>

#include "module.h"
#include "../utils/config_loader.h"
#include "../udp/udp_policy.h"

// apply torque from outside policy
template <size_t DOF>
class PolicyModule : public Module<DOF> {
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

  public:
    PolicyModule(const Config& config, std::unique_ptr<PolicyUDPHandler<DOF>> handler)
        : config_(config), handler_(std::move(handler)) {
        for (size_t i = 0; i < TELEOP_DOF; ++i) {
            clip_val[i] = i < config_.policy.clip_val.size() ? config_.policy.clip_val[i] : 0.0;
            clip_ref_torque_[i] =
                i < config_.policy.clip_ref_torque.size() ? config_.policy.clip_ref_torque[i] : 0.0;
        }

        const auto& action = config_.policy.action;
        // TODO: I hate all this. will have to have to change the way my config handles mutliple policies
        const auto& base_fields = config_.policy.type == "dg" ? action.dg.fields : action.base.fields;
        const auto& res_fields = config_.policy.type == "cr" ? action.cr.fields : action.rlpd.fields;

        base_has_gripper = std::count(base_fields.begin(), base_fields.end(), "gripper_cmd");
        res_has_gripper = std::count(res_fields.begin(), res_fields.end(), "gripper_cmd");
    }

    char key() const override { return 'p'; }
    const char* name() const override { return "policy"; }
    bool producesTorque() const override { return true; }

    void onLoad() override { std::cout << "policy module loaded" << std::endl; }
    void onUnload() override { std::cout << "policy module unloaded" << std::endl; }

    void receive(ControlContext<DOF>& ctx, TeleopData<DOF>& st) override {
        if (ctx.cancel_policy) {
            handler_->clearQueueAndPause();
        }

        boost::optional<PolicyReceivedData> data = handler_->getLatestPolicyReceived();
        if (!data) {
            // policy defaults
            setLocalStateValue(*ctx.cur_pos, st.policyJp);
            // TODO: fix CR so it also uses absolute for its delta output
            if (config_.policy.type == "rlpd") {
                setLocalStateValue(st.leader_jp, st.resPolicyJp);
            } else {
                setLocalStateValue(jp_teleop_type::Zero(), st.resPolicyJp);
            }
            st.res_confidence = 0.0;
            setLocalStateValue(jt_teleop_type::Zero(), st.refPolicyTorque);
            setLocalStateValue(jt_teleop_type::Zero(), st.policyTorqueScale);
            return;
        }

        // base jp is a position command, clipped around where the leader is now
        jp_teleop_type base_jp;
        for (size_t i = 0; i < TELEOP_DOF; ++i) base_jp[i] = data->base.jp[i];
        setLocalStateValue(clipToRange(base_jp, st.leader_jp, clip_val), st.policyJp);

        // The operator keeps priority
        if (!st.manual_gripper_active) {
            if (res_has_gripper && data->res.res_confidence > 0.0) {
                st.gripper_cmd = data->res.gripper_cmd;
            } else if (base_has_gripper) {
                st.gripper_cmd = data->base.gripper_cmd;
            }
        }

        if (config_.policy.type == "dg") {
            jt_teleop_type ref_torque;
            for (size_t i = 0; i < TELEOP_DOF; ++i) ref_torque[i] = data->base.ext_torque[i];
            setLocalStateValue(clipToRange(ref_torque, st.filtered_human_torque, clip_ref_torque_),
                               st.refPolicyTorque);
        }

        if (config_.policy.type == "cr") {
            jp_teleop_type res_jp;
            for (size_t i = 0; i < TELEOP_DOF; ++i) res_jp[i] = data->res.delta_jp[i];
            const jp_teleop_type zero_jp = jp_teleop_type::Zero();
            setLocalStateValue(clipToRange(res_jp, zero_jp, clip_val), st.resPolicyJp);

            jt_teleop_type ref_torque;
            for (size_t i = 0; i < TELEOP_DOF; ++i) ref_torque[i] = data->res.ext_torque[i];
            setLocalStateValue(
                clipToRange(ref_torque, st.filtered_environment_torque, clip_ref_torque_),
                st.refPolicyTorque);
        }

        if (config_.policy.type == "rlpd") {
            jp_teleop_type res_jp;
            for (size_t i = 0; i < TELEOP_DOF; ++i) res_jp[i] = data->res.jp[i];
            setLocalStateValue(clipToRange(res_jp, st.leader_jp, clip_val), st.resPolicyJp);
            st.res_confidence = data->res.res_confidence;
        }
    }

    void send(TeleopData<DOF>& st) override { handler_->send(st); }

    jt_teleop_type torque(const ControlContext<DOF>& ctx) override {
        const TeleopData<DOF>& st = *ctx.st;
        const jt_teleop_type base = st.policyTorqueScale.asDiagonal() * st.policyJt;

        jt_teleop_type u = base;
        if (config_.policy.type == "dg") {
            // policy torque applied as feed forward
            u = base + st.refPolicyTorque;
        } else if (config_.policy.type == "cr") {
            // policy torque treated as a desired torque, PID tracks it
            u = base + st.resPolicyJt + st.refTorquePolicyJt;
        } else if (config_.policy.type == "rlpd") {
            // Cross-fade from the base command to the policy-scaled residual
            // torque using the learned intervention confidence.
            const double confidence = std::min(std::max(st.res_confidence, 0.0), 1.0);
            u = (1.0 - confidence) * base +
                confidence * (st.policyTorqueScale.asDiagonal() * st.resPolicyJt);
        }
        return u;
    }

  private:
    template <typename Vec>
    static Vec clipToRange(const Vec& value, const Vec& center, const Vec& clip_val) {
        Vec clipped = value;
        for (size_t i = 0; i < TELEOP_DOF; ++i) {
            const double delta = value[i] - center[i];
            if (delta > clip_val[i]) {
                clipped[i] = center[i] + clip_val[i];
            } else if (delta < -clip_val[i]) {
                clipped[i] = center[i] - clip_val[i];
            }
        }
        return clipped;
    }

    Config config_;
    std::unique_ptr<PolicyUDPHandler<DOF>> handler_;

    jp_teleop_type clip_val;
    jt_teleop_type clip_ref_torque_;

    bool base_has_gripper;
    bool res_has_gripper;
};
