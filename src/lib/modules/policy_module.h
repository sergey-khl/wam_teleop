#pragma once

#include <algorithm>
#include <iostream>
#include <memory>

#include "module.h"
#include "../utils/config_loader.h"
#include "../udp/udp_policy.h"

// Apply configured policy targets using the existing position/torque PIDs.
template <size_t DOF>
class PolicyModule : public Module<DOF> {
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

    struct Fields {
        bool jp, delta_jp, ext_torque, gripper, confidence;
        jp_teleop_type position_clip;
        jt_teleop_type torque_clip;
        explicit Fields(const ActionStreamConfig& config)
            : jp(config.has("jp")), delta_jp(config.has("delta_jp")),
              ext_torque(config.has("ext_torque")), gripper(config.has("gripper_cmd")),
              confidence(config.has("res_confidence")) {
            const auto pos = config.positionController().clip;
            const auto torque = config.controller("ext_torque").clip;
            for (size_t i = 0; i < TELEOP_DOF; ++i) {
                position_clip[i] = pos[i];
                torque_clip[i] = torque[i];
            }
        }
    };

  public:
    PolicyModule(const Config& config, std::unique_ptr<PolicyUDPHandler<DOF>> handler)
        : handler_(std::move(handler)), base_(config.policy.base), res_(config.policy.res) {}

    char key() const override { return 'p'; }
    const char* name() const override { return "policy"; }
    bool producesTorque() const override { return true; }
    void onLoad() override { std::cout << "policy module loaded" << std::endl; }
    void onUnload() override { std::cout << "policy module unloaded" << std::endl; }

    void receive(ControlContext<DOF>& ctx, TeleopData<DOF>& st) override {
        if (ctx.cancel_policy) {
            handler_->clearQueueAndPause();
        }
        const auto data = handler_->getLatestPolicyReceived();
        have_base_ = data && data->have_base;
        have_res_ = data && data->have_res;

        neutralPosition(base_, *ctx.cur_pos, st.policyJp);
        neutralPosition(res_, *ctx.cur_pos, st.resPolicyJp);
        st.refPolicyTorque.setZero();
        st.res_confidence = 0.0;
        st.action_sent_ns = st.action_accepted_ns = 0;
        st.res_action_sent_ns = st.res_action_accepted_ns = 0;
        if (have_base_) {
            applyTargets(base_, data->base, st, st.policyJp);
            st.action_sent_ns = data->action_sent_ns;
            st.action_accepted_ns = data->action_accepted_ns;
        }
        if (have_res_) {
            applyTargets(res_, data->res, st, st.resPolicyJp);
            if (res_.confidence)
                st.res_confidence = std::min(std::max(data->res.res_confidence, 0.0), 1.0);
            st.res_action_sent_ns = data->res_action_sent_ns;
            st.res_action_accepted_ns = data->res_action_accepted_ns;
        }
        if (!have_base_ && !have_res_) {
            st.policyTorqueScale.setZero();
            return;
        }
        // The operator keeps priority
        if (!st.manual_gripper_active) {
            if (have_res_ && res_.gripper && (!res_.confidence || st.res_confidence > 0.0))
                st.gripper_cmd = data->res.gripper_cmd;
            else if (have_base_ && base_.gripper)
                st.gripper_cmd = data->base.gripper_cmd;
        }
    }

    void send(TeleopData<DOF>& st) override { handler_->send(st); }

    jt_teleop_type torque(const ControlContext<DOF>& ctx) override {
        const auto& st = *ctx.st;
        jt_teleop_type base = jt_teleop_type::Zero();
        jt_teleop_type res = jt_teleop_type::Zero();
        if (have_base_) {
            if (base_.jp || base_.delta_jp)
                base = st.policyTorqueScale.asDiagonal() * st.policyJt;
            if (base_.ext_torque) base += st.refTorquePolicyJt;
        }
        if (have_res_) {
            if (res_.jp || res_.delta_jp) res = st.resPolicyJt;
            if (res_.confidence) res = st.policyTorqueScale.asDiagonal() * res;
            if (res_.ext_torque) res += st.refTorquePolicyJt;
        }
        if (res_.confidence) {
            const double c = st.res_confidence;
            return (1.0 - c) * base + c * res;
        }
        return base + res;
    }

  private:
    static void neutralPosition(const Fields& fields, const jp_teleop_type& current, jp_teleop_type& target) {
        if (fields.delta_jp) target.setZero();
        else target = current;
    }

    static void applyTargets(const Fields& fields, const ActionData& action, TeleopData<DOF>& st,
                             jp_teleop_type& target) {
        if (fields.jp || fields.delta_jp) {
            jp_teleop_type value, center = jp_teleop_type::Zero();
            if (fields.jp) center = st.leader_jp;
            const double* jp = fields.jp ? action.jp : action.delta_jp;
            for (size_t i = 0; i < TELEOP_DOF; ++i) value[i] = jp[i];
            target = clipToRange(value, center, fields.position_clip);
        }
        if (fields.ext_torque) {
            jt_teleop_type value;
            for (size_t i = 0; i < TELEOP_DOF; ++i) value[i] = action.ext_torque[i];
            st.refPolicyTorque = clipToRange(value, st.filtered_environment_torque, fields.torque_clip);
        }
    }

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

    std::unique_ptr<PolicyUDPHandler<DOF>> handler_;
    const Fields base_, res_;
    bool have_base_ = false, have_res_ = false;
};
