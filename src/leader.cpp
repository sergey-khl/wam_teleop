/*
 * ex11_master_master.cpp  (wrist-enabled)
 *
 *  Created on: Feb 22, 2010
 *      Author: Christopher Dellin
 *      Author: Dan Cody
 *      Author: Brian Zenowich
 *  Updated: 2025-11-07  (add haptic wrist support)
 */

// This a version of 7dof-7dof control

#include <iostream>
#include <memory>
#include <string>

#include <boost/thread.hpp>

#include <barrett/detail/stl_utils.h>
#include <barrett/os.h>
#include <barrett/products/product_manager.h>
#include <barrett/systems.h>
#include <barrett/units.h>

#define BARRETT_SMF_VALIDATE_ARGS
#include <barrett/standard_main_function.h>

#include <haptic_wrist/handle.h>
#include <haptic_wrist/haptic_wrist.h>
#include "lib/leader.h"
#include "lib/dynamics/leader_dynamics.h"
#include "lib/dynamics/dynamic_external_torque.h"
#include "lib/dynamics/leader_vertical_dynamics.h"
#include "lib/policy/policy_torque.h"

using namespace barrett;
using detail::waitForEnter;


bool validate_args(int argc, char** argv) {
    const std::string config_dir = get_teleop_config_directory();
    if (config_dir.empty()) {
        throw std::runtime_error("No valid configuration directory found.");
    }

    try {
        Config config = load_config(config_dir);
        print_leader_banner(config);
    } catch (...) {
        printf("ERROR: could not print leader config... exiting\n.");
        return false;
    }
    return true;
}

template <size_t DOF>
int wam_main(int argc, char **argv, ProductManager &pm, systems::Wam<DOF> &wam) {
    BARRETT_UNITS_TEMPLATE_TYPEDEFS(DOF);

    const std::string config_dir = get_teleop_config_directory();
    if (config_dir.empty()) {
        throw std::runtime_error("No valid configuration directory found.");
    }

    const Config config = load_config(config_dir);

    jp_teleop_type SYNC_POS; // the position each WAM should move to before linking
    if (DOF != 4 && DOF != 7) {
        printf("Error: only 4 or 7 DOF supported\n");
        return false;
    }
    for (size_t i = 0; i < TELEOP_DOF; ++i) {
        SYNC_POS[i] = config.leader.sync_pos[i];
    }

    haptic_wrist::Handle handle;

    // A custom wrist is only mounted on the 4 DOF arm; the 7 DOF WAM has its own.
    std::unique_ptr<haptic_wrist::HapticWrist> wrist;
    if (DOF < 7) {
        wrist.reset(new haptic_wrist::HapticWrist());
        wrist->gravityCompensate(false);
        wrist->run();
    }

    barrett::systems::Summer<jt_type, 3> customjtSum;
    pm.getExecutionManager()->startManaging(customjtSum);

    barrett::systems::Summer<jt_teleop_type, 2> customPolicyJtSum;
    pm.getExecutionManager()->startManaging(customPolicyJtSum);

    barrett::systems::PIDController<jp_teleop_type, jt_teleop_type> base_policy_controller;
    apply_gains<TELEOP_DOF>(base_policy_controller, config.policy.base);
    barrett::systems::PIDController<jp_teleop_type, jt_teleop_type> res_policy_controller;
    apply_gains<TELEOP_DOF>(res_policy_controller, config.policy.res);
    barrett::systems::PIDController<jt_teleop_type, jt_teleop_type> torque_policy_controller;
    apply_gains<TELEOP_DOF>(torque_policy_controller, config.policy.torque);

    LeaderDynamics<DOF> leaderDynamics(pm.getExecutionManager(), config.dynamics);
    DynamicExternalTorque<DOF> dynamicExternalTorque(pm.getExecutionManager());
    PolicyTorque<DOF> policyTorque(pm.getExecutionManager());

    LeaderDynamics<DOF>* horizontalGravity = nullptr;
    LeaderVerticalDynamics<DOF>* leaderVerticalDynamics = nullptr;
    if (config.leader.vertical) {
        horizontalGravity = new LeaderDynamics<DOF>(pm.getExecutionManager(), config.dynamics);
        leaderVerticalDynamics = new LeaderVerticalDynamics<DOF>(pm.getExecutionManager());
    }

    // filters
    barrett::systems::FirstOrderFilter<jt_teleop_type> extFilter;
    jt_teleop_type omega_p(80.0);
    extFilter.setLowPass(omega_p);
    pm.getExecutionManager()->startManaging(extFilter);

    jp_teleop_type jp;
    jp.setConstant(0.0);
    systems::Constant<jp_teleop_type> zeroPosition(jp);
    pm.getExecutionManager()->startManaging(zeroPosition);

    jv_type jv; jv.setConstant(0.0);
    systems::Constant<jv_type> zeroVelocity(jv);
    pm.getExecutionManager()->startManaging(zeroVelocity);

    ja_type ja; ja.setConstant(0.0);
    systems::Constant<ja_type> zeroAcceleration(ja);
    pm.getExecutionManager()->startManaging(zeroAcceleration);

    Leader<DOF> leader(pm.getExecutionManager(), &handle, wrist.get(), config);

    systems::PrintToStream<jt_type> printTOQ(pm.getExecutionManager(), "TOQ: ");

    double h_omega_p = 25.0;
    barrett::systems::FirstOrderFilter<jv_type> hp1;
    hp1.setHighPass(jv_type(h_omega_p), jv_type(h_omega_p));
    systems::Gain<jv_type, double, ja_type> jaWAM(1.0);
    pm.getExecutionManager()->startManaging(hp1);

    barrett::systems::FirstOrderFilter<ja_type> jaFilter;
    ja_type l_omega_p = ja_type::Constant(50.0);
    jaFilter.setLowPass(l_omega_p);
    pm.getExecutionManager()->startManaging(jaFilter);


    // current values needed for dynamics. zero vel and acc is just grav comp.
    systems::connect(wam.jpOutput, leaderDynamics.jpInputDynamics);
    systems::connect(wam.jvOutput, leaderDynamics.jvInputDynamics);
    // filtered acc for dynamics
    // systems::connect(wam.jvOutput, hp1.input);
    // systems::connect(hp1.output, jaWAM.input);
    // systems::connect(jaWAM.output, jaFilter.input);
    // systems::connect(jaFilter.output, leaderDynamics.jaInputDynamics);
    systems::connect(zeroAcceleration.output, leaderDynamics.jaInputDynamics);

    if (config.leader.vertical) {
        systems::connect(wam.jpOutput, horizontalGravity->jpInputDynamics);
        systems::connect(zeroVelocity.output, horizontalGravity->jvInputDynamics);
        systems::connect(zeroAcceleration.output, horizontalGravity->jaInputDynamics);

        systems::connect(leaderDynamics.dynamicsFeedFWD, leaderVerticalDynamics->leaderDynamicsIn);
        systems::connect(horizontalGravity->dynamicsFeedFWD, leaderVerticalDynamics->horizontalGravityIn);
        systems::connect(wam.gravity.output, leaderVerticalDynamics->gravityIn);
    }

    // leader info
    systems::connect(wam.jpOutput, leader.wamJPIn);
    systems::connect(wam.jvOutput, leader.wamJVIn);
    systems::connect(dynamicExternalTorque.wamExternalTorqueOut, leader.dyngravcompTorqueIn);
    systems::connect(wam.gravity.output, leader.wamGravIn);
    systems::connect(wam.toolPose.output, leader.wamTPIn);
    systems::connect(base_policy_controller.controlOutput, leader.basePolicyJtIn);
    systems::connect(res_policy_controller.controlOutput, leader.resPolicyJtIn);
    systems::connect(torque_policy_controller.controlOutput, leader.refTorquePolicyJtIn);
    systems::connect(policyTorque.policyTorqueScaleOutput, leader.policyTorqueScaleIn);
    systems::connect(policyTorque.extTorqueOutput, leader.humanTorqueIn);
    systems::connect(extFilter.output, leader.filteredHumanTorqueIn);
    if (config.leader.vertical) {
        systems::connect(leaderVerticalDynamics->leaderVerticalDynamicsOut, leader.wamDynIn);
    } else {
        systems::connect(leaderDynamics.dynamicsFeedFWD, leader.wamDynIn);
    }

    // if using dyn_comp-grav_comp as feedforward then customjtSum will find the the non dynamically compensated ext torque
    systems::connect(leader.wamJTOutput, customjtSum.getInput(0));
    systems::connect(wam.gravity.output, customjtSum.getInput(1));
    systems::connect(wam.supervisoryController.output, customjtSum.getInput(2)); // this will be 0 initially until we command the wam
    systems::connect(customjtSum.output, dynamicExternalTorque.wamTorqueSumIn);

    // pass dynamics for other systems
    if (config.leader.vertical) {
        systems::connect(leaderVerticalDynamics->leaderVerticalDynamicsOut, dynamicExternalTorque.wamDynamicsIn);
    } else {
        systems::connect(leaderDynamics.dynamicsFeedFWD, dynamicExternalTorque.wamDynamicsIn);
    }

    // in rlpd we need to do the intervention on the base + residual policy
    systems::connect(base_policy_controller.controlOutput, customPolicyJtSum.getInput(0));
    systems::connect(res_policy_controller.controlOutput, customPolicyJtSum.getInput(1));

    // find and rate limit the scale
    systems::connect(dynamicExternalTorque.wamExternalTorqueOut, policyTorque.wamExtTorqueIn);
    // systems::connect(base_policy_controller.controlOutput, policyTorque.policyExtTorqueIn);
    systems::connect(customPolicyJtSum.output, policyTorque.policyExtTorqueIn);

    // filter torques
    systems::connect(policyTorque.extTorqueOutput, extFilter.input);

    // policy impedance control
    systems::connect(leader.basePolicyJpOutput, base_policy_controller.referenceInput);
    systems::connect(leader.currentJpOutput, base_policy_controller.feedbackInput);
    systems::connect(leader.resPolicyJpOutput, res_policy_controller.referenceInput);
    systems::connect(zeroPosition.output, res_policy_controller.feedbackInput);
    systems::connect(leader.refPolicyJtOutput, torque_policy_controller.referenceInput);
    systems::connect(leader.filteredEnvironmentTorqueOutput, torque_policy_controller.feedbackInput);


    wam.gravityCompensate();

    // NOTE: avoid connecting multiple signals to wam.input because it causes free motion to be worse. even if the signal is 0
    connect(leader.wamJTOutput, wam.input);


    std::string line;
    v_type gainTmp;
    bool going = true;

    while (going) {
        printf(">>> ");
        std::getline(std::cin, line);
        if (line.empty()) { printf("\n"); continue; }

        switch (line[0]) {
        case 'l':
            if (leader.isLinked()) {
                leader.unlink();
                printf("Unlinked.\n");
            } else {
                // Sync both arm and wrist before link
                wam.moveTo(jp_type(SYNC_POS.head(DOF)), true);
                leader.syncWrist(SYNC_POS);

                printf("Press [Enter] to link with the other WAM.\n");
                waitForEnter();

                // Only link when both arms are (nearly) at the same position.
                const jp_type our_jp = wam.getJointPositions();
                if (!leader.teleop().theirIsNear(config.link_tolerance)) {
                    std::cout << "WARNING: their WAM is not near ours; refusing to link.\n"
                              << "         ours:      [" << our_jp.transpose() << "]\n"
                              << "         tolerance: " << config.link_tolerance << " rad\n";
                    break;
                }

                leader.tryLink();
                wam.trackReferenceSignal(leader.theirJPOutput);

                btsleep(0.1); // wait an execution cycle or two
                if (leader.isLinked()) {
                    printf("Linked with remote WAM.\n");
                } else {
                    printf("WARNING: Linking was unsuccessful.\n");
                }
            }
            break;

        case 'p':
            leader.modules().toggle('p');
            printf("Policy module %s.\n", leader.policyLoaded() ? "loaded" : "unloaded");
            break;

        case 'd':
            leader.modules().toggle('d');
            printf("Dynamics module %s.\n", leader.dynamicsLoaded() ? "loaded" : "unloaded");
            break;

        case 'g':
            leader.modules().toggle('g');
            printf("Logging module %s.\n", leader.loggingLoaded() ? "loaded" : "unloaded");
            break;

        case 't': {
            size_t jointNumber;
            std::cout << "\tJoint: ";
            std::cin >> jointNumber;
            size_t jointIndex = jointNumber - 1;

            if (jointIndex >= DOF) {
                std::cout << "\tBad joint number: " << jointNumber;
                break;
            }

            char gainId;
            std::cout << "\tGain identifier (p, i, or d): ";
            std::cin >> line;
            gainId = line[0];

            std::cout << "\tCurrent value: ";
            switch (gainId) {
            case 'p': gainTmp = wam.jpController.getKp(); break;
            case 'i': gainTmp = wam.jpController.getKi(); break;
            case 'd': gainTmp = wam.jpController.getKd(); break;
            default:  std::cout << "\tBad gain identifier.";
            }
            std::cout << gainTmp[jointIndex] << std::endl;

            std::cout << "\tNew value: ";
            std::cin >> gainTmp[jointIndex];
            switch (gainId) {
            case 'p': wam.jpController.setKp(gainTmp); break;
            case 'i': wam.jpController.setKi(gainTmp); break;
            case 'd': wam.jpController.setKd(gainTmp); break;
            default:  std::cout << "\tBad gain identifier.";
            }
            } break;

        case 'x':
            going = false;
            break;

        default:
            printf("\n");
            printf("    'l' to toggle linking with other WAM (and wrist)\n");
            printf("    'p' to toggle the policy module\n");
            printf("    'd' to toggle the dynamics module\n");
            printf("    'g' to toggle the logging module\n");
            printf("    't' to tune WAM JP control gains\n");
            printf("    'x' to exit\n");
            break;
        }
    }

    if (wrist) {
        wrist->stop();
    }

    pm.getSafetyModule()->waitForMode(SafetyModule::IDLE);

    return 0;
}
