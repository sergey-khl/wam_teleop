# Description
Useful features for the WAM robots.

- Teleoperation supporting different wrists and grippers.
- Run with policy (separate repos). Interpolate received action chunks to 500hz and execute with variable gain shared control.
- Dynamic compensation
- Logging

Communication is done through udp. See `src/lib/udp/`. While this is a ros package, communication between WAMs does not use ros.



## Run Instructions

`config/` contains the Barrett configuration files for the leader and follower. 
You can set the correct config file by using `setup_leader` and `setup_follower` if using [wam-ros-docker](https://github.com/ualberta-robotics/wam-ros-docker) ;)
These will set the env variable `BARRETT_CONFIG_FILE` to the correct path. You may need to modify the bus port in `config/leader.conf` and `config/follower.conf` depending on the can interface. Note that these environment variables only persist for the current terminal session.

to run each node:
```bash
rosrun wam_teleop leader
rosrun wam_teleop follower
```
to change what is sent between robots, and more see:
    teleop_config.yaml
    policy_config.yaml
    logging_config.yaml
    dynamics_config.yaml
    handle_config.yaml
    gripper_config.yaml
   

In your host computer, run 
```bash
source scripts\can_init_pciefd.sh
```
or,
```bash
source scripts\can_init_usb.sh
```
or, edit to your needs depending on how you communicate with the wam's.

NOTE: you might have to tweak the can# based on the order you plugged the can cables into the computer.

In a separate terminal session, start the master node with: `roscore`.

In a separate terminal session, start the leader in `wam_ws\src\wam_teleop`:
```bash
source scripts/setup_leader.sh
rosrun wam_teleop leader
```
In another separate terminal session, start the follower in `wam_ws\src\wam_teleop`:
```bash
source scripts/setup_follower.sh
rosrun wam_teleop follower
```

## Starting teleoperation

Once both nodes have started:

1) On the leader use `l` to go to the sync position.
2) On the follower use `l` to go to the sync position. Ensure both arms have reached the sync position before continuing.
3) Press enter to link leader
4) Press enter to link follower

Linking is refused if the two arms are not within `link_tolerance` rad of each
other (see `config/teleop_config.yaml`).

## Starting Policy
1) On either leader or follower press `p` and enter.
2) Set `policy.auto_load: true` in `config/policy_config.yaml` to load it on startup instead.
3) TODO: Provide python udp template for easy setup

## Starting Dynamics
1) On either leader or follower press `d` and enter.
2) Set `dynamics.auto_load: true` in `config/dynamics_config.yaml` to load it on startup instead.
3) `dynamics.dof` (4 or 7) chooses the regressor/beta size, independent of the arm
   DOF, and `dynamics.leader_beta` / `dynamics.follower_beta` pick the beta vector.

## Starting Logging
1) On either leader or follower press `g` and enter.
2) Set `auto_load: true` in `config/logging_config.yaml` to load it on startup instead.
3) See `config/logging_config` for what gets printed


## Gripper

Select the hardware in `config/gripper_config.yaml` (and install the config to
`/etc/teleop`, or use your existing teleop config directory):

```yaml
auto_load: false
type: robotiq # or gecko
```

to test without starting the wams or doing teleop:

```bash
rosrun wam_teleop test_joystick_gripper robotiq
# or: rosrun wam_teleop test_joystick_gripper gecko
```

Bumper opens, trigger closes, and the existing cancel-policy button exits this
test.

## Full Command List
* `l` - link/unlink the teleop module
* `p` - toggle the policy module
* `d` - toggle the dynamics module
* `g` - toggle the logging module
* `e` - toggle the gripper module (follower)
* `t` - tune WAM JP control gains
* `x` - exit

Loaded modules that produce torque (policy, dynamics) are summed into the final
control torque. The dynamics control law is shared by both sides and set with
`dynamics.law` in `config/dynamics_config.yaml`; which fields the logging module
prints is set in `config/logging_config.yaml`.

To turn off, it is recommended to go through the following procedure to ensure proper thread and socket cleanup.
1) Return both wams to home position
2) On the leader, press `x` to exit the loop.
3) Shift idle the leader
4) Repeat for follower. Press `x` to exit the loop
5) Shift idle the follower.

## using policies

see config/policy_config.yaml for policy settings. Load a policy by setting a valid action in types. Ex:   types: ["dmp", "rlpd"]

This will use a dmp as the base policy and rl as the residual policy. Make sure that your policy is sending at uninterp_hz and matches in horizon size
