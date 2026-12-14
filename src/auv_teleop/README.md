# auv_teleop

Keyboard teleop for the AUV. Publishes one command per thruster on
`/thrusters/cmd` (`std_msgs/Float32MultiArray`, -1..1) and the body effort on
`/teleop/effort` (`geometry_msgs/Twist`).

## Run
```bash
cd ~/auv_ws && colcon build --symlink-install --packages-select auv_teleop
source install/setup.bash
ros2 run auv_teleop keyboard_teleop --ros-args \
  --params-file ~/auv_ws/install/auv_teleop/share/auv_teleop/config/teleop.yaml
```
Must run in a real terminal (`ros2 run`), not from a launch file.

## Keys
| Key | Action |
|---|---|
| w / s | forward / back |
| q / e | strafe left / right |
| r / f | up / down |
| a / d | turn left / right |
| 1 .. 9 | power 10% .. 90% (starts at 30%) |
| space | stop all |
| x or Ctrl-C | quit (sends zeros first) |

Hold a key to move, let go to stop (~0.15 s). One movement key at a time.

## Thruster layout
Edit `config/teleop.yaml` -> `num_thrusters` and `mixing_matrix`
(one row per thruster: `[surge, sway, heave, yaw]`, always write decimals like `1.0`).
Default is 6 thrusters: T1-T4 horizontal at 45 deg (FL, FR, RL, RR), T5-T6 vertical.

## Test
```bash
colcon test --packages-select auv_teleop && colcon test-result --verbose
```
