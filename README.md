# HOPEJr ROS 2 Control

<p align="center">
  <img src="docs/media/arm_small.gif" width="49%" alt="HOPEJr arm driven with a gamepad">
  <img src="docs/media/HOPEJrRviz.png" width="49%" alt="HOPEJr arm model in RViz">
</p>
<p align="center"><em>Left: the physical arm under gamepad teleop. Right: the arm model in RViz.</em></p>

ROS 2 workspace for the HOPEJr humanoid arm: a 23-joint arm and hand (7 arm DOF + 16 finger/thumb joints) driven by Feetech serial-bus servos through `ros2_control`, with MoveIt planning and gamepad teleoperation.

## Packages
| Package | Purpose |
|---|---|
| `hopejr_arm_description` | URDF/xacro, STL meshes, `ros2_control` tags, RViz display launch |
| `hopejr_arm_hardware` | `ros2_control` hardware interface: STS servos (arm) and SCS servos (hand) over one serial bus (`/dev/ttyUSB0`), using the Feetech SDK |
| `hopejr_arm_controllers` | Custom controller plugin |
| `hopejr_arm_moveit_config` | MoveIt 2 configuration (Setup Assistant output) |
| `hopejr_teleop` | Gamepad → joint velocities → integrated position trajectories for the arm |
| `hopejr_arm_bringup` | Top-level launch and controller config |

## Build and run
```bash
colcon build
source install/setup.bash
ros2 launch hopejr_arm_bringup hopejr_arm.launch.xml
```
This starts `robot_state_publisher`, the controller manager with a `JointTrajectoryController`, MoveIt `move_group`, RViz, and the gamepad teleop.

To view the model without hardware:
```bash
ros2 launch hopejr_arm_description display.launch.xml
```

## Gamepad mapping (Xbox layout)
| Input | Joint |
|---|---|
| Left stick ↕ / ↔ | shoulder pitch / shoulder roll |
| Right stick ↔ / ↕ | elbow yaw / elbow pitch |
| LB / RB | wrist roll |
| D-pad ↔ / ↕ | wrist yaw / wrist pitch |
