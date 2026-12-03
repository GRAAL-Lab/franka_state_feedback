# Panda state feedback lesson

Control several Panda joints at once using their measured angles. The `observer`
estimates angle and angular velocity for each selected joint. The `controller`
uses those estimates for state feedback. The `simulator` supplies the measured
angles and publishes ground truth for comparison. The controller reuses the FER
home posture, joint limits, and `DynamicControlData` message. All topics are
under `/franka_state_feedback`.

## Build and run

Use ROS 2 Jazzy on Ubuntu 24.04. If the FER dependencies are missing, run the
installer from the workspace root (`isc_ros2_ws`). [FER installation guide](../franka_ctrl_ros2/README.md#dependencies-and-build)

```bash
./src/franka_ctrl_ros2/scripts/install_dependencies.sh --sim-only
```

Build and launch from `isc_ros2_ws`. Colcon writes `build/`, `install/`, and
`log/` relative to the directory where you run it.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to franka_state_feedback
source install/setup.bash
ros2 launch franka_state_feedback lesson.launch.py
```

The default simulation controls joints 1, 2, and 4 with a double integrator per
joint, integrated with forward Euler at 100 Hz. Joint 1 moves from 0.15 rad to
0.6 rad. Joints 2 and 4 move 0.3 rad from their FER home angles. Press Ctrl+C to
stop the launch.

## Choose joints and targets

Supply one target angle in radians per selected joint, in the same order. Joint
numbers run from 1 through 7. The controller checks each target against the
corresponding Panda joint limits.

```bash
ros2 launch franka_state_feedback lesson.launch.py \
  joints:='[1, 2, 4]' targets_rad:='[0.8, -0.5, -2.0]' kd:=4.0
```

Use the original one-joint exercise or select all seven arm joints.

```bash
ros2 launch franka_state_feedback lesson.launch.py joints:='[1]' target_rad:=0.6
ros2 launch franka_state_feedback lesson.launch.py joints:='[1, 2, 3, 4, 5, 6, 7]'
```

When `targets_rad` is omitted, joint 1 uses `target_rad` and each other selected
joint targets its home angle plus 0.3 rad. The gains apply to every selected
joint. Run `ros2 launch franka_state_feedback lesson.launch.py --show-args` for
the available launch arguments.

## Check the closed loop

While the launch is running, open a second terminal at the workspace root.

```bash
source install/setup.bash
ros2 node list
ros2 topic echo /franka_state_feedback/estimated_joint_state --once
ros2 topic echo /franka_state_feedback/true_joint_state --once
```

The node list should include `controller`, `observer`, and `simulator` under
`/franka_state_feedback`. After the motion settles, both joint state messages
should report joints 1, 2, and 4 at approximately `[0.600, -0.485, -2.056]` rad
with velocities near zero for the default launch.

To compare the velocity estimates during the move, start `ros2 topic echo`
before launching the lesson and omit `--once`. Match each value to the joint
listed in `name`.

## PyBullet view

PyBullet provides a 3D Panda model and a torque-driven physics simulation.
Inverse dynamics converts the vector of acceleration references into joint
torques and holds inactive joints near the home posture. The same observer and
feedback law work with both plants. [PyBullet Quickstart Guide](https://github.com/bulletphysics/bullet3/blob/master/docs/pybullet_quickstart_guide/PyBulletQuickstartGuide.md.html)

From the workspace root, install PyBullet into a virtual environment using the
same Python version as ROS. On Ubuntu 24.04, PyBullet 3.2.7 builds from source,
so the install can take several minutes. [PyBullet 3.2.7 distribution files](https://pypi.org/project/pybullet/3.2.7/#files)

```bash
sudo apt install python3-venv python3-dev
/usr/bin/python3 -m venv --system-site-packages .venv-pybullet
source .venv-pybullet/bin/activate
python -m pip install pybullet==3.2.7
source install/setup.bash
ros2 launch franka_state_feedback lesson.launch.py backend:=pybullet gui:=true
```

Use `backend:=pybullet gui:=false` for the same physics on a headless machine.

## Equations and topics

For each selected joint, the sample period is $h=0.01$ s, the state is
$x=[q,\dot q]^T$, and the measurement is $y=q$. The model input $u$ is the
joint acceleration in rad/s². Stacking the individual states gives a
block-diagonal model with one copy of the double integrator per joint.

```text
A = [0  1]     B = [0]     C = [1  0]
    [0  0]         [1]

Plant       x_dot     = A x + B u
Observer    x_hat_dot = A x_hat + B u + H (y - C x_hat)
Euler step  x_hat_new = x_hat_old + h x_hat_dot_old
Feedback    u         = kp (q_ref - q_hat) - kd dq_hat
```

The continuous observer gain $H$ uses `position_gain:=24.0` and
`velocity_gain:=140.0` by default, placing the poles of $A-HC$ at $-10$
and $-14$ s⁻¹. The observer uses the previous measured angle and the input
reported for the elapsed interval. The controller clips acceleration to
±4 rad/s² per joint. The linear simulator also uses Euler, so its position step
omits the exact constant-acceleration term $\tfrac12 h^2u$.

| Topic under `/franka_state_feedback` | Data to inspect |
| --- | --- |
| `joint_sample` | Measured angles and applied inputs in `name` order |
| `estimated_joint_state` | Estimated angles and angular velocities in `name` order |
| `true_joint_state` | Simulated angles and angular velocities in `name` order |
| `acceleration_reference` | Seven acceleration slots in Panda joint order, with zeros for inactive joints |

Try `kd:=4.0` and compare the tracking response against the default `kd:=8.0`.
