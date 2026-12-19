# MCT443s Autonomous Mobile Robot Simulation

**Physical robot** · [Operating guide, wiring, calibration and troubleshooting](hardware/README.md) · [Host firmware](hardware/CarHost/) · [Camera firmware](hardware/CameraNow/)

ROS 2 Lyrical and Gazebo Jetty simulate a differential-drive robot on two 10 m tracks. Task 1 follows black tape along a single 0.40 m lane. Task 2 starts in the right lane and avoids blocks at 4 m in the right lane and 8 m in the left lane. Each lane is 0.40 m wide. The obstacle positions are defined in the Task 2 world file. The controller receives a forward range measurement and switches lanes when the range drops below its trigger threshold.

## Repository layout

| Path | Contents |
| --- | --- |
| `src/mct443_bringup/` | Full scenario launch files, RViz setup, and world geometry tests |
| `src/mct443_description/` | Robot chassis, wheels, and sensors defined in Xacro |
| `src/mct443_gazebo/` | Gazebo worlds, track models, and ROS bridge launch configuration |
| `src/mct443_msgs/` | Shared lane and obstacle message definitions |
| `src/mct443_perception/` | Camera-based lane detection and forward range processing |
| `src/mct443_localization/` | Planar pose estimation using wheel motion and IMU heading |
| `src/mct443_control/` | Speed and steering control, lane-change logic, and safety stops |
| `src/amr_sensors/worlds/simple_robot.sdf` | Standalone Gazebo sensor model |
| `scripts/benchmark.py` | Scenario runner and measurement script |
| `docs/benchmarks/` | Saved benchmark reports for both scenarios |
| [`archive/`](archive/README.md) | Earlier Desktop workspace snapshot |

The scenario launch starts Gazebo, spawns the robot, and starts the ROS nodes. Simulated camera and range signals feed perception. Wheel motion and IMU heading feed localization. The controller uses those outputs to command the simulated drivetrain. These scenarios run in simulation.

## Installation

Use Ubuntu 26.04 with ROS 2 Lyrical, Gazebo Jetty, and `ros_gz` from the same ROS distribution. The ROS underlay must include the ROS CLI, `ros_gz_sim`, `ros_gz_bridge`, RViz2, Xacro, `robot_state_publisher`, and `cv_bridge`. The workspace also uses colcon, NumPy, OpenCV, and pytest.

On a fresh VM with the ROS 2 Lyrical APT repository already configured, the base packages are `ros-lyrical-desktop`, `ros-lyrical-ros-gz-sim`, `ros-lyrical-ros-gz-bridge`, and `ros-dev-tools`. With administrator approval, install them and initialize rosdep if needed:

```bash
sudo apt install ros-lyrical-desktop ros-lyrical-ros-gz-sim ros-lyrical-ros-gz-bridge ros-dev-tools
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro lyrical
```

Run the rosdep commands from the repository root, with the project source under `src/`. Skip `rosdep init` if it was previously initialized. Check dependencies and build:

```bash
source /opt/ros/lyrical/setup.bash
gz sim --versions
rosdep check --from-paths src --ignore-src --rosdistro lyrical
colcon build --symlink-install
source install/setup.bash
```

The verification VM already had the required build and runtime packages. Its rosdep database was uninitialized, so the installed packages were checked directly.

## Run the simulations

Open one scenario at a time. Both start autonomously after the sensor streams arrive.

```bash
ros2 launch mct443_bringup task1_full.launch.py
ros2 launch mct443_bringup task2_full.launch.py
```

The default launches the Gazebo server with headless rendering, including the camera and GPU range sensor. To open Gazebo's GUI, append `gz_options:='-v 3'` on a desktop with working 3D acceleration. Open RViz in a separate sourced terminal with `ros2 launch mct443_bringup rviz.launch.py`.

To restart a run, press **Ctrl+C** in the launch terminal, wait for shutdown, then rerun the same launch command. Gazebo’s **Restart** resets the world and can remove the robot because ROS spawns it at launch. Relaunching also resets the EKF, finish state, and controller.

Useful topics include `/perception/lane_debug`, `/perception/obstacle_state`, `/joint_states`, `/imu`, `/localization/odom`, and `/task/state`. Run `ros2 topic echo /task/state` to see the lane and finish states. If no sensor messages arrive, check `/clock`, `/camera/image`, and `/ultrasonic/scan`. In a restricted environment, ROS and Gazebo need local discovery sockets and writable log and cache directories. In a VM with software OpenGL, use `LIBGL_ALWAYS_SOFTWARE=1` if necessary.

Latch the emergency stop for the current controller process:

```bash
ros2 topic pub --once /safety/estop std_msgs/msg/Bool '{data: true}'
```

Restart the scenario to clear the latch. The controller also commands zero on close range, stale inputs, prolonged Task 1 tape loss before the finish approach, or finish. The timeout timer uses a steady clock so it can stop sending motion commands even if the simulation clock stalls.

## Model and control

- `mct443_description/urdf/amr.urdf.xacro` defines the provisional 250 × 220 mm chassis, 65 mm wheels, 180 mm wheel separation, and 1.5 kg total mass. Edit its Xacro defaults and adjust the sensor mounts and inertias when CAD is available.
- `mct443_gazebo` launches the worlds and bridges the RGB camera, IMU, narrow GPU range scan, and wheel joint feedback. The range scan models the forward field of view of the HC-SR04. The IMU supplies simulated heading. MPU6050 yaw behavior and the actual ESP32-S3 camera calibration will require separate modeling once the hardware is finalized.
- `mct443_perception` thresholds dark tape with OpenCV and estimates a lane center from visible boundaries. It also reduces the forward scan to the nearest valid range.
- `mct443_localization` uses a planar EKF. Gazebo DiffDrive integrates wheel motion, the EKF predicts from the wheel-derived twist, and the IMU corrects yaw. The estimate is published on `/localization/odom` and as the `odom → base_footprint` transform.
- `mct443_control` regulates forward speed with encoder-derived velocity feedback. Task 1 combines camera lateral error with EKF heading stabilization. Task 2 uses continuous pose feedback to approach the target lane at reduced speed after a range trigger. It rearms once the lane change settles and the measured range stays clear. Gazebo DiffDrive applies the wheel kinematics, with wheel speeds `(v ± ωb/2)/r` for wheel separation `b` and radius `r`.

Tune node parameters in each package's `config/` directory. The Task 1 and Task 2 controller files are `control_task1.yaml` and `control.yaml`. Additional parameter defaults are declared in the nodes and can be inspected with `ros2 param dump <node>`.

## Tests and benchmarks

```bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
python3 scripts/benchmark.py 1 --output /tmp/mct443-task1.json
python3 scripts/benchmark.py 2 --output /tmp/mct443-task2.json
```

The 18 pytest cases cover tape detection, range handling, EKF prediction and correction, PID saturation, lane-change rearming, emergency-stop and timeout behavior, and installed world geometry. Run the benchmark with any existing simulation stopped. It launches and shuts down its own scenario, writes JSON and a companion launch log, and returns nonzero if it fails to cross the finish, the controller fails to finish, an obstacle is contacted, the footprint crosses an outer boundary, or the lane-change sequence is incorrect. Increase `--timeout` on slower VMs.

Elapsed time uses simulation timestamps from the first 1 cm of travel through the first ground-truth sample at or beyond 10 m. Lateral RMSE and maximum error measure distance from the nearest lane center, including the Task 2 lane changes. Boundary violations count episodes in which the yaw-adjusted rectangular footprint crosses the outside edges. The internal divider is crossed intentionally in Task 2. Collision count measures distinct obstacle contact sensors that reported a contact. Ground-truth and contact topics are used only for measurement.

## Verified results

One headless run per task on Ubuntu 26.04.1, ROS 2 Lyrical, Gazebo Sim 10.5.0, and OpenCV 4.10. Both runs crossed 10 m and entered `FINISH`.

| Scenario | Sim time | Lateral RMSE | Peak lateral error | Obstacle contacts | Outer boundary violations |
| --- | ---: | ---: | ---: | ---: | ---: |
| Task 1 | 26.28 s | 3.1 mm | 6.6 mm | 0 | 0 |
| Task 2 | 29.16 s | 49.8 mm | 199.6 mm | 0 | 0 |

Task 2 changed right → left → right. Its peak nearest-center error occurs when crossing the divider, which is 200 mm from either center. Raw reports are in [Task 1 JSON](docs/benchmarks/task1.json) and [Task 2 JSON](docs/benchmarks/task2.json).

During shutdown on this VM, the Gazebo launcher needed SIGTERM after receiving SIGINT, and the installed ROS–Gazebo bridge sometimes exited with a segmentation fault. These events occurred after the finish measurements. The RViz launch and configuration were checked without a desktop rendering session.
