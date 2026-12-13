# Repository Guidelines

## Workspace Layout

This ROS 2 Lyrical workspace targets Ubuntu 26.04 and Gazebo Jetty. The seven packages live under `src/`. Keep OpenCV perception, EKF localization, and PID and behavior control in `mct443_perception`, `mct443_localization`, and `mct443_control`. Shared interfaces live in `mct443_msgs/msg/`. The robot Xacro is in `mct443_description/urdf/`, worlds in `mct443_gazebo/worlds/`, and full launches, RViz, and tests in `mct443_bringup`.

## Build, Run, and Test

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test
colcon test-result --verbose
```

Run `ros2 launch mct443_bringup task1_full.launch.py` or `task2_full.launch.py`. Use `rviz.launch.py` for ROS visualization. Add pytest cases in the relevant package’s `test/test_*.py` files. Run both scenarios with `scripts/benchmark.py` for runtime changes. Record measured completion time, lateral error, obstacle contacts, and outer boundary violations. Keep installation, execution, and actual results documented.

## Simulation Requirements

Task 1 follows black tape on a straight 10 m track with a 40 cm lane, using camera guidance, IMU heading stabilization, and encoder speed feedback. Task 2 starts in the right lane of a 10 m track with two 40 cm lanes. Place obstacles in the right lane at 4 m and the left at 8 m. Keep obstacle coordinates in the world and trigger smooth lane changes from sensor observations.

Keep the provisional 250 × 220 mm chassis, 1.5 kg mass, 65 mm wheels, 180 mm wheel separation, sensor mounts, and controller parameters adjustable. Model the camera, MPU6050 IMU, HC-SR04 range sensor, and encoders. Preserve emergency stops and stale-sensor handling. Use Gazebo Sim systems. Ask before system installations. Keep MATLAB and ESP32 firmware outside this simulation scope.

## Style and Contributions

Use four-space Python indentation, `snake_case` functions and modules, `PascalCase` classes and message names, and the `mct443_` package prefix. Keep tunables in package YAML files and include units in parameter names where helpful. Preserve unrelated files. Leave generated build, install, and log output out of commits. Use short, imperative commit subjects and report the checks run. Commit and push verified source only when the specified remote is private and write access is available.
