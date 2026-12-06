# my_amr

ROS 2 Humble bringup and robot-description package for the PBL4 differential-drive AMR.

## Supported workflows

- **Simulation:** the simulation launch starts the robot description, controllers, and Gazebo support.
- **Mapping:** the mapping launch starts the supported SLAM and RViz configuration.
- **Navigation:** the laptop and Raspberry Pi launch paths use the existing Nav2 stack, native velocity admission, UART bridge, odometry, and diagnostics.
- **Diagnostics:** use the dedicated diagnostics launch or the opt-in tracing described in the operational documentation.

For physical operation, follow the [PBL4 quick start](QUICK_START.md). The Dashboard repository contains the [ROS 2 architecture audit](https://github.com/lolrrphagame/RobotAMR_WebDashboard/blob/main/ROS2_ARCHITECTURE_AUDIT.md), [diagnostics guide](https://github.com/lolrrphagame/RobotAMR_WebDashboard/blob/main/ROS2_DIAGNOSTICS.md), [master acceptance record](docs/MASTER_ACCEPTANCE.md), and [deployment and rollback procedure](https://github.com/lolrrphagame/RobotAMR_WebDashboard/blob/main/acceptance/phase7a6/DEPLOYMENT_AND_ROLLBACK.md).

The robot has a master power switch and no independent hardware emergency stop. Preserve the existing safety checks and verify the final stationary STOP before closing a bringup.

## Build and test

From a ROS 2 Humble environment:

    source /opt/ros/humble/setup.bash
    cd ~/dev_ws
    colcon build --symlink-install --packages-select my_amr
    colcon test --packages-select my_amr
    colcon test-result --verbose

Launch and configuration tests require the package dependencies listed in **package.xml**. The package installs its launch files, supported RViz configurations, robot description, maps/configuration resources, and bringup helpers through **CMakeLists.txt**.

## Current package areas

- **launch/** contains simulation, mapping, navigation, robot-state, and diagnostics launch entry points.
- **amr_bringup/** contains supervised Pi and laptop process setup.
- **description/** contains the active URDF/Xacro model and ros2_control configuration.
- **config/** contains active SLAM, Nav2, AMCL, controller, and RViz settings.
- **tests/** contains mock bringup, supervision, activation, and diagnostics dependency coverage.

Use **main** for current checkout instructions. Historical phase records retain their original context and pin their source revisions where a checkout command is required.
