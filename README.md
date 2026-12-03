## Physical AMR bringup

The [Quick Start](QUICK_START.md) runs ROS 2 Humble on the Pi and Laptop using
the Dashboard launcher and the shared LAN configuration at
`~/.config/pbl4/lan.env`. The
[master acceptance report](docs/MASTER_ACCEPTANCE.md) records the control
path, regression results, physical test limits and rollback.

Nav2 uses NavFn and the Feasible RPP plugin on the Laptop. A local velocity
node gates the controller's output on live feedback and the selected human
interface. The Pi checks the DDS writer, command stamps and deadman before
sending UART commands to the ESP32. Both hosts and the optional Web
Dashboard share domain 42. The Pi build uses
`-DAMR_BUILD_NAV_CONTROLLER=OFF`.

Use **AMR Drive** in RViz to check motion readiness. Web control uses the
same native actions with a live browser lease. Mapping and commissioning
retain their original separate launch modes.

## Robot Package Template

This is a GitHub template. You can make your own copy by clicking the green "Use this template" button.

It is recommended that you keep the repo/package name the same, but if you do change it, ensure you do a "Find all" using your IDE (or the built-in GitHub IDE by hitting the `.` key) and rename all instances of `my_amr` to whatever your project's name is.

Note that each directory currently has at least one file in it to ensure that git tracks the files (and, consequently, that a fresh clone has direcctories present for CMake to find). These example files can be removed if required (and the directories can be removed if `CMakeLists.txt` is adjusted accordingly).
