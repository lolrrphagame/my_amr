## Physical AMR bringup

See [Quick Start](QUICK_START.md) for ROS 2 Humble startup and activation. The
[Master navigation and acceptance report](docs/MASTER_ACCEPTANCE.md) covers sequential
Nav2 Goals and rollback for both repositories. The [Phase 6F.1 audit](docs/PHASE_6F1.md)
documents the original split-domain architecture, and
[troubleshooting](docs/TROUBLESHOOTING.md) lists component logs.

On the Laptop, the physical configuration uses the Humble RPP plugin
with wheel-feasibility projection and collision recheck. The Pi build
uses `-DAMR_BUILD_NAV_CONTROLLER=OFF` because the controller runs on the
Laptop. Normal launch keeps RViz ownership. See the quick start for the
Web control acceptance gate and exclusive Web launch argument.

## Robot Package Template

This is a GitHub template. You can make your own copy by clicking the green "Use this template" button.

It is recommended that you keep the repo/package name the same, but if you do change it, ensure you do a "Find all" using your IDE (or the built-in GitHub IDE by hitting the `.` key) and rename all instances of `my_amr` to whatever your project's name is.

Note that each directory currently has at least one file in it to ensure that git tracks the files (and, consequently, that a fresh clone has direcctories present for CMake to find). These example files can be removed if required (and the directories can be removed if `CMakeLists.txt` is adjusted accordingly).
