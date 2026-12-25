#!/bin/bash
# Sources ROS 2 and the workspace, then runs the demo program.
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
export HOME="${HOME:-/tmp}"
[ -w "$HOME" ] || export HOME=/tmp
exec python3 /demo/demo.py "$@"
