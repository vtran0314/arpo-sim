#!/bin/bash
# Entrypoint for the Python agents (PyTorch) container.
set -e

# Source ROS 2 if this image was built with it (ROS_ONLINE=true).
# .bashrc only covers interactive shells, so this also handles `docker run <image> python ...`.
if [ -n "${ROS_DISTRO}" ] && [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
    source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi

# Source the workspace overlay if it has been built.
if [ -f "/home/dev/ws/install/setup.bash" ]; then
    source "/home/dev/ws/install/setup.bash"
fi

# Hand off to the container command (defaults to CMD ["bash"]).
exec "$@"
