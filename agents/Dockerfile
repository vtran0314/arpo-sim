#Dockerfile for Creating Image for Python Agents
ARG OS_VERSION=ubuntu:24.04
FROM ${OS_VERSION}

ARG ROS_ONLINE=false
ARG ROS_DISTRO=lyrical
ARG HOST_UID=1000
ARG HOST_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

COPY apt-packages.txt /tmp/apt-packages.txt
RUN apt-get -y update && apt-get install -y --no-install-recommends python3 && \
    xargs -a /tmp/apt-packages.txt apt-get install -y --no-install-recommends && \
    rm -rf /var/lib/apt/lists/* && \
    rm /tmp/apt-packages.txt

COPY requirements.txt /tmp/requirements.txt
# CUDA=false: no NVIDIA GPU, install CPU-only PyTorch (much smaller; overrides TORCH_INDEX_URL).
# Optional PyTorch wheel index, e.g. https://download.pytorch.org/whl/cu132 for
# Jetson (JetPack 7.x, arm64 CUDA). Empty = torch comes from PyPI like everything else.
ARG CUDA=true
ARG TORCH_INDEX_URL=""
RUN if [ "$CUDA" = "false" ]; then \
        TORCH_INDEX_URL="https://download.pytorch.org/whl/cpu"; \
    fi; \
    if [ -n "$TORCH_INDEX_URL" ]; then \
        PIP_BREAK_SYSTEM_PACKAGES=1 python3 -m pip install --no-cache-dir \
            --index-url "$TORCH_INDEX_URL" torch torchvision; \
    fi
# Pin the torch/torchvision already installed (from the step above or the base image)
# so pip can't swap them for CPU-only PyPI wheels. Empty when none is installed.
# PIP_BREAK_SYSTEM_PACKAGES works on new pip and is ignored by old pip.
RUN (python3 -m pip freeze 2>/dev/null | grep -iE '^(torch|torchvision)==' > /tmp/constraints.txt || true) && \
    PIP_BREAK_SYSTEM_PACKAGES=1 python3 -m pip install --no-cache-dir \
        -c /tmp/constraints.txt -r /tmp/requirements.txt && \
    rm /tmp/requirements.txt /tmp/constraints.txt


RUN if [ "$ROS_ONLINE" = "true" ]; then \
        apt-get update && apt-get upgrade -y && apt-get install -y --no-install-recommends \
            ros-${ROS_DISTRO}-desktop \
            ros-${ROS_DISTRO}-ros-gz \
            ros-${ROS_DISTRO}-gz-transport-vendor \
            ros-${ROS_DISTRO}-gz-msgs-vendor \
            ros-${ROS_DISTRO}-geographic-msgs \
            ros-${ROS_DISTRO}-mavros \
            ros-${ROS_DISTRO}-mavros-msgs \
            python3-pyqt5 \
            ros-dev-tools \
            libglfw3-dev \
            libglfw3 \
            python3-colcon-common-extensions \
            mesa-utils \
            git vim sudo xterm \
        && rm -rf /var/lib/apt/lists/*\ 
    ;else \
        echo "Skipping ROS2";\
    fi

RUN userdel -r ubuntu 2>/dev/null || true \
 && groupadd -g ${HOST_GID} dev \
 && useradd -m -u ${HOST_UID} -g ${HOST_GID} -s /bin/bash dev

USER dev
WORKDIR /home/dev/ws

RUN if [ "$ROS_ONLINE" = "true" ]; then \
        echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc; \
    fi

COPY --chown=dev:dev entrypoint.sh /home/dev/entrypoint.sh
RUN chmod +x /home/dev/entrypoint.sh
ENTRYPOINT ["/home/dev/entrypoint.sh"]
CMD ["bash"]
