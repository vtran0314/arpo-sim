ARG ROS_DISTRO=lyrical

# ── Stage 1: build Rmagine + RadaRays artifacts ────────────────────────────────
# No gz-sim packages here — plugin is built in Stage 2 against the runtime's
# vendored Gazebo to avoid gz-plugin SONAME mismatch.
FROM nvidia/cuda:12.6.0-devel-ubuntu24.04 AS radar_builder

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build git wget pkg-config \
      libtbb-dev libeigen3-dev libglfw3-dev libglm-dev libassimp-dev \
      libboost-dev libboost-filesystem-dev libboost-system-dev \
      libjsoncpp-dev glslang-tools libopencv-dev \
    && rm -rf /var/lib/apt/lists/*

# Intel Embree 4 pre-built binary (CPU ray tracing backend)
ARG EMBREE_VERSION=4.3.3
RUN wget -q https://github.com/RenderKit/embree/releases/download/v${EMBREE_VERSION}/embree-${EMBREE_VERSION}.x86_64.linux.tar.gz \
      -O /tmp/embree.tar.gz \
    && tar -xf /tmp/embree.tar.gz -C /opt --strip-components=1 \
    && rm /tmp/embree.tar.gz

ENV embree_DIR=/opt/lib/cmake/embree-${EMBREE_VERSION}
ENV LD_LIBRARY_PATH=/opt/lib:${LD_LIBRARY_PATH}

# NVIDIA OptiX headers (GPU backend; runtime ships with NVIDIA driver)
RUN git clone --depth 1 https://github.com/NVIDIA/optix-dev.git /opt/optix-dev
ENV OptiX_INCLUDE_DIR=/opt/optix-dev/include

# Rmagine (ray tracing abstraction layer — Embree CPU + CUDA/OptiX GPU)
ARG RMAGINE_VERSION=main
RUN git clone --depth 1 --branch ${RMAGINE_VERSION} \
      https://github.com/uos/rmagine.git /tmp/rmagine \
    && cmake -S /tmp/rmagine -B /tmp/rmagine/build \
         -G Ninja \
         -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_INSTALL_PREFIX=/usr/local \
         -DRMAGINE_BUILD_EMBREE_BACKEND=ON \
         -DRMAGINE_BUILD_CUDA_BACKEND=ON \
         -DRMAGINE_BUILD_OPTIX_BACKEND=ON \
         -DOptiX_INCLUDE_DIR=${OptiX_INCLUDE_DIR} \
    && cmake --build /tmp/rmagine/build --parallel $(nproc) \
    && cmake --install /tmp/rmagine/build \
    && rm -rf /tmp/rmagine

# RadaRays core: clone upstream (ROS1 catkin), extract pure-C++ files,
# build against our CMakeLists.txt + replacement catkin-generated headers.
COPY radarays/ /tmp/radarays-build/
RUN git clone --depth 1 https://github.com/uos/radarays_ros.git /tmp/radarays_ros \
    && mkdir -p /tmp/radarays-build/src \
    && cp -r /tmp/radarays_ros/src/radarays_ros /tmp/radarays-build/src/ \
    && cp -r /tmp/radarays_ros/include/radarays_ros/. /tmp/radarays-build/include/radarays_ros/ \
    && rm -f /tmp/radarays-build/src/radarays_ros/ros_helper.cpp \
             /tmp/radarays-build/src/radarays_ros/Radar.cpp \
             /tmp/radarays-build/src/radarays_ros/RadarCPU.cpp \
             /tmp/radarays-build/src/radarays_ros/RadarGPU.cpp \
    && rm -rf /tmp/radarays_ros \
    && cmake -S /tmp/radarays-build -B /tmp/radarays-build/build \
         -G Ninja \
         -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_INSTALL_PREFIX=/usr/local \
    && cmake --build /tmp/radarays-build/build --parallel $(nproc) \
    && cmake --install /tmp/radarays-build/build \
    && rm -rf /tmp/radarays-build

# Stub libiomp5.so — rmagine-embree dlopen()s it at init time; Embree 4 no
# longer ships it. Without the stub, gz-sim's plugin loader reports a spurious
# "no plugins detected" error.
RUN printf 'void __kmp_stub(){}\n' > /tmp/iomp5_stub.c \
    && gcc -shared -fPIC -Wl,-soname,libiomp5.so \
           /tmp/iomp5_stub.c -o /usr/local/lib/libiomp5.so \
    && ldconfig \
    && rm /tmp/iomp5_stub.c

# Collect CPU/Embree runtime artifacts into staging dir (no plugin yet).
# libassimp.so.5 is included because the runtime base image (Ubuntu 26.04)
# only ships libassimp6 — we bring the Ubuntu 24.04 .so.5 so rmagine-embree
# can resolve its SONAME without conflicting with the system .so.6.
RUN mkdir -p /radar-stage && \
    cp -P \
      /usr/local/lib/libradarays.so \
      /usr/local/lib/librmagine-core.so* \
      /usr/local/lib/librmagine-embree.so* \
      /usr/local/lib/libiomp5.so \
      /usr/local/lib/libembree4.so* \
      /usr/local/lib/libtbb.so* \
      /usr/local/lib/libtbbmalloc.so* \
      /radar-stage/ && \
    # Ubuntu 24.04 libs that rmagine-embree depends on but Ubuntu 26.04 doesn't ship
    cp -P \
      /usr/lib/x86_64-linux-gnu/libassimp.so.5* \
      /usr/lib/x86_64-linux-gnu/libdraco.so.8* \
      /usr/lib/x86_64-linux-gnu/libminizip.so.1* \
      /usr/lib/x86_64-linux-gnu/libpugixml.so.1* \
      /radar-stage/ 2>/dev/null || true

# ── Stage 2: build gz-sim System Plugin against runtime's vendored Gazebo ──────
# Using the same ROS base image as the runtime ensures the plugin links against
# the identical gz-plugin SONAME (libgz-plugin.so.4) that gz sim will use.
FROM osrf/ros:${ROS_DISTRO}-desktop AS plugin_builder

ARG ROS_DISTRO
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      cmake ninja-build build-essential \
      ros-${ROS_DISTRO}-ros-gz \
    && rm -rf /var/lib/apt/lists/*

# Copy Rmagine + RadaRays headers, libs, and cmake configs from radar_builder
COPY --from=radar_builder /usr/local/include/ /usr/local/include/
COPY --from=radar_builder /usr/local/lib/librmagine*.so* /usr/local/lib/
COPY --from=radar_builder /usr/local/lib/libradarays.so /usr/local/lib/
COPY --from=radar_builder /usr/local/lib/libembree4.so* /usr/local/lib/
COPY --from=radar_builder /usr/local/lib/libtbb.so* /usr/local/lib/
COPY --from=radar_builder /usr/local/lib/libtbbmalloc.so* /usr/local/lib/
COPY --from=radar_builder /usr/local/lib/cmake/ /usr/local/lib/cmake/
RUN ldconfig

# Build the plugin. Source ROS setup.bash first so cmake can find the vendored
# gz packages via CMAKE_PREFIX_PATH (set by setup.bash).
COPY ws/src/arpo/plugin/radar/ /tmp/radar_plugin/
RUN /bin/bash -c "\
    source /opt/ros/${ROS_DISTRO}/setup.bash && \
    cmake -S /tmp/radar_plugin -B /tmp/radar_plugin/build \
         -G Ninja \
         -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_INSTALL_PREFIX=/usr/local && \
    cmake --build /tmp/radar_plugin/build --parallel \$(nproc) && \
    cmake --install /tmp/radar_plugin/build && \
    rm -rf /tmp/radar_plugin/build"

# ── Stage 3: arpo-sim runtime ─────────────────────────────────────────────────
FROM osrf/ros:${ROS_DISTRO}-desktop

ARG ROS_DISTRO
ARG HOST_UID=1000
ARG HOST_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get upgrade -y && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ros-gz \
      ros-${ROS_DISTRO}-gz-transport-vendor \
      ros-${ROS_DISTRO}-gz-msgs-vendor \
      ros-${ROS_DISTRO}-geographic-msgs \
      ros-${ROS_DISTRO}-mavros \
      ros-${ROS_DISTRO}-mavros-msgs \
      python3-pyqt5 \
      ros-dev-tools \
      python3-colcon-common-extensions \
      mesa-utils \
      git vim sudo xterm \
    && rm -rf /var/lib/apt/lists/*

# Copy radar CPU/Embree runtime libraries from radar_builder
COPY --from=radar_builder /radar-stage/ /usr/local/lib/
# Plugin and mesh assets come from plugin_builder (built against vendored gz)
COPY --from=plugin_builder /usr/local/lib/libRadarPlugin.so /usr/local/lib/
COPY --from=plugin_builder /usr/local/share/radarays_plugin/ /usr/local/share/radarays_plugin/
RUN ldconfig

# gz-sim will search this path for System plugins
ENV GZ_SIM_SYSTEM_PLUGIN_PATH=/usr/local/lib

# Ubuntu 24.04 images ship a default "ubuntu" user at UID 1000; remove it
# so the host UID can be reused.
RUN userdel -r ubuntu 2>/dev/null || true \
 && groupadd -g ${HOST_GID} dev \
 && useradd -m -u ${HOST_UID} -g ${HOST_GID} -s /bin/bash dev \
 && echo "dev ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/dev

USER dev
WORKDIR /home/dev/ws
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc \
 && echo "[ -f ~/ws/install/setup.bash ] && source ~/ws/install/setup.bash" >> ~/.bashrc

COPY --chown=dev:dev entrypoint.sh /home/dev/entrypoint.sh
RUN chmod +x /home/dev/entrypoint.sh
ENTRYPOINT ["/home/dev/entrypoint.sh"]
CMD ["bash"]
