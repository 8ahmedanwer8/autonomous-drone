# Simulation-only dev image: ROS 2 Jazzy + Gazebo Harmonic + PX4 SITL.
FROM ros:jazzy-ros-base

ARG PX4_VERSION=v1.18.0
ARG AGENT_VERSION=v2.4.3
# Parallel compile jobs. Kept low so a 16 GB laptop stays responsive.
ARG JOBS=4

ENV DEBIAN_FRONTEND=noninteractive

# --- PX4 dependencies and Gazebo Harmonic, via PX4's own setup script ---
# --no-nuttx skips the firmware toolchain, which is only needed for real hardware.
ADD https://raw.githubusercontent.com/PX4/PX4-Autopilot/${PX4_VERSION}/Tools/setup/ubuntu.sh /tmp/px4setup/ubuntu.sh
ADD https://raw.githubusercontent.com/PX4/PX4-Autopilot/${PX4_VERSION}/Tools/setup/requirements.txt /tmp/px4setup/requirements.txt
# The base image already has apt-installed Python packages that pip cannot uninstall, so
# install alongside them. NumPy stays on 1.26, which ROS's compiled modules expect.
RUN echo 'numpy==1.26.4' > /tmp/px4setup/constraints.txt \
 && PIP_CONSTRAINT=/tmp/px4setup/constraints.txt PIP_IGNORE_INSTALLED=1 \
    RUNS_IN_DOCKER=true bash /tmp/px4setup/ubuntu.sh --no-nuttx \
 && apt-get install -y --no-install-recommends ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap \
 && rm -rf /tmp/px4setup /var/lib/apt/lists/* /root/.cache

# --- Micro XRCE-DDS Agent: the bridge between PX4 and ROS 2 ---
# Installed under its own prefix so its Fast DDS copy does not clash with ROS's.
RUN git clone --depth 1 --branch ${AGENT_VERSION} https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/agent \
 && cmake -S /tmp/agent -B /tmp/agent/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/xrce \
 && cmake --build /tmp/agent/build -j${JOBS} \
 && cmake --install /tmp/agent/build \
 && rm -rf /tmp/agent

# The base image ships a user "ubuntu" with UID 1000, matching a typical host user.
RUN mkdir -p /opt/PX4-Autopilot /opt/px4_ws && chown ubuntu:ubuntu /opt/PX4-Autopilot /opt/px4_ws
USER ubuntu

# --- PX4 SITL ---
RUN git clone --depth 1 --branch ${PX4_VERSION} --recurse-submodules --shallow-submodules \
      https://github.com/PX4/PX4-Autopilot.git /opt/PX4-Autopilot \
 && cd /opt/PX4-Autopilot \
 && CMAKE_BUILD_PARALLEL_LEVEL=${JOBS} make px4_sitl_default

# --- px4_msgs: message definitions matching this PX4 version ---
RUN git clone --depth 1 --branch ${PX4_VERSION} https://github.com/PX4/px4_msgs.git /opt/px4_ws/src/px4_msgs \
 && cd /opt/px4_ws \
 && . /opt/ros/jazzy/setup.sh \
 && MAKEFLAGS=-j${JOBS} colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log

RUN echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc \
 && echo 'source /opt/px4_ws/install/setup.bash' >> ~/.bashrc \
 && echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> ~/.bashrc

# --- Phase 2: mapping. Bridge Gazebo topics into ROS, OctoMap, and RViz to view the map ---
USER root
RUN apt-get update \
 && apt-get install -y --no-install-recommends ros-jazzy-ros-gz-bridge ros-jazzy-octomap ros-jazzy-rviz2 \
 && rm -rf /var/lib/apt/lists/*
USER ubuntu
# PX4 runs Gazebo on the loopback address; the bridge has to use the same one.
ENV GZ_IP=127.0.0.1

# --- Phase 5: VIO. evo scores estimated trajectories against ground truth ---
USER root
RUN echo 'numpy==1.26.4' > /tmp/constraints.txt \
 && PIP_CONSTRAINT=/tmp/constraints.txt pip install --break-system-packages --no-cache-dir evo \
 && rm /tmp/constraints.txt
USER ubuntu

WORKDIR /ws
