# syntax=docker/dockerfile:1

# ####################################################
#                   Basic setup                      #
# ####################################################

# Start from the base image created by Murillo.
FROM murilomarinho/sas:jazzy

# Use bash for Dockerfile RUN instructions.
SHELL ["/bin/bash", "-c"]

# declare environment variables and arguments
ENV ROS_DOMAIN_ID=42
ENV BASH_ENV=/etc/bash_env
ARG SAS_TOOLS_COMMIT=f376f7dba8b9c3801eb4207bfa8559745ecc8f0d
ARG UNITREE_SDK2_COMMIT=21d0a3b2c46ee48c8fdf2783becb6be3beb0a59b
ARG UNITREE_DRIVERS_COMMIT=6f146afadae769e71a597b18fe21f2918b67ad9c

# Set working directory
WORKDIR /root/ros_ws

# ####################################################
#            Install standard packages               #
# ####################################################

# Needed packages include git, open CV, and the camera image transports used by the videohub feed.
RUN apt-get update && \
    apt-get purge -y 'ros-jazzy-sas-*-dbgsym' && \
    apt-get install -y --only-upgrade 'ros-jazzy-sas-*' && \
    apt-get install -y --no-install-recommends \
      git \
      libopencv-dev \
      ros-jazzy-image-transport \
      ros-jazzy-compressed-image-transport \
      ros-jazzy-ffmpeg-image-transport && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

# ####################################################
#           Configure shell environment              #
# ####################################################

RUN mkdir -p /root/ros_ws/src && \
    cat <<'EOF' > /etc/bash_env
source /opt/ros/jazzy/setup.bash
if [ -f /root/ros_ws/install/setup.bash ]; then
    source /root/ros_ws/install/setup.bash
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
EOF

RUN echo "source /etc/bash_env" >> /root/.bashrc

# ####################################################
#              Clone source dependencies             #
# ####################################################

# Fetch pinned source dependencies as detached checkouts.
RUN git clone --branch main --single-branch \
      https://github.com/Adorno-Lab/sas_tools.git /root/ros_ws/src/sas_tools && \
    git -C /root/ros_ws/src/sas_tools checkout --detach "${SAS_TOOLS_COMMIT}" && \
    git clone --branch main --single-branch \
      https://github.com/unitreerobotics/unitree_sdk2.git /root/ros_ws/src/unitree_sdk2 && \
    git -C /root/ros_ws/src/unitree_sdk2 checkout --detach "${UNITREE_SDK2_COMMIT}" && \
    git clone --branch main --single-branch \
      https://github.com/Adorno-Lab/unitree_drivers.git /root/ros_ws/src/unitree_drivers && \
    git -C /root/ros_ws/src/unitree_drivers checkout --detach "${UNITREE_DRIVERS_COMMIT}"

# ####################################################
#          Build and install CMake libraries         #
# ####################################################

# These upstream projects (the Unitree SDK and the Unitree Drivers library) 
# are CMake libraries, not ROS packages, so install them before building the 
# ROS packages in the workspace.
RUN cmake -S /root/ros_ws/src/unitree_sdk2 \
          -B /tmp/unitree_sdk2_build \
          -DCMAKE_BUILD_TYPE=Release \
          -DCMAKE_INSTALL_PREFIX=/usr/local \
          -DBUILD_EXAMPLES=OFF && \
    cmake --build /tmp/unitree_sdk2_build -j$(nproc) && \
    cmake --install /tmp/unitree_sdk2_build && \
    cmake -S /root/ros_ws/src/unitree_drivers \
          -B /tmp/unitree_build \
          -DCMAKE_BUILD_TYPE=Release \
          -DCMAKE_INSTALL_PREFIX=/usr/local && \
    cmake --build /tmp/unitree_build -j$(nproc) && \
    cmake --install /tmp/unitree_build && \
    ldconfig

# ########################################################
#           Copy source files from this repo             #
# ########################################################

COPY . /root/ros_ws/src/sas_robot_driver_unitree_h1/

# ####################################################
#              Build the ROS 2 workspace             #
# ####################################################

RUN source /opt/ros/jazzy/setup.bash && \
    colcon build \
      --packages-up-to sas_robot_driver_unitree_h1 \
      --cmake-args -DCMAKE_BUILD_TYPE=Release

# ####################################################
#         Define interactive terminal helpers        #
# ####################################################

RUN cat <<'EOF' >> /root/.bashrc

# Rebuild the H1 package and its workspace dependencies.
build_and_source() {
    (
        cd /root/ros_ws || exit 1

        source /opt/ros/jazzy/setup.bash || exit 1
        colcon build \
            --packages-up-to sas_robot_driver_unitree_h1 \
            --cmake-args -DCMAKE_BUILD_TYPE=Release
    ) || return 1

    source /root/ros_ws/install/setup.bash
}

# Launch the real-robot launch file.
launch_h1_driver() {
    if [ "$#" -lt 1 ]; then
        echo "Usage: launch_h1_driver <robot_name> [launch arguments...]"
        return 1
    fi

    local robot_name="$1"
    shift

    if [ "${robot_name}" = "dummy" ]; then
        ros2 launch sas_robot_driver_unitree_h1 \
            dummy_H1_launch.py \
            "$@"
    else
        ros2 launch sas_robot_driver_unitree_h1 \
            real_H1_launch.py \
            "robot_name:=${robot_name}" \
            "$@"
    fi
}
EOF

# ####################################################
#           Declare entrypoint and command           #
# ####################################################

# Keep the entrypoint outside the workspace so a development
# bind mount over the workspace wouldn't hide it.
COPY docker/h1_entrypoint.sh /usr/local/bin/h1_entrypoint.sh
RUN chmod +x /usr/local/bin/h1_entrypoint.sh

ENTRYPOINT ["/usr/local/bin/h1_entrypoint.sh"]

# Clear any default command inherited from the base image.
# A robot name must be supplied explicitly.
CMD []
