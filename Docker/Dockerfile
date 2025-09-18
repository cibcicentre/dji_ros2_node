# Use the official ROS2 Humble base image
FROM ros:humble

# Install necessary dependencies
RUN apt-get update && apt-get install -y \
    python3-colcon-common-extensions \
    ros-humble-nav2-bringup \
    ros-humble-nav2-lifecycle-manager \
    ros-humble-nav2-planner \
    ros-humble-nav2-common \
    && rm -rf /var/lib/apt/lists/*

# Create a workspace
RUN mkdir -p ros2_ws/src
WORKDIR /home/ros2_ws

# Copy the package source code
COPY ../../.. /home/ros2_ws/src

# Build the workspace
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && colcon build --symlink-install"

# Source the setup script
RUN echo "source /home/ros2_ws/install/setup.bash" >> /root/.bashrc

# Set the entrypoint to source the setup script and keep the container running
ENTRYPOINT ["/bin/bash", "-c", "source /home/ros2_ws/install/setup.bash && tail -f /dev/null"]