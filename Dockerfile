# Start from the ROS 2 Humble base image
FROM osrf/ros:humble-desktop-full

# Install the GUI tool permanently
RUN apt-get update && apt-get install -y \
    ros-humble-joint-state-publisher-gui \
    && rm -rf /var/lib/apt/lists/*

# Set default working directory
WORKDIR /root/4_DOF_ARM_SIMULATION
