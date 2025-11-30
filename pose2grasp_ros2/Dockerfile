FROM osrf/ros:humble-desktop-full

# Install dependencies
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-colcon-common-extensions \
    ros-humble-cv-bridge \
    ros-humble-tf2-ros \
    ros-humble-tf2-geometry-msgs \
    ros-humble-xacro \
    ros-humble-joint-state-publisher-gui \
    && rm -rf /var/lib/apt/lists/*

# Install Python requirements
RUN pip3 install \
    opencv-python \
    numpy \
    open3d \
    joblib \
    scikit-learn \
    xgboost

# Create workspace
WORKDIR /root/pose2grasp_ros2
COPY . /root/pose2grasp_ros2/

# Build
RUN /bin/bash -c "source /opt/ros/humble/setup.bash && colcon build"

# Source entrypoint
COPY ./entrypoint.sh /
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
