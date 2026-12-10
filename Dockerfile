FROM osrf/ros:humble-desktop-full

SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y \
    ros-humble-gazebo-plugins \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-joint-state-publisher \
    ros-humble-joint-state-publisher-gui \
    ros-humble-laser-filters \
    ros-humble-nav2-bringup \
    ros-humble-nav2-map-server \
    ros-humble-navigation2 \
    ros-humble-robot-localization \
    ros-humble-robot-state-publisher \
    ros-humble-rviz2 \
    ros-humble-slam-toolbox \
    ros-humble-teleop-twist-keyboard \
    ros-humble-xacro \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-ament-cmake-python \
    python3-colcon-common-extensions \
    python3-colcon-mixin \
    python3-rosdep \
    python3-vcstool \
    python3-yaml \
    python3-opencv \
    python3-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /root/robot_ws

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc

CMD ["bash"]
