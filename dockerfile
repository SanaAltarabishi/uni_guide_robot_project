FROM osrf/ros:jazzy-desktop

RUN apt-get update && apt-get install -y \
    ros-jazzy-ros-gz \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-robot-localization \
    ros-jazzy-twist-mux \
    ros-jazzy-tf2-tools \
    python3-colcon-common-extensions \
    x11-apps \
    && rm -rf /var/lib/apt/lists/*

ENV WS_DIR=/ws
ENV ROS_DOMAIN_ID=42

USER ubuntu
WORKDIR $WS_DIR

RUN echo "source /opt/ros/jazzy/setup.bash" >> /home/ubuntu/.bashrc
RUN echo "source $WS_DIR/install/setup.bash" >> /home/ubuntu/.bashrc