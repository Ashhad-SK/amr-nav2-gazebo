FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
      ros-jazzy-robot-localization ros-jazzy-nav2-simple-commander \
      ros-jazzy-teleop-twist-keyboard ros-jazzy-xacro liburdfdom-tools \
      python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src ./src
RUN . /opt/ros/jazzy/setup.sh && colcon build --symlink-install

RUN echo "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash" >> /root/.bashrc
CMD ["bash"]
