FROM ros:noetic-ros-core

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    python3-numpy \
    python3-pip \
    python3-rosdep \
    ros-noetic-catkin \
    ros-noetic-gazebo-ros \
    ros-noetic-gazebo-ros-control \
    ros-noetic-joint-state-controller \
    ros-noetic-effort-controllers \
    ros-noetic-controller-manager \
    ros-noetic-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install matplotlib

RUN rosdep init || true
RUN rosdep update || true

WORKDIR /root/catkin_ws

COPY ./src /root/catkin_ws/src

RUN /bin/bash -lc "source /opt/ros/noetic/setup.bash && catkin_make"

ENTRYPOINT ["/bin/bash"]
