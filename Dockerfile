FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    procps python3-pytest \
    ros-jazzy-controller-manager ros-jazzy-gz-ros2-control ros-jazzy-joint-state-broadcaster \
    ros-jazzy-joint-trajectory-controller ros-jazzy-kdl-parser ros-jazzy-ros-gz-bridge \
    ros-jazzy-ros-gz-sim ros-jazzy-rosbag2-storage-mcap ros-jazzy-ur-description ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY src src
RUN . /opt/ros/jazzy/setup.sh && colcon build --event-handlers console_cohesion+ --cmake-args -DCMAKE_BUILD_TYPE=Release
RUN printf '#!/bin/bash\nsource /ws/install/setup.bash\nexec "$@"\n' > /run.sh && chmod +x /run.sh
COPY trials trials
COPY tests tests
COPY bags bags
ENTRYPOINT ["/run.sh"]
