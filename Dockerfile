# EGO-Planner (ZJU FAST Lab, RA-L 2021) - replication image, ROS Noetic, CPU only, headless.
# "EGO-Planner: An ESDF-Free Gradient-Based Local Planner for Quadrotors"
#
# Build (from the repo root, at most 3 parallel compile jobs):
#   docker build --progress=plain -t osrr/zju-fast-lab__ego-planner:demo .
# Run the default headless demo (3 flights across the 40 x 40 m simulated map):
#   docker run --rm osrr/zju-fast-lab__ego-planner:demo
# Options: -e SCENARIOS="mockamap forest:200:200 forest:800:0" -e TIMEOUT=120 -e GOAL_X=18 -e GOAL_Y=0
#          -e OUT=/out -v <dir>:/out   (keep logs, trajectories and planning times)
# The README trigger (RViz "2D Nav Goal") is replaced by a /move_base_simple/goal message.
# The simulator uses the CPU point-cloud sensor (local_sensing ENABLE_CUDA false, the upstream default).
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
# The image's ROS apt source (snapshots.ros.org/noetic/final) answers 403 Forbidden: switch to
# packages.ros.org with the current ROS signing key.
RUN grep -l snapshots.ros.org /etc/apt/sources.list.d/* | xargs -r rm -f \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        build-essential libarmadillo-dev python3-numpy python3-scipy \
    && rm -rf /var/lib/apt/lists/*

COPY src /catkin_ws/src
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

COPY docker /opt/demo
RUN chmod +x /opt/demo/run_demo.sh \
    && useradd -m -s /bin/bash demo
ENV ROS_MASTER_URI=http://localhost:11351 ROSCONSOLE_STDOUT_LINE_BUFFERED=1
USER demo
WORKDIR /home/demo
CMD ["/opt/demo/run_demo.sh"]
