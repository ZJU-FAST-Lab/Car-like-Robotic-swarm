# Car-like Robotic Swarm (Ma et al., "Decentralized Planning for Car-Like Robotic Swarm in Cluttered
# Environments", IROS 2023) on ROS 1 Noetic / Ubuntu 20.04, CPU only, headless.
#
# Build:   docker build -t osrr/zju-fast-lab__car-like-robotic-swarm:demo .
#
# Demo:    the scene of the upstream swarm.launch (8 cars, 23 obstacles, 6 m/s) without RViz; the
#          "2D Nav Goal" click is replaced by a script, all trajectories are recorded, and an independent
#          check of the full car rectangles against each other and against the obstacles ends with
#          "[demo] RESULT: PASS|FAIL" (about 3 minutes):
#          docker run --rm osrr/zju-fast-lab__car-like-robotic-swarm:demo
#
# Batches: the experiments of the replication (scenes, goals and seeds are in docker/carswarm/scenes.py):
#          docker run --rm -v <out>:/out osrr/zju-fast-lab__car-like-robotic-swarm:demo \
#            /ws/docker/run_batch.sh released full 6 0 9
#          arguments: scene (released | case1 | case2 | case3 | case3r), planner (full | no_tg | no_sp | none | tg6),
#          maximum speed in m/s, first and last trial number.
#          env: RTF (simulated seconds per real second, default 0.25), OUT (default /out if it is
#          mounted, else a fresh temporary directory)

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# The image's ROS apt source (snapshots.ros.org) answers 403: use packages.ros.org with the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get -o Acquire::Retries=5 update \
    && apt-get -o Acquire::Retries=5 install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list

# libompl-dev and libgoogle-glog-dev are not named in the README (upstream issues 4 and 17).
RUN apt-get -o Acquire::Retries=5 update \
    && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
        libompl-dev libgoogle-glog-dev libprotobuf-dev protobuf-compiler \
        ros-noetic-rviz ros-noetic-costmap-2d ros-noetic-base-local-planner python3-numpy \
    && rm -rf /var/lib/apt/lists/*

COPY src /ws/src

# The packages do not declare that they need the generated message headers (upstream issues 4 and 6):
# generate the messages first, then build everything.
RUN . /opt/ros/noetic/setup.sh && cd /ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j2 \
        kinematics_simulator_generate_messages_cpp swarm_bridge_generate_messages_cpp \
        decomp_ros_msgs_generate_messages_cpp \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j2

# Second planner binary for the ablation study of Fig. 10 (switches that are not in the released code).
# The full method always runs the unmodified binary.
COPY docker/ablation.patch /ws/docker/ablation.patch
RUN . /opt/ros/noetic/setup.sh && cd /ws && B=devel/lib/traj_planner \
    && cp $B/planner_node /ws/planner_node_released \
    && patch -p1 < docker/ablation.patch \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j2 planner_node \
    && mv $B/planner_node $B/planner_node_ablation \
    && mv /ws/planner_node_released $B/planner_node \
    && patch -R -p1 < docker/ablation.patch

COPY docker /ws/docker
RUN chmod +x /ws/docker/*.sh /ws/docker/carswarm/*.py \
    && chmod +x /ws/src/simulator/map_generator/src/map_generator_easy.py \
    && useradd -m -u 1000 swarm
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
USER swarm
CMD ["/ws/docker/run_demo.sh"]
