# Shared Windows/Linux runtime; Unity runs on the host.
# Build from the repository root:  docker build -t drone-sorting-ros -f ROS1/docker/Dockerfile ROS1
FROM ros:noetic-ros-base-focal
# Noetic's archive server sometimes refuses requests, which fails the whole update. Only tf2_msgs is
# missing from the base image, so it is built from source below and that server is not used.
RUN rm -f /etc/apt/sources.list.d/ros* \
    && apt-get update && apt-get install -y --no-install-recommends git python3-pip python3-numpy \
        python3-aiohttp \
    && rm -rf /var/lib/apt/lists/*
# 1.9.0 works with Noetic's own Python 3.8 and NumPy 1.17, so neither is replaced.
COPY requirements/runtime.txt /tmp/runtime.txt
RUN pip3 install --no-cache-dir -r /tmp/runtime.txt && pip3 check
# Same endpoint revision as ROS1/scripts/internal/config.sh.
RUN git clone https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git /ws/src/ROS-TCP-Endpoint \
    && git -C /ws/src/ROS-TCP-Endpoint checkout --quiet 993d366b8900bf9f3d2da444fde64c0379b4dc7c
RUN git clone --quiet --depth 1 --branch 0.7.7 https://github.com/ros/geometry2.git /tmp/geometry2 \
    && mv /tmp/geometry2/tf2_msgs /ws/src/tf2_msgs && rm -rf /tmp/geometry2
# Same layout as the repository, which the tests rely on.
COPY package /repo/ROS1/package
COPY tests /repo/ROS1/tests
COPY tools /repo/ROS1/tools
COPY docker/check_runtime.sh /repo/ROS1/docker/check_runtime.sh
# A Windows checkout may have CRLF line endings, which break "#!" lines.
RUN find /repo /ws/src/ROS-TCP-Endpoint -name '*.py' -exec sed -i 's/\r$//' {} + \
    && chmod +x /repo/ROS1/package/nodes/*.py \
    && ln -s /repo/ROS1/package /ws/src/drone_sorting \
    && . /opt/ros/noetic/setup.sh && cd /ws && catkin_make
WORKDIR /repo
ENV ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
ENV PYTHONPATH=/repo/ROS1/tools
EXPOSE 10000 10002
ENTRYPOINT ["/bin/bash", "-c", "source /ws/devel/setup.bash && exec \"$@\"", "--"]
CMD ["roslaunch", "drone_sorting", "warehouse.launch"]
