FROM ros:jazzy
SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip python3-colcon-common-extensions libgl1 libglfw3 \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir --break-system-packages mujoco==3.3.6
WORKDIR /workspace
COPY ros2_ws /workspace/ros2_ws
RUN source /opt/ros/jazzy/setup.bash && cd /workspace/ros2_ws && \
    rm -rf build install log && colcon build --symlink-install
ENV MUJOCO_GL=disable
CMD ["bash", "-lc", "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && ros2 run shared_autonomy_hand hand_sim_node"]
