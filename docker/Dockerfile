# Image for the UR5e hand-teleoperation simulation.
# ROS 2 Humble + Gazebo Fortress + UR stack + MoveIt 2 + MediaPipe hand tracking.

FROM osrf/ros:humble-desktop

ARG USERNAME=ros
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive

# ROS packages:
#   ros-gz            Gazebo Fortress and its bridge to ROS
#   gz-ros2-control   lets ros2_control drive joints inside Gazebo
#   ur, ur-simulation-gz   UR5e description, driver, MoveIt config, Gazebo launch files
#   moveit, moveit-servo   motion planning and real-time Cartesian control
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-ros-gz \
        ros-humble-gz-ros2-control \
        ros-humble-ros2-controllers \
	# ros-humble-ros2controlcli \
        ros-humble-ur \
        ros-humble-ur-simulation-gz \
        ros-humble-moveit \
        ros-humble-moveit-servo \
        python3-pip \
        python3-colcon-common-extensions \
        v4l-utils \
        mesa-utils \
        sudo \
        bash-completion \
    && rm -rf /var/lib/apt/lists/*

# Hand tracking. The pins keep NumPy 1.x, which ROS Humble is built against:
# mediapipe 0.10.21 still ships the "hands" solution, and OpenCV wheels from
# 4.12 on require NumPy 2.
RUN pip3 install --no-cache-dir \
        "mediapipe==0.10.21" \
        "numpy<2" \
        "opencv-contrib-python<4.12"

# Fail the build now if MediaPipe and ROS cannot be imported together.
RUN python3 -c "import mediapipe as mp, cv2, numpy; mp.solutions.hands.Hands; print('mediapipe', mp.__version__, 'opencv', cv2.__version__, 'numpy', numpy.__version__)" \
 && bash -c "source /opt/ros/humble/setup.bash && python3 -c 'import rclpy, tf2_ros, cv_bridge, scipy, matplotlib; print(\"ROS Python imports OK\")'"

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-robotiq-description \
        ros-humble-ros2controlcli \
    && rm -rf /var/lib/apt/lists/*
    
# A normal user with the same UID/GID as on the laptop, so files created in the
# shared src/ folder belong to you, and in the video group, so it can read the webcam.
RUN groupadd --gid ${USER_GID} ${USERNAME} \
 && useradd --uid ${USER_UID} --gid ${USER_GID} --create-home --shell /bin/bash ${USERNAME} \
 && usermod -aG video,sudo ${USERNAME} \
 && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
 && chmod 0440 /etc/sudoers.d/${USERNAME}

# Workspace folders. build/install/log are created here so the Docker volumes
# mounted on them start out owned by the user, not by root.
RUN mkdir -p /ws/src /ws/build /ws/install /ws/log \
 && chown -R ${USER_UID}:${USER_GID} /ws

COPY docker/ros_env.sh /opt/ros_env.sh
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod 0755 /entrypoint.sh \
 && echo "source /opt/ros_env.sh" >> /home/${USERNAME}/.bashrc

USER ${USERNAME}
WORKDIR /ws

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
