FROM ros:humble

USER root
SHELL ["/bin/bash", "-c"]

WORKDIR /root/yamasemi_ws

COPY src /root/yamasemi_ws/src

RUN <<EOF
set -e
apt-get update
apt-get upgrade -y --no-install-recommends
apt-get install -y --no-install-recommends \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  python3-rosdep \
  build-essential

if [ ! -e /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  rosdep init
fi

rosdep update --rosdistro=humble
rosdep install -iyr --from-paths src --rosdistro=humble --skip-keys="catkin ypspur"

# Enable ROS 2 and colcon completion automatically for interactive shells.
grep -qxF 'source /opt/ros/humble/setup.bash' /root/.bashrc || echo 'source /opt/ros/humble/setup.bash' >> /root/.bashrc
grep -qxF 'source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash' /root/.bashrc || echo 'source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash' >> /root/.bashrc

apt-get clean
rm -rf /var/lib/apt/lists/*
EOF

CMD ["bash"]
