# Dev container for the autonomous ground robot.
# Serves BOTH sides of development from one image:
#   * ROS 2 (Jazzy) node authoring + colcon builds  -> deployed to the Pi
#   * ESP32 firmware compile (PlatformIO) + optional flash
#   * STM32 flash tooling (st-flash / OpenOCD) for the hoverboard mainboard
#
# The container runs on the x86_64 dev machine (native Ubuntu). The robot RUNTIME lives on
# the ARM64 Pi — hardware (serial, camera, GPIO) is not present here. This image
# is for writing, compiling and unit-testing logic, not for talking to real motors.

FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive

# --- Core dev + firmware toolchain -------------------------------------------
# gh: GitHub CLI (noble's own package) — open PRs, watch CI (`gh pr checks
# --watch`), merge. Login is per container: `gh auth login` (browser code);
# the token lands in ~/.config/gh, which a rebuild does not keep.
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git curl wget vim less \
      python3-pip python3-venv \
      python3-colcon-common-extensions python3-rosdep \
      stlink-tools openocd \
      usbutils udev \
      python3-serial python3-smbus2 python3-shapely python3-websockets \
      gh \
    && rm -rf /var/lib/apt/lists/*

# --- ROS 2 packages central to the robot (trim if the image gets too big) ----
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-robot-localization ros-jazzy-imu-filter-madgwick \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
      ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
      ros-jazzy-diff-drive-controller \
      ros-jazzy-nmea-navsat-driver \
      ros-jazzy-image-transport ros-jazzy-camera-info-manager \
      ros-jazzy-tf2-ros ros-jazzy-tf2-tools \
      ros-jazzy-twist-mux \
      ros-jazzy-image-proc ros-jazzy-camera-ros \
    && rm -rf /var/lib/apt/lists/*

# --- PlatformIO (ESP32 firmware build + flash) -------------------------------
RUN pip3 install --break-system-packages platformio

# --- WebRTC for the fleet agent's live view (robot_fleet_agent/video.py) ------
# Optional on the robot (no aiortc: live=false); here so the `stack` stage runs
# test_video.py and robot_sim's test_video_sim.py instead of skipping them.
# Same range as robot_fleet_agent's setup.py (video.install_bitrate_cap).
# --ignore-installed: aiortc needs a newer cryptography than Debian's
# python3-cryptography, whose missing RECORD file makes pip's uninstall fail.
RUN pip3 install --break-system-packages --ignore-installed "aiortc>=1.9,<1.18"

# --- Serial device access for flashing (when a device is passed through) -----
RUN usermod -aG dialout ubuntu || true

# --- Passwordless sudo for the dev user --------------------------------------
# The base image's 'ubuntu' user is already in the sudo group, but its password
# is locked — so sudo prompts for a password nobody knows and every apt install
# dies. This is what the devcontainers 'common-utils' feature would set up; we
# write it explicitly instead so it is visible here rather than implied.
#
# Scope: a throwaway dev container. Nothing in it runs on the robot — the Pi is
# provisioned from docs/deployment.md, not from this image.
# visudo -c fails the build on a malformed rule, rather than at first use when
# sudo would refuse to run at all.
RUN echo 'ubuntu ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu \
    && visudo -c -f /etc/sudoers.d/ubuntu

USER ubuntu
RUN rosdep update || true
