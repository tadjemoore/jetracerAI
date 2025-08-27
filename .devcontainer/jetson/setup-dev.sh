#!/bin/bash
set -e

# Use parameters
NEWUSER=$1

# Install sudo + gosu for user switching
apt-get update
apt-get install -y sudo gosu udev v4l-utils pulseaudio-utils
rm -rf /var/lib/apt/lists/*

# Jetson-specific NVIDIA container toolkit tweaks:
#  - Ensure GPU runtime inside containers
#  - Map user to docker group to avoid needing sudo
groupadd -for -g 999 docker
usermod -aG docker root

# TODO: Make sure there is a NEWUSER set
usermod -aG docker $NEWUSER
usermod -aG audio $NEWUSER
usermod -aG video $NEWUSER

# This will cause an issue with other docker customizations 
# such as relocating the source directory.
# && echo '{"runtimes":{"nvidia":{"path":"nvidia-container-runtime","runtimeArgs":[]}},"default-runtime":"nvidia"}' > /etc/docker/daemon.json


# Start udev in background to watch hotplug events
if command -v udevd >/dev/null; then
    /lib/systemd/systemd-udevd --daemon || true
fi
udevadm trigger || true