#!/bin/bash
set -e

# ===== Colors =====
RED='\033[0;31m'
GREEN='\033[0;32m'
NC='\033[0m' # No Color

# Log file
LOG_FILE="/home/$1/logs/device_events.log"
mkdir -p "/home/$1/logs"
touch "$LOG_FILE"
chown $(id -u):$(id -g) "$LOG_FILE"

# ===== Function: Show Summary =====
show_summary() {
    echo "========================================================================================="
    echo "|                          Jetson Devcontainer Device Summary                           |"
    echo "========================================================================================="

    # GPU info
    if command -v nvidia-smi >/dev/null; then
        echo "[GPU] NVIDIA GPU detected:"
        if ! nvidia-smi; then
            echo "[GPU] Error: 'nvidia-smi' failed to run. Please check your NVIDIA driver installation."
        fi
    else
        echo "[GPU] No NVIDIA GPU detected."
    fi

    # Jetson platform info
    if [ -f /etc/nv_tegra_release ]; then
        echo ""
        echo "[Jetson] Jetson platform detected:"
        head -n 1 /etc/nv_tegra_release
        echo ""
    fi

    # Camera info
    if command -v v4l2-ctl >/dev/null; then
        echo "[Camera] Video devices:"
        v4l2-ctl --list-devices || echo "No cameras found."
    else
        echo "[Camera] v4l2-ctl not installed."
    fi

    # Audio info
    if command -v pactl >/dev/null; then
        echo "[Audio] PulseAudio sinks:"
        pactl list short sinks || echo "No audio sinks found."
        echo "[Audio] PulseAudio sources:"
        pactl list short sources || echo "No audio sources found."
    else
        echo "[Audio] pactl not installed."
    fi

    echo "========================================================================================="
    echo ""
}

# Initial summary
show_summary

# ===== Live Device Monitor with color + log =====
if command -v udevadm >/dev/null; then
    echo "[Monitor] Starting USB/device event listener..."
    udevadm monitor --udev --property | \
    while read -r line; do
        if [[ "$line" == "DEVNAME="* ]]; then
            DEV_NAME="${line#DEVNAME=}"
        elif [[ "$line" == "ACTION=add" ]]; then
            echo -e "[Event] Device added: ${GREEN}${DEV_NAME}${NC}"
            echo "$(date '+%Y-%m-%d %H:%M:%S') ADD ${DEV_NAME}" >> "$LOG_FILE"
            show_summary
        elif [[ "$line" == "ACTION=remove" ]]; then
            echo -e "[Event] Device removed: ${RED}${DEV_NAME}${NC}"
            echo "$(date '+%Y-%m-%d %H:%M:%S') REMOVE ${DEV_NAME}" >> "$LOG_FILE"
            show_summary
        fi
    done &
else
    echo "[Monitor] udevadm not found, skipping live monitor."
fi



# TODO: Implement a more efficient refresh mechanism
# it keeps showing the summary even though it's not done.

# Run as vscode user
#exec gosu vscode "$@"