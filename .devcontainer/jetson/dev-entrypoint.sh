#!/bin/bash
set -e

# Default UID/GID to 1000 if not set
NEWUSER=jetson
CONTAINER_WORKSPACE=/home/${NEWUSER}/ros2_ws
USER_ID=${UID:-1000}
GROUP_ID=${GID:-1000}

# If the group doesn't exist, create it
if ! getent group $NEWUSER >/dev/null; then
    groupadd --gid "$GROUP_ID" $NEWUSER
fi

# If the user doesn't exist, create it
if ! id $NEWUSER >/dev/null 2>&1; then
    useradd --uid "$USER_ID" --gid "$GROUP_ID" -m $NEWUSER
    usermod -aG sudo $NEWUSER
    echo "$NEWUSER ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers
fi

# Fix ownership of workspace if mounted
if [ -d "${CONTAINER_WORKSPACE}" ]; then
    chown -R $NEWUSER:$NEWUSER ${CONTAINER_WORKSPACE}
fi

# Adding gosu may not be needed
apt-get update
apt-get install -y sudo gosu
rm -rf /var/lib/apt/lists/*

# Drop into the requested command as the vscode user
exec gosu $NEWUSER "$@"