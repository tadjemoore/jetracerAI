#!/bin/bash
set -e

# Default UID/GID to 1000 if not set
# Use parameters
NEWUSER=$1
CONTAINER_WORKSPACE=/home/${NEWUSER}/ros2_ws
USER_ID=$2
GROUP_ID=$3

# Use environemnt variables
# NEWUSER=${USER_NAME_VAR}
# CONTAINER_WORKSPACE=/home/${NEWUSER}/ros2_ws
# USER_ID=${UID_VAR:-1000}
# GROUP_ID=${GID_VAR:-1000}

# TODO: Validate inputs
# probably the values should be greater than 1000
# are there some usernames to not allow
# if it fails, how to exit which will shut down the build prceoss.

# If the group doesn't exist, create it
if ! getent group $NEWUSER >/dev/null; then
    echo "Creating group $GROUP_ID:$NEWUSER" 
    groupadd --gid "$GROUP_ID" $NEWUSER
else
    echo "Group $NEWUSER exists" 
fi

# If the user doesn't exist, create it
if ! id $NEWUSER >/dev/null 2>&1; then
    echo "Creating user $USER_ID:$NEWUSER" 
    useradd --uid "$USER_ID" --gid "$GROUP_ID" -m $NEWUSER
    usermod -aG sudo $NEWUSER
    echo "$NEWUSER ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers

    # https://code.visualstudio.com/remote/advancedcontainers/add-nonroot-user
    # echo $NEWUSER ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$NEWUSER \
    # && chmod 0440 /etc/sudoers.d/$NEWUSER

else
    echo "User $NEWUSER exists" 
fi