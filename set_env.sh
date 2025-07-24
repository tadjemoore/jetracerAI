if [ "$1" = "mac" ]; then
  export CONTAINER_IP=192.168.100.10
  export LOCAL_IP=192.168.100.10
  export PEER_IP=192.168.100.11
elif [ "$1" = "jetson" ]; then
    export CONTAINER_IP=192.168.100.11
    export LOCAL_IP=192.168.100.11
    export PEER_IP=192.168.100.10
else
    echo "Usage: source set_env.sh [macos|jetson]"
    return 1
fi
echo "ENV set: CONTAINER_IP=$CONTAINER_IP, LOCAL_IP=$LOCAL_IP, PEER_IP=$PEER_IP"

sed -e "s|\${CONTAINER_IP}|$CONTAINER_IP|g" \
    -e "s|\${LOCAL_IP}|$LOCAL_IP|g" \
    -e "s|\${PEER_IP}|$PEER_IP|g" \
    /ros2_ws/.devcontainer/fastdds.xml > /etc/fastdds.xml

export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fastdds.xml
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp