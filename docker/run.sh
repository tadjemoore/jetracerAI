DOCKER_BASE_NAME=ros_nodes

# Require DOCKER_TAG to be provided as the first argument
if [ -z "$1" ]; then
  echo "Usage: $0 <docker_tag>"
  exit 1
fi
DOCKER_TAG="$1"
echo "Using DOCKER_TAG: $DOCKER_TAG"

# Everything after the first argument
EXTRA_ARGS="${@:2}"

# See if jetson-containers is installed
if command -v jetson-containers >/dev/null 2>&1
then
    jetson-containers run $DOCKER_TAG $EXTRA_ARGS
else
    echo "jetson-containers could not be found"
    # Create a timestamped docker container name using DOCKER_BASE_NAME
    TIMESTAMP=$(date +"%Y%m%d-%H%M%S")
    DOCKER_CONTAINER_NAME="${DOCKER_BASE_NAME}_${TIMESTAMP}"
    echo "Docker container name: $DOCKER_CONTAINER_NAME"

    # use docker directly
    docker run \
        --runtime nvidia \
        --env NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics \
        -it \
        --rm \
        --network host \
        --shm-size=8g \
        --volume /tmp/argus_socket:/tmp/argus_socket \
        --volume /etc/enctune.conf:/etc/enctune.conf \
        --volume /etc/nv_tegra_release:/etc/nv_tegra_release \
        --volume /tmp/nv_jetson_model:/tmp/nv_jetson_model \
        --volume /var/run/dbus:/var/run/dbus \
        --volume /var/run/avahi-daemon/socket:/var/run/avahi-daemon/socket \
        --volume /var/run/docker.sock:/var/run/docker.sock \
        --volume /home/jetson/jetson-containers/data:/data \
        -v /etc/localtime:/etc/localtime:ro \
        -v /etc/timezone:/etc/timezone:ro \
        --device /dev/snd \
        -e PULSE_SERVER=unix:/run/user/1000/pulse/native \
        -v /run/user/1000/pulse:/run/user/1000/pulse \
        --device /dev/bus/usb \
        --device=/dev/i2c-0 \
        --device=/dev/i2c-1 \
        --device=/dev/i2c-2 \
        --device=/dev/i2c-4 \
        --device=/dev/i2c-5 \
        --device=/dev/i2c-7 \
        --device=/dev/i2c-9 \
        --device /dev/hidraw2 \
        --device /dev/hidraw1 \
        --device /dev/hidraw0 \
        --device /dev/video0 \
        --device /dev/ttyACM0 \
        --device /dev/ttyACM1 \
        --device /dev/ttyUSB0 \
        --device /dev/ttyUSB1 \
        --name $DOCKER_CONTAINER_NAME \
        $DOCKER_TAG \
        $EXTRA_ARGS
fi
