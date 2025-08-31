#!/bin/bash

set -e

# Require DOCKER_TAG to be provided as the first argument
if [ -z "$1" ]; then
  echo "Usage: $0 <docker_tag>"
  exit 1
fi
DOCKER_TAG="$1"
echo "Using DOCKER_TAG: $DOCKER_TAG"

# build the docker image
DOCKER_BUILDKIT=0 docker build -t $DOCKER_TAG .
# docker build -t $DOCKER_TAG --progress=plain .

# verify the image was built
if ! docker inspect "$DOCKER_TAG" &> /dev/null; then
    echo $'\timage does not exist!'
    false
fi

# verify the packages were installed.
DOCKER_TAG=$DOCKER_TAG $(dirname "$0")/test.sh

# push the image to docker hub
# docker push $DOCKER_TAG
#!/usr/bin/env bash
