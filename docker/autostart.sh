# Check for --enabled or --disabled argument
if [[ "$1" == "--enabled" ]]; then
  RESTART_POLICY="unless-stopped"
elif [[ "$1" == "--disabled" ]]; then
  RESTART_POLICY="no"
else
  echo "Usage: $0 [--enabled|--disabled] <container_name>"
  exit 1
fi

# Get the last argument as the container name
CONTAINER_NAME="${@: -1}"

if [ -z "$CONTAINER_NAME" ] || [[ "$CONTAINER_NAME" == --* ]]; then
  echo "Usage: $0 [--enabled|--disabled] <container_name>"
  exit 1
fi

# Validate Docker container name (must match Docker's allowed pattern)
if ! [[ "$CONTAINER_NAME" =~ ^[a-zA-Z0-9][a-zA-Z0-9_.-]+$ ]]; then
  echo "Error: Invalid container name '$CONTAINER_NAME'. Must start with alphanumeric and contain only [a-zA-Z0-9_.-]"
  exit 1
fi

# Check if the container name is an existing Docker container
if ! docker ps -a --format '{{.Names}}' | grep -wq "$CONTAINER_NAME"; then
  echo "Error: Container '$CONTAINER_NAME' does not exist."
  exit 1
fi

# docker run -d --restart $RESTART_POLICY --name "$CONTAINER_NAME" my_image

docker update --restart $RESTART_POLICY "$CONTAINER_NAME"

# restart policies
# no
# on-failure
# always
# unless-stopped