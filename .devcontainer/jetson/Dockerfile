ARG USER_NAME_ARG=jetson
ARG UID_ARG=1000
ARG GID_ARG=1000

ARG BASE_IMAGE
FROM $BASE_IMAGE

USER root

ARG USER_NAME_ARG UID_ARG GID_ARG

# Pass the user info as parameters rather than environment
# so it doesn'get baked into the image.
# ENV USER_NAME_VAR=$USER_NAME_ARG UID_VAR=$UID_ARG GID_VAR=$GID_ARG

# Add a user to the container if it does not exist
COPY add-user.sh setup-dev.sh device-summary.sh /tmp/

RUN chmod +x /tmp/add-user.sh && /tmp/add-user.sh $USER_NAME_ARG $UID_ARG $GID_ARG && chmod +x /tmp/setup-dev.sh && /tmp/setup-dev.sh $USER_NAME_ARG