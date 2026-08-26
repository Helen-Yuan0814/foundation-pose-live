#!/usr/bin/env bash

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(dirname "$SCRIPT_DIR")"

docker rm -f foundationpose >/dev/null 2>&1 || true

DOCKER_ARGS=(
    run
    --gpus all
    --env NVIDIA_DISABLE_REQUIRE=1
    -it
    --privileged
    --network=host
    --name foundationpose
    --cap-add=SYS_PTRACE
    --security-opt seccomp=unconfined
    --volume "$REPO_DIR:$REPO_DIR"
    --volume /home:/home
    --volume /mnt:/mnt
    --volume /tmp/.X11-unix:/tmp/.X11-unix
    --volume /tmp:/tmp
    --ipc=host
    --env DISPLAY="${DISPLAY}"
    --env GIT_INDEX_FILE
    --workdir "$REPO_DIR"
)

if [[ -d /dev/bus/usb ]]; then
    DOCKER_ARGS+=(--volume /dev/bus/usb:/dev/bus/usb)
else
    echo "Warning: /dev/bus/usb is unavailable; RealSense USB access will not work." >&2
fi

DOCKER_ARGS+=(foundationpose:latest bash)

xhost + && docker "${DOCKER_ARGS[@]}"
