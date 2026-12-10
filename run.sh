#!/bin/bash

echo "🚀 Starting Nav2 Development Environment..."
echo ""

# Check if image exists
if [[ "$(docker images -q nav2_student:humble 2> /dev/null)" == "" ]]; then
    echo "❌ Docker image 'nav2_student:humble' not found."
    echo "Please run ./build.sh first to build the image."
    exit 1
fi

# Enable X11 forwarding
echo "🖥️  Enabling X11 forwarding for GUI applications..."
xhost +local:docker > /dev/null 2>&1

# NVIDIA GPU: docker-compose.nvidia.yml is added only where Docker can hand the
# GPU to the container, since Docker refuses to start it elsewhere. Detection
# looks for the toolkit's own programs: on some hosts `docker info` lists no
# nvidia runtime although GPU requests work. NAV2_GPU=1 forces it, NAV2_GPU=0
# turns it off.
has_nvidia_toolkit() {
    nvidia-smi -L > /dev/null 2>&1 &&
        { command -v nvidia-container-runtime-hook > /dev/null 2>&1 ||
          command -v nvidia-ctk > /dev/null 2>&1; }
}
COMPOSE_FILES=(-f docker-compose.yml)
case "${NAV2_GPU:-auto}" in
    1) use_gpu=yes ;;
    0) use_gpu=no ;;
    *) if has_nvidia_toolkit; then use_gpu=yes; else use_gpu=no; fi ;;
esac
if [ "$use_gpu" = yes ]; then
    COMPOSE_FILES+=(-f docker-compose.nvidia.yml)
    echo "🎮 NVIDIA GPU: on (NAV2_GPU=0 ./run.sh to start without it)"
else
    echo "🎮 NVIDIA GPU: off, software rendering (see docs/installation.md to use one)"
fi

# Start container
echo "🐳 Starting Docker container..."
docker compose "${COMPOSE_FILES[@]}" up -d nav2_dev

if [ $? -eq 0 ]; then
    echo ""
    echo "✅ Nav2 development environment started!"
    echo ""
    echo "Access the container:"
    echo "  docker exec -it nav2_workspace bash"
    echo ""
    echo "Stop environment:"
    echo "  ./stop.sh"
else
    echo "❌ Failed to start container. Check Docker daemon status."
    if [ "$use_gpu" = yes ]; then
        echo "   The NVIDIA GPU was requested: try again without it with NAV2_GPU=0 ./run.sh"
    fi
    exit 1
fi
