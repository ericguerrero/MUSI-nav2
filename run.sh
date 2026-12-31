#!/bin/bash

GPU=false
for arg in "$@"; do
    case "$arg" in
        --gpu) GPU=true ;;
        -h|--help)
            echo "Usage: ./run.sh [--gpu]"
            echo ""
            echo "  --gpu  Launch with NVIDIA GPU acceleration. Launches with the GPU"
            echo "         override (docker-compose.gpu.yml). Does not configure the"
            echo "         host; requires the NVIDIA driver/toolkit to already be set up."
            exit 0 ;;
        *)
            echo "Unknown option: $arg"
            echo "Usage: ./run.sh [--gpu]"
            exit 1 ;;
    esac
done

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

if [ "$GPU" = true ]; then
    echo "🐳 Starting Docker container with GPU..."
    if ! docker compose -f docker-compose.yml -f docker-compose.gpu.yml up -d nav2_dev; then
        echo ""
        echo "❌ Failed to start container with GPU. Check the toolkit and docker daemon."
        exit 1
    fi

    echo "🔍 Verifying GPU inside container..."
    if docker exec nav2_workspace nvidia-smi; then
        echo "✅ GPU acceleration enabled."
    else
        echo "⚠️  nvidia-smi failed inside the container."
        echo "   GPU acceleration may not be active. Check the toolkit and docker daemon."
    fi
else
    echo "🐳 Starting Docker container..."
    docker compose up -d nav2_dev

    if [ $? -ne 0 ]; then
        echo "❌ Failed to start container. Check Docker daemon status."
        exit 1
    fi
fi

echo ""
echo "✅ Nav2 development environment started!"
echo ""
echo "Access the container:"
echo "  docker exec -it nav2_workspace bash"
echo ""
echo "Stop environment:"
echo "  ./stop.sh"
