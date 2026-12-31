#!/bin/bash

GPU=false
for arg in "$@"; do
    case "$arg" in
        --gpu) GPU=true ;;
        -h|--help)
            echo "Usage: ./build.sh [--gpu]"
            echo ""
            echo "  --gpu  Build the image and force-configure NVIDIA GPU"
            echo "         acceleration (nvidia-ctk runtime configure, restart docker,"
            echo "         rebuild the container, verify inside). Can fail if the"
            echo "         GPU/driver/toolkit requirements are not met."
            exit 0 ;;
        *)
            echo "Unknown option: $arg"
            echo "Usage: ./build.sh [--gpu]"
            exit 1 ;;
    esac
done

echo "🚀 Building Nav2 Student Docker Image..."
echo ""

# Create directory structure
mkdir -p ros2_ws/src
mkdir -p shared/maps
mkdir -p shared/configs
mkdir -p shared/bags
mkdir -p shared/student_work

echo "📁 Directory structure created"
echo ""

# Build with error checking
echo "🐳 Building Docker image (this may take 5-10 minutes)..."
docker build \
    --build-arg USER_UID="$(id -u)" \
    --build-arg USER_GID="$(id -g)" \
    -t nav2_student:humble .

if [ $? -ne 0 ]; then
    echo ""
    echo "❌ Build failed. Please check Docker daemon and error messages above."
    exit 1
fi

echo ""
echo "✅ Build complete! Image: nav2_student:humble"
echo ""

if [ "$GPU" = true ]; then
    source "$(dirname "$0")/gpu-setup.sh"
    if ! setup_gpu; then
        echo ""
        echo "❌ GPU configuration failed. The image was built, but NVIDIA acceleration"
        echo "   was not configured. Check nvidia-smi, nvidia-container-toolkit and"
        echo "   the docker daemon, then re-run: ./build.sh --gpu"
        exit 1
    fi

    echo "🔄 Rebuilding container with GPU..."
    if ! docker compose -f docker-compose.yml -f docker-compose.gpu.yml up -d --force-recreate nav2_dev; then
        echo ""
        echo "❌ GPU container rebuild failed. Check the toolkit and docker daemon."
        exit 1
    fi

    echo "🔍 Verifying GPU inside container..."
    if docker exec nav2_workspace nvidia-smi; then
        echo "✅ GPU acceleration configured."
    else
        echo "⚠️  nvidia-smi failed inside the container."
        echo "   GPU acceleration may not be active. Check the toolkit and docker daemon."
    fi
fi

echo "Next steps:"
echo "  1. Run: ./run.sh"
if [ "$GPU" = true ]; then
    echo "     (or: ./run.sh --gpu to force GPU launch)"
fi
echo "  2. Access container: docker exec -it nav2_workspace bash"
echo "  3. Inside container: ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py"
