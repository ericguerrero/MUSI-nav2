#!/bin/bash
# Shared NVIDIA GPU setup helper, sourced by build.sh.
#
# setup_gpu:
#   1. Detect nvidia-smi on the host. If missing, exit (no GPU to configure).
#   2. Check for nvidia-container-toolkit (nvidia-ctk). If missing, prompt the
#      user to install it, then continue anyway.
#   3. Force-configure the NVIDIA runtime and restart docker.
#
# Returns 0 on success, 1 if the configuration failed.

setup_gpu() {
    echo ""
    echo "🔧 Configuring NVIDIA GPU acceleration..."

    # 1. Detect nvidia-smi
    if command -v nvidia-smi >/dev/null 2>&1; then
        echo "✅ nvidia-smi found."
    else
        echo "❌ nvidia-smi not found — no NVIDIA GPU/driver detected."
        exit 1
    fi

    # 2. Check for nvidia-container-toolkit
    if command -v nvidia-ctk >/dev/null 2>&1; then
        echo "✅ nvidia-container-toolkit found."
    else
        echo "⚠️  nvidia-container-toolkit not found (nvidia-ctk missing)."
        echo "   Install it first, e.g.:"
        echo "     Ubuntu/Debian: sudo apt-get install -y nvidia-container-toolkit"
        echo "     Fedora:        sudo dnf install -y nvidia-container-toolkit"
        echo "     Arch:          sudo pacman -S nvidia-container-toolkit"
        if [ -t 0 ]; then
            read -p "Continue anyway? [y/N] " -n 1 -r
            echo
            [[ $REPLY =~ ^[Yy]$ ]] || return 1
        else
            echo "   (non-interactive stdin — continuing anyway)"
        fi
    fi

    # 3. Force-configure the NVIDIA runtime and restart docker
    local context
    context="$(docker context show 2>/dev/null || echo "")"

    if [ "$context" = "rootless" ]; then
        echo "🔧 Configuring NVIDIA runtime (rootless)..."
        if ! nvidia-ctk runtime configure --runtime=docker --config="$HOME/.config/docker/daemon.json"; then
            echo "❌ nvidia-ctk runtime configure failed."
            return 1
        fi
        echo "🔄 Restarting rootless docker..."
        if ! systemctl --user restart docker; then
            echo "❌ systemctl --user restart docker failed."
            return 1
        fi
        echo "🔧 Setting nvidia-container-cli.no-cgroups..."
        if ! sudo nvidia-ctk config --set nvidia-container-cli.no-cgroups --in-place; then
            echo "❌ nvidia-ctk config --set nvidia-container-cli.no-cgroups failed."
            return 1
        fi
    else
        echo "🔧 Configuring NVIDIA runtime (system)..."
        if ! sudo nvidia-ctk runtime configure --runtime=docker; then
            echo "❌ sudo nvidia-ctk runtime configure failed."
            return 1
        fi
        echo "🔄 Restarting docker..."
        if ! sudo systemctl restart docker; then
            echo "❌ sudo systemctl restart docker failed."
            return 1
        fi
    fi

    echo "✅ NVIDIA runtime configured."
    return 0
}
