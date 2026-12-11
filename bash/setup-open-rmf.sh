#!/bin/bash

################################################################################
# Script Name: setup-open-rmf.sh
# Description: Installs the Open-RMF binary packages for an installed ROS distro
#
# Usage:
#   bash setup-open-rmf.sh
#   ROS_DISTRO=jazzy bash setup-open-rmf.sh
#   bash setup-open-rmf.sh jazzy
#
# Supported ROS 2 distributions:
#   humble, jazzy, kilted, rolling
################################################################################

set -euo pipefail

if [[ $EUID -eq 0 ]]; then
    echo "Please run this script as a normal user; sudo will be requested when needed."
    exit 1
fi

if [[ $# -gt 1 ]]; then
    echo "Usage: bash setup-open-rmf.sh [humble|jazzy|kilted|rolling]"
    exit 1
fi

if [[ -r /etc/os-release ]]; then
    # shellcheck disable=SC1091
    source /etc/os-release
else
    echo "Cannot determine the operating system from /etc/os-release."
    exit 1
fi

if [[ ${ID:-} != "ubuntu" ]]; then
    echo "This script supports Ubuntu only; detected: ${NAME:-unknown}"
    exit 1
fi

is_supported_distro() {
    case "$1" in
        humble|jazzy|kilted|rolling)
            return 0
            ;;
        *)
            return 1
            ;;
    esac
}

INSTALLED_DISTROS=()
for setup_file in /opt/ros/*/setup.bash; do
    [[ -f "$setup_file" ]] || continue

    installed_distro="$(basename "$(dirname "$setup_file")")"
    if is_supported_distro "$installed_distro"; then
        INSTALLED_DISTROS+=("$installed_distro")
    fi
done

DISTRO="${1:-${ROS_DISTRO:-}}"
DISTRO="${DISTRO,,}"

if [[ -z "$DISTRO" ]]; then
    case "${#INSTALLED_DISTROS[@]}" in
        0)
            echo "No supported ROS 2 distribution was found under /opt/ros."
            echo "Install ROS 2 or pass a supported distro explicitly."
            exit 1
            ;;
        1)
            DISTRO="${INSTALLED_DISTROS[0]}"
            ;;
        *)
            echo "Multiple ROS 2 distributions are installed: ${INSTALLED_DISTROS[*]}"
            echo "Pass the distro to install Open-RMF for, for example:"
            echo "  bash setup-open-rmf.sh jazzy"
            exit 1
            ;;
    esac
fi

if ! is_supported_distro "$DISTRO"; then
    echo "Unsupported ROS distro '${DISTRO}'."
    echo "Supported distros: humble, jazzy, kilted, rolling"
    exit 1
fi

if [[ ! -f "/opt/ros/${DISTRO}/setup.bash" ]]; then
    echo "ROS 2 ${DISTRO} is not installed at /opt/ros/${DISTRO}."
    echo "Install that ROS distribution before running this script."
    exit 1
fi

RMF_PACKAGE="ros-${DISTRO}-rmf-dev"

echo "Installing Open-RMF for ROS 2 ${DISTRO}..."

sudo apt-get update
sudo apt-get install -y ros-dev-tools

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi

rosdep update
sudo apt-get install -y "$RMF_PACKAGE"

dpkg-query --show --showformat='${Package} ${Version}\n' "$RMF_PACKAGE"
echo "Open-RMF was installed for ROS 2 ${DISTRO}."
