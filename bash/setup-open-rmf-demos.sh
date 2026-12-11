#!/bin/bash

################################################################################
# Script Name: setup-open-rmf-demos.sh
# Description: Installs Open-RMF demos for an installed ROS 2 distribution
#
# Usage:
#   bash setup-open-rmf-demos.sh
#   ROS_DISTRO=jazzy bash setup-open-rmf-demos.sh
#   bash setup-open-rmf-demos.sh jazzy
#
# Supported ROS 2 distributions:
#   humble, jazzy, kilted, rolling
# Note: Simulation demos are not part of the released binaries, and therefore 
# a built workspace with at least the demos repository would be required for 
# trying out the web dashboard with simulation.
################################################################################

set -euo pipefail

if [[ $EUID -eq 0 ]]; then
    echo "Please run this script as a normal user; sudo will be requested when needed."
    exit 1
fi

if [[ $# -gt 1 ]]; then
    echo "Usage: bash setup-open-rmf-demos.sh [humble|jazzy|kilted|rolling]"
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
            echo "Pass the distro to install Open-RMF demos for, for example:"
            echo "  bash setup-open-rmf-demos.sh jazzy"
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

PACKAGE_CANDIDATES=(
    "ros-${DISTRO}-rmf-demos-gz"
    "ros-${DISTRO}-rmf-demos"
)
RMF_DEV_PACKAGE="ros-${DISTRO}-rmf-dev"

get_rmf_demos_branch() {
    case "$1" in
        rolling)
            echo "main"
            ;;
        *)
            echo "$1"
            ;;
    esac
}

echo "Installing Open-RMF demos for ROS 2 ${DISTRO}..."

sudo apt-get update
sudo apt-get install -y ros-dev-tools
sudo apt install python3-fastapi python3-uvicorn -y
sudo apt install python3-socketio -y

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi

rosdep update

SELECTED_PACKAGE=""
for package_name in "${PACKAGE_CANDIDATES[@]}"; do
    if apt-cache show "$package_name" >/dev/null 2>&1; then
        SELECTED_PACKAGE="$package_name"
        break
    fi
done

if [[ -z "$SELECTED_PACKAGE" ]]; then
    echo "No Open-RMF demos package was found for ROS 2 ${DISTRO}."
    echo "Checked packages: ${PACKAGE_CANDIDATES[*]}"
    echo "Falling back to source build of rmf_demos."

    if apt-cache show "$RMF_DEV_PACKAGE" >/dev/null 2>&1; then
        sudo apt-get install -y "$RMF_DEV_PACKAGE"
    else
        echo "Required base package '${RMF_DEV_PACKAGE}' was not found."
        echo "Install Open-RMF for ${DISTRO} first (e.g. via setup-open-rmf.sh), then retry."
        exit 1
    fi

    RMF_DEMOS_BRANCH="$(get_rmf_demos_branch "$DISTRO")"
    RMF_DEMOS_WS="${RMF_DEMOS_WS:-$HOME/rmf_demos_ws}"
    RMF_DEMOS_SRC_DIR="${RMF_DEMOS_WS}/src/rmf_demos"

    mkdir -p "${RMF_DEMOS_WS}/src"

    if [[ -d "$RMF_DEMOS_SRC_DIR/.git" ]]; then
        git -C "$RMF_DEMOS_SRC_DIR" fetch --all --tags
    elif [[ -e "$RMF_DEMOS_SRC_DIR" ]]; then
        echo "Path '${RMF_DEMOS_SRC_DIR}' exists but is not a git checkout."
        echo "Please move it away or set RMF_DEMOS_WS to another workspace path."
        exit 1
    else
        git clone --branch "$RMF_DEMOS_BRANCH" https://github.com/open-rmf/rmf_demos.git "$RMF_DEMOS_SRC_DIR"
    fi

    git -C "$RMF_DEMOS_SRC_DIR" checkout "$RMF_DEMOS_BRANCH"
    git -C "$RMF_DEMOS_SRC_DIR" pull --ff-only origin "$RMF_DEMOS_BRANCH"

    source "/opt/ros/${DISTRO}/setup.bash"
    cd "$RMF_DEMOS_WS"

    rosdep install --from-paths src --ignore-src --rosdistro "$DISTRO" -y
    colcon build --symlink-install

    echo "Open-RMF demos were built from source in ${RMF_DEMOS_WS}."
    echo "Source the workspace before running demos:"
    echo "  source ${RMF_DEMOS_WS}/install/setup.bash"
    exit 0
fi

sudo apt-get install -y "$SELECTED_PACKAGE"

dpkg-query --show --showformat='${Package} ${Version}\n' "$SELECTED_PACKAGE"
echo "Open-RMF demos were installed for ROS 2 ${DISTRO}."
