#!/bin/bash

################################################################################
# Script Name: setup-gazebo.sh
# Description: Installs the Gazebo version matching the active ROS 2 distro
#
# Usage:
#   bash setup-gazebo.sh
#   ROS_DISTRO=jazzy bash setup-gazebo.sh
#   bash setup-gazebo.sh humble
#
# Supported mappings:
#   Humble  -> Gazebo Fortress
#   Jazzy   -> Gazebo Harmonic
#   Lyrical -> Gazebo Jetty
#   Rolling -> Gazebo Harmonic
################################################################################

set -euo pipefail

if [[ $EUID -eq 0 ]]; then
    echo "Please run this script as a normal user; sudo will be requested when needed."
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

DISTRO="${1:-${ROS_DISTRO:-}}"
DISTRO="${DISTRO,,}"

case "$DISTRO" in
    humble)
        GZ_VERSION="fortress"
        ;;
    jazzy|rolling)
        GZ_VERSION="harmonic"
        ;;
    lyrical)
        GZ_VERSION="jetty"
        ;;
    "")
        echo "ROS distro is not set. Source your ROS 2 environment or pass it explicitly."
        echo "Example: bash setup-gazebo.sh jazzy"
        exit 1
        ;;
    *)
        echo "Unsupported ROS distro '${DISTRO}'."
        echo "Supported distros: humble, jazzy, lyrical, rolling"
        exit 1
        ;;
esac

if [[ -z ${UBUNTU_CODENAME:-} ]]; then
    UBUNTU_CODENAME="$(lsb_release -cs)"
fi

echo "Installing Gazebo ${GZ_VERSION} for ROS 2 ${DISTRO}..."

sudo apt-get update
sudo apt-get install -y lsb-release wget gnupg curl

KEYRING="/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg"
sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    --output "$KEYRING"

echo "deb [arch=$(dpkg --print-architecture) signed-by=${KEYRING}] http://packages.osrfoundation.org/gazebo/ubuntu-stable ${UBUNTU_CODENAME} main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null

sudo apt-get update
sudo apt-get install -y "gz-${GZ_VERSION}" "ros-${DISTRO}-ros-gz"

if [[ -f "$HOME/.bashrc" ]] && ! grep -qxF "export GZ_VERSION=${GZ_VERSION}" "$HOME/.bashrc"; then
    echo "export GZ_VERSION=${GZ_VERSION}" >> "$HOME/.bashrc"
fi

export GZ_VERSION="${GZ_VERSION}"
export ROS_DISTRO="${DISTRO}"

echo "Gazebo ${GZ_VERSION} and ros-${DISTRO}-ros-gz were installed."
