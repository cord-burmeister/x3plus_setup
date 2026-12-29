#!/bin/bash

################################################################################
# Script Name: setup-ws-gz.sh
# Description: Sets up X3Plus Gazebo simulation workspace
#
# Purpose:
#   This script creates and configures the ROS 2 workspace for the X3Plus
#   Gazebo simulation environment. It clones the necessary repositories,
#   installs dependencies, and configures the user environment.
#
# Prerequisites:
#   - ROS 2 Humble installed (run setup-humble.sh first)
#   - Gazebo Harmonic installed (run setup-ros2-gz-harmonic.sh)
#   - Internet connection for cloning repositories
#   - sudo privileges for installing dependencies
#
# Usage:
#   bash setup-ws-gz.sh
#
# What it does:
#   1. Sources the user's .bashrc to load ROS environment
#   2. Installs development tools (vcstool, colcon, git, wget, libgflags-dev)
#   3. Creates workspace directory: ~/x3plus_ws/src
#   4. Downloads and imports x3plus and x3plus_gz repositories
#   5. Initializes and updates rosdep
#   6. Installs all ROS dependencies for the workspace
#   7. Configures .bashrc with:
#      - RCUTILS_COLORIZED_OUTPUT for better logging
#      - Auto-sourcing of workspace setup
#      - Auto-navigation to workspace directory
#
# Expected Outcome:
#   - Workspace created at ~/x3plus_ws with all simulation packages
#   - Dependencies installed and ready to build with 'colcon build'
#   - .bashrc configured for automatic workspace setup
#
# Directory Structure:
#   ~/x3plus_ws/src/     - Main workspace with simulation packages
#
# Notes:
#   - The script is idempotent for .bashrc modifications
#   - You need to build the workspace with 'colcon build' after running this
#   - Source your .bashrc or open a new terminal for changes to take effect
#   - Use this for Gazebo simulation development
#
# Author: X3Plus Setup Project
# Version: 1.0
################################################################################

# bash won't source .bashrc from an interactive terminal unless I manually run bash from a terminal:
# $ bash
# or manually source it:
source /home/$USER/.bashrc

workspacename=x3plus_ws

# First install required development tools
sudo apt install python3-vcstool python3-colcon-common-extensions git wget -y
sudo apt install libgflags-dev -y
# Install xterm for terminal emulation
sudo apt install xterm -y
# The build-essential package includes GCC, G++, and Make.
sudo apt install build-essential cmake -y


# Then create a folder which contains the driver and hardware dependend components
cd /home/$USER

# Then create a new workspace and load the git repositories which are required.
mkdir -p /home/$USER/$workspacename/src
cd /home/$USER/$workspacename/src


wget -O x3plus.repos https://raw.githubusercontent.com/cord-burmeister/x3plus/refs/heads/main/x3plus.repos
vcs import < x3plus.repos
wget -O x3plus_gz.repos https://raw.githubusercontent.com/cord-burmeister/x3plus_gz/refs/heads/main/x3plus_gz.repos
vcs import < x3plus_gz.repos

if [ "$ROS_DISTRO" = "humble" ]; then

python3 -c '
import urllib.request

sub = "packages."
dom = "osrfoundation.org"
path = "/gazebo/ubuntu-stable"

urllib.request.urlretrieve(f"https://{sub}{dom}/gazebo.gpg", "/tmp/gazebo.gpg")
with open("/tmp/gazebo-stable.list", "w") as f:
    f.write(f"deb [arch=amd64 signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://{sub}{dom}{path} jammy main\n")
'
    sudo mv /tmp/gazebo.gpg /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    sudo mv /tmp/gazebo-stable.list /etc/apt/sources.list.d/gazebo-stable.list

    # Once apt finishes installing those libraries, CMake will find gz-transport13 and sdformat14 automatically:    
    sudo apt install -y gz-harmonic libgz-transport13-dev libsdformat14-dev
    # 3. Import the Gazebo-specific repositories for Humble Harmonic
    wget -O x3plus_gz_humble_harmonic.repos https://raw.githubusercontent.com/cord-burmeister/x3plus_gz/refs/heads/main/x3plus_gz_humble_harmonic.repos
    vcs import < x3plus_gz_humble_harmonic.repos
fi

# Import playground repositories as well for the current environment status
wget -O x3plus_playground.repos https://raw.githubusercontent.com/cord-burmeister/x3plus_playground/refs/heads/main/x3plus_playground.repos
vcs import < x3plus_playground.repos

# Before building the workspace, you need to resolve the package dependencies. 
# You may have all the dependencies already, but best practice is to check for 
# dependencies every time you clone. You wouldn’t want a build to fail after 
# a long wait only to realize that you have missing dependencies.

sudo apt update

cd /home/$USER/$workspacename
if [ -e /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    echo rosdep init  was already running.....
else
    sudo rosdep init
fi
rosdep update    
echo rosdep install -r -y --from-path src --rosdistro $ROS_DISTRO 
rosdep install -r -y --from-path src --rosdistro $ROS_DISTRO

# cd /home/vagrant/$workspacename
# colcon build

source /home/$USER/$workspacename/install/setup.bash

# Add some help finding errors in the logging 
if (grep -q "export RCUTILS_COLORIZED_OUTPUT=1" /home/$USER/.bashrc); then
    echo "RCUTILS_COLORIZED_OUTPUT already set in .bashrc"
else
    echo "export RCUTILS_COLORIZED_OUTPUT=1" >> /home/$USER/.bashrc
fi

 # Add sourcing to your shell startup script
if (grep -q "source /home/$USER/$workspacename/install/setup.bash" /home/$USER/.bashrc ) then 
    echo "source /home/$USER/$workspacename/install/setup.bash already set in .bashrc"
else
 echo "source /home/$USER/$workspacename/install/setup.bash" >> /home/$USER/.bashrc
fi

# Add RMW_IMPLEMENTATION to use cyclonedds as default middleware
if (grep -q "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" /home/$USER/.bashrc ); then
    echo "RMW_IMPLEMENTATION already set in .bashrc"
else
    echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> /home/$USER/.bashrc
fi

sudo apt install ros-$ROS_DISTRO-rmw-cyclonedds-cpp -y

# Add auto navigation to workspace directory
if (grep -q "cd /home/$USER/$workspacename" /home/$USER/.bashrc ) then 
    echo "cd /home/$USER/$workspacename already set in .bashrc"
else
 echo "cd /home/$USER/$workspacename" >> /home/$USER/.bashrc
fi




