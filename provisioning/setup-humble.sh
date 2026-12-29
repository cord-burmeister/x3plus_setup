#!/usr/bin/env bash

echo "Setting up x3plus humble environment..."

cd ~
git clone https://github.com/cord-burmeister/x3plus_setup.git

cd ~/x3plus_setup/bash

bash setup-humble.sh
source /opt/ros/humble/setup.bash
bash setup-humble-user.sh
source ~/.bashrc
bash setup-ros2-gz-harmonic.sh


