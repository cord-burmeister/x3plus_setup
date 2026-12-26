#!/usr/bin/env bash

echo "Setting up x3plus environment..."

cd ~
git clone https://github.com/cord-burmeister/x3plus_setup.git

cd ~/x3plus_setup/bash

bash setup-jazzy.sh
bash setup-jazzy-user.sh
bash setup-gazebo.sh

