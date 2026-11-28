#!/usr/bin/env bash
# CARLA 0.9.15 setup on Ubuntu 22.04 (needs an NVIDIA GPU and ~20 GB of disk).
# Usage: bash install.sh
set -e
python3 -m pip install -r requirements.txt
if [ ! -d "$HOME/CARLA_0.9.15" ]; then
  mkdir -p "$HOME/CARLA_0.9.15" && cd "$HOME/CARLA_0.9.15"
  wget https://carla-releases.s3.us-east-005.backblazeb2.com/Linux/CARLA_0.9.15.tar.gz
  tar -xzf CARLA_0.9.15.tar.gz && rm CARLA_0.9.15.tar.gz
fi
echo "Done. Start the simulator with:  ~/CARLA_0.9.15/CarlaUE4.sh -quality-level=Low"
echo "Offline test (no simulator needed): python3 scripts/bicycle_test.py"
