#!/bin/bash


#### python version
# cd /home/unitree/Yizhi/go2_wb/unitree_sdk2_python/example/go2/low_level
# source ~/miniconda3/etc/profile.d/conda.sh
# conda activate go2_wb
# python go2_stand_example.py

#### c++ version
cd /home/unitree/Yizhi/go2_wb/go2_locomanip_deploy/go2_deployment/go2_gym/go2_d1t_deploy/unitree_legged_sdk_bin
source ~/miniconda3/etc/profile.d/conda.sh
conda activate go2_wb
sudo ./go2_stand eth0
