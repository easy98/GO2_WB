#!/bin/bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate go2_wb

echo "Launching Unitree SDK bridge..."
cd /home/unitree/Yizhi/go2_wb/RoboDuet_Deployment/go2_deployment/go2_gym/go2_d1t_deploy/unitree_legged_sdk_bin
sudo ./lcm_position_vr_go2 eth0 &

sleep 10  # wait for the bridge to initialize

echo "Launching Python policy..."
POLICY_DIR="/home/unitree/Yizhi/go2_wb/RoboDuet_Deployment/go2_deployment/go2_gym/go2_d1t_deploy/scripts"
if [ -f "$POLICY_DIR/deploy_policy_vr.py" ]; then
	cd "$POLICY_DIR" || exit 1
	python3 deploy_policy_vr.py
else
	echo "ERROR: deploy_policy_vr.py not found at $POLICY_DIR"
fi

wait
# chmod +x run_robotduet.sh
