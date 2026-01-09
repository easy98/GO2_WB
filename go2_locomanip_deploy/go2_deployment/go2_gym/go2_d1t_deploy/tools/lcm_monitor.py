#!/usr/bin/env python3
import lcm
import time

from go2_arx_deploy.lcm_types.vr_command_lcmt import vr_command_lcmt
from go2_arx_deploy.lcm_types.gripper_lcmt import gripper_lcmt
from go2_arx_deploy.lcm_types.pd_tau_targets_lcmt import pd_tau_targets_lcmt

lc = lcm.LCM("udpm://239.255.76.67:7314?ttl=255")


def cb_vr(channel, data):
    msg = vr_command_lcmt.decode(data)
    print(f"[{time.time():.3f}] VR -> ee_pose: {msg.ee_pose}")


def cb_gripper(channel, data):
    msg = gripper_lcmt.decode(data)
    print(f"[{time.time():.3f}] Gripper -> gripper_cmd: {msg.gripper_cmd}")


def cb_pd(channel, data):
    msg = pd_tau_targets_lcmt.decode(data)
    print(f"[{time.time():.3f}] PD -> q_arm_des: {getattr(msg, 'q_arm_des', None)} | q_des(sample): {msg.q_des[:6] if hasattr(msg,'q_des') else 'N/A'}")


if __name__ == '__main__':
    subs = []
    subs.append(lc.subscribe("vr_command", cb_vr))
    subs.append(lc.subscribe("gripper_command", cb_gripper))
    subs.append(lc.subscribe("pd_plustau_targets", cb_pd))
    print("LCM monitor started, listening on vr_command, gripper_command, pd_plustau_targets")
    try:
        while True:
            lc.handle_timeout(1000)
    except KeyboardInterrupt:
        print("Exiting")
        for s in subs:
            lc.unsubscribe(s)
