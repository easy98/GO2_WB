#!/usr/bin/env python
import lcm
from time import sleep
import signal
import glob
import sys
import numpy as np
from evdev import InputDevice, categorize, ecodes

sys.path.append("../")

from go2_d1t_deploy.lcm_types.vr_command_lcmt import vr_command_lcmt
from go2_d1t_deploy.lcm_types.gripper_lcmt import gripper_lcmt


# ============================================================
# Path to your Sony PS4/PS5 controller event device
# run:  ls /dev/input/event*
# ============================================================
def find_gamepad():
    with open("/proc/bus/input/devices") as f:
        blocks = f.read().split("\n\n")

    for block in blocks:
        if "Wireless Controller" in block:
            for line in block.splitlines():
                if line.startswith("H:"):
                    for token in line.split():
                        if token.startswith("event"):
                            return "/dev/input/" + token

    raise RuntimeError("Wireless Controller not found")


GAMEPAD_EVENT = find_gamepad()

# LCM channel settings
lcm_node = lcm.LCM("udpm://239.255.76.67:7314?ttl=255")


# ============================================================
# Internal states for joystick axes and buttons
# ============================================================
ABS_VALUES = {
    ecodes.ABS_X: 128,    # Left stick horizontal
    ecodes.ABS_Y: 128,    # Left stick vertical
    ecodes.ABS_RX: 128,   # Right stick horizontal
    ecodes.ABS_RY: 128,   # Right stick vertical
    ecodes.ABS_Z: 0,      # L2
    ecodes.ABS_RZ: 0,     # R2
}

KEY_VALUES = {
    ecodes.BTN_SOUTH: 0,  # X button
    ecodes.BTN_EAST: 0,   # O button
    ecodes.BTN_NORTH: 0,  # Triangle button
    ecodes.BTN_WEST: 0,   # Square button
    ecodes.BTN_TR: 0,     # R1 button (gripper)
}


# ============================================================
# Deadzone function: removes small joystick noise
# ============================================================
def apply_deadzone(val, dz=0.12):
    if abs(val) < dz:
        return 0.0
    return val


# ============================================================
# Exponential smoothing filter for stable motion
# ============================================================
def smooth(prev, curr, alpha=1.0):
    """Low-pass filter for smooth joystick control."""
    return alpha * curr + (1 - alpha) * prev


# ============================================================
# Convert raw controller readings into VR-style action[0:20]
# Fully compatible with your original VR teleop system
# ============================================================
def get_raw_action():
    # Normalize joystick axes to [-1, 1]
    lx = (ABS_VALUES[ecodes.ABS_X] - 128) / 128.0
    ly = (ABS_VALUES[ecodes.ABS_Y] - 128) / 128.0
    rx = (ABS_VALUES[ecodes.ABS_RX] - 128) / 128.0
    ry = (ABS_VALUES[ecodes.ABS_RY] - 128) / 128.0

    # Normalize L2/R2 to [0, 1]
    l2 = ABS_VALUES[ecodes.ABS_Z] / 255.0
    r2 = ABS_VALUES[ecodes.ABS_RZ] / 255.0

    # Apply deadzone (filters noise)
    lx = apply_deadzone(lx)
    ly = apply_deadzone(ly)
    rx = apply_deadzone(rx)
    ry = apply_deadzone(ry)

    # Map joysticks to robot motion (tunable scaling)
    # Simulation ranges
    # x1: [-0.45π, 0.45π] ≈ [-1.413, 1.413]
    # y1: [-0.5π, 0.5π] ≈ [-1.571, 1.571]
    # z1: [0.30, 0.75]
    # roll1: [-0.45π, 0.45π] ≈ [-1.413, 1.413]
    # pitch1: [-60°, 60°] ≈ [-1.047, 1.047]
    # yaw1: [-75°, 75°] ≈ [-1.309, 1.309]

    x1 = lx * 1.413
    y1 = ly * 1.571
    z1 = l2 * (0.75 - 0.30) + 0.30

    roll1  = rx * 1.413
    pitch1 = ry * 1.047
    yaw1   = r2 * 1.309

    gripper1 = KEY_VALUES[ecodes.BTN_TR]  # R1 button = gripper

    # Second arm disabled (can be enabled later)
    x2 = y2 = z2 = roll2 = pitch2 = yaw2 = 0
    gripper2 = 0

    # Buttons A B X Y following your VR mapping
    a = KEY_VALUES[ecodes.BTN_SOUTH]   # X
    b = KEY_VALUES[ecodes.BTN_EAST]    # O
    x = KEY_VALUES[ecodes.BTN_WEST]    # Square
    y = KEY_VALUES[ecodes.BTN_NORTH]   # Triangle

    thumb_x = rx
    thumb_y = ry

    # Return full 20-length action array
    return np.array([
        # Arm 1 pose
        x1, y1, z1, roll1, pitch1, yaw1, gripper1,
        # Arm 2 pose
        x2, y2, z2, roll2, pitch2, yaw2, gripper2,
        # Control buttons
        a, b, x, y, thumb_x, thumb_y
    ])


# ============================================================
# Calibration step
# Sample 50 frames of the joystick at rest and compute offset
# ============================================================
def calibrate(gamepad):
    print("Calibration started. Please keep the controller still...")

    buf = []
    while len(buf) < 50:
        event = next(gamepad.read_loop())

        # Update controller state
        if event.type == ecodes.EV_ABS:
            ABS_VALUES[event.code] = event.value
        elif event.type == ecodes.EV_KEY:
            KEY_VALUES[event.code] = event.value

        raw = get_raw_action()
        buf.append(raw)

    buf = np.stack(buf, axis=0)
    offset = np.mean(buf[:, :14], axis=0)  # only arm-related elements

    print("Calibration complete!")
    print("Offset:", offset)

    return offset


# ============================================================
# Main teleoperation loop
# ============================================================
def main():
    gamepad = InputDevice(GAMEPAD_EVENT)
    # print(f"Using controller: {gamepad}")

    arm_pose_msg = vr_command_lcmt()
    gripper_msg = gripper_lcmt()

    previous_action = np.zeros(14)
    previous_gripper = 0

    offset = np.zeros(14)
    calibrated = False

    print("Press SQUARE (□) to start calibration")

    for event in gamepad.read_loop():

        # ------------------------------------
        # Update controller states
        # ------------------------------------
        if event.type == ecodes.EV_ABS:
            ABS_VALUES[event.code] = event.value
        elif event.type == ecodes.EV_KEY:
            KEY_VALUES[event.code] = event.value

        # Convert controller state to action
        raw = get_raw_action()
        a, b, x, y, thumb_x, thumb_y = raw[14:]

        # ------------------------------------
        # Calibration triggered by Square (□)
        # ------------------------------------
        if x == 1 and not calibrated:
            offset = calibrate(gamepad)
            calibrated = True
            print("Calibration successful. Teleoperation enabled.")
            continue

        if not calibrated:
            # Ignore commands until calibration is done
            continue

        # ------------------------------------
        # Apply offset + smoothing filter
        # ------------------------------------
        action = raw.copy()
        action[:14] = raw[:14] - offset

        # Smooth the arm inputs
        action[:14] = smooth(previous_action, action[:14])

        # Extract EE pose and gripper command
        pose = action[:6]
        gripper = action[6]

        # compute delta against the previous_action (do NOT overwrite previous_action yet)
        delta = pose - previous_action[:6]

        # print delta (formatted) for debugging
        # try:
        #     print("arm motion %.3f %.3f %.3f %.3f %.3f %.3f" % tuple(delta))
        # except Exception:
        #     print("arm motion:", delta)

        # Threshold for arm movement
        if np.any(np.abs(delta) > 1e-5):
            arm_pose_msg.ee_pose = pose
            lcm_node.publish("vr_command", arm_pose_msg.encode())
            try:
                print("arm %.3f %.3f %.3f %.3f %.3f %.3f" % tuple(pose))
            except Exception:
                print("arm pose:", pose)

        # update previous_action after using it
        previous_action = action[:14]

        # Threshold for gripper
        if abs(gripper - previous_gripper) > 0.1:
            gripper_msg.gripper_cmd = gripper
            previous_gripper = gripper
            lcm_node.publish("gripper_command", gripper_msg.encode())
            # print("gripper:", gripper)

        sleep(0.001)


if __name__ == "__main__":
    main()      