from __future__ import annotations


STILL = 0.05

STILL_JOINT_SPEED = 1.0

STILL_STEPS = 25

def sticks_off(vel_command) -> bool:
    return max(abs(vel_command.lin_vel_x), abs(vel_command.lin_vel_y), abs(vel_command.ang_vel_yaw)) < STILL

def standing_still(vel_command, robot) -> bool:
    return sticks_off(vel_command) and float(robot.data.joint_vel.abs().max()) < STILL_JOINT_SPEED
