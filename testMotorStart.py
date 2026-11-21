from abc import abstractmethod
from math import cos, sin
import math
import os
import sys
import threading
from pistorms import PiStorms
import time
from navigation.sensor_thread import Button, Camera, Lidar, RobotState, Odometry, IR
from navigation.drive_base import DriveBase
from navigation.two_wheels_driver import Driver



def apply_min_speed(speed, min_speed):
    if 0 < speed < min_speed: return min_speed
    if -min_speed < speed < 0: return -min_speed
    return speed

def scale_motors(left, right, max_motor):
    """Préserve le ratio gauche/droite en normalisant si nécessaire"""
    max_val = max(abs(left), abs(right))
    if max_val > max_motor:
        factor = max_motor / max_val
        left  *= factor
        right *= factor
    return left, right


def ramp_toward(current, target, max_step):
    print(f"current speed: {current}")
    """Avance current vers target d'au plus max_step."""
    delta = target - current
    if abs(delta) <= max_step:
        return target
    return current + math.copysign(max_step, delta)


if __name__ == '__main__':
    psm = PiStorms()
    psm.led(1,0,0,0)  # Blue LED to indicate the program is running
    drive = DriveBase(psm)      # wheels of this model: robot_profile.json


    try:

        # both wheels forward at 10 %, started together, without a ramp:
        # this test is about how the motors start
        drive.left.runDegs(0)
        drive.right.runDegs(0)
        drive.forward(10, acceleration=None)
        time.sleep(2)


    except KeyboardInterrupt:
        print("KeyboardInterrupt ...")     
    
    drive.brake(acceleration=None)

    print("Exiting program.")

    