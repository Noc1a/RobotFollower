from abc import abstractmethod
from math import cos, sin
import math
import os
import sys
import threading
sys.path.append(os.path.join("PiStorms/sys"))
sys.path.append(os.path.join("PiStorms/navigation"))
from PiStorms import PiStorms
import time
from sensor_thread import Button, Camera, Lidar, RobotState, Odometry, IR
from two_wheels_driver import Driver

WHEEL_DIAMETER = 0.0942  # diamètre de ta roue en mètres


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


    try:

        psm.BAM1.runDegs(0)
        psm.BAM2.runDegs(0)
        psm.BAM1.setSpeed(-int(10))
        psm.BAM2.setSpeed(-int(10))
        time.sleep(2)


    except KeyboardInterrupt:
        print("KeyboardInterrupt ...")     
    
    psm.BAM1.brakeSync()

    print("Exiting program.")

    