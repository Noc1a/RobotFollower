from abc import abstractmethod
from math import cos, sin
import math
import os
import sys
import threading
sys.path.append(os.path.join("PiStorms/sys"))
sys.path.append(os.path.join("PiStorms/navigation"))
from PiStorms import PiStorms
from MsDevices import AbsoluteIMU
import time
from sensor_thread import Button, Camera, Lidar, RobotState, Odometry, IR
from two_wheels_driver import Driver
import web_viz

WHEEL_DIAMETER = 0.0942  # diamètre de ta roue en mètres
WHEEL_BASE     = 0.17    # entraxe des roues en mètres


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
    robot_state = RobotState(running = True)

    web_viz.start(robot_state)

    imu = AbsoluteIMU(psm.BBS2)
    odometry = Odometry(robot_state, imu, psm.BAM1, psm.BAM2, WHEEL_DIAMETER, WHEEL_BASE)
    sensors = [Camera(robot_state), Lidar(robot_state), odometry, Button(robot_state, psm)]
    sensorThreads = [threading.Thread(target=sensor.run) for sensor in sensors]
    for t in sensorThreads:
        t.start()

    
    # to reset the motors' internal target position to their current position, preventing weird jumps on the first setSpeed() call
    psm.BAM1.runDegs(0)
    psm.BAM2.runDegs(0)

# Tuning parameters
    kp_turn = 0.2
    kp_dist = 2.5
    min_speed = 3
    max_turn = 40
    max_base = 40
    max_motor = 50
    max_step_acc = 2
    max_step_dec = 4
    max_step_turn = 6   # réponse angulaire plus vive que la translation

    # Dead zones to prevent jitter
    dead_zone_x = 5
    dead_zone_dist = 5
    loop_delay = 0.05
    moving = False
    distance_error = 0.0
    current_base = 0.0
    current_turn = 0.0

    try:
        # Wait for the first pose to be detected
        while robot_state.running and robot_state.targetPose.pose_timestamp is None:
            time.sleep(loop_delay)

        while robot_state.running:
            x_error = robot_state.targetPose.x

            if robot_state.frontObstacleDistance is not None:
                distance_error = robot_state.frontObstacleDistance * 0.1 - 50
            elif robot_state.targetDistance is not None:
                distance_error = robot_state.targetDistance * 0.1 - 80

            target_base = max(-max_base, min(max_base, distance_error * kp_dist))
            target_turn = max(-max_turn, min(max_turn, x_error * kp_turn))

            if abs(x_error) > dead_zone_x or abs(distance_error) > dead_zone_dist:
                current_base = ramp_toward(current_base, target_base, max_step_acc)
                current_turn = ramp_toward(current_turn, target_turn, max_step_turn)

                left  = current_base + current_turn
                right = current_base - current_turn
                left, right = scale_motors(left, right, max_motor)
                left  = apply_min_speed(left,  min_speed)
                right = apply_min_speed(right, min_speed)

                psm.BAM1.setSpeed(-int(left))
                psm.BAM2.setSpeed(-int(right))
                moving = True
            elif moving:
                current_base = ramp_toward(current_base, 0.0, max_step_dec)
                current_turn = ramp_toward(current_turn, 0.0, max_step_dec)

                left  = current_base + current_turn
                right = current_base - current_turn

                if abs(left) < 1 and abs(right) < 1:
                    psm.BAM1.brakeSync()
                    current_base = current_turn = 0.0
                    moving = False
                else:
                    psm.BAM1.setSpeed(-int(left))
                    psm.BAM2.setSpeed(-int(right))

            print(f"x_error: {x_error:.2f}, dist_error: {distance_error:.2f} → base:{current_base:.1f} turn:{current_turn:.1f}")
            time.sleep(loop_delay)
            
    except KeyboardInterrupt:
        robot_state.running = False   
        print("KeyboardInterrupt ...")     

    for t in sensorThreads:
        t.join()
    psm.BAM1.brakeSync()

    print("Exiting program.")

    