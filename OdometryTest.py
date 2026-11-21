from abc import abstractmethod
from math import cos, sin
import math
import os
import sys
import threading
from turtle import left, right
from turtle import left
import numpy as np
from pistorms.devices import AbsoluteIMU
from pistorms import PiStorms
import time
from navigation.sensor_thread import Button, Camera, RobotState, Odometry, IR
from navigation.drive_base import DriveBase
from navigation.robot_profile import load_profile
from navigation.two_wheels_driver import Driver





if __name__ == '__main__':
    # Wheels, ports and sensor mounting of this model: robot_profile.json
    profile = load_profile()
    psm = PiStorms()
    drive = DriveBase(psm, profile)
    robot_state = RobotState(running = True)
    imu = AbsoluteIMU(profile.imu_sensor_port(psm))

    sensors = [Odometry(robot_state, imu, drive), Button(robot_state, psm)]
    sensorThreads = [threading.Thread(target=sensor.run) for sensor in sensors]
    for t in sensorThreads:
        t.start()

    try:

        for i in range(1000):
            #print(f"Pose: x={robot_state.pose.x:.2f} m, y={robot_state.pose.y:.2f} m, angle={math.degrees(robot_state.pose.angle_rad):.1f}°")
            time.sleep(0.1)

        # drive.forward(20)
        # time.sleep(2)
        # drive.brake()
        # print(robot_state.pose.x, robot_state.pose.y, math.degrees(robot_state.pose.angle_rad))


    except KeyboardInterrupt:
        robot_state.running = False   
        print("KeyboardInterrupt ...")     

    for t in sensorThreads:
        t.join()
    drive.brake(acceleration=None)

    print("Exiting program.")

    