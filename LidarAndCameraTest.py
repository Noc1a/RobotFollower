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
from navigation.sensor_thread import Button, Camera, Lidar, RobotState, Odometry, IR
from navigation.two_wheels_driver import Driver





if __name__ == '__main__':
    psm = PiStorms()
    robot_state = RobotState(running = True)

    # the LiDAR's port and direction come from robot_profile.json
    sensors = [Camera(robot_state),Lidar(robot_state)]
    sensorThreads = [threading.Thread(target=sensor.run) for sensor in sensors]
    for t in sensorThreads:
        t.start()

    try:

        while True:
            time.sleep(0.5)



    except KeyboardInterrupt:
        robot_state.running = False   
        print("KeyboardInterrupt ...")     

    for t in sensorThreads:
        t.join()

    print("Exiting program.")

    