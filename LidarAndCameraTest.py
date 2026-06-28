from abc import abstractmethod
from math import cos, sin
import math
import os
import sys
import threading
from turtle import left, right
from turtle import left
import numpy as np
sys.path.append(os.path.join("PiStorms/sys"))
sys.path.append(os.path.join("PiStorms/navigation"))
from MsDevices import AbsoluteIMU
from PiStorms import PiStorms
import time
from sensor_thread import Button, Camera, Lidar, RobotState, Odometry, IR
from two_wheels_driver import Driver


WHEEL_DIAMETER = 0.0942  # diamètre de ta roue en mètres



if __name__ == '__main__':
    psm = PiStorms()
    robot_state = RobotState(running = True)
    imu = AbsoluteIMU(psm.BBS2)

    sensors = [Camera(robot_state),Lidar(robot_state)]
    sensorThreads = [threading.Thread(target=sensor.run) for sensor in sensors]
    for t in sensorThreads:
        t.start()

    try:

        while True:
            time.sleep(0.5)

        # psm.BAM1.setSpeedSync(-20)
        # time.sleep(2)
        # psm.BAM1.brakeSync()
        # print(robot_state.pose.x, robot_state.pose.y, math.degrees(robot_state.pose.angle_rad))


    except KeyboardInterrupt:
        robot_state.running = False   
        print("KeyboardInterrupt ...")     

    for t in sensorThreads:
        t.join()
    #psm.BAM1.brakeSync()

    print("Exiting program.")

    