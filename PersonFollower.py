import os
import signal
import sys
import threading
import time

from pistorms import PiStorms
from pistorms.devices import AbsoluteIMU
from navigation.drive_base import DriveBase
from navigation.robot_profile import load_profile
from navigation.sensor_thread import Button, Camera, Lidar, Odometry, Slam
from navigation.robot_state import RobotState
from navigation.controllers import FollowObjectController, GoHomeController, ManualController, NavigateController
from navigation.slam import SCREEN_HEIGHT, SCREEN_WIDTH, show_map_on_screen
import web_viz

LOOP_DELAY     = 0.05     # s — ~20 Hz dispatch
SCREEN_MAP_PERIOD = 2.0   # s between two SLAM map pictures on the robot's screen


def show_slam_map(state: RobotState, psm: PiStorms) -> None:
    """Thread: the SLAM map on the robot's screen, every SCREEN_MAP_PERIOD."""
    while state.running:
        if state.slam is not None and state.slam.trail:
            try:
                goal = None if state.nav_goal is None else state.nav_goal[:2]
                picture = state.slam.map_image(SCREEN_WIDTH, SCREEN_HEIGHT, path=state.nav_path, goal=goal)
                show_map_on_screen(psm.screen, picture)
            except Exception as e:
                print(f"Screen map error: {e!r}")
        time.sleep(SCREEN_MAP_PERIOD)


if __name__ == '__main__':
    # `kill` / `systemctl stop` send SIGTERM, which by default ends Python
    # without running `finally` — the motors would keep their last speed.
    # Turn it into SystemExit so the cleanup below brakes them.
    signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(0))

    # Wheels, ports and sensor mounting of this model: robot_profile.json
    # (written by python3 -m navigation.calibration)
    profile = load_profile()
    psm = PiStorms()
    psm.led(1, 0, 0, 0)
    drive = DriveBase(psm, profile)
    robot_state = RobotState(running=True)

    web_viz.start(robot_state)

    imu = AbsoluteIMU(profile.imu_sensor_port(psm))
    odometry = Odometry(robot_state, imu, drive)
    # --record: keep every scan for tests/testSlam.py (saved when the program ends)
    record_slam = '--record' in sys.argv
    slam = Slam(robot_state, record=record_slam)
    sensors = [Camera(robot_state), Lidar(robot_state), odometry, slam, Button(robot_state, psm)]
    sensorThreads = [threading.Thread(target=s.run, daemon=True) for s in sensors]
    sensorThreads.append(threading.Thread(target=show_slam_map, args=(robot_state, psm), daemon=True))
    for t in sensorThreads:
        t.start()

    # reset motor target to current position to avoid jumps on first setSpeed


    controllers = {
        RobotState.MODE_MANUAL: ManualController(robot_state, drive),
        RobotState.MODE_FOLLOW: FollowObjectController(robot_state, drive),
        RobotState.MODE_HOME:   GoHomeController(robot_state, drive),
        RobotState.MODE_GOTO:   NavigateController(robot_state, drive),
    }
    current_mode = None




    try:
        while robot_state.running:
            mode = robot_state.mode
            if mode != current_mode:
                if current_mode is not None:
                    controllers[current_mode].stop()
                current_mode = mode
            controllers[current_mode].step()
            time.sleep(LOOP_DELAY)

            

    except KeyboardInterrupt:
        print("KeyboardInterrupt ...")
    finally:
        robot_state.running = False
        if current_mode is not None:
            controllers[current_mode].stop()
        # End of the program (STOP button, Ctrl+C): a safety stop, at once
        drive.brake(acceleration=None)
        for t in sensorThreads:
            t.join(timeout=2.0)
        if record_slam:
            runs_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'tests', 'slam_runs')
            os.makedirs(runs_dir, exist_ok=True)
            slam.save_recording(os.path.join(runs_dir, f"live_{time.strftime('%Y%m%d_%H%M%S')}.json"))
        print("Exiting program.")
