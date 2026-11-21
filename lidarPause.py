from rplidar import RPLidar
import time

from navigation.robot_profile import load_profile
PORT_NAME = load_profile().lidar_port or '/dev/ttyUSB0'    # robot_profile.json

def run_lidar():
    lidar = RPLidar(PORT_NAME)

    try:
        lidar.stop()
        lidar.stop_motor()

        while True:
            time.sleep(5)


    except KeyboardInterrupt:
        print("\nArrêt par l'utilisateur.")
    except Exception as e:
        print(f"Erreur : {e}")
    finally:
        lidar.disconnect()
        print("LiDAR déconnecté.")

if __name__ == '__main__':
    run_lidar()