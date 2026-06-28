from rplidar import RPLidar
import time

# Remplace par '/dev/tty.usbserial-XXXX' sur Mac ou '/dev/ttyUSB0' sur Pi
PORT_NAME = '/dev/ttyUSB0' 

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