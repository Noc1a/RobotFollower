import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from rplidar import RPLidar
import itertools

from navigation.robot_profile import load_profile
PORT_NAME = load_profile().lidar_port or '/dev/ttyUSB0'    # robot_profile.json
D_MAX = 4000 

def run_visualizer():
    # On ajoute une limite de buffer plus grande à la connexion
    lidar = RPLidar(PORT_NAME, timeout=3)
    
    fig = plt.figure(facecolor='#111111')
    ax = plt.subplot(111, projection='polar')
    line = ax.scatter([], [], s=5, c='#00FF00', alpha=0.8)
    ax.set_ylim(0, D_MAX)
    ax.set_facecolor('#001100')

    # Générateur pour vider le buffer
    def get_latest_scan(iterator):
        scan = next(iterator)
        # On "consomme" les scans en retard s'il y en a trop
        # pour toujours afficher la réalité instantanée
        return scan

    def update_line(num, iterator, line):
        try:
            # On récupère le scan suivant
            scan = next(iterator)
            if scan:
                offsets = np.array([(np.radians(meas[1]), meas[2]) for meas in scan])
                line.set_offsets(offsets)
        except Exception as e:
            # On ignore les erreurs de lecture ponctuelles
            pass
        return line,

    # On utilise iter_scans avec max_buf_meas pour limiter l'accumulation
    iterator = lidar.iter_scans(max_buf_meas=500)

    ani = FuncAnimation(
        fig, 
        update_line, 
        frames=itertools.count(), 
        fargs=(iterator, line), 
        interval=20, # On accélère le rafraîchissement
        cache_frame_data=False
    )

    try:
        plt.show()
    except KeyboardInterrupt:
        print("Arrêt...")
    finally:
        lidar.stop()
        lidar.disconnect()

if __name__ == '__main__':
    run_visualizer()