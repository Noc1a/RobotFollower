from rplidar import RPLidar
import time

from navigation.robot_profile import load_profile
PORT_NAME = load_profile().lidar_port or '/dev/ttyUSB0'    # robot_profile.json

def run_lidar():
    lidar = RPLidar(PORT_NAME)

    try:
        print("Lecture des données... Appuyez sur Ctrl+C pour arrêter.")


        # iter_scans() donne une liste de points à chaque rotation complète
        for i, scan in enumerate(lidar.iter_scans(scan_type="normal")):
            print(f"\n--- Scan n°{i} ({len(scan)} points détectés) ---")
            
            for (quality, angle, distance) in scan:
                # quality: Intensité du signal (0 à 15)
                # angle: Angle en degrés (0 à 360)
                # distance: Distance en mm
                
                print(f"Angle: {angle:6.2f}° | Distance: {distance:8.2f} mm | Qualité: {quality}")
            
            # Limite pour ne pas saturer la console au début
            if i >= 5: 
                print("\nFin du test de 5 scans.")
                break

    except KeyboardInterrupt:
        print("\nArrêt par l'utilisateur.")
    except Exception as e:
        print(f"Erreur : {e}")
    finally:
        lidar.stop()
        lidar.disconnect()
        print("LiDAR déconnecté.")

if __name__ == '__main__':
    run_lidar()