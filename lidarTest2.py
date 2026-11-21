import pygame
import math
from rplidar import RPLidar

from navigation.robot_profile import load_profile
PORT_NAME = load_profile().lidar_port or '/dev/ttyUSB0'    # robot_profile.json
WIDTH, HEIGHT = 700, 700
CX, CY = WIDTH // 2, HEIGHT // 2
MAX_DIST = 8000       # mm affichés au bord
MIN_QUALITY = 3
FADE_SCANS = 4        # nombre de scans gardés en mémoire (traîne)

# Couleurs — plus vives et contrastées
BLACK      = (8, 12, 8)
GRID_RING  = (0, 80, 30)       # cercles : vert sombre mais visible
GRID_RAY   = (0, 60, 20)       # rayons : encore plus discrets
AXIS_COLOR = (0, 140, 50)      # axes X/Y : bien visibles
LABEL_COLOR= (0, 230, 80)      # textes distances : vert vif
ANGLE_COLOR= (0, 255, 100)     # labels 0°/90°/180°/270°
HUD_COLOR  = (0, 180, 60)      # texte HUD en bas
POINT_NEAR = (80, 255, 120)    # points proches
POINT_FAR  = (20, 140, 60)     # points lointains
SWEEP  = (0, 200, 60, 40)   # RGBA pour la ligne de sweep


def dist_to_screen(d):
    return int((d / MAX_DIST) * (WIDTH // 2 - 20))

def point_color(dist):
    t = dist / MAX_DIST                        # 0 = proche, 1 = loin
    r = int(POINT_NEAR[0] + (POINT_FAR[0] - POINT_NEAR[0]) * t)
    g = int(POINT_NEAR[1] + (POINT_FAR[1] - POINT_NEAR[1]) * t)
    b = int(POINT_NEAR[2] + (POINT_FAR[2] - POINT_NEAR[2]) * t)
    return (r, g, b)

def draw_grid(surface):
    surface.fill(BLACK)

    for frac in [0.25, 0.5, 0.75, 1.0]:
        r = int((WIDTH // 2 - 24) * frac)
        pygame.draw.circle(surface, GRID_RING, (CX, CY), r, 1)
        label = font_small.render(f"{int(MAX_DIST * frac)}mm", True, LABEL_COLOR)
        surface.blit(label, (CX + 6, CY - r + 2))

    for a in range(0, 360, 30):
        rad = math.radians(a - 90)
        x = CX + math.cos(rad) * (WIDTH // 2 - 24)
        y = CY + math.sin(rad) * (WIDTH // 2 - 24)
        pygame.draw.line(surface, GRID_RAY, (CX, CY), (int(x), int(y)), 1)

    # labels 0° 90° 180° 270° — plus grands
    for a, txt in [(0, "0°"), (90, "90°"), (180, "180°"), (270, "270°")]:
        rad = math.radians(a - 90)
        lx = int(CX + math.cos(rad) * (WIDTH // 2 - 14))
        ly = int(CY + math.sin(rad) * (WIDTH // 2 - 14))
        lbl = font_angle.render(txt, True, ANGLE_COLOR)
        rect = lbl.get_rect(center=(lx, ly))
        surface.blit(lbl, rect)

    pygame.draw.line(surface, AXIS_COLOR, (CX, 10), (CX, HEIGHT - 10), 1)
    pygame.draw.line(surface, AXIS_COLOR, (10, CY), (WIDTH - 10, CY), 1)

def draw_scan(surface, scan, alpha=255):
    for quality, angle, distance in scan:
        if distance <= 0 or distance > MAX_DIST or quality < MIN_QUALITY:
            continue
        r = dist_to_screen(distance)
        rad = math.radians(angle - 90)
        x = int(CX + math.cos(rad) * r)
        y = int(CY + math.sin(rad) * r)
        if alpha < 255:
            dot = pygame.Surface((6, 6), pygame.SRCALPHA)
            c = point_color(distance)
            pygame.draw.circle(dot, (*c, alpha), (3, 3), 3)
            surface.blit(dot, (x - 3, y - 3))
        else:
            pygame.draw.circle(surface, point_color(distance), (x, y), 3)


def draw_sweep(surface, angle):
    rad = math.radians(angle - 90)
    ex = int(CX + math.cos(rad) * (WIDTH // 2 - 20))
    ey = int(CY + math.sin(rad) * (WIDTH // 2 - 20))
    sweep_surf = pygame.Surface((WIDTH, HEIGHT), pygame.SRCALPHA)
    pygame.draw.line(sweep_surf, SWEEP, (CX, CY), (ex, ey), 2)
    surface.blit(sweep_surf, (0, 0))

def main():
    global font_small, font_angle, font_info   # ← ajoute font_angle

    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("RPLidar A1M8")
    font_small = pygame.font.SysFont("monospace", 12)
    font_angle = pygame.font.SysFont("monospace", 15, bold=True)  # ← nouveau
    font_info  = pygame.font.SysFont("monospace", 14)
    clock = pygame.time.Clock()

    lidar = RPLidar(PORT_NAME)
    scan_history = []   # liste des derniers scans
    sweep_angle = 0

    try:
        for scan in lidar.iter_scans():

            # Événements pygame
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return
                if event.type == pygame.KEYDOWN and event.key == pygame.K_q:
                    return

            # Mise à jour de l'historique
            scan_history.append(scan)
            if len(scan_history) > FADE_SCANS:
                scan_history.pop(0)

            # Angle de sweep = dernier angle du scan
            if scan:
                sweep_angle = scan[-1][1]

            # Rendu
            draw_grid(screen)

            for i, s in enumerate(scan_history):
                alpha = int(60 + 195 * (i + 1) / len(scan_history))
                draw_scan(screen, s, alpha)

            draw_sweep(screen, sweep_angle)

            # HUD
            info = font_info.render(
                f"Points: {len(scan)}  |  Scans mémorisés: {len(scan_history)}  |  Q pour quitter",
                True, (80, 80, 80)
            )
            screen.blit(info, (10, HEIGHT - 20))

            pygame.display.flip()
            clock.tick(60)

    except KeyboardInterrupt:
        pass
    finally:
        lidar.stop()
        lidar.disconnect()
        pygame.quit()

if __name__ == '__main__':
    main()