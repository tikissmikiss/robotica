'''
a2_mapping.py

Práctica A2: exploración y construcción de un mapa de ocupación con el
Pioneer 3-DX en CoppeliaSim. Ver docs/PLAN_A2.md.

La pose se estima SOLO con odometría de encoders: no se usa ninguna función
del simulador que devuelva la posición del robot.

Uso (desde la raíz del repo, con scenes/pioneer-lidar-hokuyo.ttt abierta):
    python scripts/a2_mapping.py --show
    python scripts/a2_mapping.py --mode wall --max-time 300

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import argparse
import json
import math
import os
import time
from datetime import datetime

import cv2

from core import Coppelia
from core import P3DX
from a2 import Controller, Explorer, OccupancyGrid, Odometry, hokuyo_to_points


def parse_args(args=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--mode', choices=('explore', 'wall'), default='explore',
                   help='explore: fronteras + A*; wall: A1 + FSM')
    p.add_argument('--res', type=float, default=0.05, help='celda (m)')
    p.add_argument('--size', type=float, default=30.0, help='lado del mapa (m)')
    p.add_argument('--l-occ', type=float, default=0.85)
    p.add_argument('--l-free', type=float, default=-0.4)
    p.add_argument('--robot-radius', type=float, default=0.30,
                   help='radio de inflado para planificar (m)')
    p.add_argument('--lidar-order', default='ccw',
                   choices=('ccw', 'cw', 'halves-swapped'),
                   help='orden de los haces del Hokuyo (ver calibración)')
    p.add_argument('--max-time', type=float, default=900.0,
                   help='tiempo máximo de simulación (s)')
    p.add_argument('--snapshot', type=float, default=30.0,
                   help='guardar una captura del mapa cada N s simulados')
    p.add_argument('--out', default='maps', help='carpeta de salida')
    p.add_argument('--name', default=None, help='nombre de la ejecución')
    p.add_argument('--show', action='store_true',
                   help='mostrar el mapa en vivo (ventana OpenCV)')
    p.add_argument('--seed', type=int, default=None)
    return p.parse_args(args)


def read_lidar(robot, order):
    try:
        data = robot.get_lidar()
    except Exception:          # por si la señal aún no existe
        return None
    if not data:
        return None
    return hokuyo_to_points(data, order=order)


def main(args=None):
    a = parse_args(args)
    name = a.name or f'hokuyo_{a.mode}_{datetime.now():%Y%m%d_%H%M%S}'
    run_dir = os.path.join(a.out, name)
    os.makedirs(os.path.join(run_dir, 'snapshots'), exist_ok=True)

    coppelia = Coppelia()
    sim = coppelia.sim
    robot = P3DX(sim, 'PioneerP3DX', use_lidar=True)

    grid = OccupancyGrid(size_m=a.size, resolution=a.res,
                         l_occ=a.l_occ, l_free=a.l_free)
    odom = Odometry()
    explorer = Explorer(grid, robot_radius=a.robot_radius) \
        if a.mode == 'explore' else None
    controller = Controller(explorer, mode=a.mode, seed=a.seed)

    trajectory, coverage = [], []
    last_scan_pose = None
    next_snapshot = 0.0
    next_coverage = 0.0
    wall_start = time.time()
    t = 0.0
    end_reason = 'detenido por el usuario'

    sim.setStepping(True)
    coppelia.start_simulation()
    try:
        while coppelia.is_running():
            t = sim.getSimulationTime()
            pose = odom.update(sim.getJointPosition(robot.left_motor),
                               sim.getJointPosition(robot.right_motor))
            sonar = robot.get_sonar()

            # Integrar el barrido solo si el robot se ha movido (rendimiento).
            moved = last_scan_pose is None or (
                math.hypot(pose[0] - last_scan_pose[0],
                           pose[1] - last_scan_pose[1]) > 0.05
                or abs(pose[2] - last_scan_pose[2]) > math.radians(3))
            if moved:
                scan = read_lidar(robot, a.lidar_order)
                if scan is not None:
                    grid.update(pose, *scan)
                    last_scan_pose = pose

            w_r, w_l = controller.step(t, pose, sonar, grid.known_area())
            robot.set_wheel_velocities(w_r, w_l)

            if not trajectory or math.hypot(pose[0] - trajectory[-1][0],
                                            pose[1] - trajectory[-1][1]) > 0.02:
                trajectory.append(pose)

            if t >= next_coverage:
                coverage.append((round(t, 2), round(grid.known_area(), 3)))
                next_coverage += 5.0

            if t >= next_snapshot:
                img = grid.to_color(trajectory, pose=pose,
                                    goal=controller.plan.goal
                                    if controller.plan else None,
                                    path=controller.plan.path
                                    if controller.plan else None)
                iy0, iy1, ix0, ix1 = grid.crop_box()
                n = grid.n
                cv2.imwrite(os.path.join(run_dir, 'snapshots',
                                         f't{int(t):04d}.png'),
                            img[n - iy1:n - iy0, ix0:ix1])
                next_snapshot += a.snapshot
                print(f't={t:6.1f}s estado={controller.state:14s} '
                      f'área={grid.known_area():6.1f} m² '
                      f'pose=({pose[0]:+.2f}, {pose[1]:+.2f}, '
                      f'{math.degrees(pose[2]):+.0f}°)')

            if a.show and int(t / 0.05) % 10 == 0:
                img = grid.to_color(trajectory, pose=pose,
                                    goal=controller.plan.goal
                                    if controller.plan else None,
                                    path=controller.plan.path
                                    if controller.plan else None)
                iy0, iy1, ix0, ix1 = grid.crop_box(margin=40)
                n = grid.n
                cv2.imshow('A2 - mapa', img[n - iy1:n - iy0, ix0:ix1])
                cv2.waitKey(1)

            if controller.finished:
                end_reason = controller.end_reason
                break
            if t >= a.max_time:
                end_reason = 'tiempo máximo'
                break
            sim.step()
    except KeyboardInterrupt:
        end_reason = 'interrumpido (Ctrl+C)'
    finally:
        robot.set_wheel_velocities(0.0, 0.0)
        coverage.append((round(t, 2), round(grid.known_area(), 3)))
        info = {
            'name': name, 'end_reason': end_reason,
            'sim_time_s': round(t, 2),
            'wall_time_s': round(time.time() - wall_start, 1),
            'params': vars(a),
            'known_area_m2': round(grid.known_area(), 3),
            'distance_m': round(odom.distance, 3),
            'rotation_rad': round(odom.rotation, 3),
            'final_pose': [round(v, 4) for v in odom.pose],
            'frontiers_left': explorer.frontier_count if explorer else None,
            'stats': controller.stats,
            'coverage': coverage,
        }
        grid.save(os.path.join(run_dir, 'map'), trajectory, extra=info)
        print(json.dumps({k: v for k, v in info.items()
                          if k not in ('coverage', 'stats', 'params')},
                         indent=2, ensure_ascii=False))
        print(f'*** mapa guardado en {run_dir}')
        if a.show:
            cv2.destroyAllWindows()
        try:
            coppelia.stop_simulation()
        finally:
            sim.setStepping(False)


if __name__ == '__main__':
    main()
