'''
run_recorder.py

Registro de una ejecución de scripts/a2_mapping.py y guardado de sus
resultados en una carpeta:

  map.*        el mapa (ver map_io.save_map)
  map.json     parámetros, métricas, transiciones de estado del
               controlador y curva de cobertura
  snapshots/   una imagen del mapa cada `snapshot_period` segundos
  raw_log.npz  datos en bruto (RawLog): encoders de cada paso y barridos
               integrados, para reconstruir el mapa con otros parámetros
               sin repetir la simulación (scripts/a2_replay.py)

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import json
import math
import os
import time

import cv2
import numpy as np

from .map_io import crop_to_observed, draw, save_map

COVERAGE_PERIOD = 5.0     # s entre muestras de la curva de cobertura
LIVE_VIEW_EVERY = 10      # pasos de simulación entre refrescos de --show
TRAJECTORY_STEP = 0.02    # m mínimos entre puntos guardados de la trayectoria


class RunRecorder:

    def __init__(self, folder, snapshot_period=30.0, show=False):
        self.folder = folder
        self.snapshot_period = snapshot_period
        self.show = show
        os.makedirs(os.path.join(folder, 'snapshots'), exist_ok=True)
        self.trajectory = []          # poses estimadas
        self.coverage = []            # (t, área conocida en m²)
        self.t = 0.0
        self.steps = 0
        self.next_coverage = 0.0
        self.next_snapshot = 0.0
        self.started = time.time()

    def record(self, t, pose, grid, controller):
        '''Llamar una vez por paso de simulación.'''
        self.t = t
        self.steps += 1
        if (not self.trajectory
                or math.dist(pose[:2], self.trajectory[-1][:2]) > TRAJECTORY_STEP):
            self.trajectory.append(pose)

        if t >= self.next_coverage:
            self.coverage.append((round(t, 2), round(grid.known_area(), 3)))
            self.next_coverage += COVERAGE_PERIOD

        if t >= self.next_snapshot:
            image = self._image(pose, grid, margin=10)
            name = os.path.join(self.folder, 'snapshots', f't{int(t):04d}.png')
            cv2.imwrite(name, image)
            print(f't={t:6.1f}s  estado={controller.label:16s} '
                  f'área={grid.known_area():6.1f} m²  '
                  f'pose=({pose[0]:+.2f}, {pose[1]:+.2f}, '
                  f'{math.degrees(pose[2]):+.0f}°)')
            self.next_snapshot += self.snapshot_period

        if self.show and self.steps % LIVE_VIEW_EVERY == 0:
            cv2.imshow('A2 - mapa', self._image(pose, grid, margin=40))
            cv2.waitKey(1)

    def save(self, grid, odometry, controller, end_reason, params,
             matcher_stats=None):
        '''Guardar el mapa y map.json al terminar la ejecución.
        matcher_stats: estadísticas del scan matching (fase 3), o None.'''
        self.coverage.append((round(self.t, 2), round(grid.known_area(), 3)))
        info = {
            'name': os.path.basename(os.path.normpath(self.folder)),
            'end_reason': end_reason,
            'sim_time_s': round(self.t, 2),
            'wall_time_s': round(time.time() - self.started, 1),
            'params': params,
            'known_area_m2': round(grid.known_area(), 3),
            'distance_m': round(odometry.distance, 3),
            'rotation_rad': round(odometry.rotation, 3),
            'final_pose': [round(v, 4) for v in odometry.pose],
            'odometry_corrections': odometry.corrections,
            'matcher': matcher_stats,
            'wall_loops': controller.loops,
            'closed_loops': getattr(controller, 'closed_loops', None),
            'transitions': controller.transitions,
            'coverage': self.coverage,
        }
        save_map(grid, os.path.join(self.folder, 'map'), self.trajectory)
        with open(os.path.join(self.folder, 'map.json'), 'w',
                  encoding='utf-8') as f:
            json.dump(info, f, indent=2, ensure_ascii=False)
        if self.show:
            cv2.destroyAllWindows()

        print(f'*** fin: {end_reason}; t={info["sim_time_s"]} s; '
              f'área={info["known_area_m2"]} m²; '
              f'recorrido={info["distance_m"]} m')
        print(f'*** resultados guardados en {self.folder}')

    def _image(self, pose, grid, margin):
        image = draw(grid, self.trajectory, pose=pose)
        return crop_to_observed(image, grid, margin)


class RawLog:
    '''Datos en bruto de los sensores de una ejecución: el ángulo de los dos
    encoders en cada paso y cada barrido del lidar que se integró en el mapa,
    con el paso en el que se tomó.

    Con esto, scripts/a2_replay.py repite exactamente el mismo cálculo de la
    pose y el mapa (odometría, scan matching, EKF, log-odds) con otros
    parámetros, sobre los mismos datos. No hay nada del simulador aparte de
    los sensores: ni pose ni verdad del terreno. Los barridos se guardan en
    float32 si eso no pierde precisión y si no en float64, para que la
    repetición sea exacta (6 o 12 MB sin comprimir en 900 s).
    '''

    def __init__(self):
        self.times, self.left, self.right = [], [], []
        self.scan_steps, self.scans = [], []

    def step(self, t, left_angle, right_angle):
        self.times.append(t)
        self.left.append(left_angle)
        self.right.append(right_angle)

    def scan(self, ranges):
        '''Barrido integrado en el paso actual (el último de step()).'''
        if ranges:
            self.scan_steps.append(len(self.times) - 1)
            self.scans.append(np.asarray(ranges, dtype=float))

    def save(self, folder):
        scans = np.array(self.scans, dtype=float)
        if np.array_equal(scans.astype(np.float32), scans):
            scans = scans.astype(np.float32)
        np.savez_compressed(
            os.path.join(folder, 'raw_log.npz'),
            times=np.array(self.times), left=np.array(self.left),
            right=np.array(self.right),
            scan_steps=np.array(self.scan_steps, dtype=np.int32),
            scans=scans)
