'''
scan_matching.py

Corrección de la deriva de la odometría, fase 3 (docs/PLAN_A2.md, D7 y 0.5):
alinear cada barrido del lidar con el mapa construido hasta ese momento,
antes de integrarlo.

Es el scan matching de Cartographer (diap. 3.4-7, Hess et al., 2016),
    argmin_ξ Σ_k (1 - S(T_ξ h_k))²,
resuelto con una búsqueda correlativa en dos niveles (Olson, ICRA 2009):
se prueban todas las poses de una rejilla pequeña alrededor de la odometría
(± 10 cm en pasos de 2.5 cm, ± 3° en pasos de 0.5°) y después, alrededor de
la mejor, otra rejilla más fina (± medio paso grueso, en pasos de 0.5 cm y
0.1°).

La puntuación S es el *likelihood field* de Thrun et al., Probabilistic
Robotics, §6.4: para el extremo de cada haz con impacto,
    S = exp(-D² / 2σ²),
con D la distancia (m) a la celda ocupada más cercana del mapa
(cv2.distanceTransform), interpolada bilinealmente entre celdas para que la
puntuación varíe de forma continua con la pose.

La pose obtenida es la medida z del EKF de a2/odometry.py (diap. 3.3-21).

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

import cv2
import numpy as np

from .params import (MATCH_FINE_TH_STEP, MATCH_FINE_XY_STEP, MATCH_MAX_POINTS,
                     MATCH_MIN_GAIN, MATCH_MIN_HITS, MATCH_MIN_OCCUPIED,
                     MATCH_MIN_SCORE,
                     MATCH_SIGMA, MATCH_TH_SPAN, MATCH_TH_STEP, MATCH_XY_SPAN,
                     MATCH_XY_STEP)


def _pose_grid(xy_span, xy_step, th_span, th_step):
    '''Desplazamientos (dx, dy, dθ) de una rejilla de poses centrada en 0,
    K x 3. El centro (0, 0, 0) es siempre la fila K // 2.'''
    def offsets(span, step):
        n = int(round(span / step))
        return np.arange(-n, n + 1) * step
    dx, dth = offsets(xy_span, xy_step), offsets(th_span, th_step)
    gx, gy, gth = np.meshgrid(dx, dx, dth, indexing='ij')
    return np.column_stack((gx.ravel(), gy.ravel(), gth.ravel())).astype(np.float32)


COARSE_GRID = _pose_grid(MATCH_XY_SPAN, MATCH_XY_STEP,
                         MATCH_TH_SPAN, MATCH_TH_STEP)
# El óptimo está a menos de medio paso grueso del mejor candidato grueso.
FINE_GRID = _pose_grid(MATCH_XY_STEP / 2, MATCH_FINE_XY_STEP,
                       MATCH_TH_STEP / 2, MATCH_FINE_TH_STEP)


class MapMatcher:
    '''Pose del barrido que mejor encaja en el mapa, cerca de la odometría.

    match() devuelve la pose corregida, o None si no hay con qué alinear o
    el encaje no es fiable:
    - el mapa aún tiene pocas celdas ocupadas (primeros segundos) o el
      barrido tiene pocos impactos;
    - la puntuación de la mejor pose es menor que MATCH_MIN_SCORE: la
      mayoría de los impactos no caen cerca de ninguna pared conocida (zona
      nueva u obstáculo movido), así que el encaje no significa nada.

    Con min_gain = 0 (por defecto) se corrige en cada barrido aunque la
    mejora sea pequeña. Si solo se corrige cuando la puntuación mejora la
    de la odometría en más de min_gain (la guía 0.5 proponía un 5-10 %), el
    error pequeño de cada barrido se acumula sin corregir y el mapa se va
    deformando (maps/a5_gain5; docs/PLAN_A2.md, 0.5).
    '''

    def __init__(self, min_gain=MATCH_MIN_GAIN):
        self.min_gain = min_gain
        # Estadísticas para map.json (memoria).
        self.stats = {'calls': 0, 'corrected': 0, 'low_score': 0, 'no_gain': 0,
                      'not_enough_data': 0, 'sum_dxy_m': 0.0,
                      'sum_dth_rad': 0.0, 'max_dxy_m': 0.0, 'max_dth_rad': 0.0}

    def match(self, grid, pose, points_hit):
        '''Pose (x, y, theta) corregida del sensor, o None.

        grid        mapa de ocupación (sin el barrido actual)
        pose        pose del sensor según la odometría
        points_hit  Nx2, extremos de los haces con impacto (marco del sensor)
        '''
        self.stats['calls'] += 1
        occupied = grid.occupied_mask()
        if (len(points_hit) < MATCH_MIN_HITS
                or occupied.sum() < MATCH_MIN_OCCUPIED):
            self.stats['not_enough_data'] += 1
            return None

        field = self._likelihood_field(grid, occupied)
        points = self._subsample(np.asarray(points_hit, dtype=np.float32))
        odometry_pose = np.asarray(pose, dtype=np.float32)
        best, _ = self._search(grid, field, points, odometry_pose, COARSE_GRID)
        best, score = self._search(grid, field, points, best, FINE_GRID)
        if score < MATCH_MIN_SCORE:
            self.stats['low_score'] += 1
            return None
        if self.min_gain > 0:
            odometry_score = self._scores(grid, field, points,
                                          odometry_pose[None, :])[0]
            if score <= odometry_score * (1.0 + self.min_gain):
                self.stats['no_gain'] += 1
                return None

        self._count_correction(best - odometry_pose)
        return tuple(float(v) for v in best)

    # --- Ayudantes ------------------------------------------------------------
    def _search(self, grid, field, points, center, offsets):
        '''Mejor pose (y su puntuación) entre center + offsets.'''
        poses = center + offsets
        scores = self._scores(grid, field, points, poses)
        best = int(np.argmax(scores))
        return poses[best], float(scores[best])

    @staticmethod
    def _likelihood_field(grid, occupied):
        '''S = exp(-D²/2σ²) en cada celda, con D la distancia (m) a la celda
        ocupada más cercana. Se recalcula en cada llamada: con el mapa de
        600 x 600 celdas cuesta unos pocos milisegundos.'''
        distance = cv2.distanceTransform((~occupied).astype(np.uint8),
                                         cv2.DIST_L2, 5) * grid.res
        return np.exp(-distance ** 2 / (2 * MATCH_SIGMA ** 2)).astype(np.float32)

    @staticmethod
    def _subsample(points):
        '''Como mucho MATCH_MAX_POINTS impactos, repartidos por el barrido:
        bastan para alinear y la búsqueda cuesta proporcional a su número.'''
        if len(points) > MATCH_MAX_POINTS:
            keep = np.linspace(0, len(points) - 1, MATCH_MAX_POINTS).astype(int)
            points = points[keep]
        return points

    @staticmethod
    def _scores(grid, field, points, poses):
        '''Puntuación media de S para cada pose candidata (K x 3) -> K.

        Los extremos de los haces se pasan a coordenadas continuas de celda
        (centro de la celda (i, j) en (i, j)) y S se interpola bilinealmente
        entre las cuatro celdas vecinas. Fuera del mapa, S = 0.
        Todo en float32: es la mitad de memoria y bastante más rápido.'''
        inv_res = np.float32(1.0 / grid.res)
        origin = grid.origin.astype(np.float32)
        x = (poses[:, 0:1] - origin[0]) * inv_res - np.float32(0.5)
        y = (poses[:, 1:2] - origin[1]) * inv_res - np.float32(0.5)
        c = np.cos(poses[:, 2:3]) * inv_res
        s = np.sin(poses[:, 2:3]) * inv_res
        u = x + c * points[None, :, 0] - s * points[None, :, 1]   # columna
        v = y + s * points[None, :, 0] + c * points[None, :, 1]   # fila

        u0, v0 = np.floor(u), np.floor(v)
        fu, fv = u - u0, v - v0                   # (restar enteros pasaría
        u0, v0 = u0.astype(np.int32), v0.astype(np.int32)   # a float64)
        inside = (u0 >= 0) & (v0 >= 0) & (u0 < grid.n - 1) & (v0 < grid.n - 1)
        u0 = np.clip(u0, 0, grid.n - 2)
        v0 = np.clip(v0, 0, grid.n - 2)
        value = ((1 - fu) * (1 - fv) * field[v0, u0]
                 + fu * (1 - fv) * field[v0, u0 + 1]
                 + (1 - fu) * fv * field[v0 + 1, u0]
                 + fu * fv * field[v0 + 1, u0 + 1])
        return np.where(inside, value, 0.0).mean(axis=1)

    def _count_correction(self, delta):
        dxy, dth = math.hypot(delta[0], delta[1]), abs(float(delta[2]))
        st = self.stats
        st['corrected'] += 1
        st['sum_dxy_m'] += dxy
        st['sum_dth_rad'] += dth
        st['max_dxy_m'] = max(st['max_dxy_m'], dxy)
        st['max_dth_rad'] = max(st['max_dth_rad'], dth)
