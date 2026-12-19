'''
occupancy_grid.py

Mapa de ocupación probabilístico con representación log-odds
(decisión D3 de docs/PLAN_A2.md).

- Cada celda guarda l = log(p / (1 - p)). l = 0 es p = 0.5 (desconocido).
- Actualización bayesiana en log-odds: l <- l + l_inv
  (Thrun, Burgard y Fox, Probabilistic Robotics, cap. 9; diap. 3.3-2/6).
- Regla por haz (Cartographer, diap. 3.4-6): la celda del impacto se marca
  ocupada y las atravesadas entre el sensor y el impacto, libres.
- Recorte a [L_MIN, L_MAX] para no saturar (p_min/p_max, diap. 3.4-5).

Indexado: L[iy, ix]. La celda (0, 0) tiene su esquina inferior izquierda en
`origin`. Coordenadas del mapa = pose inicial del robot.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

import numpy as np

from .params import (FREE_PROB, L_FREE, L_MAX, L_MIN, L_OCC, MAP_RESOLUTION,
                     MAP_SIZE, OCC_PROB)


def logodds(p):
    return math.log(p / (1.0 - p))


class OccupancyGrid:

    def __init__(self, size=MAP_SIZE, resolution=MAP_RESOLUTION,
                 l_occ=L_OCC, l_free=L_FREE):
        self.res = resolution
        self.n = int(round(size / resolution))          # celdas por lado
        half = self.n * resolution / 2.0
        self.origin = np.array([-half, -half])
        self.L = np.zeros((self.n, self.n), dtype=np.float32)
        self.observed = np.zeros((self.n, self.n), dtype=bool)
        self.l_occ = l_occ
        self.l_free = l_free

    # --- Coordenadas ------------------------------------------------------
    def world_to_cell(self, x, y):
        '''Índices (ix, iy) de la celda que contiene el punto (x, y).'''
        ix = np.floor((np.asarray(x) - self.origin[0]) / self.res).astype(int)
        iy = np.floor((np.asarray(y) - self.origin[1]) / self.res).astype(int)
        return ix, iy

    def in_bounds(self, ix, iy):
        return (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)

    # --- Actualización con un barrido -------------------------------------
    def update(self, pose, points, hit, weak=None, free_points=None):
        '''Integrar un barrido del lidar.

        pose    (x, y, theta) del sensor en el marco del mapa
        points  Nx2, extremo de cada haz en el marco del sensor
        hit     N bool, True si el haz terminó en un obstáculo
        weak    N bool o None: haces poco fiables (impactos lejanos, ver
                LidarMapper) que liberan su rayo pero no pueden rebajar
                una celda que ya está ocupada
        free_points  Nx2 o None: hasta dónde libera cada rayo, si no es
                hasta su extremo (ver LidarMapper)
        '''
        if len(points) == 0:
            return
        if weak is None:
            weak = np.zeros(len(points), bool)
        end_x, end_y = self._to_map_frame(pose, points)
        start_ix, start_iy = self.world_to_cell(pose[0], pose[1])
        end_ix, end_iy = self.world_to_cell(end_x, end_y)
        occupied = self._flat_indices(end_ix[hit], end_iy[hit])
        if free_points is not None:
            end_ix, end_iy = self.world_to_cell(*self._to_map_frame(pose, free_points))
        crossed = self._flat_indices(*self._cells_before_end(
            start_ix, start_iy, end_ix[~weak], end_iy[~weak]))
        crossed_weak = self._flat_indices(*self._cells_before_end(
            start_ix, start_iy, end_ix[weak], end_iy[weak]))
        already_occupied = self.L.reshape(-1)[crossed_weak] > logodds(OCC_PROB)
        crossed = np.union1d(crossed, crossed_weak[~already_occupied])
        free = np.setdiff1d(crossed, occupied)    # un impacto no se libera

        self._add(free, self.l_free)
        self._add(occupied, self.l_occ)

    @staticmethod
    def _to_map_frame(pose, points):
        x, y, theta = pose
        c, s = math.cos(theta), math.sin(theta)
        return (x + c * points[:, 0] - s * points[:, 1],
                y + s * points[:, 0] + c * points[:, 1])

    @staticmethod
    def _cells_before_end(sx, sy, end_x, end_y):
        '''Celdas atravesadas por cada rayo desde la celda (sx, sy) hasta
        la celda (end_x[i], end_y[i]), sin incluir la final.

        DDA entero: un paso por celda a lo largo del eje mayor del rayo
        (las mismas celdas que Bresenham), calculado para todos los rayos a
        la vez con numpy.
        '''
        dx, dy = end_x - sx, end_y - sy
        steps = np.maximum(np.abs(dx), np.abs(dy))       # celdas por rayo
        k = np.arange(steps.max() if len(steps) else 0)   # 0, 1, 2, ...
        fraction = k / np.maximum(steps, 1)[:, None]      # avance en el rayo
        xs = np.rint(sx + dx[:, None] * fraction).astype(int)
        ys = np.rint(sy + dy[:, None] * fraction).astype(int)
        before_end = k < steps[:, None]
        return xs[before_end], ys[before_end]

    def _flat_indices(self, ix, iy):
        '''Índices lineales, sin repetir, de las celdas dentro del mapa.'''
        inside = self.in_bounds(ix, iy)
        return np.unique(iy[inside] * self.n + ix[inside])

    def _add(self, cells, delta):
        L = self.L.reshape(-1)          # vistas, no copias
        L[cells] = np.clip(L[cells] + delta, L_MIN, L_MAX)
        self.observed.reshape(-1)[cells] = True

    # --- Consultas ---------------------------------------------------------
    def probability(self):
        return 1.0 - 1.0 / (1.0 + np.exp(self.L))

    def free_mask(self):
        return self.observed & (self.L < logodds(FREE_PROB))

    def occupied_mask(self):
        return self.observed & (self.L > logodds(OCC_PROB))

    def unknown_mask(self):
        return ~self.observed

    def known_area(self):
        '''Superficie observada, en m².'''
        return float(self.observed.sum()) * self.res ** 2
