'''
frontiers.py

Exploración por fronteras (Yamauchi, 1997, "A frontier-based approach for
autonomous exploration"):
- Frontera: celda libre con algún vecino desconocido (8-conectividad).
- Agrupación con componentes conexas; se descartan los grupos pequeños.
- Espacio de configuración: obstáculos dilatados con el radio del robot
  (suma de Minkowski, diap. 4.1-16/18); lo desconocido no es transitable.
- Objetivo: la frontera alcanzable con el camino A* más corto.

La planificación se hace sobre una versión reducida del mapa
(`plan_factor` celdas por lado) para que A* en Python sea rápido.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

import cv2
import numpy as np

from .astar import astar, path_length


def _disk(radius_cells):
    k = 2 * radius_cells + 1
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))


class Plan:
    def __init__(self, goal, path, cost, size):
        self.goal = goal          # (x, y) en metros
        self.path = path          # lista de (x, y) en metros
        self.cost = cost          # longitud del camino (m)
        self.size = size          # tamaño de la frontera (m)


class Explorer:

    def __init__(self, grid, robot_radius=0.30, plan_factor=2,
                 min_frontier=0.40, candidates=6, hysteresis=0.7):
        self.grid = grid
        self.f = plan_factor
        self.res = grid.res * plan_factor
        self.inflate_cells = max(1, int(math.ceil(robot_radius / self.res)))
        self.min_frontier_cells = max(2, int(round(min_frontier / self.res)))
        self.candidates = candidates
        self.hysteresis = hysteresis
        self.blacklist = []
        self.failures = {}
        self.status = 'init'      # 'ok', 'no_frontiers', 'unreachable'
        self.frontier_count = 0
        self._passable = None

    # --- rejillas reducidas -------------------------------------------------
    def _pool(self, mask, mode):
        n = (mask.shape[0] // self.f) * self.f
        blocks = mask[:n, :n].reshape(n // self.f, self.f, n // self.f, self.f)
        if mode == 'any':
            return blocks.any(axis=(1, 3))
        return blocks.mean(axis=(1, 3)) >= 0.5

    def layers(self, inflate_cells=None):
        k = self.inflate_cells if inflate_cells is None else inflate_cells
        occ = self._pool(self.grid.occupied_mask(), 'any')
        free = self._pool(self.grid.free_mask(), 'majority') & ~occ
        unknown = self._pool(self.grid.unknown_mask(), 'majority')
        inflated = cv2.dilate(occ.astype(np.uint8), _disk(k)).astype(bool)
        passable = free & ~inflated
        return occ, free, unknown, passable

    def cell(self, x, y):
        col = int((x - self.grid.origin[0]) // self.res)
        row = int((y - self.grid.origin[1]) // self.res)
        return row, col

    def world(self, row, col):
        return (self.grid.origin[0] + (col + 0.5) * self.res,
                self.grid.origin[1] + (row + 0.5) * self.res)

    # --- fronteras ------------------------------------------------------------
    def frontiers(self, free, unknown):
        near_unknown = cv2.dilate(unknown.astype(np.uint8),
                                  np.ones((3, 3), np.uint8)).astype(bool)
        frontier = free & near_unknown
        num, labels, stats, cents = cv2.connectedComponentsWithStats(
            frontier.astype(np.uint8), connectivity=8)
        clusters = []
        for i in range(1, num):
            size = stats[i, cv2.CC_STAT_AREA]
            if size < self.min_frontier_cells:
                continue
            clusters.append((labels == i, size, cents[i]))   # cent = (col, row)
        return clusters

    def _goal_cell(self, mask, centroid, passable):
        cand = mask & passable
        if not cand.any():
            # Frontera pegada a obstáculos: buscar celdas transitables cerca.
            grown = cv2.dilate(mask.astype(np.uint8),
                               _disk(self.inflate_cells + 1)).astype(bool)
            cand = grown & passable
            if not cand.any():
                return None
        rows, cols = np.nonzero(cand)
        d = (cols - centroid[0]) ** 2 + (rows - centroid[1]) ** 2
        i = int(np.argmin(d))
        return int(rows[i]), int(cols[i])

    def _blacklisted(self, xy, radius=0.6):
        return any(math.hypot(xy[0] - b[0], xy[1] - b[1]) < radius
                   for b in self.blacklist)

    def add_blacklist(self, xy):
        self.blacklist.append(tuple(xy))

    # --- planificación ----------------------------------------------------------
    def plan(self, pose, current_goal=None):
        '''Elegir la frontera alcanzable más cercana y planificar con A*.

        Si ninguna es alcanzable con el inflado completo, se reintenta con
        una celda menos (puertas estrechas; la capa reactiva de sónares
        protege del roce). Las fronteras que fallan MAX_FAILURES veces pasan
        a la lista negra. status: 'ok', 'no_frontiers' (incluye que todas
        estén en la lista negra) o 'unreachable'.
        '''
        levels = sorted({self.inflate_cells, max(1, self.inflate_cells - 1)},
                        reverse=True)
        failed = {}
        best = None
        any_goal = False
        for k in levels:
            best, goals = self._plan_level(pose, current_goal, k, failed)
            any_goal = any_goal or bool(goals)
            if best is not None or self.status == 'no_frontiers':
                break
        if best is None and self.status != 'no_frontiers':
            for key, xy in failed.items():
                self.failures[key] = self.failures.get(key, 0) + 1
                if self.failures[key] >= self.MAX_FAILURES:
                    self.add_blacklist(xy)
            if not any_goal:
                self.status = 'no_frontiers'
        return best

    MAX_FAILURES = 3

    def _plan_level(self, pose, current_goal, inflate_cells, failed):
        occ, free, unknown, passable = self.layers(inflate_cells)
        start = self.cell(pose[0], pose[1])
        # El robot puede estar dentro de la zona inflada (p. ej. tras seguir
        # una pared): se libera un disco a su alrededor si no hay obstáculo.
        disk = np.zeros_like(passable, dtype=np.uint8)
        cv2.circle(disk, (start[1], start[0]), inflate_cells, 1, -1)
        passable = passable | (disk.astype(bool) & ~occ)
        self._passable = passable

        clusters = self.frontiers(free, unknown)
        self.frontier_count = len(clusters)
        if not clusters:
            self.status = 'no_frontiers'
            return None, []

        goals = []
        for mask, size, cent in clusters:
            g = self._goal_cell(mask, cent, passable)
            if g is None:
                continue
            xy = self.world(*g)
            if self._blacklisted(xy):
                continue
            goals.append((math.hypot(xy[0] - pose[0], xy[1] - pose[1]),
                          g, xy, size))
        if not goals and all(self._blacklisted(self.world(
                int(c[1]), int(c[0]))) for _, _, c in clusters):
            self.status = 'no_frontiers'
            return None, []
        goals.sort(key=lambda item: item[0])

        best = None
        for _, g, xy, size in goals[: self.candidates]:
            path = astar(passable, start, g)
            if path is None:
                failed[(round(xy[0] / 0.3), round(xy[1] / 0.3))] = xy
                continue
            cost = path_length(path) * self.res
            if current_goal is not None and math.hypot(
                    xy[0] - current_goal[0], xy[1] - current_goal[1]) < 0.3:
                cost *= self.hysteresis       # preferir el objetivo actual
            if best is None or cost < best.cost:
                best = Plan(xy, [self.world(r, c) for r, c in path], cost,
                            size * self.res)
        self.status = 'ok' if best else 'unreachable'
        return best, goals

    def path_blocked(self, path, start_index=0, skip=3):
        '''¿Ha aparecido un obstáculo (inflado) sobre el resto del camino?

        Se ignoran las primeras `skip` celdas: el robot puede estar dentro
        de la zona inflada de una pared cercana.
        '''
        if not path:
            return False
        occ = self._pool(self.grid.occupied_mask(), 'any')
        inflated = cv2.dilate(occ.astype(np.uint8),
                              _disk(self.inflate_cells)).astype(bool)
        for x, y in path[start_index + skip:]:
            r, c = self.cell(x, y)
            if not (0 <= r < inflated.shape[0] and 0 <= c < inflated.shape[1]):
                return True
            if inflated[r, c]:
                return True
        return False

    def is_frontier(self, xy, radius=0.3):
        '''¿Sigue habiendo frontera cerca de xy?'''
        _, free, unknown, _ = self.layers()
        r, c = self.cell(*xy)
        k = max(1, int(round(radius / self.res)))
        r0, r1 = max(r - k, 0), r + k + 1
        c0, c1 = max(c - k, 0), c + k + 1
        near_unknown = cv2.dilate(unknown.astype(np.uint8),
                                  np.ones((3, 3), np.uint8)).astype(bool)
        return bool((free & near_unknown)[r0:r1, c0:c1].any())
