'''
occupancy_grid.py

Mapa de ocupación probabilístico con representación log-odds.

- Actualización: l <- l + l_inv - l0, con l0 = 0 (prior 0.5)
  (Thrun, Burgard y Fox, Probabilistic Robotics, cap. 9; diap. 3.3-2/6).
- Regla por haz (diap. 3.4-6, Cartographer): la celda del impacto se marca
  ocupada; las celdas atravesadas entre el sensor y el impacto, libres.
- Recorte a [l_min, l_max] para no saturar (p_min/p_max, diap. 3.4-5).
- Trazado de rayos: DDA entero, que recorre una celda por paso a lo largo del
  eje mayor (mismas celdas que Bresenham, 1965), vectorizado con numpy para
  todos los haces a la vez. `bresenham()` se incluye como referencia escalar;
  está basada en la de PythonRobotics (Mapping/lidar_to_grid_map, licencia
  MIT, https://github.com/AtsushiSakai/PythonRobotics).

Indexado: L[iy, ix]; la celda (0, 0) tiene su esquina inferior izquierda en
`origin` (coordenadas del mapa = pose inicial del robot).

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import json
import math
import os

import cv2
import numpy as np

FREE_P = 0.35
OCC_P = 0.65


def bresenham(x0, y0, x1, y1):
    '''Celdas (x, y) de la recta entre dos celdas enteras, extremos incluidos.'''
    cells = []
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x1 > x0 else -1
    sy = 1 if y1 > y0 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return cells


class OccupancyGrid:

    def __init__(self, size_m=30.0, resolution=0.05, l_occ=0.85, l_free=-0.4,
                 l_min=-5.0, l_max=5.0):
        self.res = float(resolution)
        self.n = int(round(size_m / self.res))
        self.origin = np.array([-self.n * self.res / 2.0,
                                -self.n * self.res / 2.0])
        self.L = np.zeros((self.n, self.n), dtype=np.float32)
        self.observed = np.zeros((self.n, self.n), dtype=bool)
        self.l_occ, self.l_free = l_occ, l_free
        self.l_min, self.l_max = l_min, l_max
        self.updates = 0

    # --- conversiones -----------------------------------------------------
    def world_to_grid(self, x, y):
        ix = np.floor((np.asarray(x) - self.origin[0]) / self.res).astype(int)
        iy = np.floor((np.asarray(y) - self.origin[1]) / self.res).astype(int)
        return ix, iy

    def grid_to_world(self, ix, iy):
        x = self.origin[0] + (np.asarray(ix) + 0.5) * self.res
        y = self.origin[1] + (np.asarray(iy) + 0.5) * self.res
        return x, y

    def in_bounds(self, ix, iy):
        return (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)

    # --- actualización ----------------------------------------------------
    def update(self, pose, pts_robot, hit):
        '''Integrar un barrido.

        pose: (x, y, theta) del sensor en el marco del mapa.
        pts_robot: Nx2 puntos finales de los haces en el marco del sensor.
        hit: N bool, True si el haz terminó en un obstáculo.
        '''
        if len(pts_robot) == 0:
            return
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        ex = x + c * pts_robot[:, 0] - s * pts_robot[:, 1]
        ey = y + s * pts_robot[:, 0] + c * pts_robot[:, 1]
        sx, sy = self.world_to_grid(x, y)
        exi, eyi = self.world_to_grid(ex, ey)

        # DDA vectorizado: n pasos por haz; t = 0..n-1 son celdas libres.
        dx, dy = exi - sx, eyi - sy
        steps = np.maximum(np.abs(dx), np.abs(dy))
        m = int(steps.max()) if steps.size else 0
        if m > 0:
            t = np.arange(m)
            frac = t[None, :] / np.maximum(steps, 1)[:, None]
            fx = np.rint(sx + dx[:, None] * frac).astype(int)
            fy = np.rint(sy + dy[:, None] * frac).astype(int)
            mask = t[None, :] < steps[:, None]
            fx, fy = fx[mask], fy[mask]
            ok = self.in_bounds(fx, fy)
            free = np.unique(fy[ok] * self.n + fx[ok])
        else:
            free = np.zeros(0, dtype=int)

        hx, hy = exi[hit], eyi[hit]
        ok = self.in_bounds(hx, hy)
        occ = np.unique(hy[ok] * self.n + hx[ok])
        free = np.setdiff1d(free, occ, assume_unique=True)

        flat = self.L.reshape(-1)
        obs = self.observed.reshape(-1)
        flat[free] += self.l_free
        flat[occ] += self.l_occ
        np.clip(flat, self.l_min, self.l_max, out=flat)
        obs[free] = True
        obs[occ] = True
        self.updates += 1

    # --- consultas --------------------------------------------------------
    def probability(self):
        return 1.0 - 1.0 / (1.0 + np.exp(self.L))

    def free_mask(self):
        return self.observed & (self.L < math.log(FREE_P / (1 - FREE_P)))

    def occupied_mask(self):
        return self.observed & (self.L > math.log(OCC_P / (1 - OCC_P)))

    def unknown_mask(self):
        return ~self.observed

    def known_fraction(self):
        return float(self.observed.mean())

    def known_area(self):
        return float(self.observed.sum()) * self.res ** 2

    # --- imágenes y guardado ----------------------------------------------
    def to_image(self):
        '''uint8: blanco libre, negro ocupado, gris desconocido; y hacia arriba.'''
        img = ((1.0 - self.probability()) * 255.0).astype(np.uint8)
        return np.flipud(img)

    def to_color(self, trajectory=None, goal=None, path=None, pose=None):
        img = cv2.cvtColor(self.to_image(), cv2.COLOR_GRAY2BGR)

        def px(x, y):
            ix, iy = self.world_to_grid(x, y)
            return int(ix), int(self.n - 1 - iy)

        if trajectory is not None and len(trajectory) > 1:
            pts = np.array([px(p[0], p[1]) for p in trajectory], np.int32)
            cv2.polylines(img, [pts], False, (255, 0, 0), 1)
        if path:
            pts = np.array([px(p[0], p[1]) for p in path], np.int32)
            cv2.polylines(img, [pts], False, (0, 160, 0), 1)
        if goal is not None:
            cv2.circle(img, px(*goal), 4, (0, 0, 255), -1)
        if pose is not None:
            p = px(pose[0], pose[1])
            q = px(pose[0] + 0.4 * math.cos(pose[2]),
                   pose[1] + 0.4 * math.sin(pose[2]))
            cv2.arrowedLine(img, p, q, (0, 0, 255), 2, tipLength=0.4)
        return img

    def crop_box(self, margin=10):
        '''Límites (iy0, iy1, ix0, ix1) de la zona observada.'''
        ys, xs = np.nonzero(self.observed)
        if len(xs) == 0:
            return 0, self.n, 0, self.n
        return (max(ys.min() - margin, 0), min(ys.max() + margin + 1, self.n),
                max(xs.min() - margin, 0), min(xs.max() + margin + 1, self.n))

    def save(self, base, trajectory=None, extra=None):
        '''Guardar <base>.npz, <base>.png, <base>_traj.png, <base>.pgm y .yaml.

        El PGM/YAML sigue el formato de ROS map_server
        (https://wiki.ros.org/map_server): 254 libre, 0 ocupado, 205
        desconocido; origin = esquina inferior izquierda en metros.
        '''
        os.makedirs(os.path.dirname(base) or '.', exist_ok=True)
        traj = np.asarray(trajectory if trajectory is not None else [],
                          dtype=float)
        np.savez_compressed(base + '.npz', logodds=self.L,
                            observed=self.observed, resolution=self.res,
                            origin=self.origin, trajectory=traj,
                            free_p=FREE_P, occ_p=OCC_P)
        cv2.imwrite(base + '.png', self.to_image())
        cv2.imwrite(base + '_traj.png', self.to_color(trajectory=traj))

        pgm = np.full(self.L.shape, 205, dtype=np.uint8)
        pgm[self.free_mask()] = 254
        pgm[self.occupied_mask()] = 0
        cv2.imwrite(base + '.pgm', np.flipud(pgm))
        name = os.path.basename(base)
        with open(base + '.yaml', 'w', encoding='utf-8') as f:
            f.write(f'image: {name}.pgm\n'
                    f'resolution: {self.res}\n'
                    f'origin: [{self.origin[0]:.4f}, {self.origin[1]:.4f}, 0.0]\n'
                    f'negate: 0\noccupied_thresh: {OCC_P}\n'
                    f'free_thresh: {FREE_P}\n')
        if extra is not None:
            with open(base + '.json', 'w', encoding='utf-8') as f:
                json.dump(extra, f, indent=2, ensure_ascii=False)

    @classmethod
    def load(cls, path):
        d = np.load(path)
        grid = cls.__new__(cls)
        grid.res = float(d['resolution'])
        grid.L = d['logodds'].astype(np.float32)
        grid.n = grid.L.shape[0]
        grid.observed = d['observed']
        grid.origin = d['origin']
        grid.l_occ, grid.l_free, grid.l_min, grid.l_max = 0.85, -0.4, -5, 5
        grid.updates = 0
        return grid
