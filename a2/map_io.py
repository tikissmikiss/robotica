'''
map_io.py

Guardar, cargar y dibujar mapas (decisión D4 de docs/PLAN_A2.md).

save_map() crea:
  <base>.npz        log-odds, celdas observadas, resolución, origen,
                    trayectoria y umbrales libre/ocupado; se vuelve a
                    cargar con load_map() (A3)
  <base>.png        probabilidad en grises (blanco libre, negro ocupado)
  <base>_traj.png   igual, con la trayectoria estimada en azul
  <base>.pgm/.yaml  formato de ROS map_server (https://wiki.ros.org/map_server):
                    254 libre, 0 ocupado, 205 desconocido

En todas las imágenes, el eje y del mapa apunta hacia arriba (la fila 0 de
la imagen es la y máxima).

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math
import os

import cv2
import numpy as np

from .occupancy_grid import OccupancyGrid
from .params import FREE_PROB, OCC_PROB

PGM_FREE = 254
PGM_OCCUPIED = 0
PGM_UNKNOWN = 205

# Umbrales del .yaml. map_server convierte cada píxel en p = (255 - píxel) / 255:
# libre (254) -> p = 0.004, desconocido (205) -> p = 0.196, ocupado (0) -> p = 1.
# Con los valores por defecto de ROS se recuperan las tres clases tal cual.
# Con free_thresh = FREE_PROB (0.35), lo desconocido se leería como libre.
ROS_OCCUPIED_THRESH = 0.65
ROS_FREE_THRESH = 0.196

BLUE = (255, 0, 0)       # colores en BGR (OpenCV)
RED = (0, 0, 255)


# --- Guardar y cargar ----------------------------------------------------------
def save_map(grid, base, trajectory=()):
    '''Guardar el mapa; `base` es la ruta sin extensión.'''
    os.makedirs(os.path.dirname(base) or '.', exist_ok=True)
    trajectory = np.asarray(trajectory, dtype=float)
    np.savez_compressed(base + '.npz', logodds=grid.L, observed=grid.observed,
                        resolution=grid.res, origin=grid.origin,
                        trajectory=trajectory,
                        free_prob=FREE_PROB, occ_prob=OCC_PROB)
    cv2.imwrite(base + '.png', grayscale(grid))
    cv2.imwrite(base + '_traj.png', draw(grid, trajectory=trajectory))
    _save_ros_map(grid, base)


def _save_ros_map(grid, base):
    pgm = np.full(grid.L.shape, PGM_UNKNOWN, dtype=np.uint8)
    pgm[grid.free_mask()] = PGM_FREE
    pgm[grid.occupied_mask()] = PGM_OCCUPIED
    cv2.imwrite(base + '.pgm', np.flipud(pgm))     # fila 0 = y máxima
    with open(base + '.yaml', 'w', encoding='utf-8') as f:
        f.write(f'image: {os.path.basename(base)}.pgm\n'
                f'resolution: {grid.res}\n'
                f'origin: [{grid.origin[0]:.4f}, {grid.origin[1]:.4f}, 0.0]\n'
                f'negate: 0\n'
                f'occupied_thresh: {ROS_OCCUPIED_THRESH}\n'
                f'free_thresh: {ROS_FREE_THRESH}\n')


def load_map(path):
    '''Cargar un mapa guardado con save_map() (fichero .npz).'''
    data = np.load(path)
    resolution = float(data['resolution'])
    grid = OccupancyGrid(size=data['logodds'].shape[0] * resolution,
                         resolution=resolution)
    grid.L = data['logodds'].astype(np.float32)
    grid.observed = data['observed']
    grid.origin = data['origin']
    return grid


# --- Imágenes ----------------------------------------------------------------------
def grayscale(grid):
    '''Probabilidad de ocupación en grises: blanco libre, negro ocupado,
    gris (127) desconocido.'''
    image = ((1.0 - grid.probability()) * 255.0).astype(np.uint8)
    return np.flipud(image)


def draw(grid, trajectory=None, pose=None):
    '''Mapa en color con la trayectoria (azul) y la pose del robot (flecha
    roja).'''
    image = cv2.cvtColor(grayscale(grid), cv2.COLOR_GRAY2BGR)

    def pixel(x, y):
        ix, iy = grid.world_to_cell(x, y)
        return int(ix), int(grid.n - 1 - iy)

    if trajectory is not None and len(trajectory) > 1:
        pixels = np.array([pixel(p[0], p[1]) for p in trajectory], np.int32)
        cv2.polylines(image, [pixels], False, BLUE, 1)
    if pose is not None:
        x, y, theta = pose
        tip = (x + 0.4 * math.cos(theta), y + 0.4 * math.sin(theta))
        cv2.arrowedLine(image, pixel(x, y), pixel(*tip), RED, 2,
                        tipLength=0.4)
    return image


def crop_to_observed(image, grid, margin=10):
    '''Recortar una imagen del mapa a la zona observada, más un margen.'''
    rows, cols = np.nonzero(np.flipud(grid.observed))
    if len(rows) == 0:
        return image
    return image[max(rows.min() - margin, 0):rows.max() + margin + 1,
                 max(cols.min() - margin, 0):cols.max() + margin + 1]
