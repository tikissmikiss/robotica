'''
lidar.py

Lidar Hokuyo (escena scenes/pioneer-lidar-hokuyo.ttt): conversión de cada
barrido en puntos del marco del robot e integración en el mapa.

robot.get_lidar() devuelve 684 distancias: dos sensores de 342 haces,
centrados en -60° y +60° (240° en total). Los haces que no chocan con nada
valen ~LIDAR_MAX_RANGE y solo aportan espacio libre.

Solo se usa el Hokuyo (decisión D0 de docs/PLAN_A2.md). El orden y el
ángulo de los haces se verificaron con scripts/a2_calibrate_lidar.py
(ver beam_angles).

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

import numpy as np

from .odometry import wrap_angle
from .params import (FAR_HIT_FREE_MARGIN, FAR_HIT_KEEP_OCCUPIED, HIT_FREE_MARGIN,
                     LIDAR_FOV, LIDAR_MAX_RANGE,
                     LIDAR_MIN_RANGE, OCC_MAX_RANGE,
                     SCAN_MIN_MOVE, SCAN_MIN_TURN)

BEAM_ORDERS = ('ccw', 'cw', 'halves-swapped')


def beam_angles(n, order='ccw'):
    '''Ángulo de cada haz en el marco del robot (rad; 0 = delante,
    positivo = izquierda).

    Dos bloques de n/2 haces, uno por sensor de visión, cada uno con la mitad
    del FOV y los extremos incluidos: sensor1 cubre [-120°, 0°] y sensor2
    [0°, +120°], en pasos de 120°/341, y el haz de 0° aparece dos veces.
    Verificado en CoppeliaSim con scripts/a2_calibrate_lidar.py el 19/12
    (docs/PLAN_A2.md, 0.3 paso 2): error 0.000° con 'ccw'. El modelo de
    haces equiespaciados en 240° tenía hasta 0.175° de error.

    order:
      'ccw'             de derecha (-120°) a izquierda (+120°); el real
      'cw'              de izquierda a derecha
      'halves-swapped'  primero el sensor izquierdo y luego el derecho,
                        cada uno de derecha a izquierda
    '''
    half_fov = LIDAR_FOV / 2
    block = np.linspace(-half_fov / 2, half_fov / 2, n // 2)
    angles = np.concatenate([block - half_fov / 2, block + half_fov / 2])
    if order == 'ccw':
        return angles
    if order == 'cw':
        return angles[::-1]
    if order == 'halves-swapped':
        half = n // 2
        return np.concatenate([angles[half:], angles[:half]])
    raise ValueError(f'orden de haces desconocido: {order}')


def hokuyo_to_points(ranges, order='ccw'):
    '''Convertir un barrido en puntos del marco del robot.

    Devuelve (points, hit):
      points  array Nx2 con el extremo (x, y) de cada haz
      hit     array N de bool: True si el haz chocó con un obstáculo
    '''
    distances = np.asarray(ranges, dtype=float)
    angles = beam_angles(len(distances), order)

    valid = np.isfinite(distances) & (distances > LIDAR_MIN_RANGE)
    distances, angles = distances[valid], angles[valid]

    hit = distances < 0.98 * LIDAR_MAX_RANGE    # ~alcance máximo = sin impacto
    distances = np.minimum(distances, LIDAR_MAX_RANGE)
    points = np.column_stack((distances * np.cos(angles),
                              distances * np.sin(angles)))
    return points, hit


class LidarMapper:
    '''Integra los barridos del Hokuyo en el mapa de ocupación.

    Solo se integra un barrido cuando el robot se ha movido SCAN_MIN_MOVE o
    girado SCAN_MIN_TURN desde el anterior: con el robot parado, repetir el
    mismo barrido no aporta información y cuesta cálculo.

    Con un `matcher` (fase 3, a2/scan_matching.py), antes de integrar el
    barrido se alinea con el mapa y la pose se corrige con el EKF: así el
    barrido se integra con la pose corregida y no deforma el mapa.

    Solo los impactos a menos de `occ_max_range` marcan su celda como
    ocupada. Los más lejanos solo liberan su rayo, y con dos protecciones
    para no borrar las paredes ya marcadas de cerca (su +L_OCC ya no
    compensa la resta del rayo):
    - el rayo se corta `far_margin` antes del impacto;
    - no rebaja ninguna celda que ya esté ocupada. Hace falta además del
      margen: un rayo casi rasante va casi paralelo a la pared y atraviesa
      celdas de ella mucho antes del impacto (con 5° de incidencia y 3 cm
      de error de pose, hasta ~0.9 m antes). Cualquier error de rumbo desplaza el
    impacto en proporción a la distancia, y una pared vista de lejos con un
    rumbo algo equivocado quedaba escrita en el mapa para siempre; al pasar
    después cerca, se dibujaba otra vez en su sitio (paredes dobles). El
    scan matching sí usa todos los impactos: los lejanos son los que mejor
    fijan el giro.
    '''

    def __init__(self, grid, beam_order='ccw', matcher=None,
                 occ_max_range=OCC_MAX_RANGE, far_margin=FAR_HIT_FREE_MARGIN,
                 far_keep_occupied=FAR_HIT_KEEP_OCCUPIED,
                 hit_margin=HIT_FREE_MARGIN):
        self.grid = grid
        self.beam_order = beam_order
        self.matcher = matcher
        self.occ_max_range = occ_max_range
        self.far_margin = far_margin
        self.far_keep_occupied = far_keep_occupied
        self.hit_margin = hit_margin
        self.last_pose = None       # pose del último barrido integrado

    def needs_scan(self, pose):
        '''¿Se ha movido el robot lo suficiente desde el último barrido?'''
        if self.last_pose is None:
            return True
        x0, y0, theta0 = self.last_pose
        moved = math.hypot(pose[0] - x0, pose[1] - y0)
        turned = abs(wrap_angle(pose[2] - theta0))
        return moved > SCAN_MIN_MOVE or turned > SCAN_MIN_TURN

    def add_scan(self, ranges, odometry):
        '''Integrar un barrido (lista de distancias) tomado en la pose actual
        de `odometry`, corrigiéndola antes si hay matcher. Devuelve la pose
        con la que se ha integrado.'''
        pose = odometry.pose
        if not ranges:
            return pose
        points, hit = hokuyo_to_points(ranges, self.beam_order)
        if self.matcher is not None:
            measured = self.matcher.match(self.grid, pose, points[hit])
            if measured is not None:
                pose = odometry.correct(measured)
        far, free_points = self.free_extent(points, hit)
        self.grid.update(pose, points, hit & ~far,
                         weak=far if self.far_keep_occupied else None,
                         free_points=free_points)
        self.last_pose = pose
        return pose

    def free_extent(self, points, hit):
        '''(far, free_points): qué impactos son lejanos (no marcan ocupado) y
        hasta dónde libera cada rayo. Los haces sin impacto, hasta su
        extremo; los impactos, `hit_margin` antes (lejanos: `far_margin`).'''
        distance = np.hypot(points[:, 0], points[:, 1])
        far = hit & (distance >= self.occ_max_range)
        margin = np.where(far, self.far_margin, np.where(hit, self.hit_margin, 0.0))
        free_points = points * (np.maximum(distance - margin, 0)
                                / np.maximum(distance, 1e-9))[:, None]
        return far, free_points
