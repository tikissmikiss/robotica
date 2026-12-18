'''
lidar.py

Conversión de los datos del lidar Hokuyo de la escena
`scenes/pioneer-lidar-hokuyo.ttt` a puntos 2D en el marco del robot.

`robot.get_lidar()` devuelve 684 distancias (rangeData=true en el script de
la escena): dos sensores de visión de 342 haces cada uno, centrados en -60 y
+60 grados (FOV total ~240), con alcance de 5 m. Los haces sin impacto valen
~5 m y aportan espacio libre.

Solo se usa el Hokuyo: el SICK de la otra escena descarta los haces sin
retorno y se pierde el espacio libre (ver docs/PLAN_A2.md, decisión D0).
El orden exacto de los haces debe verificarse con
scripts/a2_calibrate_lidar.py.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

import numpy as np

HOKUYO_FOV = math.radians(240.0)
HOKUYO_MAX_RANGE = 5.0
MIN_RANGE = 0.05


def hokuyo_angles(n, fov=HOKUYO_FOV, order='ccw'):
    '''Ángulo (rad, marco del robot) de cada haz.

    order:
      'ccw'            de -fov/2 a +fov/2 (derecha -> izquierda).
      'cw'             de +fov/2 a -fov/2.
      'halves-swapped' cada mitad en ccw, pero el primer bloque es el izquierdo.
    '''
    k = np.arange(n)
    angles = -fov / 2.0 + (k + 0.5) * fov / n
    if order == 'cw':
        angles = angles[::-1]
    elif order == 'halves-swapped':
        h = n // 2
        angles = np.concatenate([angles[h:], angles[:h]])
    elif order != 'ccw':
        raise ValueError(f'orden de haces desconocido: {order}')
    return angles


def hokuyo_to_points(ranges, fov=HOKUYO_FOV, max_range=HOKUYO_MAX_RANGE,
                     order='ccw'):
    '''Devolver (puntos Nx2 en el marco del robot, impacto bool N).

    Los haces sin impacto se recortan al alcance máximo y se marcan como
    no impacto: solo aportan espacio libre.
    '''
    r = np.asarray(ranges, dtype=float)
    if r.size == 0:
        return np.zeros((0, 2)), np.zeros(0, dtype=bool)
    angles = hokuyo_angles(r.size, fov, order)
    valid = np.isfinite(r) & (r > MIN_RANGE)
    r, angles = r[valid], angles[valid]
    hit = r < max_range * 0.98
    r = np.minimum(r, max_range)
    pts = np.column_stack((r * np.cos(angles), r * np.sin(angles)))
    return pts, hit
