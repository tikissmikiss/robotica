'''
odometry.py

Odometría del Pioneer 3-DX a partir de los encoders de las ruedas
(diapositivas 3.3, 28-32). No usa ninguna función del simulador que
devuelva la pose del robot: solo el ángulo girado por cada rueda.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

# Geometría leída de las escenas del repositorio (ver docs/PLAN_A2.md, sec. 3).
WHEEL_RADIUS = 0.0975   # m
WHEEL_BASE = 0.331      # m, separación entre ruedas
AXLE_OFFSET = 0.0445    # m, el eje está por delante del origen del robot


def wrap_angle(angle):
    '''Normalizar un ángulo a [-pi, pi).'''
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class Odometry:
    '''Estimación de la pose del origen del robot (donde está el lidar).

    El marco del mapa es la pose inicial del robot: (0, 0, 0).
    Internamente se integra el movimiento del punto medio del eje y se
    devuelve la pose del origen del robot, situado AXLE_OFFSET por detrás.
    '''

    def __init__(self, radius=WHEEL_RADIUS, base=WHEEL_BASE,
                 axle_offset=AXLE_OFFSET):
        self.r = radius
        self.b = base
        self.axle_offset = axle_offset
        # Pose del punto medio del eje en el marco del mapa.
        self.xa = axle_offset
        self.ya = 0.0
        self.th = 0.0
        self.prev = None
        self.distance = 0.0         # recorrido acumulado (m)
        self.rotation = 0.0         # giro acumulado en valor absoluto (rad)
        self.last_ds = 0.0
        self.last_dth = 0.0

    def update(self, q_left, q_right):
        '''Integrar una nueva lectura de encoders (ángulos de las ruedas, rad).

        Las articulaciones son cíclicas: la diferencia se normaliza, lo que
        es válido mientras cada rueda gire menos de pi rad entre lecturas.
        '''
        if self.prev is None:
            self.prev = (q_left, q_right)
            return self.pose
        dl = self.r * wrap_angle(q_left - self.prev[0])
        dr = self.r * wrap_angle(q_right - self.prev[1])
        self.prev = (q_left, q_right)
        ds = (dr + dl) / 2.0
        dth = (dr - dl) / self.b
        mid = self.th + dth / 2.0
        self.xa += ds * math.cos(mid)
        self.ya += ds * math.sin(mid)
        self.th = wrap_angle(self.th + dth)
        self.distance += abs(ds)
        self.rotation += abs(dth)
        self.last_ds, self.last_dth = ds, dth
        return self.pose

    @property
    def pose(self):
        '''(x, y, theta) del origen del robot en el marco del mapa.'''
        x = self.xa - self.axle_offset * math.cos(self.th)
        y = self.ya - self.axle_offset * math.sin(self.th)
        return x, y, self.th

    def set_pose(self, x, y, th):
        '''Sustituir la pose (p. ej. tras una corrección por scan matching).'''
        self.th = wrap_angle(th)
        self.xa = x + self.axle_offset * math.cos(self.th)
        self.ya = y + self.axle_offset * math.sin(self.th)
