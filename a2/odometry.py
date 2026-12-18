'''
odometry.py

Estimación de la pose del robot solo con los encoders de las ruedas
(modelo del robot diferencial, diapositivas 3.3-28/32). No usa ninguna
función del simulador que devuelva la pose del robot.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

from .params import AXLE_OFFSET, WHEEL_BASE, WHEEL_RADIUS


def wrap_angle(angle):
    '''Normalizar un ángulo a [-pi, pi).'''
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class Odometry:
    '''Pose (x, y, theta) del robot en el marco del mapa.

    El marco del mapa es la pose inicial del robot: (0, 0, 0).
    Se integra el movimiento del punto medio del eje de las ruedas y se
    devuelve la pose del origen del robot, que está AXLE_OFFSET por detrás.
    '''

    def __init__(self):
        # Pose del punto medio del eje de las ruedas.
        self.axle_x = AXLE_OFFSET
        self.axle_y = 0.0
        self.theta = 0.0
        self.previous = None        # última lectura (rueda izq., rueda der.)
        self.distance = 0.0         # recorrido acumulado (m)
        self.rotation = 0.0         # giro acumulado en valor absoluto (rad)

    def update(self, left_angle, right_angle):
        '''Integrar una lectura de los encoders (ángulo girado por cada
        rueda, en rad) y devolver la nueva pose.'''
        if self.previous is None:
            self.previous = (left_angle, right_angle)
            return self.pose

        # Las articulaciones son cíclicas: se normaliza la diferencia, lo que
        # es válido mientras cada rueda gire menos de media vuelta por paso.
        d_left = WHEEL_RADIUS * wrap_angle(left_angle - self.previous[0])
        d_right = WHEEL_RADIUS * wrap_angle(right_angle - self.previous[1])
        self.previous = (left_angle, right_angle)

        ds = (d_right + d_left) / 2.0              # avance del eje
        dtheta = (d_right - d_left) / WHEEL_BASE   # giro
        heading = self.theta + dtheta / 2.0        # rumbo medio del paso
        self.axle_x += ds * math.cos(heading)
        self.axle_y += ds * math.sin(heading)
        self.theta = wrap_angle(self.theta + dtheta)

        self.distance += abs(ds)
        self.rotation += abs(dtheta)
        return self.pose

    @property
    def pose(self):
        '''(x, y, theta) del origen del robot, donde está el lidar.'''
        return (self.axle_x - AXLE_OFFSET * math.cos(self.theta),
                self.axle_y - AXLE_OFFSET * math.sin(self.theta),
                self.theta)

    def set_pose(self, x, y, theta):
        '''Sustituir la pose (para una corrección de deriva, fase 3).'''
        self.theta = wrap_angle(theta)
        self.axle_x = x + AXLE_OFFSET * math.cos(self.theta)
        self.axle_y = y + AXLE_OFFSET * math.sin(self.theta)
