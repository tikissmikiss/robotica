'''
odometry.py

Estimación de la pose del robot solo con los encoders de las ruedas
(modelo cinemático del robot diferencial; Siegwart et al., 2011, cap. 5).
No usa ninguna función del simulador que devuelva la pose del robot.

Para la fase 3 (corrección de la deriva, docs/PLAN_A2.md D7), la odometría
es la predicción de un filtro de Kalman extendido (EKF; Thrun et al.,
cap. 3): en cada lectura de los encoders se propaga también la covarianza
de la pose, y correct() la corrige con la pose medida por el scan matching
contra el mapa (a2/scan_matching.py). Sin corrección, la pose es la de la
odometría pura.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

import numpy as np

from .params import (AXLE_OFFSET, EKF_MEASUREMENT_STD, EKF_WHEEL_NOISE,
                     WHEEL_BASE, WHEEL_RADIUS)


def wrap_angle(angle):
    '''Normalizar un ángulo a [-pi, pi).'''
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class Odometry:
    '''Pose (x, y, theta) del robot en el marco del mapa, con su covarianza.

    El marco del mapa es la pose inicial del robot: (0, 0, 0).
    Se integra el movimiento del punto medio del eje de las ruedas (el punto
    del modelo cinemático) y se devuelve la pose del origen del robot, que
    está AXLE_OFFSET por detrás y es donde va el lidar.
    '''

    def __init__(self):
        # Pose del punto medio del eje de las ruedas.
        self.axle_x = AXLE_OFFSET
        self.axle_y = 0.0
        self.theta = 0.0
        self.covariance = np.zeros((3, 3))   # la pose inicial se conoce
        self.previous = None        # última lectura (rueda izq., rueda der.)
        self.distance = 0.0         # recorrido acumulado (m)
        self.rotation = 0.0         # giro acumulado en valor absoluto (rad)
        self.corrections = 0        # veces que correct() ha cambiado la pose

    def update(self, left_angle, right_angle):
        '''Integrar una lectura de los encoders (ángulo girado por cada
        rueda, en rad) y devolver la nueva pose. Es la predicción del EKF.'''
        if self.previous is None:
            self.previous = (left_angle, right_angle)
            return self.pose

        # Las articulaciones son cíclicas: se normaliza la diferencia, lo que
        # es válido mientras cada rueda gire menos de media vuelta por paso.
        turn_left = wrap_angle(left_angle - self.previous[0])
        turn_right = wrap_angle(right_angle - self.previous[1])
        self.previous = (left_angle, right_angle)

        d_left, d_right = WHEEL_RADIUS * turn_left, WHEEL_RADIUS * turn_right
        ds = (d_right + d_left) / 2.0              # avance del eje
        dtheta = (d_right - d_left) / WHEEL_BASE   # giro
        heading = self.theta + dtheta / 2.0        # rumbo medio del paso
        self._propagate_covariance(ds, heading, turn_right, turn_left)

        self.axle_x += ds * math.cos(heading)
        self.axle_y += ds * math.sin(heading)
        self.theta = wrap_angle(self.theta + dtheta)
        self.distance += abs(ds)
        self.rotation += abs(dtheta)
        return self.pose

    def _propagate_covariance(self, ds, heading, turn_right, turn_left):
        '''Predicción del EKF: Σ ← F Σ Fᵀ + V Q Vᵀ.

        F = ∂f/∂(x, y, θ) y V = ∂f/∂(Δφ_r, Δφ_l), con f el modelo de arriba.
        El ruido de cada encoder crece con lo que gira la rueda:
        Q = diag(k|Δφ_r|, k|Δφ_l|), k = EKF_WHEEL_NOISE.
        '''
        c, s = math.cos(heading), math.sin(heading)
        F = np.array([[1.0, 0.0, -ds * s],
                      [0.0, 1.0, ds * c],
                      [0.0, 0.0, 1.0]])
        half_r = WHEEL_RADIUS / 2.0
        turn_term = ds * WHEEL_RADIUS / (2.0 * WHEEL_BASE)   # efecto de dθ/2
        V = np.array([[half_r * c - turn_term * s, half_r * c + turn_term * s],
                      [half_r * s + turn_term * c, half_r * s - turn_term * c],
                      [WHEEL_RADIUS / WHEEL_BASE, -WHEEL_RADIUS / WHEEL_BASE]])
        Q = np.diag([EKF_WHEEL_NOISE * abs(turn_right),
                     EKF_WHEEL_NOISE * abs(turn_left)])
        self.covariance = F @ self.covariance @ F.T + V @ Q @ V.T

    def correct(self, measured):
        '''Corrección del EKF con la pose medida (x, y, θ) del origen del
        robot (scan matching). Como la medida es la propia pose, H = I:
            K = Σ (Σ + R)⁻¹,   μ ← μ + K (z − μ),   Σ ← (I − K) Σ.
        Devuelve la pose corregida.'''
        x, y, theta = measured
        z = np.array([x + AXLE_OFFSET * math.cos(theta),     # al punto medio
                      y + AXLE_OFFSET * math.sin(theta),     # del eje
                      theta])
        mean = np.array([self.axle_x, self.axle_y, self.theta])
        innovation = z - mean
        innovation[2] = wrap_angle(innovation[2])
        R = np.diag(np.square(EKF_MEASUREMENT_STD))
        gain = self.covariance @ np.linalg.inv(self.covariance + R)
        mean = mean + gain @ innovation
        self.covariance = (np.eye(3) - gain) @ self.covariance
        self.axle_x, self.axle_y = float(mean[0]), float(mean[1])
        self.theta = wrap_angle(float(mean[2]))
        self.corrections += 1
        return self.pose

    @property
    def pose(self):
        '''(x, y, theta) del origen del robot, donde está el lidar.'''
        return (self.axle_x - AXLE_OFFSET * math.cos(self.theta),
                self.axle_y - AXLE_OFFSET * math.sin(self.theta),
                self.theta)

    def set_pose(self, x, y, theta):
        '''Sustituir la pose del origen del robot.'''
        self.theta = wrap_angle(theta)
        self.axle_x = x + AXLE_OFFSET * math.cos(self.theta)
        self.axle_y = y + AXLE_OFFSET * math.sin(self.theta)
