'''
controller.py

Controlador del robot: el de la práctica A1, ampliado con mejoras para
explorar (decisión D5 de docs/PLAN_A2.md). No planifica caminos: eso es
de la práctica A3. Solo usa los sónares.

  Estado        Qué hace                        Pasa a
  ------------  ------------------------------  ----------------------------------
  AVANZAR       vaga: avanza a FORWARD_SPEED    SEGUIR_PARED si hay un obstáculo
                cambiando de giro al azar         delante (< WALL_FOUND_FRONT) o a
                cada WANDER_PERIOD                un lado (< WALL_FOUND_SIDE); la
                                                  pared se sigue por el lado en que
                                                  está más cerca
  SEGUIR_PARED  controlador de la A1 por ese    (se queda)
                lado (izquierda o derecha)

La orden de cualquier estado pasa después por el suavizado (_smooth).

Mejoras sobre la A1 (ver D5):
  1. AVANZAR -> SEGUIR_PARED: sin pared a menos de 1 m a la izquierda, la
     A1 gira en círculos sin avanzar.
  2. Vagar en AVANZAR (esquema wander/noise, diap. 2.1-13/18): en vez de ir
     recto, pequeños giros al azar; cada ejecución llega a una pared
     distinta.
  3. Seguir la pared por el lado más cercano: la A1 solo sigue la pared
     izquierda; con una pared a la derecha tendría que dar la vuelta.
  4. Suavizar los giros y la velocidad (pendiente de la memoria de la A1):
     la A1 salta de golpe de avanzar (1.0, 1.0) a girar casi parado
     (-0.8, +0.3). Los saltos hacen patinar las ruedas y la odometría
     deriva; se limitan las aceleraciones lineal y angular.

Al dejar de ver la pared NO se vuelve a AVANZAR. Al llegar de frente a una
pared, la A1 gira y la deja en el lado contrario al que sigue, donde no
la ven los sónares que mira; el robot se iría antes de seguirla (ver D5).

Sónares del P3DX (get_sonar(), 1.0 = nada detectado) por su ángulo
respecto al frente del robot (positivo = izquierda):

    0: +90°  1: +50°  2: +30°  3: +10°  4: -10°  5: -30°  6: -50°  7: -90°
    8-15: parte trasera

Todas las órdenes son velocidades de las ruedas (w_r, w_l) en rad/s, en el
orden de P3DX.set_wheel_velocities().

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import random
from enum import Enum

from .params import (FORWARD_SPEED, MAX_ANGULAR_ACCEL, MAX_LINEAR_ACCEL,
                     WALL_FOUND_FRONT, WALL_FOUND_SIDE, WANDER_PERIOD,
                     WANDER_TURN_MAX, WHEEL_BASE, WHEEL_RADIUS)

LEFT, RIGHT = 'IZQ', 'DER'   # lado de la pared que se sigue


class State(Enum):
    AVANZAR = 'AVANZAR'
    SEGUIR_PARED = 'SEGUIR_PARED'


class Controller:

    def __init__(self, seed=None):
        self.rng = random.Random(seed)
        self.state = State.AVANZAR
        self.side = None             # LEFT o RIGHT al encontrar la pared
        self.transitions = []        # (t, estado anterior, estado nuevo)
        self.wander_turn = 0.0       # rad/s del vagabundeo actual
        self.wander_until = 0.0      # cuándo elegir el siguiente
        self.last_t = 0.0            # } última orden enviada, para el
        self.last_vw = (0.0, 0.0)    # } suavizado (el robot arranca parado)

    @property
    def label(self):
        '''Estado legible, con el lado si sigue una pared.'''
        if self.state is State.SEGUIR_PARED:
            return f'{self.state.value}_{self.side}'
        return self.state.value

    def step(self, t, sonar):
        '''Velocidades de las ruedas (w_r, w_l) para este paso.'''
        if self.state is State.AVANZAR:
            wheels = self._avanzar(t, sonar)
        else:
            wheels = self._follow_wall(sonar)
        return self._smooth(t, wheels)

    # --- Estados ------------------------------------------------------------
    def _avanzar(self, t, sonar):
        front = min(sonar[2:6])
        sides = min(sonar[0], sonar[1], sonar[6], sonar[7])
        if front < WALL_FOUND_FRONT or sides < WALL_FOUND_SIDE:
            self.side = _nearest_side(sonar)
            self._go_to(State.SEGUIR_PARED, t)
            return self._follow_wall(sonar)

        if t >= self.wander_until:
            self.wander_turn = self.rng.uniform(-WANDER_TURN_MAX, WANDER_TURN_MAX)
            self.wander_until = t + self.rng.uniform(*WANDER_PERIOD)
        return _drive(FORWARD_SPEED, self.wander_turn)

    # --- Ayudantes ------------------------------------------------------------
    def _smooth(self, t, wheels):
        '''Acercar la orden (w_r, w_l) a la deseada sin que la velocidad
        lineal cambie más de MAX_LINEAR_ACCEL ni la de giro más de
        MAX_ANGULAR_ACCEL por segundo. Se limitan v y w, y no cada rueda,
        para que un giro brusco se suavice sin alterar su sentido.'''
        dt = max(t - self.last_t, 0.0)
        v_goal, w_goal = _to_vw(*wheels)
        v_last, w_last = self.last_vw
        v = v_last + _clamp(v_goal - v_last, MAX_LINEAR_ACCEL * dt)
        w = w_last + _clamp(w_goal - w_last, MAX_ANGULAR_ACCEL * dt)
        self.last_t, self.last_vw = t, (v, w)
        return _drive(v, w)

    def _follow_wall(self, sonar):
        if self.side == LEFT:
            return a1_wall_follow_left(sonar)
        return a1_wall_follow_right(sonar)

    def _go_to(self, state, t):
        old = self.label
        self.state = state
        self.transitions.append((round(t, 2), old, self.label))


def _nearest_side(sonar):
    '''Lado en el que el obstáculo está más cerca: sónares 0-3 (izquierda)
    frente a 4-7 (derecha). En caso de empate, la izquierda, como la A1.'''
    return LEFT if min(sonar[0:4]) <= min(sonar[4:8]) else RIGHT


def _drive(v, w):
    '''Velocidades de las ruedas (w_r, w_l) para avanzar a v m/s girando a
    w rad/s (w > 0: a la izquierda).'''
    half = w * WHEEL_BASE / 2.0
    return (v + half) / WHEEL_RADIUS, (v - half) / WHEEL_RADIUS


def _to_vw(w_r, w_l):
    '''Lo contrario de _drive: (v m/s, w rad/s) de unas velocidades de rueda.'''
    v = WHEEL_RADIUS * (w_r + w_l) / 2.0
    w = WHEEL_RADIUS * (w_r - w_l) / WHEEL_BASE
    return v, w


def _clamp(x, limit):
    return max(-limit, min(limit, x))


def a1_wall_follow_right(sonar):
    '''La A1 reflejada: sigue la pared DERECHA (sónares 7 y 6).

    Se refleja la lectura (el sónar i pasa a ser el 7 - i: izquierda <->
    derecha), se aplica la A1 sin cambios y se intercambian las ruedas.
    '''
    mirrored = [sonar[7 - i] for i in range(8)]
    w_r, w_l = a1_wall_follow_left(mirrored)
    return w_l, w_r


def a1_wall_follow_left(sonar):
    '''Controlador de la práctica A1, sin cambios: sigue la pared IZQUIERDA
    (sónares 0 y 1) a unos 0.25 m.

    Nota: get_sonar() devuelve 1.0 cuando no detecta nada, así que la
    condición "> 1.0" no se cumple nunca. Sin pared actúa la corrección
    proporcional (error = 0.75), que también gira a la izquierda buscando
    la pared, en un círculo de unos 0.22 m de radio.
    '''
    front = min(sonar[2:6])
    front_left = sonar[1]
    left = sonar[0]

    if front < 0.25:
        return -0.8, +0.3                  # pared delante: girar a la derecha
    if min(front_left, left) > 1.0:
        return 0.5, 0.1                    # sin pared: curva a la izquierda
    error = min(front_left, left) - 0.25
    return 1.0 + error, 1.0 - error        # (w_r, w_l)
