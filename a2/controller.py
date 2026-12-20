'''
controller.py

Controlador del robot para explorar la escena: avanza hasta una pared, la
sigue hasta darle una vuelta completa y busca otra. Usa los sónares y la
pose estimada por la odometría.

  Estado            Qué hace                     Pasa a
  ----------------  ---------------------------  ------------------------------
  AVANZAR           vaga: avanza a FORWARD_SPEED SEGUIR_PARED si hay un
                    cambiando de giro al azar      obstáculo delante (<
                    cada WANDER_PERIOD             WALL_FOUND_FRONT) o a un lado
                                                   (< WALL_FOUND_SIDE; no durante
                                                   WALL_EXIT_CLEAR s tras cambiar
                                                   de pared); la pared se sigue
                                                   por el lado más cercano
  SEGUIR_PARED      sigue la pared por ese lado  CAMBIAR_DE_PARED al cerrar una
                    (izquierda o derecha)          vuelta: alejarse WALL_LOOP_LEAVE
                                                   del punto de inicio y volver a
                                                   menos de WALL_LOOP_CLOSE, con un
                                                   giro acumulado de al menos
                                                   WALL_LOOP_MIN_TURN (o, como
                                                   último recurso, al acumular
                                                   WALL_LOOP_MAX_TURN). Signo del
                                                   giro: + ha rodeado una isla;
                                                   - el contorno exterior
  CAMBIAR_DE_PARED  gira en el sitio hacia el    AVANZAR al girar WALL_EXIT_TURN
                    lado contrario de la pared     con el frente libre (o al girar
                                                   WALL_EXIT_MAX_TURN)

La orden de cualquier estado pasa después por el suavizado (_smooth) y,
con --speed-scale, por el factor de velocidad (ver step()).

Fin de la exploración: explored_both() se cumple al cerrar (volviendo al
punto de inicio) una vuelta a una pared interior y otra al contorno
exterior, en cualquier orden; scripts/a2_mapping.py termina entonces.

Sónares del P3DX (get_sonar(), 1.0 = nada detectado) por su ángulo
respecto al frente del robot (positivo = izquierda):

    0: +90°  1: +50°  2: +30°  3: +10°  4: -10°  5: -30°  6: -50°  7: -90°
    8-15: parte trasera

Todas las órdenes son velocidades de las ruedas (w_r, w_l) en rad/s, en el
orden de P3DX.set_wheel_velocities().

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math
import random
from enum import Enum

from .odometry import wrap_angle
from .params import (FORWARD_SPEED, MAX_ANGULAR_ACCEL, MAX_LINEAR_ACCEL,
                     SPEED_SCALE, WALL_EXIT_CLEAR, WALL_EXIT_MAX_TURN, WALL_EXIT_SPEED,
                     WALL_EXIT_TURN,
                     WALL_FOUND_FRONT, WALL_FOUND_SIDE, WALL_LOOP_CLOSE,
                     WALL_LOOP_LEAVE, WALL_LOOP_MAX_TURN, WALL_LOOP_MIN_TURN,
                     WALL_LOOP_TURN,
                     WANDER_PERIOD, WANDER_TURN_MAX, WHEEL_BASE, WHEEL_RADIUS)

LEFT, RIGHT = 'IZQ', 'DER'   # lado de la pared que se sigue


class State(Enum):
    AVANZAR = 'AVANZAR'
    SEGUIR_PARED = 'SEGUIR_PARED'
    CAMBIAR_DE_PARED = 'CAMBIAR_DE_PARED'


class Controller:

    def __init__(self, seed=None, loop_closure=True, loop_turn=WALL_LOOP_TURN,
                 speed_scale=SPEED_SCALE):
        self.rng = random.Random(seed)
        self.speed_scale = speed_scale   # ver step()
        self.loop_closure = loop_closure   # False: la vuelta se completa
        self.loop_turn = loop_turn         # al girar loop_turn (rad)
        self.position = (0.0, 0.0)   # posición estimada (odometría)
        self.loop_start = None       # dónde empezó a seguir la pared
        self.left_start = False      # ¿se ha alejado ya de ese punto?
        self.state = State.AVANZAR
        self.side = None             # LEFT o RIGHT al encontrar la pared
        self.transitions = []        # (t, estado anterior, estado nuevo)
        self.wander_turn = 0.0       # rad/s del vagabundeo actual
        self.wander_until = 0.0      # cuándo elegir el siguiente
        self.last_t = 0.0            # } última orden enviada, para el
        self.last_vw = (0.0, 0.0)    # } suavizado (el robot arranca parado)
        self.last_heading = None     # rumbo del paso anterior (odometría)
        self.turned = 0.0            # giro acumulado en el estado actual
        self.ignore_sides_until = 0.0
        self.loops = {'interior': 0, 'exterior': 0}   # vueltas completas
        # De ellas, las cerradas al volver al punto de inicio (no al llegar
        # a WALL_LOOP_MAX_TURN); las usa explored_both().
        self.closed_loops = {'interior': 0, 'exterior': 0}

    @property
    def label(self):
        '''Estado legible, con el lado si sigue una pared.'''
        if self.state is State.SEGUIR_PARED:
            return f'{self.state.value}_{self.side}'
        return self.state.value

    def step(self, t, sonar, pose):
        '''Velocidades de las ruedas (w_r, w_l) para este paso.
        pose: (x, y, rumbo) estimados por la odometría, para medir cuánto
        gira y saber cuándo ha vuelto al punto de partida.

        Con speed_scale = k, el controlador ve pasar el tiempo k veces más
        deprisa y sus órdenes se multiplican por k: el mismo comportamiento
        a cámara rápida, con velocidades ×k y aceleraciones ×k².'''
        t = t * self.speed_scale
        self.position, heading = (pose[0], pose[1]), pose[2]
        if self.last_heading is not None:
            self.turned += wrap_angle(heading - self.last_heading)
        self.last_heading = heading

        if self.state is State.AVANZAR:
            wheels = self._avanzar(t, sonar)
        elif self.state is State.SEGUIR_PARED:
            wheels = self._seguir_pared(t, sonar)
        else:
            wheels = self._cambiar_de_pared(t, sonar)
        w_r, w_l = self._smooth(t, wheels)
        return w_r * self.speed_scale, w_l * self.speed_scale

    # --- Estados ------------------------------------------------------------
    def _avanzar(self, t, sonar):
        front = min(sonar[2:6])
        sides = min(sonar[0], sonar[1], sonar[6], sonar[7])
        if t < self.ignore_sides_until:
            sides = 1.0            # recién cambiado de pared: solo el frente
        if front < WALL_FOUND_FRONT or sides < WALL_FOUND_SIDE:
            self.side = _nearest_side(sonar)
            self._go_to(State.SEGUIR_PARED, t)
            return self._follow_wall(sonar)

        if t >= self.wander_until:
            self.wander_turn = self.rng.uniform(-WANDER_TURN_MAX, WANDER_TURN_MAX)
            self.wander_until = t + self.rng.uniform(*WANDER_PERIOD)
        return _drive(FORWARD_SPEED, self.wander_turn)

    def _seguir_pared(self, t, sonar):
        # Giro acumulado HACIA la pared: a la izquierda si la pared está a la
        # izquierda, a la derecha si está a la derecha.
        toward_wall = self.turned if self.side == LEFT else -self.turned
        closed = self._loop_closed(abs(toward_wall))
        if closed:
            kind = 'interior' if toward_wall > 0 else 'exterior'
            self.loops[kind] += 1
            if closed == 'cerrada':
                self.closed_loops[kind] += 1
            self._go_to(State.CAMBIAR_DE_PARED, t)
            return self._cambiar_de_pared(t, sonar)
        return self._follow_wall(sonar)

    def _loop_closed(self, turned):
        '''¿Ha dado una vuelta completa a la pared que sigue? 'cerrada' si ha
        vuelto al punto de inicio, 'forzada' si ha acumulado
        WALL_LOOP_MAX_TURN (con loop_closure=False, loop_turn) y None si no.'''
        if not self.loop_closure:
            return 'forzada' if turned >= self.loop_turn else None
        distance = math.dist(self.position, self.loop_start)
        if distance > WALL_LOOP_LEAVE:
            self.left_start = True
        if self.left_start and distance < WALL_LOOP_CLOSE and turned >= WALL_LOOP_MIN_TURN:
            return 'cerrada'
        return 'forzada' if turned >= WALL_LOOP_MAX_TURN else None

    def explored_both(self):
        '''¿Ha cerrado ya al menos una vuelta a una pared interior y otra al
        contorno exterior? Es el criterio de fin de la exploración.'''
        return all(n >= 1 for n in self.closed_loops.values())

    def _cambiar_de_pared(self, t, sonar):
        '''Girar en el sitio hacia el lado contrario de la pared y volver a
        AVANZAR, sin reaccionar a los lados durante WALL_EXIT_CLEAR s.
        Sigue girando mientras haya un obstáculo delante, hasta
        WALL_EXIT_MAX_TURN.'''
        front_clear = min(sonar[2:6]) >= WALL_FOUND_FRONT
        turned = abs(self.turned)
        if ((turned >= WALL_EXIT_TURN and front_clear)
                or turned >= WALL_EXIT_MAX_TURN):
            self.ignore_sides_until = t + WALL_EXIT_CLEAR
            self.wander_until = t          # elegir un vagabundeo nuevo
            self._go_to(State.AVANZAR, t)
            return self._avanzar(t, sonar)
        away = -1.0 if self.side == LEFT else 1.0    # +: a la izquierda
        return _drive(0.0, away * WALL_EXIT_SPEED)

    # --- Ayudantes ------------------------------------------------------------
    def _smooth(self, t, wheels):
        '''Acercar la orden (w_r, w_l) a la deseada sin que la velocidad
        lineal cambie más de MAX_LINEAR_ACCEL ni la de giro más de
        MAX_ANGULAR_ACCEL por segundo. Se limitan v y w, no cada rueda.'''
        dt = max(t - self.last_t, 0.0)
        v_goal, w_goal = _to_vw(*wheels)
        v_last, w_last = self.last_vw
        v = v_last + _clamp(v_goal - v_last, MAX_LINEAR_ACCEL * dt)
        w = w_last + _clamp(w_goal - w_last, MAX_ANGULAR_ACCEL * dt)
        self.last_t, self.last_vw = t, (v, w)
        return _drive(v, w)

    def _follow_wall(self, sonar):
        if self.side == LEFT:
            return wall_follow_left(sonar)
        return wall_follow_right(sonar)

    def _go_to(self, state, t):
        old = self.label
        self.state = state
        self.turned = 0.0            # el giro se mide desde el cambio
        self.loop_start = self.position   # y la vuelta, desde aquí
        self.left_start = False
        # t es el tiempo del controlador (ver step()); se guarda el real.
        self.transitions.append((round(t / self.speed_scale, 2), old, self.label))


def _nearest_side(sonar):
    '''Lado en el que el obstáculo está más cerca: sónares 0-3 (izquierda)
    frente a 4-7 (derecha). En caso de empate, la izquierda.'''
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


def wall_follow_right(sonar):
    '''Seguir la pared DERECHA (sónares 7 y 6): se refleja la lectura (el
    sónar i pasa a ser el 7 - i), se aplica wall_follow_left y se
    intercambian las ruedas.'''
    mirrored = [sonar[7 - i] for i in range(8)]
    w_r, w_l = wall_follow_left(mirrored)
    return w_l, w_r


def wall_follow_left(sonar):
    '''Seguir la pared IZQUIERDA (sónares 0 y 1) a unos 0.25 m.

    Devuelve (w_r, w_l) en rad/s. Con un obstáculo a menos de 0.25 m delante
    (sónares 2-5), gira a la derecha casi parado; si no, corrige en
    proporción al error de distancia a la pared. Sin pared a menos de 1 m,
    get_sonar() da 1.0, el error es 0.75 y el robot gira a la izquierda en
    un círculo de unos 0.22 m de radio.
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
