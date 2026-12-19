'''
controller.py

Controlador del robot: el de la práctica A1, ampliado con mejoras para
explorar (decisión D5 de docs/PLAN_A2.md). No planifica caminos: eso es
de la práctica A3. Usa los sónares y el rumbo estimado por la odometría.

  Estado            Qué hace                     Pasa a
  ----------------  ---------------------------  ------------------------------
  AVANZAR           vaga: avanza a FORWARD_SPEED SEGUIR_PARED si hay un
                    cambiando de giro al azar      obstáculo delante (<
                    cada WANDER_PERIOD             WALL_FOUND_FRONT) o a un lado
                                                   (< WALL_FOUND_SIDE; no durante
                                                   WALL_EXIT_CLEAR s tras cambiar
                                                   de pared); la pared se sigue
                                                   por el lado más cercano
  SEGUIR_PARED      controlador de la A1 por ese CAMBIAR_DE_PARED al cerrar una
                    lado (izquierda o derecha)     vuelta: alejarse WALL_LOOP_LEAVE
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

Mejoras sobre la A1 (ver D5):
  1. AVANZAR -> SEGUIR_PARED: sin pared a menos de 1 m a la izquierda, la
     A1 gira en círculos sin avanzar.
  2. Vagar en AVANZAR (wander de Brooks, 1986; esquema noise de Arkin,
     1989): en vez de ir recto, pequeños giros al azar; cada ejecución
     llega a una pared distinta.
  3. Seguir la pared por el lado más cercano: la A1 solo sigue la pared
     izquierda; con una pared a la derecha tendría que dar la vuelta.
  4. Suavizar los giros y la velocidad (pendiente de la memoria de la A1):
     la A1 salta de golpe de avanzar (1.0, 1.0) a girar casi parado
     (-0.8, +0.3). Los saltos hacen patinar las ruedas y la odometría
     deriva; se limitan las aceleraciones lineal y angular.
  5. Cambiar de pared en cada vuelta completa (idea del usuario, 19/12).
     Siguiendo una pared por la derecha, el robot gira hacia la derecha
     al rodear un obstáculo aislado (+360° hacia la pared por vuelta) y
     hacia la izquierda al recorrer el contorno de la habitación (-360°);
     por la izquierda, al revés. El giro acumulado desde que empezó a
     seguir la pared (odometría) dice a qué ha dado la vuelta. La vuelta se
     da por cerrada al volver al punto donde empezó a seguir la pared: el
     giro acumulado no sirve para eso, porque no crece de forma regular
     (cada punta de tabique suma 180° de golpe) y llegaba a ±360° antes de
     cerrar la vuelta, justo antes de volver al pasillo
     (maps/b3_vuelta396_seed2). Entonces el robot gira hacia el lado
     contrario de la pared y vuelve a AVANZAR hasta otra pared. Así alterna entre paredes
     interiores y el contorno exterior, siempre en bucle, y no se queda
     dando vueltas a la misma pared.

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
        self.loop_closure = loop_closure   # False: criterio anterior, solo
        self.loop_turn = loop_turn         # el giro (rad, WALL_LOOP_TURN)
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
        # De ellas, las cerradas volviendo al punto de inicio (no por el
        # último recurso de WALL_LOOP_MAX_TURN): deciden el fin de la
        # exploración (explored_both).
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
        deprisa y sus órdenes se multiplican por k: es el mismo
        comportamiento a cámara rápida (los mismos giros, las mismas
        distancias de vagabundeo y las mismas rampas del suavizado, medidas
        en distancia), con velocidades ×k y aceleraciones ×k². Así, lo que
        cambie en el mapa se debe a la velocidad (patinaje de las ruedas,
        sónares que reaccionan más tarde) y no a otro recorrido.'''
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
        vuelto al punto de inicio, 'forzada' por el último recurso (o con el
        criterio anterior, solo de giro) y None si no.'''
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
        contorno exterior? Es el criterio de fin de la exploración: para
        entonces ha recorrido las paredes de los dos tipos.'''
        return all(n >= 1 for n in self.closed_loops.values())

    def _cambiar_de_pared(self, t, sonar):
        '''Girar en el sitio hacia el lado contrario de la pared y volver a
        AVANZAR, sin reaccionar a los lados durante WALL_EXIT_CLEAR s.
        Se sigue girando mientras haya un obstáculo delante (hasta
        WALL_EXIT_MAX_TURN): si no, AVANZAR volvería a engancharse a la
        misma pared en el paso siguiente (maps/prueba3_alterna, t = 349 s).'''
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
        self.turned = 0.0            # el giro se mide desde el cambio
        self.loop_start = self.position   # y la vuelta, desde aquí
        self.left_start = False
        # t es el tiempo del controlador (ver step()); se guarda el real.
        self.transitions.append((round(t / self.speed_scale, 2), old, self.label))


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
