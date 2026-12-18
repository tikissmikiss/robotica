'''
controller.py

Controlador híbrido (diap. 2.1-8/13/30) con máquina de estados:

  Modo 'explore' (fronteras + A*):
    GIRO_INICIAL -> PLANIFICAR -> IR_A_FRONTERA -> ... -> FIN
    con SEGUIR_PARED (A1) como capa reactiva y RECUPERAR ante atascos.
  Modo 'wall' (A1 mejorada, sin planificación):
    AVANZAR <-> SEGUIR_PARED, SALIR_DE_PARED si no se descubre nada nuevo,
    RECUPERAR ante atascos. Termina por tiempo.

La capa de seguridad (sónares) tiene prioridad sobre la deliberativa
(arbitraje tipo subsunción, Brooks 1986).

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math
import random
from collections import deque

from .odometry import WHEEL_BASE, WHEEL_RADIUS, wrap_angle

# --- Parámetros (documentar en la memoria) ---------------------------------
FRONT_STOP = 0.25        # m, umbral frontal de la A1
V_MAX = 0.25             # m/s, velocidad lineal al seguir caminos
W_MAX = 0.9              # rad/s
K_HEADING = 1.8          # ganancia del control de rumbo
LOOKAHEAD = 0.35         # m, punto objetivo sobre el camino
GOAL_TOL = 0.25          # m
ROTATE_IN_PLACE = 0.9    # rad, error a partir del cual se gira sin avanzar
REPLAN_PERIOD = 2.0      # s
WALL_OVERRIDE_TIME = 3.0     # s de seguimiento de pared tras un bloqueo
UNREACHABLE_WALL_TIME = 15.0 # s de seguimiento de pared si no hay camino
MAX_UNREACHABLE = 4          # intentos fallidos seguidos antes de terminar
STUCK_WINDOW = 5.0       # s
STUCK_DIST = 0.05        # m
STUCK_ROT = 0.3          # rad
NOINFO_TIME = 30.0       # s sin descubrir área nueva (modo wall)
NOINFO_AREA = 0.25       # m^2
NO_WALL_TIME = 4.0       # s sin pared a la izquierda -> AVANZAR (modo wall)
FORWARD_WHEEL = 1.5      # rad/s en AVANZAR


def a1_avoid(readings):
    '''Controlador entregado en la práctica A1: seguimiento de la pared
    izquierda con los sónares 0 y 1. Devuelve (w_r, w_l).'''
    front = min(readings[2:6])
    front_left = readings[1]
    left = readings[0]
    if front < FRONT_STOP:
        return -0.8, +0.3
    if min(front_left, left) > 1.0:
        return 0.5, 0.1
    error = min(front_left, left) - 0.25
    return 1.0 + error, 1.0 - error


def wheels(v, w):
    '''(v, w) del robot -> (w_r, w_l) de las ruedas (rad/s).'''
    return ((v + w * WHEEL_BASE / 2.0) / WHEEL_RADIUS,
            (v - w * WHEEL_BASE / 2.0) / WHEEL_RADIUS)


class Controller:

    def __init__(self, explorer=None, mode='explore', seed=None):
        if mode not in ('explore', 'wall'):
            raise ValueError(mode)
        if mode == 'explore' and explorer is None:
            raise ValueError('el modo explore necesita un Explorer')
        self.mode = mode
        self.explorer = explorer
        self.rng = random.Random(seed)
        self.state = 'GIRO_INICIAL' if mode == 'explore' else 'AVANZAR'
        self.state_t = None
        self.plan = None
        self.path_index = 0
        self.plan_t = -1e9
        self.goal_t = 0.0
        self.wall_until = 0.0
        self.spin = 0.0
        self.prev_th = None
        self.history = deque()
        self.recover = None
        self.no_wall_since = None
        self.info_mark = (0.0, 0.0)          # (t, área conocida)
        self.exit_target = None
        self.stats = {'goals': 0, 'reached': 0, 'blacklisted': 0,
                      'recoveries': 0, 'wall_exits': 0, 'replans': 0,
                      'safety_overrides': 0, 'transitions': []}
        self.finished = False
        self.end_reason = None
        self.unreachable_count = 0

    # --- utilidades -----------------------------------------------------------
    def _set(self, state, t):
        if state != self.state:
            self.stats['transitions'].append((round(t, 2), self.state, state))
        self.state = state
        self.state_t = t

    def _stuck(self, t, pose):
        self.history.append((t, pose[0], pose[1], pose[2]))
        while self.history and t - self.history[0][0] > STUCK_WINDOW:
            self.history.popleft()
        if t - self.history[0][0] < STUCK_WINDOW * 0.9:
            return False
        t0, x0, y0, th0 = self.history[0]
        moved = math.hypot(pose[0] - x0, pose[1] - y0)
        turned = abs(wrap_angle(pose[2] - th0))
        return moved < STUCK_DIST and turned < STUCK_ROT

    def _start_recovery(self, t, sonar):
        rear_clear = min(sonar[8:16]) > 0.3
        self.recover = {
            'back_until': t + (1.5 if rear_clear else 0.0),
            'turn_until': t + (1.5 if rear_clear else 0.0)
                          + self.rng.uniform(1.0, 2.5),
            'dir': self.rng.choice((-1, 1)),
        }
        self.history.clear()
        self.stats['recoveries'] += 1
        self._set('RECUPERAR', t)

    # --- paso de control --------------------------------------------------------
    def step(self, t, pose, sonar, known_area=0.0):
        if self.state_t is None:
            self.state_t = t
            self.info_mark = (t, known_area)
        if self.state == 'FIN':
            return 0.0, 0.0

        if self.state not in ('RECUPERAR', 'GIRO_INICIAL', 'SALIR_DE_PARED') \
                and self._stuck(t, pose):
            self._start_recovery(t, sonar)

        if self.state == 'RECUPERAR':
            return self._recovery(t)
        if self.mode == 'explore':
            return self._explore(t, pose, sonar)
        return self._wall_mode(t, pose, sonar, known_area)

    def _recovery(self, t):
        r = self.recover
        if t < r['back_until']:
            return -1.5, -1.5
        if t < r['turn_until']:
            return r['dir'] * 1.2, -r['dir'] * 1.2
        self.history.clear()
        self._set('PLANIFICAR' if self.mode == 'explore' else 'AVANZAR', t)
        return 0.0, 0.0

    # --- modo exploración por fronteras -----------------------------------------
    def _explore(self, t, pose, sonar):
        front = min(sonar[2:6])

        if self.state == 'GIRO_INICIAL':
            if self.prev_th is not None:
                self.spin += abs(wrap_angle(pose[2] - self.prev_th))
            self.prev_th = pose[2]
            if self.spin < 2.0 * math.pi:
                return wheels(0.0, 0.6)
            self._set('PLANIFICAR', t)

        if self.state == 'SEGUIR_PARED':
            if t < self.wall_until:
                return a1_avoid(sonar)
            self._set('PLANIFICAR', t)

        if self.state == 'PLANIFICAR':
            return self._replan(t, pose, sonar, new_goal=True)

        if self.state == 'IR_A_FRONTERA':
            # Capa de seguridad: obstáculo cercano que no está en el mapa
            # (p. ej. por debajo del plano del lidar).
            if front < FRONT_STOP:
                self.stats['safety_overrides'] += 1
                self.wall_until = t + WALL_OVERRIDE_TIME
                self._set('SEGUIR_PARED', t)
                return a1_avoid(sonar)
            goal = self.plan.goal
            dist_goal = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
            if dist_goal < GOAL_TOL:
                self.stats['reached'] += 1
                self._set('PLANIFICAR', t)
                return 0.0, 0.0
            timeout = 15.0 + 3.0 * self.plan.cost / V_MAX
            if t - self.goal_t > timeout:
                self.explorer.add_blacklist(goal)
                self.stats['blacklisted'] += 1
                self._set('PLANIFICAR', t)
                return 0.0, 0.0
            if t - self.plan_t > REPLAN_PERIOD:
                if (not self.explorer.is_frontier(goal)
                        or self.explorer.path_blocked(self.plan.path,
                                                      self.path_index)):
                    return self._replan(t, pose, sonar, new_goal=True)
                return self._replan(t, pose, sonar, new_goal=False)
            return self._follow(pose, front)

        return 0.0, 0.0

    def _replan(self, t, pose, sonar, new_goal):
        current = None if new_goal or self.plan is None else self.plan.goal
        plan = self.explorer.plan(pose, current_goal=current)
        self.plan_t = t
        self.stats['replans'] += 1
        if plan is None:
            self.plan = None
            if self.explorer.status == 'no_frontiers':
                return self._finish(t, 'no quedan fronteras')
            # Hay fronteras pero ninguna alcanzable: explorar con la A1 un
            # tiempo (puede descubrir un acceso) y, si persiste, terminar.
            self.unreachable_count += 1
            if self.unreachable_count > MAX_UNREACHABLE:
                return self._finish(t, 'solo quedan fronteras inalcanzables')
            self.wall_until = t + UNREACHABLE_WALL_TIME
            self._set('SEGUIR_PARED', t)
            return a1_avoid(sonar)
        self.unreachable_count = 0
        if self.plan is None or math.hypot(
                plan.goal[0] - self.plan.goal[0],
                plan.goal[1] - self.plan.goal[1]) > 0.3:
            self.goal_t = t
            self.stats['goals'] += 1
        self.plan = plan
        self.path_index = 0
        self._set('IR_A_FRONTERA', t)
        return self._follow(pose, min(sonar[2:6]))

    def _finish(self, t, reason):
        self._set('FIN', t)
        self.finished = True
        self.end_reason = reason
        return 0.0, 0.0

    def _follow(self, pose, front):
        path = self.plan.path
        x, y, th = pose
        # Avanzar el índice hasta el punto más cercano y luego el lookahead.
        best_i, best_d = self.path_index, float('inf')
        for i in range(self.path_index, min(len(path), self.path_index + 40)):
            d = math.hypot(path[i][0] - x, path[i][1] - y)
            if d < best_d:
                best_i, best_d = i, d
        self.path_index = best_i
        target = path[-1]
        for i in range(best_i, len(path)):
            if math.hypot(path[i][0] - x, path[i][1] - y) >= LOOKAHEAD:
                target = path[i]
                break
        err = wrap_angle(math.atan2(target[1] - y, target[0] - x) - th)
        if abs(err) > ROTATE_IN_PLACE:
            return wheels(0.0, math.copysign(W_MAX * 0.7, err))
        w = max(-W_MAX, min(W_MAX, K_HEADING * err))
        v = V_MAX * math.cos(err)
        if front < 2 * FRONT_STOP:
            v *= max(0.3, (front - FRONT_STOP) / FRONT_STOP)
        return wheels(v, w)

    # --- modo A1 mejorada ------------------------------------------------------
    def _wall_mode(self, t, pose, sonar, known_area):
        front = min(sonar[2:6])
        left = min(sonar[0:2])

        # Sin información nueva durante NOINFO_TIME: abandonar la pared
        # (evita dar vueltas a una isla o a la misma habitación).
        if known_area - self.info_mark[1] > NOINFO_AREA:
            self.info_mark = (t, known_area)
        elif (t - self.info_mark[0] > NOINFO_TIME
              and self.state == 'SEGUIR_PARED'):
            self.exit_target = wrap_angle(
                pose[2] - self.rng.uniform(math.pi / 2, math.pi))
            self.info_mark = (t, known_area)
            self.stats['wall_exits'] += 1
            self._set('SALIR_DE_PARED', t)

        if self.state == 'SALIR_DE_PARED':
            err = wrap_angle(self.exit_target - pose[2])
            if abs(err) > 0.1 and t - self.state_t < 8.0:
                return wheels(0.0, math.copysign(0.6, err))
            self._set('AVANZAR', t)

        if self.state == 'AVANZAR':
            if front < 2 * FRONT_STOP or left < FRONT_STOP:
                self.no_wall_since = None
                self._set('SEGUIR_PARED', t)
            else:
                return FORWARD_WHEEL, FORWARD_WHEEL

        # SEGUIR_PARED
        if left > 1.0 and front > 1.0:
            if self.no_wall_since is None:
                self.no_wall_since = t
            elif t - self.no_wall_since > NO_WALL_TIME:
                self._set('AVANZAR', t)
                return FORWARD_WHEEL, FORWARD_WHEEL
        else:
            self.no_wall_since = None
        return a1_avoid(sonar)
