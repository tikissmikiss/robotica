'''
avoid.tangent.ok.py

Sonar-based Tangent Bug adaptation for the Pioneer P3DX. Without a goal
position, drive straight in the current direction whenever the path is
free. Remember the heading at each obstacle encounter only to decide when
to leave its contour. This is a local avoidance controller, not the full
goal-reaching Tangent Bug algorithm.

Copyright (C) 2026 Javier de Lope

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.
'''

import math

from core import Coppelia
from core import P3DX


# Metros desde los sensores al obstáculo. Ajustar esta constante para
# cambiar la separación; el margen permite reaccionar antes de alcanzarla.
SAFETY_DISTANCE = 0.12
REACTION_MARGIN = 0.09
ROBOT_HALF_WIDTH = 0.25
SONAR_MAX = 0.8

# Velocidades de las ruedas en rad/s; ganancias para control diferencial.
FORWARD_SPEED = 1.5 
FOLLOW_SPEED = 1.85 
TURN_SPEED = 1.0 *2
REVERSE_SPEED = 0.5 
WALL_GAIN = 3.0 *2
MIN_PROGRESS = 0.10 

# Ángulos del arco frontal estándar del Pioneer: izquierda -> derecha.
SONAR_ANGLES = tuple(math.radians(a) for a in
                     (90, 50, 30, 10, -10, -30, -50, -90))


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, lower, upper):
    return max(lower, min(value, upper))


class TangentBug:
    def __init__(self):
        if not 0 < SAFETY_DISTANCE < SAFETY_DISTANCE + REACTION_MARGIN < SONAR_MAX:
            raise ValueError('La distancia y el margen deben caber en el alcance del sonar')
        self.heading = None
        self.following = False
        self.turn_direction = 1  # +1: giro izquierdo, obstáculo a la derecha.
        self.hit_position = None
        self.wall_seen = False

    def choose_tangent(self, readings, goal_angle):
        """Elegir una discontinuidad libre del arco, sin cambiar de lado luego."""
        threshold = SAFETY_DISTANCE + REACTION_MARGIN
        candidates = []
        for i in range(7):
            # Una transición ocupado/libre aproxima el extremo visible
            # del obstáculo (tangente) con los sonares disponibles.
            if (readings[i] < threshold) != (readings[i + 1] < threshold):
                free = i if readings[i] >= threshold else i + 1
                angle = SONAR_ANGLES[free]
                cost = abs(wrap_angle(angle - goal_angle))
                candidates.append((cost, 1 if angle > 0 else -1))
        if candidates:
            return min(candidates, key=lambda candidate: candidate[0])[1]
        # Pared extensa o sin discontinuidad visible: escoger más espacio.
        left = sum(readings[:3])
        right = sum(readings[5:8])
        return 1 if left >= right else -1

    def direction_is_clear(self, readings, goal_angle):
        """Comprobar un corredor hacia el rumbo inicial dentro del arco visible."""
        if abs(goal_angle) > math.radians(60):
            return False
        width = ROBOT_HALF_WIDTH + SAFETY_DISTANCE
        for distance, angle in zip(readings[:8], SONAR_ANGLES):
            if distance >= SONAR_MAX:
                continue
            relative = wrap_angle(angle - goal_angle)
            along = distance * math.cos(relative)
            across = abs(distance * math.sin(relative))
            if along > 0 and across < width:
                return False
        return True

    def avoid(self, readings, position, yaw):
        """Devolver (rueda derecha, rueda izquierda), conservando el estado."""
        if len(readings) != 16:
            raise ValueError('Se necesitan las 16 lecturas de sonar del P3DX')
        if any(not math.isfinite(d) or d < 0 for d in readings):
            return 0.0, 0.0
        # Sin detecciones delante ni en los flancos, cancelar cualquier
        # rodeo pendiente. No exigir progreso ni recuperar un rumbo antiguo:
        # esas condiciones podían mantener al robot girando en espacio libre.
        if min(readings[:8]) >= SONAR_MAX:
            self.following = False
            self.wall_seen = False
            self.hit_position = None
            self.heading = yaw
            return FORWARD_SPEED, FORWARD_SPEED
        if self.heading is None:
            self.heading = yaw
        goal_angle = wrap_angle(self.heading - yaw)
        front = min(readings[2:6])
        threshold = SAFETY_DISTANCE + REACTION_MARGIN

        if not self.following and min(readings[:8]) < threshold:
            self.heading = yaw
            goal_angle = 0.0
            self.following = True
            self.turn_direction = self.choose_tangent(readings, goal_angle)
            self.hit_position = position[:2]
            self.wall_seen = False

        # Evitar que un frontal demasiado cercano se convierta en contacto.
        # Sólo retroceder si los sonares traseros también dejan margen.
        if front < SAFETY_DISTANCE:
            if min(readings[8:]) > threshold:
                return -REVERSE_SPEED, -REVERSE_SPEED
            return 0.0, 0.0

        # También proteger los flancos, incluso ante un segundo obstáculo
        # situado en el lado opuesto al contorno que se está siguiendo.
        left_close = min(readings[:2]) < SAFETY_DISTANCE
        right_close = min(readings[6:8]) < SAFETY_DISTANCE
        if left_close and right_close:
            return 0.0, 0.0
        if left_close:
            return -TURN_SPEED, TURN_SPEED
        if right_close:
            return TURN_SPEED, -TURN_SPEED

        if self.following:
            indices = (6, 7) if self.turn_direction == 1 else (0, 1)
            wall_visible = any(readings[i] < SONAR_MAX for i in indices)
            if wall_visible:
                self.wall_seen = True
            dx = position[0] - self.hit_position[0]
            dy = position[1] - self.hit_position[1]
            progress = dx * math.cos(self.heading) + dy * math.sin(self.heading)
            # No abandonar el borde apenas se despeja el frontal: exigir
            # progreso respecto al encuentro y un corredor libre al rumbo.
            if (self.wall_seen and progress > MIN_PROGRESS
                    and front > threshold
                    and self.direction_is_clear(readings, goal_angle)):
                self.following = False

        if not self.following:
            self.heading = yaw
            return FORWARD_SPEED, FORWARD_SPEED

        # Girar sin avanzar hasta dejar espacio delante para bordear.
        if front < threshold:
            turn = self.turn_direction * TURN_SPEED
            return turn, -turn

        # Separación lateral: proyectar los sonares oblicuos sobre el eje
        # lateral evita confundir distancia diagonal con distancia a pared.
        if wall_visible:
            side = min(readings[i] * abs(math.sin(SONAR_ANGLES[i]))
                       for i in indices if readings[i] < SONAR_MAX)
            target = SAFETY_DISTANCE + REACTION_MARGIN / 2
            turn = self.turn_direction * WALL_GAIN * (target - side)
        else:
            # Frontal libre y contorno perdido: avanzar recto, sin describir
            # círculos buscando una pared que ya no aparece en los sonares.
            self.following = False
            self.wall_seen = False
            self.hit_position = None
            self.heading = yaw
            return FORWARD_SPEED, FORWARD_SPEED
        turn = clamp(turn, -TURN_SPEED, TURN_SPEED)
        speed = FOLLOW_SPEED
        if wall_visible and side < SAFETY_DISTANCE:
            speed = 0.0
        else:
            speed *= clamp((front - threshold) / REACTION_MARGIN, 0.2, 1.0)
        return speed + turn, speed - turn


def main(args=None):
    coppelia = Coppelia()
    robot = P3DX(coppelia.sim, 'PioneerP3DX')
    handle = coppelia.sim.getObject('/PioneerP3DX')
    controller = TangentBug()

    # Un paso por ciclo: el control no depende de la velocidad del cliente.
    coppelia.sim.setStepping(True)
    coppelia.start_simulation()
    try:
        while coppelia.is_running():
            readings = robot.get_sonar()
            position = coppelia.sim.getObjectPosition(handle, -1)
            yaw = coppelia.sim.getObjectOrientation(handle, -1)[2]
            w_r, w_l = controller.avoid(readings, position, yaw)
            robot.set_wheel_velocities(w_r, w_l)
            coppelia.sim.step()
    finally:
        robot.set_wheel_velocities(0.0, 0.0)
        coppelia.stop_simulation()
        coppelia.sim.setStepping(False)


if __name__ == '__main__':
    main()
