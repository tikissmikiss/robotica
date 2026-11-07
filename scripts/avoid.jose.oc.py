'''
avoid.py

Sample client for the Pioneer P3DX mobile robot that implements a
kind of heuristic, rule-based controller for collision avoidance.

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

from core import Coppelia
from core import P3DX

# Distancias en metros. Los sensores 3 y 4 apuntan casi directamente al frente.
TURN_DISTANCE = 0.15
EMERGENCY_DISTANCE = 0.10
FORWARD_SPEED = 1.8
TURN_SPEED = 1.2
REVERSE_SPEED = 0.7

# El lado de evitación elegido se recuerda deliberadamente. Sin esta
# histéresis, lecturas casi iguales en ambos lados hacen que el robot alterne
# izquierda/derecha en cada paso de simulación (el ``cabeceo'' observado).
LEFT_TURN = +1
RIGHT_TURN = -1
NO_TURN = 0
turn_direction = NO_TURN  # +1: izquierda, -1: derecha, 0: sin giro en curso


def compute_wheel_speeds(readings):
    """Avanza hasta que una pared frontal está cerca y entonces gira de forma persistente."""
    global turn_direction

    # Los sensores 2--5 cubren el cono frontal (de -38,6° a +38,6°).
    # Considerar solo el 3 y el 4 no detecta una pared a la que se aproxima en
    # diagonal: en ese caso los sensores 2 o 5 la ven primero, dejando
    # espacio insuficiente para girar.
    front = min(readings[2:6])

    # La media, en lugar del mínimo, se ve menos afectada por un único eco
    # ultrasónico ruidoso. Los sensores 0-2 cubren el semiarco izquierdo y
    # los 5-7 el derecho.
    left_clearance = sum(readings[0:3]) / 3.0
    right_clearance = sum(readings[5:8]) / 3.0

    # Seguir girando hasta que el robot haya dejado atrás la pared. El umbral
    # de liberación más amplio evita transiciones rápidas entre giro y avance.
    if turn_direction and front > TURN_DISTANCE + 0.10:
        turn_direction = NO_TURN

    if front < TURN_DISTANCE and not turn_direction:
        # Elegir una sola vez el lado con más espacio libre y mantener esa
        # elección. En caso de empate se usa siempre el mismo giro a la
        # izquierda (determinista), nunca una decisión que alterne de un ciclo
        # de control al siguiente.
        turn_direction = LEFT_TURN if left_clearance >= right_clearance else RIGHT_TURN

    if front < EMERGENCY_DISTANCE:
        # Esta es la única situación en la que se permite marcha atrás.
        if turn_direction == LEFT_TURN:  # Giro a la izquierda: rueda derecha más rápida.
            return -REVERSE_SPEED, -TURN_SPEED
        return -TURN_SPEED, -REVERSE_SPEED

    if turn_direction == LEFT_TURN:  # Giro a la izquierda: rueda derecha más rápida.
        return TURN_SPEED, -TURN_SPEED
    if turn_direction == RIGHT_TURN:  # Giro a la derecha: rueda izquierda más rápida.
        return -TURN_SPEED, TURN_SPEED

    return FORWARD_SPEED, FORWARD_SPEED


def avoid(readings):
    """Función principal de evitación: devuelve las velocidades de rueda derecha e izquierda."""
    return compute_wheel_speeds(readings)


def main(args=None):
    coppelia = Coppelia()
    robot = P3DX(coppelia.sim, 'PioneerP3DX')

    coppelia.start_simulation()

    while coppelia.is_running():
        readings = robot.get_sonar()
        w_r, w_l = avoid(readings)
        robot.set_wheel_velocities(w_r, w_l)

    coppelia.stop_simulation()


if __name__ == '__main__':
    main()
