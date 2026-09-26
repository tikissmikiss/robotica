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


TURN_DISTANCE = 0.18
EMERGENCY_DISTANCE = 0.10
SIDE_DISTANCE = 0.10
FORWARD_SPEED = 1.5
TURN_SPEED = 1.2
REVERSE_SPEED = 0.7

TURN_LEFT = 1
TURN_RIGHT = -1
turn_direction = 0


def avoid(readings):
    global turn_direction

    front = min(readings[2:6])
    left = min(readings[0:3])
    right = min(readings[5:8])
    left_clearance = sum(readings[0:3]) / 3.0
    right_clearance = sum(readings[5:8]) / 3.0

    if turn_direction and front > TURN_DISTANCE * 1.02:
        turn_direction = 0

    if not turn_direction and front < TURN_DISTANCE:
        turn_direction = (TURN_LEFT
                          if left_clearance >= right_clearance
                          else TURN_RIGHT)

    if not turn_direction and left < SIDE_DISTANCE:
        return FORWARD_SPEED * 0.8, FORWARD_SPEED
    if not turn_direction and right < SIDE_DISTANCE:
        return FORWARD_SPEED, FORWARD_SPEED * 0.8

    if front < EMERGENCY_DISTANCE:
        if turn_direction == TURN_LEFT:
            return -REVERSE_SPEED, -REVERSE_SPEED * 0.8
        return -REVERSE_SPEED * 0.8, -REVERSE_SPEED

    if turn_direction == TURN_LEFT:
        return TURN_SPEED, -TURN_SPEED
    if turn_direction == TURN_RIGHT:
        return -TURN_SPEED, TURN_SPEED
    return FORWARD_SPEED, FORWARD_SPEED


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
