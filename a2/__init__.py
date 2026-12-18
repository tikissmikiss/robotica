'''
a2

Práctica A2 (MUIA Robots Autónomos): construcción de mapas de ocupación con
exploración por fronteras. Ver docs/PLAN_A2.md para las decisiones de diseño.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado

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

from .odometry import Odometry, wrap_angle
from .lidar import hokuyo_to_points
from .occupancy_grid import OccupancyGrid
from .astar import astar
from .frontiers import Explorer
from .controller import Controller

__all__ = [
    "Odometry",
    "wrap_angle",
    "hokuyo_to_points",
    "OccupancyGrid",
    "astar",
    "Explorer",
    "Controller",
]
