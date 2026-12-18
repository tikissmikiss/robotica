'''
a2

Práctica A2 (MUIA Robots Autónomos): exploración y construcción de un mapa
de ocupación con el Pioneer 3-DX en CoppeliaSim. Las decisiones de diseño
están en docs/PLAN_A2.md.

  params.py          todos los parámetros ajustables
  odometry.py        pose estimada con los encoders de las ruedas
  lidar.py           barridos del Hokuyo -> puntos, e integración en el mapa
  occupancy_grid.py  mapa de ocupación log-odds
  map_io.py          guardar, cargar y dibujar mapas (npz, png, pgm + yaml)
  run_recorder.py    registro y resultados de una ejecución
  controller.py      controlador del robot (por ahora, el de la A1)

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

from .lidar import LidarMapper, hokuyo_to_points
from .map_io import load_map, save_map
from .occupancy_grid import OccupancyGrid
from .odometry import Odometry, wrap_angle

__all__ = ['Odometry', 'wrap_angle', 'hokuyo_to_points', 'OccupancyGrid',
           'LidarMapper', 'load_map', 'save_map']
