'''
a2_fakesim.py

Simulador 2D FALSO para probar el código de la A2 sin CoppeliaSim.
NO sustituye a las pruebas en CoppeliaSim ni sirve para la memoria: la
física es simplificada (sin deslizamiento) y el mundo no es la escena real.

- Mundo de 12 x 8 m con 3 habitaciones, puertas y 4 obstáculos redondos.
- Hokuyo (684 distancias, 240°, 5 m) y 16 sónares (1 m) por trazado de rayos.
- Robot diferencial con la geometría del P3DX y encoders. Si choca, no
  avanza; si puede, solo gira.
- Sustituye Coppelia y P3DX dentro de scripts/a2_mapping.py y ejecuta su
  main() con los mismos argumentos (ver python scripts/a2_mapping.py --help).

Uso:
    python scripts/a2_fakesim.py [--show] [--max-time 300] [--seed 1]

Los argumentos se pasan a a2_mapping.py; --seed fija además el ruido del
lidar falso. --slip F (solo del simulador falso) hace que el encoder derecho
cuente un F·100 % de más, para provocar deriva y probar la corrección
(--correct/--no-correct). Al final imprime la pose real en el marco del
mapa, para compararla con "final_pose" de map.json.

Salida por defecto: <raíz del proyecto>/results/simulation_<AAAAMMDD_HHMMSS>/
(se puede cambiar con --out y --name). results/ está en .gitignore: son
pruebas de depuración, no resultados de la práctica.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math
import os
import sys
from datetime import datetime

import numpy as np

SCRIPTS_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPTS_DIR)
RESULTS_DIR = os.path.join(PROJECT_ROOT, 'results')
sys.path.insert(0, SCRIPTS_DIR)

import a2_mapping                                           # noqa: E402
from a2.lidar import beam_angles                            # noqa: E402
from a2.odometry import wrap_angle                          # noqa: E402
from a2.params import AXLE_OFFSET, WHEEL_BASE, WHEEL_RADIUS  # noqa: E402

CELL = 0.01                         # m, resolución del mundo falso
WORLD_WIDTH, WORLD_HEIGHT = 12.0, 8.0
WALL = 0.1                          # m, grosor de las paredes
START_POSE = (1.0, -1.5, math.radians(-150))   # como en la escena real
DT = 0.05                           # s por paso, como CoppeliaSim
ROBOT_RADIUS = 0.22                 # m, para detectar choques
SONAR_RING = 0.2                    # m del origen del robot a los sónares
SONAR_ANGLES = np.radians([90, 50, 30, 10, -10, -30, -50, -90,
                           -90, -130, -150, -170, 170, 150, 130, 90])
SONAR_RANGE = 1.0                   # m; sin obstáculo devuelve este valor
SONAR_HALF_CONE = math.radians(10)  # semiapertura del cono de cada sónar
SONAR_CONE_RAYS = 5                 # rayos por cono
LIDAR_BEAMS = 684
LIDAR_RANGE = 5.0                   # m; sin obstáculo devuelve este valor
LIDAR_NOISE = 0.005                 # m, desviación típica


def build_world():
    '''Máscara de obstáculos (fila = y, columna = x) y su origen (x, y).'''
    origin = (-WORLD_WIDTH / 2, -WORLD_HEIGHT / 2)
    occupied = np.zeros((int(WORLD_HEIGHT / CELL), int(WORLD_WIDTH / CELL)),
                        dtype=bool)

    def wall(x0, y0, x1, y1):
        c0, c1 = int((x0 - origin[0]) / CELL), int((x1 - origin[0]) / CELL)
        r0, r1 = int((y0 - origin[1]) / CELL), int((y1 - origin[1]) / CELL)
        occupied[max(r0, 0):r1, max(c0, 0):c1] = True

    # Paredes exteriores.
    wall(-6, -4, 6, -4 + WALL)
    wall(-6, 4 - WALL, 6, 4)
    wall(-6, -4, -6 + WALL, 4)
    wall(6 - WALL, -4, 6, 4)
    # Pared vertical en x = -1, con puerta en y ∈ [1, 2].
    wall(-1, -4, -1 + WALL, 1)
    wall(-1, 2, -1 + WALL, 4)
    # Pared horizontal en y = 0.5 (izquierda), con puerta en x ∈ [-4, -3].
    wall(-6, 0.5, -4, 0.5 + WALL)
    wall(-3, 0.5, -1, 0.5 + WALL)
    # Pared vertical en x = 3, con puerta en y ∈ [-3, -2].
    wall(3, -4, 3 + WALL, -3)
    wall(3, -2, 3 + WALL, 4)

    # Obstáculos redondos (x, y, radio).
    rows, cols = np.ogrid[:occupied.shape[0], :occupied.shape[1]]
    xs, ys = cols * CELL + origin[0], rows * CELL + origin[1]
    for cx, cy, radius in ((1.5, 1.5, 0.3), (-3.5, 2.5, 0.25),
                           (4.5, 2.0, 0.4), (-2.5, -2.0, 0.3)):
        occupied |= (xs - cx) ** 2 + (ys - cy) ** 2 < radius ** 2
    return occupied, origin


class World:
    '''Estado real del robot falso. Como en el P3DX, gira alrededor del eje
    de las ruedas y los sensores están en el origen del robot, AXLE_OFFSET
    por detrás del eje.'''

    def __init__(self, seed=None, slip=0.0):
        self.occupied, self.origin = build_world()
        self.slip = slip         # el encoder derecho cuenta (1 + slip) veces
        x, y, theta = START_POSE
        self.axle_x = x + AXLE_OFFSET * math.cos(theta)
        self.axle_y = y + AXLE_OFFSET * math.sin(theta)
        self.theta = theta
        self.w_left = self.w_right = 0.0       # velocidades ordenadas (rad/s)
        self.q_left = self.q_right = 0.0       # ángulos de las ruedas (rad)
        self.t = 0.0
        self.collisions = 0
        self.rng = np.random.default_rng(seed)

    @property
    def sensor_pose(self):
        '''Pose real del origen del robot (donde están los sensores).'''
        return (self.axle_x - AXLE_OFFSET * math.cos(self.theta),
                self.axle_y - AXLE_OFFSET * math.sin(self.theta),
                self.theta)

    def step(self):
        v = WHEEL_RADIUS * (self.w_right + self.w_left) / 2
        w = WHEEL_RADIUS * (self.w_right - self.w_left) / WHEEL_BASE
        if self._try_move(v, w):
            self.q_left += self.w_left * DT
            self.q_right += self.w_right * DT * (1 + self.slip)
        else:
            self.collisions += 1
            if self._try_move(0.0, w):              # al menos girar
                turn = w * WHEEL_BASE / 2 / WHEEL_RADIUS * DT
                self.q_left -= turn
                self.q_right += turn * (1 + self.slip)
        self.t += DT

    def _try_move(self, v, w):
        '''Mover el robot si en la nueva pose no choca.'''
        heading = self.theta + w * DT / 2
        new_x = self.axle_x + v * math.cos(heading) * DT
        new_y = self.axle_y + v * math.sin(heading) * DT
        new_theta = self.theta + w * DT
        sensor_x = new_x - AXLE_OFFSET * math.cos(new_theta)
        sensor_y = new_y - AXLE_OFFSET * math.sin(new_theta)
        if self._collides(sensor_x, sensor_y):
            return False
        self.axle_x, self.axle_y, self.theta = new_x, new_y, new_theta
        return True

    def _collides(self, x, y):
        angles = np.linspace(0, 2 * math.pi, 16, endpoint=False)
        border = zip(x + ROBOT_RADIUS * np.cos(angles),
                     y + ROBOT_RADIUS * np.sin(angles))
        return self._is_occupied(x, y) or any(
            self._is_occupied(px, py) for px, py in border)

    def _is_occupied(self, x, y):
        col = int((x - self.origin[0]) / CELL)
        row = int((y - self.origin[1]) / CELL)
        rows, cols = self.occupied.shape
        if not (0 <= row < rows and 0 <= col < cols):
            return True
        return self.occupied[row, col]

    def raycast(self, angles, max_range, offset=0.0):
        '''Distancia al primer obstáculo en cada dirección (marco del
        robot), desde un punto a `offset` metros del origen del robot.'''
        x, y, theta = self.sensor_pose
        directions = theta + np.asarray(angles)
        steps = np.arange(0.0, max_range, CELL)
        xs = (x + np.cos(directions)[:, None] * (offset + steps[None, :]))
        ys = (y + np.sin(directions)[:, None] * (offset + steps[None, :]))
        cols = ((xs - self.origin[0]) / CELL).astype(int)
        rows = ((ys - self.origin[1]) / CELL).astype(int)
        inside = ((rows >= 0) & (rows < self.occupied.shape[0])
                  & (cols >= 0) & (cols < self.occupied.shape[1]))
        blocked = np.ones(inside.shape, dtype=bool)     # fuera = pared
        blocked[inside] = self.occupied[rows[inside], cols[inside]]
        first = blocked.argmax(axis=1)
        return np.where(blocked.any(axis=1), steps[first], max_range)


# --- Sustitutos de core.Coppelia y core.P3DX --------------------------------
class FakeSim:
    '''Las funciones de `sim` que usa a2_mapping.py.'''

    def __init__(self, world):
        self.world = world
        self.running = False

    def getSimulationTime(self):
        return self.world.t

    def getJointPosition(self, motor):
        angle = self.world.q_left if motor == 'left' else self.world.q_right
        return (angle + math.pi) % (2 * math.pi) - math.pi    # cíclica

    def setStepping(self, enabled):
        pass

    def step(self):
        self.world.step()


class FakeCoppelia:
    world = None            # se asigna antes de ejecutar a2_mapping.main()

    def __init__(self):
        self.sim = FakeSim(FakeCoppelia.world)

    def start_simulation(self):
        self.sim.running = True

    def stop_simulation(self):
        self.sim.running = False

    def is_running(self):
        return self.sim.running


class FakeP3DX:

    def __init__(self, sim, robot_id, use_camera=False, use_lidar=False):
        self.world = sim.world
        self.left_motor, self.right_motor = 'left', 'right'

    def set_wheel_velocities(self, w_r, w_l):
        self.world.w_right, self.world.w_left = w_r, w_l

    def get_sonar(self):
        '''Cada sónar es un cono, como los sensores de proximidad de la
        escena: la distancia mínima de SONAR_CONE_RAYS rayos repartidos en
        ± SONAR_HALF_CONE. Con un solo rayo por sónar, la punta de un tabique
        fino podía quedar entre dos sónares y el robot chocaba sin verla.'''
        spread = np.linspace(-SONAR_HALF_CONE, SONAR_HALF_CONE, SONAR_CONE_RAYS)
        angles = (SONAR_ANGLES[:, None] + spread[None, :]).ravel()
        distances = self.world.raycast(angles, SONAR_RANGE, offset=SONAR_RING)
        distances = distances.reshape(len(SONAR_ANGLES), -1).min(axis=1)
        return [float(d) for d in np.minimum(distances, SONAR_RANGE)]

    def get_lidar(self):
        '''Haces en orden 'ccw', con los mismos ángulos que la escena real.'''
        angles = beam_angles(LIDAR_BEAMS, 'ccw')
        distances = self.world.raycast(angles, LIDAR_RANGE)
        distances += self.world.rng.normal(0.0, LIDAR_NOISE, distances.shape)
        return [float(d) for d in np.minimum(distances, LIDAR_RANGE)]


def main(argv):
    argv = list(argv)
    # --seed fija el azar del controlador (en a2_mapping.py) y también el
    # ruido del lidar falso.
    seed = int(argv[argv.index('--seed') + 1]) if '--seed' in argv else None
    # --slip es solo del simulador falso: se quita antes de pasar los
    # argumentos a a2_mapping.py.
    slip = 0.0
    if '--slip' in argv:
        i = argv.index('--slip')
        slip = float(argv[i + 1])
        del argv[i:i + 2]
    if '--out' not in argv:
        argv += ['--out', os.path.relpath(RESULTS_DIR)]
    if '--name' not in argv:
        argv += ['--name', f'simulation_{datetime.now():%Y%m%d_%H%M%S}']

    FakeCoppelia.world = World(seed, slip)
    a2_mapping.Coppelia = FakeCoppelia
    a2_mapping.P3DX = FakeP3DX
    a2_mapping.main(argv)

    # Pose real final en el marco del mapa (la pose inicial), para comparar
    # con la estimada ("final_pose" de map.json). Solo el simulador falso
    # puede hacerlo: en CoppeliaSim no se lee la pose del robot.
    world = FakeCoppelia.world
    x, y, theta = world.sensor_pose
    x0, y0, theta0 = START_POSE
    c, s = math.cos(theta0), math.sin(theta0)
    map_x = c * (x - x0) + s * (y - y0)
    map_y = -s * (x - x0) + c * (y - y0)
    map_theta = wrap_angle(theta - theta0)
    print(f'*** simulador falso: {world.collisions} pasos con choque; pose '
          f'real final en el marco del mapa = ({map_x:+.3f}, {map_y:+.3f}, '
          f'{math.degrees(map_theta):+.1f}°)')


if __name__ == '__main__':
    main(sys.argv[1:])
