'''
a2_calibrate_lidar.py

Comprobación del lidar Hokuyo de la escena abierta (docs/PLAN_A2.md, sec. 0.3):

1. Lista los objetos que cuelgan del lidar y el FOV de sus sensores de
   visión (se esperan dos de ~120°).
2. Comprueba que lidarData tiene 684 distancias.
3. Para cada orden de haces posible, compara la distancia del lidar a +90°
   (izquierda), -90° (derecha) y 0° (frente) con los sónares 0, 7 y 3/4.
   El orden correcto es el que coincide; se pasa a a2_mapping.py con
   --lidar-order.

Colocar antes el robot con una pared cerca de un lado, para que la
comparación sea concluyente (los sónares solo ven hasta 1 m).
No usa la pose del robot.

Uso: python scripts/a2_calibrate_lidar.py

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

import numpy as np

from core import Coppelia
from core import P3DX
from a2.lidar import BEAM_ORDERS, beam_angles

EXPECTED_BEAMS = 684


def print_lidar_objects(sim, lidar):
    print('*** objetos bajo el lidar:')
    for handle in sim.getObjectsInTree(lidar):
        line = f'  {sim.getObjectAlias(handle, 1)}'
        if sim.getObjectType(handle) == sim.object_visionsensor_type:
            fov = sim.getObjectFloatParam(
                handle, sim.visionfloatparam_perspective_angle)
            resolution = sim.getVisionSensorRes(handle)
            line += (f'  (sensor de visión, FOV={math.degrees(fov):.1f}°, '
                     f'resolución={resolution})')
        print(line)


def read_ranges(sim, robot, steps=10):
    '''Avanzar unos pasos de simulación y leer el último barrido.'''
    ranges = []
    for _ in range(steps):
        sim.step()
        try:
            ranges = robot.get_lidar()
        except Exception:          # la señal aún no existe
            ranges = []
    return np.asarray(ranges, dtype=float)


def range_at(ranges, angles, degrees, width=3.0):
    '''Mediana de las distancias de los haces a `degrees` ± `width` grados.'''
    selected = np.abs(np.degrees(angles) - degrees) < width
    return float(np.median(ranges[selected])) if selected.any() else math.nan


def main():
    coppelia = Coppelia()
    sim = coppelia.sim
    robot = P3DX(sim, 'PioneerP3DX', use_lidar=True)
    print_lidar_objects(sim, robot.lidar)

    sim.setStepping(True)
    coppelia.start_simulation()
    try:
        ranges = read_ranges(sim, robot)
        sonar = robot.get_sonar()
    finally:
        coppelia.stop_simulation()
        sim.setStepping(False)

    if len(ranges) != EXPECTED_BEAMS:
        print(f'*** Se esperaban {EXPECTED_BEAMS} distancias y hay '
              f'{len(ranges)}: ¿está abierta scenes/pioneer-lidar-hokuyo.ttt?')
        return

    print(f'*** lidarData: {len(ranges)} distancias, '
          f'min={ranges.min():.3f} m, max={ranges.max():.3f} m')
    print(f'*** sónares (alcance 1 m): 0 (+90°) = {sonar[0]:.3f} m, '
          f'7 (-90°) = {sonar[7]:.3f} m, 3/4 (frente) = '
          f'{sonar[3]:.3f}/{sonar[4]:.3f} m')
    print('*** lidar según cada orden de haces:')
    for order in BEAM_ORDERS:
        angles = beam_angles(len(ranges), order)
        print(f'  {order:15s} +90°: {range_at(ranges, angles, 90):.3f} m   '
              f'-90°: {range_at(ranges, angles, -90):.3f} m   '
              f'0°: {range_at(ranges, angles, 0):.3f} m')
    print('  Elegir el orden que coincide con los sónares y pasarlo con '
          '--lidar-order (o cambiar el valor por defecto en a2_mapping.py).')


if __name__ == '__main__':
    main()
