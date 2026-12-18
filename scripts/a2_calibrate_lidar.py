'''
a2_calibrate_lidar.py

Comprobación del lidar de la escena abierta (docs/PLAN_A2.md, sec. 3):
- Número de datos y formato.
- Hokuyo: FOV de los sensores de visión internos y orden de los haces,
  comparando el haz a +90 grados con el sónar 0 (izquierda) y el haz a
  -90 grados con el sónar 7 (derecha) para cada hipótesis de orden.

Colocar el robot con una pared cerca a un lado para que la comparación
sea concluyente. No usa la pose del robot.

Uso: python scripts/a2_calibrate_lidar.py

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

import numpy as np

from core import Coppelia
from core import P3DX
from a2.lidar import hokuyo_angles


def beam_at(ranges, angles, target_deg, width_deg=3.0):
    sel = np.abs(np.degrees(angles) - target_deg) < width_deg
    return float(np.median(ranges[sel])) if sel.any() else float('nan')


def main():
    coppelia = Coppelia()
    sim = coppelia.sim
    robot = P3DX(sim, 'PioneerP3DX', use_lidar=True)

    print('*** objetos bajo el lidar:')
    for h in sim.getObjectsInTree(robot.lidar):
        alias = sim.getObjectAlias(h, 1)
        line = f'  {alias}'
        if sim.getObjectType(h) == sim.object_visionsensor_type:
            fov = sim.getObjectFloatParam(
                h, sim.visionfloatparam_perspective_angle)
            res = sim.getVisionSensorRes(h)
            line += f'  (vision sensor, FOV={math.degrees(fov):.1f}°, res={res})'
        print(line)

    sim.setStepping(True)
    coppelia.start_simulation()
    try:
        data = []
        for _ in range(10):
            sim.step()
            try:
                data = robot.get_lidar()
            except Exception:
                data = []
        sonar = robot.get_sonar()
        data = np.asarray(data, dtype=float)
        print(f'*** lidarData: {data.size} valores, min={data.min():.3f}, '
              f'max={data.max():.3f}' if data.size else '*** sin datos')
        print(f'*** sónar 0 (+90°) = {sonar[0]:.3f} m, '
              f'sónar 7 (-90°) = {sonar[7]:.3f} m, '
              f'sónares 3/4 (frente) = {sonar[3]:.3f}/{sonar[4]:.3f} m '
              f'(alcance máx. 1.0)')
        if data.size == 684:
            print('*** Hokuyo (684 distancias). Hipótesis de orden:')
            for order in ('ccw', 'cw', 'halves-swapped'):
                ang = hokuyo_angles(data.size, order=order)
                print(f'  {order:15s} +90°: {beam_at(data, ang, 90):.3f} m'
                      f'   -90°: {beam_at(data, ang, -90):.3f} m'
                      f'   0°: {beam_at(data, ang, 0):.3f} m')
            print('  Elegir el orden cuyo +90°/-90°/0° coincida con los '
                  'sónares 0/7/3-4 y pasarlo con --lidar-order.')
        else:
            print('*** Se esperaban 684 distancias: ¿está abierta '
                  'scenes/pioneer-lidar-hokuyo.ttt?')
    finally:
        coppelia.stop_simulation()
        sim.setStepping(False)


if __name__ == '__main__':
    main()
