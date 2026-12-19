'''
a2_calibrate_lidar.py

Comprobación del lidar Hokuyo de la escena abierta (docs/PLAN_A2.md, sec. 0.3):

1. Lista los objetos que cuelgan del lidar y el FOV de sus sensores de
   visión (se esperan dos de ~120°).
2. Comprueba que lidarData tiene 684 distancias.
3. Comprobación concluyente del orden y el ángulo de cada haz: lee los
   paquetes de los dos sensores de visión (x, y, z y distancia de cada haz
   en el marco del sensor), los pasa al marco del lidar con la montura fija
   de cada sensor y compara la dirección de cada haz con beam_angles() de
   a2/lidar.py para cada orden posible. No depende de dónde esté el robot.
4. Comprobación secundaria: para cada orden, compara la distancia del lidar
   a +90° (izquierda), -90° (derecha) y 0° (frente) con los sónares 0, 7 y
   3/4. Solo es concluyente con una pared a menos de 1 m de un lado (los
   sónares no ven más lejos) y la altura de sónar y lidar es distinta.
5. Precisión de los impactos sobre la pared recta con más impactos, según
   la distancia y el ángulo de incidencia.

El orden correcto se pasa a a2_mapping.py con --lidar-order.

No usa la pose del robot: solo la posición de cada sensor de visión
respecto al lidar, que es fija (la montura del sensor).

Uso: python scripts/a2_calibrate_lidar.py

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

import numpy as np

from core import Coppelia
from core import P3DX
from a2.lidar import BEAM_ORDERS, beam_angles, hokuyo_to_points

EXPECTED_BEAMS = 684


def find_vision_sensors(sim, lidar):
    '''Imprimir los objetos bajo el lidar y devolver sus sensores de visión,
    ordenados por nombre (sensor1, sensor2: el orden en que el script de la
    escena concatena sus datos).'''
    print('*** objetos bajo el lidar:')
    sensors = []
    for handle in sim.getObjectsInTree(lidar):
        alias = sim.getObjectAlias(handle, 1)
        line = f'  {alias}'
        if sim.getObjectType(handle) == sim.object_visionsensor_type:
            fov = sim.getObjectFloatParam(
                handle, sim.visionfloatparam_perspective_angle)
            resolution = sim.getVisionSensorRes(handle)
            line += (f'  (sensor de visión, FOV={math.degrees(fov):.1f}°, '
                     f'resolución={resolution})')
            sensors.append((alias, handle))
        print(line)
    return [handle for _, handle in sorted(sensors)]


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


def packet_beams(sim, lidar, sensors):
    '''Ángulo (rad, marco del lidar) y distancia de cada haz, leídos de los
    paquetes de los sensores de visión, en el orden sensor1 + sensor2.

    El filtro de la escena deja en el segundo paquete auxiliar:
    [ancho, alto, x0, y0, z0, d0, x1, ...] en el marco del sensor.'''
    angles, distances = [], []
    for sensor in sensors:
        packet = sim.readVisionSensor(sensor)[2]
        n = int(packet[0]) * int(packet[1])
        beams = np.asarray(packet[2:2 + 4 * n], dtype=float).reshape(n, 4)
        # Montura fija del sensor respecto al lidar (no es la pose del robot).
        mount = np.asarray(sim.getObjectMatrix(sensor, lidar),
                           dtype=float).reshape(3, 4)
        direction = beams[:, :3] @ mount[:, :3].T
        angles.append(np.arctan2(direction[:, 1], direction[:, 0]))
        distances.append(beams[:, 3])
    return np.concatenate(angles), np.concatenate(distances)


def range_at(ranges, angles, degrees, width=3.0):
    '''Mediana de las distancias de los haces a `degrees` ± `width` grados.'''
    selected = np.abs(np.degrees(angles) - degrees) < width
    return float(np.median(ranges[selected])) if selected.any() else math.nan


def check_with_packets(ranges, measured, packet_distances):
    same = (packet_distances.size == ranges.size
            and np.allclose(packet_distances, ranges, atol=1e-4))
    half = ranges.size // 2
    step = np.degrees(np.median(np.diff(measured[:half])))
    print(f'*** ángulos medidos: haz 0 {math.degrees(measured[0]):+.3f}°, '
          f'haz {half - 1} {math.degrees(measured[half - 1]):+.3f}°, '
          f'haz {half} {math.degrees(measured[half]):+.3f}°, '
          f'último {math.degrees(measured[-1]):+.3f}°, paso {step:+.4f}°')
    print(f'    las distancias de los paquetes coinciden con lidarData: {same}')
    print('*** error máximo de beam_angles() frente a los ángulos medidos:')
    errors = {}
    for order in BEAM_ORDERS:
        diff = measured - beam_angles(ranges.size, order)
        errors[order] = np.degrees(np.abs(np.arctan2(np.sin(diff),
                                                     np.cos(diff))).max())
    best = min(errors, key=errors.get)
    for order in BEAM_ORDERS:
        mark = f'   <- usar --lidar-order {order}' if order == best else ''
        print(f'  {order:15s} {errors[order]:8.3f}°{mark}')
    if errors[best] > 0.05:
        print('  Ningún orden coincide del todo: revisar beam_angles() en '
              'a2/lidar.py con los ángulos medidos de arriba.')


def check_with_sonars(ranges, sonar):
    print(f'*** sónares (alcance 1 m): 0 (+90°) = {sonar[0]:.3f} m, '
          f'7 (-90°) = {sonar[7]:.3f} m, 3/4 (frente) = '
          f'{sonar[3]:.3f}/{sonar[4]:.3f} m')
    print('*** lidar según cada orden de haces:')
    for order in BEAM_ORDERS:
        angles = beam_angles(ranges.size, order)
        print(f'  {order:15s} +90°: {range_at(ranges, angles, 90):.3f} m   '
              f'-90°: {range_at(ranges, angles, -90):.3f} m   '
              f'0°: {range_at(ranges, angles, 0):.3f} m')


def check_wall_accuracy(ranges):
    '''Precisión de los impactos sobre la pared recta con más impactos
    (RANSAC + mínimos cuadrados): desviación respecto a la recta según la
    distancia y el ángulo de incidencia. Sirvió para descartar que las
    paredes dobles vinieran del lidar (docs/PLAN_A2.md, D7).'''
    points, hit = hokuyo_to_points(ranges)
    points = points[hit]
    rng = np.random.default_rng(0)
    best = np.zeros(len(points), bool)
    for _ in range(3000):
        a, b = points[rng.choice(len(points), 2, replace=False)]
        normal = np.array([a[1] - b[1], b[0] - a[0]]) / np.linalg.norm(b - a)
        inliers = np.abs((points - a) @ normal) < 0.03
        if inliers.sum() > best.sum():
            best = inliers
    mean = points[best].mean(axis=0)
    normal = np.linalg.svd(points[best] - mean)[2][1]
    if mean @ normal < 0:
        normal = -normal                       # + = detrás de la pared
    deviation = (points - mean) @ normal
    near = np.abs(deviation) < 0.4
    distance = np.linalg.norm(points, axis=1)
    incidence = np.degrees(np.arcsin(np.clip(points @ normal / distance, 0, 1)))
    print(f'*** precisión sobre la pared recta más cercana ({mean @ normal:.2f} m; '
          f'{near.sum()} impactos; + = detrás de la pared):')
    # Percentil 90 y no máximo: cerca de una esquina entran en la franja
    # de ±0.4 m algunos impactos de la pared perpendicular.
    print('  distancia (m)  impactos  incidencia (°)  desviación media / p90 de |desv.| (cm)')
    for lo, hi in ((0, 1.5), (1.5, 2.5), (2.5, 3.5), (3.5, 5.0)):
        sel = near & (distance >= lo) & (distance < hi)
        if sel.any():
            print(f'  {lo:3.1f}-{hi:3.1f}        {sel.sum():5d}     '
                  f'{incidence[sel].min():5.1f}-{incidence[sel].max():5.1f}      '
                  f'{100 * deviation[sel].mean():+5.2f} / '
                  f'{100 * np.percentile(np.abs(deviation[sel]), 90):4.2f}')


def main():
    coppelia = Coppelia()
    sim = coppelia.sim
    robot = P3DX(sim, 'PioneerP3DX', use_lidar=True)
    sensors = find_vision_sensors(sim, robot.lidar)

    sim.setStepping(True)
    coppelia.start_simulation()
    try:
        ranges = read_ranges(sim, robot)
        sonar = robot.get_sonar()
        try:
            packets = packet_beams(sim, robot.lidar, sensors)
        except Exception as error:
            print(f'*** no se pudieron leer los paquetes de los sensores: {error}')
            packets = None
    finally:
        coppelia.stop_simulation()
        sim.setStepping(False)

    if len(ranges) != EXPECTED_BEAMS:
        print(f'*** Se esperaban {EXPECTED_BEAMS} distancias y hay '
              f'{len(ranges)}: ¿está abierta scenes/pioneer-lidar-hokuyo.ttt?')
        return

    print(f'*** lidarData: {len(ranges)} distancias, '
          f'min={ranges.min():.3f} m, max={ranges.max():.3f} m')
    if packets is not None:
        check_with_packets(ranges, *packets)
    check_with_sonars(ranges, sonar)
    check_wall_accuracy(ranges)
    print('  Pasar el orden correcto con --lidar-order (o cambiar el valor '
          'por defecto en a2_mapping.py) y anotarlo en docs/PLAN_A2.md, 0.3.')


if __name__ == '__main__':
    main()
