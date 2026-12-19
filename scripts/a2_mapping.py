'''
a2_mapping.py

Práctica A2: el Pioneer 3-DX recorre la escena con el controlador de la A1
ampliado (a2/controller.py) y construye un mapa de ocupación con el lidar
Hokuyo. Ver docs/PLAN_A2.md.

La pose se estima SOLO con los encoders de las ruedas: no se usa ninguna
función del simulador que devuelva la posición del robot.

Uso, desde la raíz del repo y con scenes/pioneer-lidar-hokuyo.ttt abierta
en CoppeliaSim:
    python scripts/a2_mapping.py --show
    python scripts/a2_mapping.py --max-time 400 --name prueba1

Termina al cerrar una vuelta a una pared interior y otra al contorno
exterior, en cualquier orden (--stop-after-loops, por defecto; decisión del
usuario, 19/12), por --max-time, al parar la simulación desde CoppeliaSim o
con Ctrl+C. Los resultados se guardan en maps/<nombre>/ (ver a2/run_recorder.py).

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import argparse
import math
import os
import signal
from datetime import datetime

from core import Coppelia
from core import P3DX
from a2 import LidarMapper, OccupancyGrid, Odometry, params
from a2.controller import Controller
from a2.lidar import BEAM_ORDERS
from a2.run_recorder import RawLog, RunRecorder
from a2.scan_matching import MapMatcher


def parse_args(args=None):
    p = argparse.ArgumentParser(
        description='Mapa de ocupación con el controlador de la A1 (práctica A2).')
    p.add_argument('--res', type=float, default=params.MAP_RESOLUTION,
                   help='lado de la celda del mapa (m)')
    p.add_argument('--size', type=float, default=params.MAP_SIZE,
                   help='lado del mapa (m)')
    p.add_argument('--l-occ', type=float, default=params.L_OCC,
                   help='log-odds que se suma a la celda de un impacto')
    p.add_argument('--l-free', type=float, default=params.L_FREE,
                   help='log-odds que se suma a cada celda atravesada (< 0)')
    p.add_argument('--lidar-order', choices=BEAM_ORDERS, default='ccw',
                   help='orden de los haces del Hokuyo (ver la calibración)')
    p.add_argument('--correct', action=argparse.BooleanOptionalAction,
                   default=True,
                   help='corregir la deriva de la odometría con scan matching '
                        '+ EKF (fase 3); --no-correct: odometría pura')
    p.add_argument('--match-min-gain', type=float, default=params.MATCH_MIN_GAIN,
                   help='corregir solo si el scan matching mejora la puntuación '
                        'de la odometría en más de esta fracción (0 = siempre)')
    p.add_argument('--occ-max-range', type=float, default=params.OCC_MAX_RANGE,
                   help='solo los impactos a menos de esta distancia (m) marcan '
                        'la celda como ocupada (inf = sin límite)')
    p.add_argument('--far-margin', type=float, default=params.FAR_HIT_FREE_MARGIN,
                   help='los impactos más lejanos que --occ-max-range solo '
                        'liberan el rayo hasta este margen (m) antes del impacto')
    p.add_argument('--hit-margin', type=float, default=params.HIT_FREE_MARGIN,
                   help='el rayo de un impacto cercano libera hasta este '
                        'margen (m) antes del impacto (grosor α/2 de Thrun)')
    p.add_argument('--far-keep-occupied', action=argparse.BooleanOptionalAction,
                   default=params.FAR_HIT_KEEP_OCCUPIED,
                   help='los rayos de los impactos lejanos no rebajan las '
                        'celdas ya ocupadas')
    p.add_argument('--raw-log', action=argparse.BooleanOptionalAction,
                   default=True,
                   help='guardar encoders y barridos en raw_log.npz, para '
                        'scripts/a2_replay.py')
    p.add_argument('--loop-closure', action=argparse.BooleanOptionalAction,
                   default=True,
                   help='cambiar de pared al volver al punto donde se empezó a '
                        'seguirla (mejora 5); --no-loop-closure: criterio '
                        'anterior, al acumular --wall-loop-turn grados')
    p.add_argument('--wall-loop-turn', type=float,
                   default=round(math.degrees(params.WALL_LOOP_TURN), 1),
                   help='con --no-loop-closure: giro acumulado (grados) que '
                        'cuenta como vuelta completa')
    p.add_argument('--stop-after-loops', action=argparse.BooleanOptionalAction,
                   default=True,
                   help='terminar al cerrar una vuelta a una pared interior y '
                        'otra al contorno exterior (en cualquier orden)')
    p.add_argument('--speed-scale', type=float, default=params.SPEED_SCALE,
                   help='factor de velocidad: el mismo controlador a cámara '
                        'rápida (velocidades ×k, aceleraciones ×k², tiempos '
                        '÷k), para ver si el mapa sigue siendo fiable')
    p.add_argument('--max-time', type=float, default=600.0,
                   help='tiempo máximo de simulación (s)')
    p.add_argument('--snapshot', type=float, default=30.0,
                   help='captura del mapa cada N s de simulación')
    p.add_argument('--out', default='maps', help='carpeta de resultados')
    p.add_argument('--name', default=None, help='nombre de la ejecución')
    p.add_argument('--show', action='store_true',
                   help='mostrar el mapa en vivo')
    p.add_argument('--render', action=argparse.BooleanOptionalAction,
                   default=True,
                   help='--no-render: no dibujar la escena en CoppeliaSim '
                        'durante la simulación (el lidar sigue funcionando). '
                        'Reduce mucho la carga: en un portátil, 15 min con la '
                        'vista 3D lo apagaron por temperatura (19/12)')
    p.add_argument('--seed', type=int, default=None,
                   help='semilla del azar del controlador (vagar en AVANZAR)')
    return p.parse_args(args)


def read_lidar(robot):
    '''Distancias del Hokuyo, o [] si la señal todavía no existe.'''
    try:
        return robot.get_lidar() or []
    except Exception:
        return []


def main(args=None):
    a = parse_args(args)
    name = a.name or f'hokuyo_{datetime.now():%Y%m%d_%H%M%S}'
    recorder = RunRecorder(os.path.join(a.out, name), a.snapshot, a.show)

    coppelia = Coppelia()
    sim = coppelia.sim
    robot = P3DX(sim, 'PioneerP3DX', use_lidar=True)

    odometry = Odometry()
    grid = OccupancyGrid(a.size, a.res, a.l_occ, a.l_free)
    matcher = MapMatcher(a.match_min_gain) if a.correct else None
    mapper = LidarMapper(grid, a.lidar_order, matcher, a.occ_max_range,
                         a.far_margin, a.far_keep_occupied, a.hit_margin)
    controller = Controller(seed=a.seed, loop_closure=a.loop_closure,
                            loop_turn=math.radians(a.wall_loop_turn),
                            speed_scale=a.speed_scale)
    raw_log = RawLog() if a.raw_log else None

    # Ctrl+C solo activa una bandera que el bucle mira entre pasos. Si
    # interrumpiera una llamada ZMQ a medias, el socket quedaría inservible:
    # no se podría parar el robot ni la simulación. Un segundo Ctrl+C aborta.
    stop_requested = False

    def on_ctrl_c(signum, frame):
        nonlocal stop_requested
        if stop_requested:
            raise KeyboardInterrupt
        stop_requested = True
        print('*** Ctrl+C: terminando y guardando el mapa (otra vez para abortar)')

    previous_handler = signal.signal(signal.SIGINT, on_ctrl_c)

    # Modo síncrono: en cada iteración se leen los sensores de un mismo
    # instante y la simulación no avanza hasta llamar a sim.step().
    sim.setStepping(True)
    coppelia.start_simulation()
    if not a.render:
        sim.setBoolParam(sim.boolparam_display_enabled, False)
    end_reason = 'simulación detenida desde CoppeliaSim'
    try:
        while coppelia.is_running():
            if stop_requested:
                end_reason = 'interrumpido (Ctrl+C)'
                break
            t = sim.getSimulationTime()
            encoders = (sim.getJointPosition(robot.left_motor),
                        sim.getJointPosition(robot.right_motor))
            pose = odometry.update(*encoders)
            if raw_log:
                raw_log.step(t, *encoders)
            # El lidar solo se lee cuando el mapa pide un barrido (tras
            # moverse 5 cm o girar 3°): leerlo en cada paso es caro. Con
            # --correct, add_scan corrige antes la pose de la odometría.
            if mapper.needs_scan(pose):
                ranges = read_lidar(robot)
                if raw_log:
                    raw_log.scan(ranges)
                pose = mapper.add_scan(ranges, odometry)

            robot.set_wheel_velocities(
                *controller.step(t, robot.get_sonar(), pose))
            recorder.record(t, pose, grid, controller)

            if a.stop_after_loops and controller.explored_both():
                end_reason = 'vueltas interior y exterior completadas'
                break
            if t >= a.max_time:
                end_reason = 'tiempo máximo'
                break
            sim.step()
    except KeyboardInterrupt:
        end_reason = 'abortado (Ctrl+C dos veces)'
    finally:
        signal.signal(signal.SIGINT, previous_handler)
        # Primero el mapa, que no depende de la conexión con el simulador:
        # si el socket ha fallado, al menos se guarda.
        recorder.save(grid, odometry, controller, end_reason, vars(a),
                      matcher.stats if matcher else None)
        if raw_log:
            raw_log.save(recorder.folder)
        try:
            robot.set_wheel_velocities(0.0, 0.0)
            coppelia.stop_simulation()
        finally:
            sim.setStepping(False)
            if not a.render:
                sim.setBoolParam(sim.boolparam_display_enabled, True)


if __name__ == '__main__':
    main()
