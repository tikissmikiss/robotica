'''
a2_replay.py

Reconstruye el mapa de una ejecución de scripts/a2_mapping.py a partir de
sus datos en bruto (raw_log.npz: encoders de cada paso y barridos del
lidar), con los parámetros del mapa y de la corrección que se quieran. No
necesita CoppeliaSim.

Repite exactamente el mismo cálculo que el bucle de a2_mapping.py
(odometría, scan matching + EKF y log-odds) y en el mismo orden. Sirve para
comparar parámetros sobre los mismos datos, sin que cambie el recorrido;
con los parámetros de la ejecución original reproduce su mapa idéntico
(se comprueba al terminar). El controlador no se repite: los barridos se
integran en los mismos pasos que en la ejecución original.

Los parámetros que no se pasan se toman del map.json original. Los
resultados se guardan como los de a2_mapping.py, en maps/<nombre>/, y su
map.json indica de qué ejecución vienen ('replayed_from'). Además se guarda
scan_poses.npz: la pose con la que se integró cada barrido, para saber qué
barridos marcaron cada celda (scripts/a2_evaluate.py --sources).

También cuenta las celdas borradas: las que estaban ocupadas y dejan de
estarlo tras integrar un barrido ('erased' en map.json: veces y celdas
distintas). Mide el borrado de paredes que se veía en vivo (D8). Cada
borrado se atribuye al primer tipo de rayo que atraviesa la celda (impacto
cercano, haz sin impacto, impacto lejano), con la distancia de la celda al
extremo del haz: si está a menos de 10 cm, es la celda de la superficie.

Uso:
    python scripts/a2_replay.py maps/b1_alcance3 --name b1_alcance_inf \\
        --occ-max-range inf
    python scripts/a2_replay.py maps/b1_alcance3 --name b1_sin_corr --no-correct

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import argparse
import json
import math
import os
import sys
from types import SimpleNamespace

import numpy as np

from a2 import LidarMapper, OccupancyGrid, Odometry
from a2.lidar import hokuyo_to_points
from a2.run_recorder import RunRecorder
from a2.scan_matching import MapMatcher

# Parámetros que se pueden cambiar en la repetición (los mismos nombres que
# en a2_mapping.py) y su valor para las ejecuciones que no los guardaban.
OVERRIDABLE = {'res': None, 'size': None, 'l_occ': None, 'l_free': None,
               'lidar_order': None, 'correct': None, 'match_min_gain': 0.0,
               'occ_max_range': math.inf, 'far_margin': 0.0,
               'far_keep_occupied': False, 'hit_margin': 0.0}


def parse_args(args=None):
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('source', help='carpeta de la ejecución con raw_log.npz')
    p.add_argument('--name', required=True, help='nombre del resultado')
    p.add_argument('--out', default='maps', help='carpeta de resultados')
    p.add_argument('--res', type=float)
    p.add_argument('--size', type=float)
    p.add_argument('--l-occ', type=float)
    p.add_argument('--l-free', type=float)
    p.add_argument('--lidar-order')
    p.add_argument('--correct', action=argparse.BooleanOptionalAction)
    p.add_argument('--match-min-gain', type=float)
    p.add_argument('--occ-max-range', type=float)
    p.add_argument('--far-margin', type=float)
    p.add_argument('--hit-margin', type=float)
    p.add_argument('--far-keep-occupied', action=argparse.BooleanOptionalAction)
    p.add_argument('--snapshot', type=float, default=30.0)
    p.add_argument('--show', action='store_true')
    return p.parse_args(args)


RAY_TYPES = ('impacto cercano', 'sin impacto', 'impacto lejano')


def erasing_rays(grid, mapper, ranges, pose, lost, gaps):
    '''Atribuir las celdas borradas (`lost`) por este barrido al primer tipo
    de rayo que las atraviesa y añadir a gaps[tipo] la distancia (m) de cada
    una al extremo de su haz.'''
    points, hit = hokuyo_to_points(ranges, mapper.beam_order)
    far, free_points = mapper.free_extent(points, hit)
    end_ix, end_iy = grid.world_to_cell(*grid._to_map_frame(pose, points))
    free_ix, free_iy = grid.world_to_cell(*grid._to_map_frame(pose, free_points))
    sx, sy = grid.world_to_cell(pose[0], pose[1])
    pending = set(np.flatnonzero(lost).tolist())
    for name, rays in zip(RAY_TYPES, (hit & ~far, ~hit, far)):
        if not pending or not rays.any():
            continue
        cx, cy = grid._cells_before_end(sx, sy, free_ix[rays], free_iy[rays])
        # Rayo de cada celda (las celdas salen en orden, rayo a rayo).
        steps = np.maximum(np.abs(free_ix[rays] - sx), np.abs(free_iy[rays] - sy))
        ray = np.repeat(np.arange(rays.sum()), steps)
        flat = cy * grid.n + cx
        mine = np.isin(flat, list(pending))
        gap = np.hypot(end_ix[rays][ray[mine]] - cx[mine],
                       end_iy[rays][ray[mine]] - cy[mine]) * grid.res
        # Una celda puede cruzarla más de un rayo: la distancia mínima.
        best = {}
        for cell, g in zip(flat[mine].tolist(), gap.tolist()):
            best[cell] = min(g, best.get(cell, g))
        gaps[name].extend(best.values())
        pending -= set(best)


def main(args=None):
    a = parse_args(args)
    with open(os.path.join(a.source, 'map.json'), encoding='utf-8') as f:
        source = json.load(f)
    params = dict(source['params'])
    for key, legacy in OVERRIDABLE.items():
        if getattr(a, key) is not None:
            params[key] = getattr(a, key)
        elif key not in params:
            params[key] = legacy
    changed = {k: params[k] for k in OVERRIDABLE
               if params[k] != source['params'].get(k, OVERRIDABLE[k])}
    params.update(name=a.name, out=a.out, show=a.show, snapshot=a.snapshot)

    log = np.load(os.path.join(a.source, 'raw_log.npz'))
    scan_at = dict(zip(log['scan_steps'].tolist(), range(len(log['scans']))))

    odometry = Odometry()
    grid = OccupancyGrid(params['size'], params['res'],
                         params['l_occ'], params['l_free'])
    matcher = MapMatcher(params['match_min_gain']) if params['correct'] else None
    mapper = LidarMapper(grid, params['lidar_order'], matcher,
                         params['occ_max_range'], params['far_margin'],
                         params['far_keep_occupied'], params['hit_margin'])
    recorder = RunRecorder(os.path.join(a.out, a.name), a.snapshot, a.show)
    # Sustituto del controlador para RunRecorder: sus datos son los de la
    # ejecución original, porque el recorrido es el mismo.
    controller = SimpleNamespace(label='repetición',
                                 loops=source.get('wall_loops'),
                                 transitions=source.get('transitions', []))

    scan_poses = []
    erased_events, erased_cells = 0, np.zeros(grid.L.shape, bool)
    gaps = {name: [] for name in RAY_TYPES}
    for i, (t, left, right) in enumerate(zip(log['times'], log['left'],
                                             log['right'])):
        pose = odometry.update(float(left), float(right))
        if i in scan_at:
            ranges = log['scans'][scan_at[i]].astype(float).tolist()
            before = grid.occupied_mask()
            pose = mapper.add_scan(ranges, odometry)
            scan_poses.append(pose)
            lost = before & ~grid.occupied_mask()
            erased_events += int(lost.sum())
            erased_cells |= lost
            if lost.any():
                erasing_rays(grid, mapper, ranges, pose, lost, gaps)
        recorder.record(float(t), pose, grid, controller)

    recorder.save(grid, odometry, controller, f'repetición de {a.source}',
                  params, matcher.stats if matcher else None)
    np.savez_compressed(os.path.join(recorder.folder, 'scan_poses.npz'),
                        poses=np.array(scan_poses),
                        scan_steps=log['scan_steps'])
    path = os.path.join(recorder.folder, 'map.json')
    with open(path, encoding='utf-8') as f:
        info = json.load(f)
    info['replayed_from'] = os.path.normpath(a.source)
    info['replay_changes'] = changed
    info['erased'] = {'events': erased_events, 'cells': int(erased_cells.sum()),
                      'by_ray': {}}
    print(f"*** celdas ocupadas borradas: {erased_events} veces, "
          f"{int(erased_cells.sum())} celdas distintas")
    for name, values in gaps.items():
        if values:
            values = np.array(values)
            info['erased']['by_ray'][name] = {
                'events': len(values),
                'within_10cm_pct': round(100 * float((values < 0.1).mean()), 1),
                'gap_p50_m': round(float(np.median(values)), 3)}
            print(f"***   por {name}: {len(values)} "
                  f"({(values < 0.1).mean():.0%} a menos de 10 cm del extremo)")
    info['wall_time_s'] = source.get('wall_time_s')   # el de la simulación
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(info, f, indent=2, ensure_ascii=False)

    if not changed:
        original = np.load(os.path.join(a.source, 'map.npz'))
        same = np.array_equal(original['logodds'], grid.L)
        print(f'*** mismos parámetros que el original: mapa '
              f'{"IDÉNTICO" if same else "DISTINTO (revisar)"}')
        if not same:
            sys.exit(1)


if __name__ == '__main__':
    main()
