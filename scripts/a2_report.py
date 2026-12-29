'''
a2_report.py

Genera tablas y figuras de resultados a partir de las ejecuciones
guardadas por scripts/a2_mapping.py (una carpeta con map.json por ejecución):

  tabla_resultados.md, .csv  parámetros y métricas de cada ejecución
  cobertura.png              área conocida frente al tiempo de simulación
  mapas.png                  mosaico con el map_traj.png de cada ejecución

Uso (desde la raíz del repo):
    python scripts/a2_report.py                 # lee maps/, escribe maps/report/
    python scripts/a2_report.py --runs maps/<ejecución1> maps/<ejecución2> \\
        --out docs/a2/evidencias/<tema>             # comparar solo algunas
    python scripts/a2_report.py --dir results   # pruebas del simulador falso

Sin --runs se omiten las copias de otra ejecución (como maps/final) y las
reproducciones de scripts/a2_replay.py.

Requiere matplotlib: pip install -e ".[report]"

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import argparse
import csv
import glob
import json
import os

import cv2
import matplotlib
import numpy as np

matplotlib.use('Agg')                # sin ventanas: solo se guardan imágenes
import matplotlib.pyplot as plt      # noqa: E402

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
UNKNOWN_GRAY = 127                   # gris de las celdas desconocidas
TILE = 400                           # px de lado de cada mapa del mosaico
TILE_TITLE = 30                      # px para el nombre encima de cada mapa


def time_to_fraction(coverage, fraction):
    '''Tiempo (s) en el que se alcanzó `fraction` del área final.'''
    if not coverage:
        return None
    final_area = coverage[-1][1]
    for t, area in coverage:
        if area >= fraction * final_area:
            return t
    return None


# Columnas de la tabla: (título, función que obtiene el valor del map.json).
COLUMNS = [
    ('Ejecución', lambda run: run['name']),
    ('Mejoras', lambda run: '1–5' if 'wall_loops' in run else '1–4'),
    ('Corrección', lambda run: 'sí' if run['params'].get('correct') else 'no'),
    ('Semilla', lambda run: run['params'].get('seed')),
    ('Celda (m)', lambda run: run['params']['res']),
    ('l_occ', lambda run: run['params']['l_occ']),
    ('l_free', lambda run: run['params']['l_free']),
    # Alcance máximo de los impactos que marcan ocupado (∞ si no se guardó).
    ('Alcance ocupado (m)', lambda run: str(
        run['params'].get('occ_max_range', float('inf'))).replace('inf', '∞')),
    # Ejecución de la que vienen los datos (reproducciones de a2_replay.py).
    ('Datos de', lambda run: os.path.basename(run.get('replayed_from', ''))
     or 'propios'),
    ('Orden lidar', lambda run: run['params']['lidar_order']),
    ('Fin', lambda run: run['end_reason']),
    ('t sim (s)', lambda run: run['sim_time_s']),
    ('Área (m²)', lambda run: run['known_area_m2']),
    ('t al 90 % (s)', lambda run: time_to_fraction(run['coverage'], 0.9)),
    ('Recorrido (m)', lambda run: run['distance_m']),
    ('Cambios de pared (int./ext.)', lambda run: (
        '{interior}/{exterior}'.format(**run['wall_loops'])
        if 'wall_loops' in run else None)),
    # Criterio de vuelta completa: cierre por posición o umbral de giro
    # acumulado (360° si no se indica).
    ('Vuelta completa', lambda run: 'cierre' if run['params'].get('loop_closure')
     else f"{run['params'].get('wall_loop_turn', 360):g}°"
     if 'wall_loops' in run else None),
    ('Barridos corregidos', lambda run: (
        f"{run['matcher']['corrected']}/{run['matcher']['calls']}"
        if run.get('matcher') else None)),
]


def load_runs(folders):
    '''El map.json de cada carpeta que lo tenga, con la carpeta en
    run['folder'].'''
    runs = []
    for folder in folders:
        path = os.path.join(folder, 'map.json')
        if os.path.isfile(path):
            with open(path, encoding='utf-8') as f:
                run = json.load(f)
            run['folder'] = folder
            runs.append(run)
    return runs


def write_tables(runs, out):
    headers = [title for title, _ in COLUMNS]
    rows = [['' if value is None else value
             for value in (get(run) for _, get in COLUMNS)]
            for run in runs]

    with open(os.path.join(out, 'tabla_resultados.csv'), 'w', newline='',
              encoding='utf-8') as f:
        writer = csv.writer(f, delimiter=';')
        writer.writerow(headers)
        writer.writerows(rows)

    with open(os.path.join(out, 'tabla_resultados.md'), 'w',
              encoding='utf-8') as f:
        f.write('| ' + ' | '.join(headers) + ' |\n')
        f.write('|' + '---|' * len(headers) + '\n')
        for row in rows:
            f.write('| ' + ' | '.join(str(value) for value in row) + ' |\n')


def plot_coverage(runs, out):
    fig, ax = plt.subplots(figsize=(7, 4))
    for run in runs:
        coverage = np.array(run['coverage'], dtype=float)    # (t, área)
        if len(coverage):
            ax.plot(coverage[:, 0], coverage[:, 1], label=run['name'])
    ax.set_xlabel('Tiempo de simulación (s)')
    ax.set_ylabel('Área conocida (m²)')
    ax.set_title('Curva de cobertura')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'cobertura.png'), dpi=150)
    plt.close(fig)


def crop_to_known(image, margin=15):
    '''Recortar la imagen de un mapa a la zona que no es gris desconocido.'''
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    known = np.abs(gray.astype(int) - UNKNOWN_GRAY) > 3
    if not known.any():
        return image
    rows, cols = np.nonzero(known)
    return image[max(rows.min() - margin, 0):rows.max() + margin,
                 max(cols.min() - margin, 0):cols.max() + margin]


def map_tile(run):
    '''map_traj.png de una ejecución, recortado y escalado, con su nombre
    encima. None si la ejecución no tiene imagen.'''
    image = cv2.imread(os.path.join(run['folder'], 'map_traj.png'))
    if image is None:
        return None
    image = crop_to_known(image)
    scale = TILE / max(image.shape[:2])
    image = cv2.resize(image, None, fx=scale, fy=scale,
                       interpolation=cv2.INTER_NEAREST)
    tile = np.full((TILE + TILE_TITLE, TILE, 3), 255, np.uint8)
    tile[TILE_TITLE:TILE_TITLE + image.shape[0], :image.shape[1]] = image
    cv2.putText(tile, run['name'][:40], (5, 20), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (0, 0, 0), 1)
    return tile


def save_mosaic(runs, out, columns=3):
    tiles = [tile for tile in map(map_tile, runs) if tile is not None]
    if not tiles:
        return
    columns = min(columns, len(tiles))
    while len(tiles) % columns:                   # completar la última fila
        tiles.append(np.full_like(tiles[0], 255))
    rows = [np.hstack(tiles[i:i + columns])
            for i in range(0, len(tiles), columns)]
    cv2.imwrite(os.path.join(out, 'mapas.png'), np.vstack(rows))


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('--dir', default=os.path.join(PROJECT_ROOT, 'maps'),
                        help='carpeta con una subcarpeta por ejecución')
    parser.add_argument('--runs', nargs='*', help='ejecuciones concretas')
    parser.add_argument('--out', default=None,
                        help='carpeta de salida (por defecto <dir>/report)')
    args = parser.parse_args()

    folders = args.runs or sorted(path for path in glob.glob(
        os.path.join(args.dir, '*')) if os.path.isdir(path))
    runs = load_runs(folders)
    if not args.runs:
        # Omitir las copias de otra ejecución (maps/final) y las
        # reproducciones de a2_replay.py.
        runs = [run for run in runs
                if 'copied_from' not in run and 'replayed_from' not in run]
    if not runs:
        raise SystemExit(f'no hay ejecuciones con map.json en {args.dir}')

    out = args.out or os.path.join(args.dir, 'report')
    os.makedirs(out, exist_ok=True)
    write_tables(runs, out)
    plot_coverage(runs, out)
    save_mosaic(runs, out)

    print(f'*** {len(runs)} ejecuciones -> {out}')
    for name in ('tabla_resultados.md', 'tabla_resultados.csv',
                 'cobertura.png', 'mapas.png'):
        print('   ', os.path.join(out, name))


if __name__ == '__main__':
    main()
