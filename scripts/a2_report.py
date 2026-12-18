'''
a2_report.py

Genera el material de resultados para la memoria a partir de las
ejecuciones guardadas por scripts/a2_mapping.py (cada una con su map.json):

- tabla_resultados.md y tabla_resultados.csv: parámetros y métricas.
- cobertura.png: área conocida frente a tiempo de simulación de todas las
  ejecuciones (curva de cobertura).
- mapas.png: mosaico con el map_traj.png de cada ejecución, recortado.

Uso (desde la raíz del repo):
    python scripts/a2_report.py                       # lee maps/, escribe maps/report/
    python scripts/a2_report.py --runs maps/explore_005 maps/wall_400
    python scripts/a2_report.py --dir results --out results/report   # pruebas del simulador falso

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
import numpy as np

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

COLUMNS = [
    ('Ejecución', lambda d: d['name']),
    ('Modo', lambda d: d['params'].get('mode')),
    ('Celda (m)', lambda d: d['params'].get('res')),
    ('l_occ', lambda d: d['params'].get('l_occ')),
    ('l_free', lambda d: d['params'].get('l_free')),
    ('Radio infl. (m)', lambda d: d['params'].get('robot_radius')),
    ('Orden lidar', lambda d: d['params'].get('lidar_order')),
    ('Fin', lambda d: d['end_reason']),
    ('t sim (s)', lambda d: d['sim_time_s']),
    ('Área (m²)', lambda d: d['known_area_m2']),
    ('Recorrido (m)', lambda d: d['distance_m']),
    ('Objetivos', lambda d: d['stats'].get('goals')),
    ('Replanif.', lambda d: d['stats'].get('replans')),
    ('Lista negra', lambda d: d['stats'].get('blacklisted')),
    ('Recuper.', lambda d: d['stats'].get('recoveries')),
    ('Salidas pared', lambda d: d['stats'].get('wall_exits')),
    ('Seguridad', lambda d: d['stats'].get('safety_overrides')),
    ('Fronteras rest.', lambda d: d.get('frontiers_left')),
]


def time_to_fraction(coverage, fraction):
    '''Tiempo en alcanzar `fraction` del área final.'''
    if not coverage:
        return None
    final = coverage[-1][1]
    for t, area in coverage:
        if area >= fraction * final:
            return t
    return None


def load_runs(paths):
    runs = []
    for p in paths:
        f = os.path.join(p, 'map.json')
        if os.path.isfile(f):
            with open(f, encoding='utf-8') as fh:
                d = json.load(fh)
            d['_dir'] = p
            runs.append(d)
    return runs


def write_tables(runs, out):
    headers = [c[0] for c in COLUMNS] + ['t al 90 % (s)']
    rows = []
    for d in runs:
        row = [c[1](d) for c in COLUMNS]
        row.append(time_to_fraction(d.get('coverage', []), 0.9))
        rows.append(['' if v is None else v for v in row])
    with open(os.path.join(out, 'tabla_resultados.csv'), 'w', newline='',
              encoding='utf-8') as fh:
        w = csv.writer(fh, delimiter=';')
        w.writerow(headers)
        w.writerows(rows)
    with open(os.path.join(out, 'tabla_resultados.md'), 'w',
              encoding='utf-8') as fh:
        fh.write('| ' + ' | '.join(headers) + ' |\n')
        fh.write('|' + '---|' * len(headers) + '\n')
        for r in rows:
            fh.write('| ' + ' | '.join(str(v) for v in r) + ' |\n')


def plot_coverage(runs, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 4))
    for d in runs:
        cov = np.array(d.get('coverage', []), dtype=float)
        if len(cov):
            ax.plot(cov[:, 0], cov[:, 1], label=d['name'])
    ax.set_xlabel('Tiempo de simulación (s)')
    ax.set_ylabel('Área conocida (m²)')
    ax.set_title('Curva de cobertura')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'cobertura.png'), dpi=150)
    plt.close(fig)


def crop_known(img, margin=15):
    '''Recortar la zona que no es gris uniforme (desconocido = 127).'''
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    mask = np.abs(gray.astype(int) - 127) > 3
    if not mask.any():
        return img
    ys, xs = np.nonzero(mask)
    return img[max(ys.min() - margin, 0):ys.max() + margin,
               max(xs.min() - margin, 0):xs.max() + margin]


def mosaic(runs, out, tile=400):
    tiles = []
    for d in runs:
        img = cv2.imread(os.path.join(d['_dir'], 'map_traj.png'))
        if img is None:
            continue
        img = crop_known(img)
        s = tile / max(img.shape[:2])
        img = cv2.resize(img, None, fx=s, fy=s,
                         interpolation=cv2.INTER_NEAREST)
        canvas = np.full((tile + 30, tile, 3), 255, np.uint8)
        canvas[30:30 + img.shape[0], :img.shape[1]] = img
        cv2.putText(canvas, d['name'][:40], (5, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        tiles.append(canvas)
    if not tiles:
        return
    cols = min(3, len(tiles))
    while len(tiles) % cols:
        tiles.append(np.full_like(tiles[0], 255))
    rows = [np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]
    cv2.imwrite(os.path.join(out, 'mapas.png'), np.vstack(rows))


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--dir', default=os.path.join(PROJECT_ROOT, 'maps'),
                   help='carpeta con una subcarpeta por ejecución')
    p.add_argument('--runs', nargs='*', help='ejecuciones concretas')
    p.add_argument('--out', default=None,
                   help='carpeta de salida (por defecto <dir>/report)')
    a = p.parse_args()
    paths = a.runs or sorted(d for d in glob.glob(os.path.join(a.dir, '*'))
                             if os.path.isdir(d))
    runs = load_runs(paths)
    if not runs:
        raise SystemExit(f'no hay ejecuciones con map.json en {a.dir}')
    out = a.out or os.path.join(a.dir, 'report')
    os.makedirs(out, exist_ok=True)
    write_tables(runs, out)
    plot_coverage(runs, out)
    mosaic(runs, out)
    print(f'*** {len(runs)} ejecuciones -> {out}')
    for f in ('tabla_resultados.md', 'tabla_resultados.csv', 'cobertura.png',
              'mapas.png'):
        print('   ', os.path.join(out, f))


if __name__ == '__main__':
    main()
