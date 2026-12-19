'''
a2_evaluate.py

Evaluación de los mapas frente a la escena real, para la memoria. Es un
análisis posterior sobre los ficheros guardados: no se ejecuta durante la
simulación, no lee la pose del robot y tampoco usa la pose inicial de la
escena.

1. Verdad del terreno: la vista cenital de la escena
   (docs/evidencias/escena_cenital.png, de scripts/a2_scene_topview.py:
   1 px = 1 cm, centrada en el origen del mundo). Obstáculo = paredes
   (blanco puro) y objetos (color saturado u oscuro); el resto es suelo.
2. Registro: transformación rígida mapa -> mundo que maximiza la media de
   exp(-D²/2σ²) en las celdas ocupadas del mapa, con D la distancia al
   obstáculo real más cercano (el mismo likelihood field que el scan
   matching, a2/scan_matching.py). Se buscan las 4 orientaciones que
   alinean la dirección dominante de las paredes del mapa con los ejes de
   la escena, en una rejilla gruesa y después fina.
3. Métricas, con el mapa registrado:
   - precisión: % de celdas ocupadas a menos de 7.5 cm de un obstáculo real
     (1.5 celdas de 5 cm);
   - celdas fantasma: % de celdas ocupadas a más de 10 cm (paredes dobles,
     copias desplazadas del mapa);
   - cobertura de paredes: % de los píxeles de pared real con una celda
     ocupada a menos de 7.5 cm.
   Y una figura por mapa (evaluacion_<nombre>.png): paredes y objetos reales
   en gris; celdas ocupadas en verde si caen sobre un obstáculo real y en
   rojo si son fantasma.
4. Origen de las celdas fantasma, si la carpeta tiene scan_poses.npz (de
   scripts/a2_replay.py): con los barridos en bruto y la pose con la que se
   integró cada uno, qué impactos cayeron en celdas fantasma, a qué
   distancia y en qué momento (origen_<nombre>.md). En la figura se dibuja
   la trayectoria, en magenta donde los barridos marcaron celdas fantasma.
   Sin scan_poses.npz se dibuja la trayectoria de map.npz, de azul (inicio)
   a rojo (final).

También genera, con --evolution, la evolución de un mapa por diferencias
entre capturas (snapshots/): negro lo que ya había en la primera captura y
un color por cada intervalo siguiente.

Uso:
    python scripts/a2_evaluate.py maps/prueba4_alterna maps/a5_nocorr \\
        --out docs/evidencias/paredes_dobles
    python scripts/a2_evaluate.py maps/final --evolution 480 600 900 \\
        --out docs/evidencias/paredes_dobles

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import argparse
import json
import math
import os

import cv2
import numpy as np

from a2.lidar import hokuyo_to_points

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCENE = os.path.join(PROJECT_ROOT, 'docs', 'evidencias', 'escena_cenital.png')
SCENE_PX = 0.01            # m por píxel de la vista cenital
ON_OBSTACLE = 0.075        # m: celda "sobre un obstáculo real"
PHANTOM = 0.10             # m: celda fantasma
SIGMA = 0.05               # m, anchura del likelihood field del registro
OCC_LOGODDS = math.log(0.65 / 0.35)   # mismo umbral que OCC_PROB


# --- Verdad del terreno -------------------------------------------------------
def scene_masks(path=SCENE):
    '''(obstáculos, paredes) de la vista cenital, como máscaras bool con la
    fila 0 arriba (y máxima).'''
    image = cv2.imread(path)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    walls = (image.min(axis=2) >= 245)
    saturated = hsv[:, :, 1] > 60
    dark = (hsv[:, :, 2] < 150) & (hsv[:, :, 2] > 40)      # sofá; no el exterior
    return walls | saturated | dark, walls


def distance_to(mask):
    '''Distancia (m) de cada píxel al píxel True más cercano.'''
    return cv2.distanceTransform((~mask).astype(np.uint8), cv2.DIST_L2, 5) * SCENE_PX


def to_scene_pixels(points):
    '''Metros del mundo -> (columna, fila) de la vista cenital.'''
    return np.column_stack((points[:, 0] / SCENE_PX + SHAPE[1] / 2,
                            SHAPE[0] / 2 - points[:, 1] / SCENE_PX))


def lookup(field, points, outside):
    px = np.rint(to_scene_pixels(points)).astype(int)
    ok = ((px[:, 0] >= 0) & (px[:, 0] < field.shape[1])
          & (px[:, 1] >= 0) & (px[:, 1] < field.shape[0]))
    out = np.full(len(points), outside, dtype=float)
    out[ok] = field[px[ok, 1], px[ok, 0]]
    return out


# --- Mapa -----------------------------------------------------------------------
def occupied_points(folder):
    '''Centros (x, y) en metros, marco del mapa, de las celdas ocupadas.'''
    data = np.load(os.path.join(folder, 'map.npz'))
    occupied = data['observed'] & (data['logodds'] > OCC_LOGODDS)
    iy, ix = np.nonzero(occupied)
    res = float(data['resolution'])
    return np.column_stack(((ix + 0.5) * res + data['origin'][0],
                            (iy + 0.5) * res + data['origin'][1])), res


def _run_info(folder):
    with open(os.path.join(folder, 'map.json'), encoding='utf-8') as f:
        return json.load(f)


def phantom_sources(folder, phantom, origin, res):
    '''Impactos de cada barrido que cayeron en celdas fantasma.

    phantom: máscara del mapa (filas = iy) con las celdas fantasma.
    Devuelve (poses de los barridos en el marco del mapa, impactos fantasma
    por barrido, informe en Markdown), o None sin scan_poses.npz.'''
    path = os.path.join(folder, 'scan_poses.npz')
    if not os.path.isfile(path):
        return None
    with open(os.path.join(folder, 'map.json'), encoding='utf-8') as f:
        run = json.load(f)
    params = run['params']
    log = np.load(os.path.join(run.get('replayed_from', folder), 'raw_log.npz'))
    poses = np.load(path)['poses']
    times = log['times'][log['scan_steps']]
    max_range = params.get('occ_max_range', math.inf)
    per_scan, ranges, on_phantom = [], [], []
    for (x, y, theta), scan in zip(poses, log['scans']):
        points, hit = hokuyo_to_points(scan, params['lidar_order'])
        distance = np.hypot(points[:, 0], points[:, 1])
        used = hit & (distance < max_range)       # los que marcaron ocupado
        c, s = math.cos(theta), math.sin(theta)
        px, py = points[used, 0], points[used, 1]
        ix = np.floor((x + c * px - s * py - origin[0]) / res).astype(int)
        iy = np.floor((y + s * px + c * py - origin[1]) / res).astype(int)
        inside = (ix >= 0) & (iy >= 0) & (ix < phantom.shape[1]) & (iy < phantom.shape[0])
        flags = np.zeros(len(ix), bool)
        flags[inside] = phantom[iy[inside], ix[inside]]
        per_scan.append(int(flags.sum()))
        ranges.append(distance[used])
        on_phantom.append(flags)
    ranges, on_phantom = np.concatenate(ranges), np.concatenate(on_phantom)
    per_scan = np.array(per_scan)

    lines = ['Impactos que marcaron una celda como ocupada, según la distancia:',
             '', '| Distancia (m) | Impactos | En celdas fantasma | % fantasma |',
             '|---|---|---|---|']
    for lo in range(0, 5):
        sel = (ranges >= lo) & (ranges < lo + 1)
        if sel.any():
            lines.append(f'| {lo}–{lo + 1} | {sel.sum()} | {on_phantom[sel].sum()} '
                         f'| {100 * on_phantom[sel].mean():.1f} |')
    lines += ['', 'Impactos en celdas fantasma por intervalo de 60 s (solo los '
              'intervalos con alguno):', '', '| t (s) | Impactos fantasma | '
              'Barridos con ≥ 5 |', '|---|---|---|']
    for t0 in range(0, int(times.max()) + 60, 60):
        sel = (times >= t0) & (times < t0 + 60)
        if per_scan[sel].sum():
            lines.append(f'| {t0}–{t0 + 60} | {per_scan[sel].sum()} | '
                         f'{(per_scan[sel] >= 5).sum()} |')
    return poses, per_scan, '\n'.join(lines) + '\n'


def dominant_angle(points, res):
    '''Dirección dominante de las paredes del mapa (rad), por Hough.'''
    cells = np.rint((points - points.min(axis=0)) / res).astype(int)
    image = np.zeros(cells.max(axis=0)[::-1] + 1, np.uint8)
    image[cells[:, 1], cells[:, 0]] = 255
    lines = cv2.HoughLines(image, 1, np.pi / 720, 30)
    return float(lines[0][0][1]) - math.pi / 2 if lines is not None else 0.0


def transform(points, pose):
    x, y, theta = pose
    c, s = math.cos(theta), math.sin(theta)
    return points @ np.array([[c, s], [-s, c]]) + (x, y)


def register(points, res, field):
    '''Pose (x, y, θ) del marco del mapa en el mundo.'''
    score = lambda pose: np.exp(-lookup(field, transform(points, pose), 1.0) ** 2
                                / (2 * SIGMA ** 2)).mean()
    base = -dominant_angle(points, res)
    center = points.mean(axis=0)
    best = (-1.0, None)
    for k in range(4):                         # 4 orientaciones posibles
        for dth in np.radians(np.arange(-3, 3.01, 0.5)):
            theta = base + k * math.pi / 2 + dth
            c, s = math.cos(theta), math.sin(theta)
            # Trasladar para que el centro de las celdas caiga cerca del
            # centro de la escena y buscar alrededor.
            rx, ry = c * center[0] - s * center[1], s * center[0] + c * center[1]
            for tx in np.arange(-0.6, 0.61, 0.1):
                for ty in np.arange(-0.6, 0.61, 0.1):
                    pose = (tx - rx, ty - ry, theta)
                    value = score(pose)
                    if value > best[0]:
                        best = (value, pose)
    for step_xy, step_th in ((0.02, math.radians(0.2)), (0.005, math.radians(0.05))):
        x0, y0, t0 = best[1]
        for dx in np.arange(-3, 4) * step_xy:
            for dy in np.arange(-3, 4) * step_xy:
                for dth in np.arange(-3, 4) * step_th:
                    pose = (x0 + dx, y0 + dy, t0 + dth)
                    value = score(pose)
                    if value > best[0]:
                        best = (value, pose)
    return best[1]


def evaluate(folder, obstacles, walls, out):
    points, res = occupied_points(folder)
    to_obstacle = distance_to(obstacles)
    pose = register(points, res, to_obstacle)
    world = transform(points, pose)
    d = lookup(to_obstacle, world, np.inf)
    # Cobertura: píxeles de pared con una celda ocupada cerca.
    occupied_image = np.zeros(walls.shape, bool)
    px = np.rint(to_scene_pixels(world)).astype(int)
    ok = ((px[:, 0] >= 0) & (px[:, 0] < walls.shape[1])
          & (px[:, 1] >= 0) & (px[:, 1] < walls.shape[0]))
    occupied_image[px[ok, 1], px[ok, 0]] = True
    near_map = distance_to(occupied_image) < ON_OBSTACLE
    name = os.path.basename(os.path.normpath(folder))
    result = {
        'name': name,
        'occupied_cells': int(len(points)),
        'precision_pct': round(100 * float((d <= ON_OBSTACLE).mean()), 1),
        'phantom_pct': round(100 * float((d > PHANTOM).mean()), 1),
        'phantom_cells': int((d > PHANTOM).sum()),
        'wall_coverage_pct': round(100 * float(near_map[walls].mean()), 1),
        'registration': [round(pose[0], 3), round(pose[1], 3),
                         round(math.degrees(pose[2]), 2)],
        # Veces que una celda ocupada dejó de estarlo (solo en las
        # reproducciones de a2_replay.py).
        'erased_events': _run_info(folder).get('erased', {}).get('events'),
        'erased_by_ray': _run_info(folder).get('erased', {}).get('by_ray'),
    }
    image = np.full(walls.shape + (3,), 255, np.uint8)
    image[obstacles] = (190, 190, 190)
    radius = max(1, int(round(res / SCENE_PX / 2)))
    for (cx, cy), dist in zip(px, d):
        color = (0, 160, 0) if dist <= ON_OBSTACLE else (
            (0, 0, 255) if dist > PHANTOM else (0, 200, 255))
        cv2.circle(image, (int(cx), int(cy)), radius, color, -1)

    # Máscara de las celdas fantasma, en celdas del mapa.
    data = np.load(os.path.join(folder, 'map.npz'))
    origin = data['origin']
    cells = np.floor((points - origin) / res).astype(int)
    phantom = np.zeros(data['logodds'].shape, bool)
    phantom[cells[d > PHANTOM, 1], cells[d > PHANTOM, 0]] = True
    sources = phantom_sources(folder, phantom, origin, res)
    if sources is not None:
        poses, per_scan, report = sources
        track = np.rint(to_scene_pixels(transform(poses[:, :2], pose))).astype(int)
        for k in range(1, len(track)):
            color = (255, 0, 255) if per_scan[k] >= 5 else (200, 120, 0)
            cv2.line(image, tuple(track[k - 1]), tuple(track[k]), color, 2)
        with open(os.path.join(out, f'origen_{name}.md'), 'w', encoding='utf-8') as f:
            f.write(f'# Origen de las celdas fantasma: {name}\n\n' + report)
        result['phantom_hits'] = int(per_scan.sum())
    else:
        # Trayectoria estimada guardada en el mapa, coloreada por orden:
        # azul al principio, rojo al final.
        trajectory = data['trajectory']
        track = np.rint(to_scene_pixels(transform(trajectory[:, :2], pose))).astype(int)
        for k in range(1, len(track)):
            level = np.uint8([[int(255 * k / len(track))]])
            color = cv2.applyColorMap(level, cv2.COLORMAP_JET)[0, 0].tolist()
            cv2.line(image, tuple(track[k - 1]), tuple(track[k]), color, 2)
    cv2.putText(image, f"{name}: precision {result['precision_pct']} %, "
                f"fantasma {result['phantom_pct']} %, paredes "
                f"{result['wall_coverage_pct']} %", (10, image.shape[0] - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.imwrite(os.path.join(out, f'evaluacion_{name}.png'), image)
    return result


# --- Evolución por diferencias entre capturas -------------------------------------
COLORS = [(0, 0, 255), (255, 0, 0), (0, 160, 0), (0, 140, 255)]


def evolution(folder, times, out):
    '''Negro: ocupado en la primera captura; color i: nuevo en el intervalo i.
    Las capturas se recortan distinto, así que se alinean con la última.'''
    shots = [cv2.imread(os.path.join(folder, 'snapshots', f't{t:04d}.png'))
             for t in times]
    black = [shot.max(axis=2) < 60 for shot in shots]
    height = max(b.shape[0] for b in black) + 12
    width = max(b.shape[1] for b in black) + 12

    def place(mask, dy, dx):
        canvas = np.zeros((height, width), bool)
        canvas[6 + dy:6 + dy + mask.shape[0], 6 + dx:6 + dx + mask.shape[1]] = mask
        return canvas

    reference = place(black[-1], 0, 0)
    aligned = []
    for mask in black:
        shifts = [(dy, dx) for dy in range(-6, 7) for dx in range(-6, 7)]
        dy, dx = max(shifts, key=lambda s: (place(mask, *s) & reference).sum())
        aligned.append(place(mask, dy, dx))
    image = np.full((height, width, 3), 255, np.uint8)
    seen = np.zeros((height, width), bool)
    for i, mask in enumerate(aligned):
        image[mask & ~seen] = (0, 0, 0) if i == 0 else COLORS[(i - 1) % len(COLORS)]
        seen |= mask
    image = cv2.resize(image, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
    legend = f't={times[0]} s: negro; ' + '; '.join(
        f'{times[i - 1]}-{times[i]} s: {"rojo azul verde naranja".split()[(i - 1) % 4]}'
        for i in range(1, len(times)))
    cv2.putText(image, legend, (10, image.shape[0] - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    name = os.path.basename(os.path.normpath(folder))
    path = os.path.join(out, f'evolucion_{name}.png')
    cv2.imwrite(path, image)
    return path


def main():
    global SHAPE
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('runs', nargs='+', help='carpetas de ejecuciones')
    parser.add_argument('--out', required=True, help='carpeta de salida')
    parser.add_argument('--scene', default=SCENE, help='vista cenital')
    parser.add_argument('--evolution', type=int, nargs='+', default=None,
                        help='solo la evolución entre estas capturas (s)')
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)

    if args.evolution:
        for folder in args.runs:
            print('***', evolution(folder, args.evolution, args.out))
        return

    obstacles, walls = scene_masks(args.scene)
    SHAPE = walls.shape
    results = [evaluate(folder, obstacles, walls, args.out) for folder in args.runs]
    headers = ['Ejecución', 'Celdas ocupadas', 'Precisión (%)', 'Fantasma (%)',
               'Celdas fantasma', 'Cobertura de paredes (%)',
               'Celdas ocupadas borradas']
    keys = ['name', 'occupied_cells', 'precision_pct', 'phantom_pct',
            'phantom_cells', 'wall_coverage_pct', 'erased_events']
    with open(os.path.join(args.out, 'evaluacion.md'), 'w', encoding='utf-8') as f:
        f.write('| ' + ' | '.join(headers) + ' |\n|' + '---|' * len(headers) + '\n')
        for r in results:
            f.write('| ' + ' | '.join('—' if r[k] is None else str(r[k])
                                      for k in keys) + ' |\n')
        # Borrados por tipo de rayo (reproducciones de a2_replay.py).
        with_rays = [r for r in results if r['erased_by_ray']]
        if with_rays:
            f.write('\nCeldas ocupadas borradas, por el primer tipo de rayo que '
                    'las cruza (entre paréntesis: % a menos de 10 cm del extremo '
                    'del haz, es decir, la celda de la superficie):\n\n'
                    '| Ejecución | Impacto cercano | Sin impacto | Impacto lejano |\n'
                    '|---|---|---|---|\n')
            for r in with_rays:
                cells = []
                for ray in ('impacto cercano', 'sin impacto', 'impacto lejano'):
                    d = r['erased_by_ray'].get(ray)
                    cells.append(f"{d['events']} ({d['within_10cm_pct']:g} %)"
                                 if d else '0')
                f.write(f"| {r['name']} | " + ' | '.join(cells) + ' |\n')
    with open(os.path.join(args.out, 'evaluacion.json'), 'w', encoding='utf-8') as f:
        json.dump(results, f, indent=2, ensure_ascii=False)
    for r in results:
        print(r)


SHAPE = (0, 0)              # tamaño de la vista cenital (lo fija main)

if __name__ == '__main__':
    main()
