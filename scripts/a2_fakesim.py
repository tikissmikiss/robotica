"""
a2_fakesim.py

Simulador 2D FALSO para probar el código de la A2 sin CoppeliaSim.
NO sustituye a las pruebas en CoppeliaSim ni sirve para la memoria: la física
es simplificada (sin deslizamiento) y el mundo no es la escena real.

- Mundo de 12 x 8 m con 3 habitaciones, puertas y 4 obstáculos redondos.
- Hokuyo (684 distancias, 240°, 5 m) y 16 sónares (1 m) por trazado de rayos.
- Cinemática diferencial (r = 0.0975, b = 0.331) y encoders; al chocar, el
  robot no avanza y los encoders tampoco.
- Sustituye Coppelia y P3DX dentro de scripts/a2_mapping.py y ejecuta su main()
  con los mismos argumentos. Al final imprime la pose real para compararla
  con la estimada (convertir con la pose inicial (1.0, -1.5, -150°)).

Uso: python scripts/a2_fakesim.py [--show] [--mode wall] [--seed 1]
Salida por defecto: <raíz del proyecto>/results/simulation_<AAAAMMDD_HHMMSS>/
(se puede cambiar con --out y --name). results/ está en .gitignore: son
pruebas de depuración, no resultados de la práctica.

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
"""
import math
import os
import sys

import numpy as np

RES = 0.01
R, B = 0.0975, 0.331


def make_world():
    # Mundo de 12 x 8 m centrado en el origen, 3 habitaciones con puertas.
    W, H = 12.0, 8.0
    n_x, n_y = int(W / RES), int(H / RES)
    occ = np.zeros((n_y, n_x), bool)
    ox, oy = -W / 2, -H / 2

    def rect(x0, y0, x1, y1):
        c0, c1 = int((x0 - ox) / RES), int((x1 - ox) / RES)
        r0, r1 = int((y0 - oy) / RES), int((y1 - oy) / RES)
        occ[max(r0, 0):r1, max(c0, 0):c1] = True

    t = 0.1
    rect(-6, -4, 6, -4 + t); rect(-6, 4 - t, 6, 4)
    rect(-6, -4, -6 + t, 4); rect(6 - t, -4, 6, 4)
    # pared vertical x=-1 con puerta en y in [1, 2]
    rect(-1, -4, -1 + t, 1); rect(-1, 2, -1 + t, 4)
    # pared horizontal y=0.5 a la izquierda, puerta x in [-4,-3]
    rect(-6, 0.5, -4, 0.5 + t); rect(-3, 0.5, -1, 0.5 + t)
    # pared vertical x=3 con puerta y in [-3,-2]
    rect(3, -4, 3 + t, -3); rect(3, -2, 3 + t, 4)
    # obstáculos
    for cx, cy, rr in ((1.5, 1.5, 0.3), (-3.5, 2.5, 0.25), (4.5, 2.0, 0.4),
                       (-2.5, -2.0, 0.3)):
        yy, xx = np.ogrid[:n_y, :n_x]
        occ |= ((xx * RES + ox - cx) ** 2 + (yy * RES + oy - cy) ** 2) < rr ** 2
    return occ, (ox, oy)


class World:
    def __init__(self, pose=(1.0, -1.5, math.radians(-150))):
        self.occ, self.o = make_world()
        self.x, self.y, self.th = pose
        self.ql = self.qr = 0.0
        self.wr = self.wl = 0.0
        self.t = 0.0
        self.dt = 0.05
        self.collisions = 0

    def hit(self, x, y):
        c = int((x - self.o[0]) / RES); r = int((y - self.o[1]) / RES)
        if r < 0 or c < 0 or r >= self.occ.shape[0] or c >= self.occ.shape[1]:
            return True
        return self.occ[r, c]

    def collides(self, x, y, rad=0.22):
        for a in np.linspace(0, 2 * math.pi, 16, endpoint=False):
            if self.hit(x + rad * math.cos(a), y + rad * math.sin(a)):
                return True
        return self.hit(x, y)

    def raycast(self, x, y, angles, max_r):
        steps = np.arange(0, max_r, RES)
        xs = x + np.cos(angles)[:, None] * steps[None, :]
        ys = y + np.sin(angles)[:, None] * steps[None, :]
        c = ((xs - self.o[0]) / RES).astype(int)
        r = ((ys - self.o[1]) / RES).astype(int)
        inside = (r >= 0) & (c >= 0) & (r < self.occ.shape[0]) & (c < self.occ.shape[1])
        h = np.ones_like(inside)
        h[inside] = self.occ[r[inside], c[inside]]
        first = np.where(h.any(axis=1), h.argmax(axis=1), len(steps))
        d = np.where(first < len(steps), steps[np.minimum(first, len(steps) - 1)], max_r)
        return d

    def step(self):
        vl, vr = self.wl * R, self.wr * R
        v, w = (vr + vl) / 2, (vr - vl) / B
        nth = self.th + w * self.dt
        nx = self.x + v * math.cos(self.th + w * self.dt / 2) * self.dt
        ny = self.y + v * math.sin(self.th + w * self.dt / 2) * self.dt
        if self.collides(nx, ny):
            self.collisions += 1
            # atascado: no avanza; las ruedas tampoco (motor bloqueado)
            if not self.collides(self.x, self.y):
                self.th = nth
                self.ql += -w * B / 2 / R * self.dt
                self.qr += w * B / 2 / R * self.dt
        else:
            self.x, self.y, self.th = nx, ny, nth
            self.ql += self.wl * self.dt
            self.qr += self.wr * self.dt
        self.t += self.dt


class FakeSim:
    def __init__(self, world):
        self.w = world
        self.running = False

    def getSimulationTime(self): return self.w.t
    def getJointPosition(self, h):
        q = self.w.ql if h == 'L' else self.w.qr
        return (q + math.pi) % (2 * math.pi) - math.pi
    def setStepping(self, v): pass
    def step(self): self.w.step()


class FakeCoppelia:
    world = None
    def __init__(self):
        self.sim = FakeSim(FakeCoppelia.world)
    def start_simulation(self): self.sim.running = True
    def stop_simulation(self): self.sim.running = False
    def is_running(self): return self.sim.running


SONAR = np.radians([90, 50, 30, 10, -10, -30, -50, -90, -90, -130, -150, -170, 170, 150, 130, 90])


class FakeP3DX:
    def __init__(self, sim, robot_id, use_camera=False, use_lidar=False):
        self.sim = sim
        self.left_motor, self.right_motor = 'L', 'R'
    def set_wheel_velocities(self, w_r, w_l):
        self.sim.w.wr, self.sim.w.wl = w_r, w_l
    def get_sonar(self):
        w = self.sim.w
        d = w.raycast(w.x, w.y, w.th + SONAR, 1.2) - 0.2
        return list(np.clip(d, 0.0, 1.0))
    def get_lidar(self):
        w = self.sim.w
        k = np.arange(684)
        ang = -math.radians(120) + (k + 0.5) * math.radians(240) / 684
        d = w.raycast(w.x, w.y, w.th + ang, 5.0)
        d = d + np.random.normal(0, 0.005, d.shape)
        return list(np.minimum(d, 5.0))


SCRIPTS_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(SCRIPTS_DIR)
RESULTS_DIR = os.path.join(PROJECT_ROOT, 'results')


def run(argv):
    from datetime import datetime
    argv = list(argv)
    # Por defecto: <raíz del proyecto>/results/simulation_<fecha_hora>/
    if '--out' not in argv:
        argv += ['--out', os.path.relpath(RESULTS_DIR)]
    if '--name' not in argv:
        argv += ['--name', f'simulation_{datetime.now():%Y%m%d_%H%M%S}']
    sys.path.insert(0, SCRIPTS_DIR)
    import a2_mapping
    FakeCoppelia.world = World()
    a2_mapping.Coppelia = FakeCoppelia
    a2_mapping.P3DX = FakeP3DX
    a2_mapping.main(argv)
    w = FakeCoppelia.world
    print('collisions(steps):', w.collisions, 'true final pose', round(w.x, 2), round(w.y, 2), round(math.degrees(w.th)))


if __name__ == '__main__':
    run(sys.argv[1:])
