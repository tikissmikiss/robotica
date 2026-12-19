'''
a2_scene_topview.py

Vista cenital de la escena abierta en CoppeliaSim, para compararla con los
mapas en la memoria (docs/PLAN_A2.md, 0.3 paso 6).

Crea un sensor de visión ortográfico temporal a 10 m de altura mirando hacia
abajo, arranca la simulación un paso para renderizarlo, guarda la imagen y
borra el sensor (la escena guardada no cambia). No lee la pose del robot:
es una foto de la escena, que no usa ningún algoritmo de la práctica.

Imagen con x hacia la derecha e y hacia arriba (marco del mundo), centrada
en el origen, de 11 x 5.6 m (la escena mide 10 x 5 m).

Uso: python scripts/a2_scene_topview.py [docs/evidencias/escena_cenital.png]

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math
import sys

import cv2
import numpy as np

from core import Coppelia

WIDTH, HEIGHT = 1100, 560        # px
VIEW_WIDTH = 11.0                # m que cubre el ancho de la imagen
HEIGHT_ABOVE = 10.0              # m de altura del sensor


def main(out='docs/evidencias/escena_cenital.png'):
    coppelia = Coppelia()
    sim = coppelia.sim
    # Opciones: 1 = se renderiza bajo demanda (handleVisionSensor);
    # 4 = no aparece en las vistas. Sin la opción 2, es ortográfico.
    sensor = sim.createVisionSensor(
        1 | 4, [WIDTH, HEIGHT, 0, 0],
        [0.01, 20.0, VIEW_WIDTH, 0.1, 0.1, 0.1, 0.5, 0.5, 0.5, 0, 0])
    try:
        sim.setObjectPosition(sensor, -1, [0.0, 0.0, HEIGHT_ABOVE])
        sim.setObjectOrientation(sensor, -1, [math.pi, 0.0, 0.0])
        sim.setStepping(True)
        coppelia.start_simulation()
        try:
            sim.step()
            sim.handleVisionSensor(sensor)
            data, resolution = sim.getVisionSensorImg(sensor)
        finally:
            coppelia.stop_simulation()
            sim.setStepping(False)
    finally:
        sim.removeObjects([sensor])

    image = np.frombuffer(data, np.uint8).reshape(resolution[1], resolution[0], 3)
    # El sensor mira hacia abajo girado 180° en x: la imagen sale girada
    # 180° respecto al marco del mundo.
    image = cv2.cvtColor(np.flipud(image), cv2.COLOR_RGB2BGR)
    image = cv2.rotate(image, cv2.ROTATE_180)
    cv2.imwrite(out, image)
    print(f'*** vista cenital guardada en {out}')


if __name__ == '__main__':
    main(*sys.argv[1:])
