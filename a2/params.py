'''
params.py

Todos los parámetros ajustables de la práctica A2, en un único sitio.

La justificación de cada valor está en docs/PLAN_A2.md (secciones 4 y 11).
La tabla de parámetros de la memoria debe copiarse de este fichero.
Algunos también se pueden cambiar desde la línea de comandos de
scripts/a2_mapping.py (ver --help).

Copyright (C) 2026 Andres Chen Luo, Jose Herce Preciado
Licencia GPL-3.0-or-later (ver a2/__init__.py).
'''

import math

# --- Robot Pioneer 3-DX (medido en la escena, docs/PLAN_A2.md sec. 3) ------
WHEEL_RADIUS = 0.0975        # m
WHEEL_BASE = 0.331           # m, distancia entre las dos ruedas
AXLE_OFFSET = 0.0445         # m, el eje de las ruedas está por delante del
                             # origen del robot (que es donde va el lidar)

# --- Lidar Hokuyo ------------------------------------------------------------
LIDAR_FOV = math.radians(240)    # campo de visión total
LIDAR_MAX_RANGE = 5.0            # m, los haces sin impacto devuelven ~5 m
LIDAR_MIN_RANGE = 0.05           # m, las lecturas más cortas se descartan

# --- Mapa de ocupación (log-odds) ---------------------------------------------
MAP_SIZE = 30.0              # m de lado, centrado en la pose inicial
MAP_RESOLUTION = 0.05        # m por celda
L_OCC = 0.85                 # suma por cada impacto (p ≈ 0.70)
L_FREE = -0.4                # suma por cada celda atravesada (p ≈ 0.40)
L_MIN, L_MAX = -5.0, 5.0     # recorte para que las celdas no se saturen
FREE_PROB = 0.35             # p < FREE_PROB  -> celda libre
OCC_PROB = 0.65              # p > OCC_PROB   -> celda ocupada
SCAN_MIN_MOVE = 0.05         # m    } solo se integra un barrido si el robot
SCAN_MIN_TURN = math.radians(3)  #  } se ha movido o girado al menos esto

# --- Controlador (a2/controller.py) -------------------------------------------
FORWARD_SPEED = 0.15         # m/s en AVANZAR
WANDER_TURN_MAX = 0.3        # rad/s } vagar en AVANZAR: cada WANDER_PERIOD s
WANDER_PERIOD = (2.0, 5.0)   # s     } (al azar) se elige un giro al azar en
                             #         ±WANDER_TURN_MAX
WALL_FOUND_FRONT = 0.5       # m  } AVANZAR -> SEGUIR_PARED si hay un obstáculo
WALL_FOUND_SIDE = 0.25       # m  } delante o a un lado a menos de esto
MAX_LINEAR_ACCEL = 0.3       # m/s²   } suavizado: lo que pueden cambiar por
MAX_ANGULAR_ACCEL = 1.5      # rad/s² } segundo la velocidad lineal y la de giro
