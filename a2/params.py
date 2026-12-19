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

# --- Corrección de la deriva, fase 3 (a2/scan_matching.py, a2/odometry.py) ----
# Scan matching contra el mapa: búsqueda en una rejilla de poses alrededor
# de la odometría (docs/PLAN_A2.md, guía 0.5), en dos niveles: gruesa y
# después fina alrededor del mejor candidato grueso (± un paso grueso).
MATCH_XY_SPAN = 0.10         # m    } x e y: ± MATCH_XY_SPAN en pasos de
MATCH_XY_STEP = 0.025        # m    } MATCH_XY_STEP
MATCH_TH_SPAN = math.radians(3.0)   # } giro: ± MATCH_TH_SPAN en pasos de
MATCH_TH_STEP = math.radians(0.5)   # } MATCH_TH_STEP
MATCH_FINE_XY_STEP = 0.005          # m   } pasos del nivel fino
MATCH_FINE_TH_STEP = math.radians(0.1)  # }
MATCH_SIGMA = 0.05           # m, anchura del likelihood field
MATCH_MIN_SCORE = 0.3        # media de S mínima para fiarse del encaje (0-1)
MATCH_MIN_GAIN = 0.0         # corregir solo si la puntuación mejora la de la
                             # odometría en más de esta fracción. 0 = corregir
                             # en cada barrido (lo elegido); la guía 0.5
                             # proponía 0.05-0.10 (ver maps/a5_gain5)
MATCH_MIN_OCCUPIED = 200     # celdas ocupadas mínimas en el mapa para alinear
MATCH_MIN_HITS = 50          # impactos mínimos en el barrido
MATCH_MAX_POINTS = 240       # impactos usados como mucho (submuestreo)
# EKF (diap. 3.3-21). Ruido de los encoders: la varianza del giro de cada
# rueda crece con lo que gira, Q = diag(k|Δφ_r|, k|Δφ_l|), en rad².
EKF_WHEEL_NOISE = 0.002      # k, rad² por rad girado
EKF_MEASUREMENT_STD = (0.03, 0.03, 0.02)   # m, m, rad: R del scan matching

# --- Controlador (a2/controller.py) -------------------------------------------
FORWARD_SPEED = 0.15         # m/s en AVANZAR
WANDER_TURN_MAX = 0.3        # rad/s } vagar en AVANZAR: cada WANDER_PERIOD s
WANDER_PERIOD = (2.0, 5.0)   # s     } (al azar) se elige un giro al azar en
                             #         ±WANDER_TURN_MAX
WALL_FOUND_FRONT = 0.5       # m  } AVANZAR -> SEGUIR_PARED si hay un obstáculo
WALL_FOUND_SIDE = 0.25       # m  } delante o a un lado a menos de esto
MAX_LINEAR_ACCEL = 0.3       # m/s²   } suavizado: lo que pueden cambiar por
MAX_ANGULAR_ACCEL = 1.5      # rad/s² } segundo la velocidad lineal y la de giro
WALL_LOOP_TURN = math.radians(360)  # giro acumulado siguiendo una pared que
                             # indica una vuelta completa: +360° hacia la pared
                             # = rodear una isla (pared interior); -360° = el
                             # contorno exterior. En ambos casos se cambia de
                             # pared (decisión del usuario, 19/12)
WALL_EXIT_TURN = math.radians(90)  # al cambiar de pared, giro en el sitio
                             # hacia el lado contrario de la pared
WALL_EXIT_MAX_TURN = math.radians(270)  # se sigue girando mientras haya
                             # un obstáculo delante, hasta este giro
WALL_EXIT_SPEED = 0.6        # rad/s, velocidad de ese giro
WALL_EXIT_CLEAR = 4.0        # s tras el giro en los que AVANZAR no reacciona
                             # a obstáculos laterales (sí a los de delante),
                             # para no volver a engancharse a la misma pared
