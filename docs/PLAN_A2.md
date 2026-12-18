# Plan Práctica A2 — Construcción de mapas (MUIA Robots Autónomos)

> Este plan recoge la investigación y las decisiones de diseño para que cualquier agente o equipo pueda continuar el trabajo.
> Ubicación: `docs/PLAN_A2.md`. Hay que mantenerlo actualizado cuando cambie una decisión.
> Fecha: 18/12/2026. **Entrega: domingo 20/12/2026** (memoria PDF en Moodle).

## 0. CÓMO CONTINUAR EN OTRO EQUIPO (leer primero)

### 0.1 Estado al cambiar de equipo (18/12)
- El código de las fases 0, 1 y 2 está escrito (sección 6b) y **solo se ha probado con el simulador falso** `scripts/a2_fakesim.py`.
- **Nunca se ha ejecutado contra CoppeliaSim.** Lo siguiente es la puesta en marcha real (0.3).
- **Pregunta abierta al profesor** (se le pregunta el 19/12): ¿la A3 dará objetivos en coordenadas del mundo? Ver sección 9. Anotar aquí la respuesta: _pendiente_.

### 0.2 Instalación
1. **CoppeliaSim 4.10 Edu** (https://www.coppeliarobotics.com/). Las escenas están guardadas para la 4.10.
   - En Ubuntu 22.04, en la A1 no arrancaba `./coppeliaSim.sh` por falta de `libxcb-cursor0` (`sudo apt install libxcb-cursor0`).
2. Clonar el repo y, desde la raíz:
   ```bash
   python3 -m venv .venv
   source .venv/bin/activate            # Windows: .venv\Scripts\activate
   pip install -e .                     # instala core + a2 y sus dependencias (numpy, opencv, cliente ZMQ)
   ```
   - Python ≥ 3.10. Si `a2` no se importa, repetir `pip install -e .`: el paquete se añadió a `pyproject.toml` después.
3. Prueba rápida sin simulador (≈ 1 min):
   ```bash
   python scripts/a2_fakesim.py --max-time 300 --seed 4      # añadir --show para verlo en vivo
   ```
   Debe terminar con `"end_reason": "no quedan fronteras"` y unos 94 m².
   - Los resultados se guardan en `results/simulation_<AAAAMMDD_HHMMSS>/` en la raíz del proyecto, sea cual sea el directorio actual.
   - `results/` está en `.gitignore`: son pruebas de depuración, no resultados de la práctica.
   - Los mapas reales de CoppeliaSim van en `maps/` y sí se versionan.

### 0.3 Puesta en marcha en CoppeliaSim (en este orden)
Todo se ejecuta desde la raíz del repo con CoppeliaSim abierto y **`scenes/pioneer-lidar-hokuyo.ttt`** cargada, con la simulación parada. Los scripts la arrancan y la paran ellos mismos.

1. **Conexión**: `python scripts/avoid.py` debe mover el robot. Parar la simulación desde CoppeliaSim para salir.
2. **Calibrar el lidar**:
   - Colocar el robot con una pared cerca de un lado, arrastrándolo en la escena *antes* de ejecutar.
   - Ejecutar `python scripts/a2_calibrate_lidar.py`.
   - El script imprime:
     - los objetos bajo el lidar, con el FOV de los dos sensores de visión (se esperan ≈ 120° cada uno);
     - el número de datos (se esperan **684**);
     - los sónares 0 (+90°, izquierda), 7 (−90°, derecha) y 3/4 (frente);
     - para cada hipótesis de orden (`ccw`, `cw`, `halves-swapped`), la distancia del lidar a +90°, −90° y 0°.
   - Elegir la hipótesis cuyos valores coincidan con los sónares (el sónar satura a 1.0 m).
   - Si ninguna coincide, o el FOV no es 120° por sensor, ajustar `HOKUYO_FOV` / `hokuyo_angles()` en `a2/lidar.py`.
   - **Anotar el resultado aquí:** `--lidar-order` = _pendiente_; FOV medido = _pendiente_.
   - Si el orden correcto no es `ccw`, cambiar el valor por defecto de `--lidar-order` en `scripts/a2_mapping.py` para no tener que pasarlo siempre.
3. **Primera exploración**: `python scripts/a2_mapping.py --show --name prueba1`.
   - Se abre una ventana OpenCV con el mapa: trayectoria en azul, camino A* en verde, objetivo en rojo y flecha roja para la pose.
   - Cada 30 s imprime el estado, el área conocida y la pose estimada.
   - Termina sola cuando no quedan fronteras, por `--max-time` (900 s por defecto), al parar la simulación en CoppeliaSim o con Ctrl+C. **En todos los casos guarda el mapa** en `maps/prueba1/`.
4. **Revisar `maps/prueba1/map_traj.png`** y comparar con la vista cenital de la escena. El mapa aparece girado ≈ −150° porque su marco es la pose inicial del robot; es lo esperado.
   - **Paredes dobles o desplazadas al volver a una zona ya vista** → la odometría deriva: hay que implementar la fase 3 (D7, sección 0.5).
   - **Paredes nítidas** → la odometría basta. Documentarlo en la memoria y no implementar la fase 3.
   - **Mapa con forma de abanico o simétrico respecto a lo esperado** → el orden de los haces está mal: volver al paso 2.
5. **Ajustes** si el comportamiento no es bueno (tabla de 0.4).
6. **Comparativas para la memoria** (sección 8). Comandos:
   ```bash
   python scripts/a2_mapping.py --name explore_005 --res 0.05
   python scripts/a2_mapping.py --name explore_010 --res 0.10
   python scripts/a2_mapping.py --name wall_400 --mode wall --max-time 400
   python scripts/a2_mapping.py --name explore_locc12 --l-occ 1.2 --l-free -0.6
   ```
   Cada ejecución deja en `maps/<nombre>/map.json` todos los parámetros y métricas (tabla de resultados de la memoria) y en `snapshots/` la evolución del mapa (figuras).
   Después, generar el material de la memoria:
   ```bash
   pip install -e ".[report]"        # una vez: añade matplotlib
   python scripts/a2_report.py       # lee maps/*/map.json y escribe maps/report/
   ```
   Se generan `tabla_resultados.md/.csv` (parámetros, métricas y tiempo hasta el 90 % de cobertura), `cobertura.png` (área frente a tiempo de todas las ejecuciones, con muestras cada 5 s) y `mapas.png` (mosaico de mapas).
   - Para comparar solo algunas ejecuciones: `--runs maps/a maps/b --out maps/report_x`.
   - **Hacer también una captura de la vista cenital de la escena en CoppeliaSim**, para compararla con el mapa en la memoria.
7. **Elegir el mapa definitivo** para la A3. Copiarlo o renombrarlo a `maps/final/` y hacer commit (los mapas se versionan).

### 0.4 Síntomas y ajustes
| Síntoma | Dónde tocar |
|---|---|
| Choca o roza paredes | Subir `--robot-radius` (0.30 → 0.35); bajar `V_MAX` en `a2/controller.py` |
| No pasa por las puertas ("solo quedan fronteras inalcanzables") | Bajar `--robot-radius` (0.30 → 0.25). Ya hay un reintento automático con una celda menos |
| Oscila entre dos fronteras | Bajar `hysteresis` en `Explorer` (0.7 → 0.5) o subir `REPLAN_PERIOD` |
| Entra mucho en `RECUPERAR` | Revisar `STUCK_DIST`/`STUCK_WINDOW`; puede que el robot vaya muy lento |
| Entra mucho en `SEGUIR_PARED` por la capa de seguridad | Obstáculos bajos que el lidar (a 0.31 m de altura) no ve, como patas de mesas o el sofá. Es esperable; comentarlo en la memoria |
| Mapa con "ruido" de celdas ocupadas sueltas | Bajar `--l-occ` o subir el umbral `OCC_P` en `a2/occupancy_grid.py` |
| Va muy lento en tiempo real | Es normal en modo síncrono, porque cada paso espera al Python. `--show` y A* cuestan; se puede subir `plan_factor` en `Explorer` (2 → 3) |
| `getFloatArrayProperty` falla | La escena abierta no es la del Hokuyo, o el lidar no se llama `/PioneerP3DX/lidar` |
| El robot gira en sentido contrario al esperado | Comprobar que `set_wheel_velocities(w_r, w_l)` recibe primero la rueda **derecha** |

### 0.5 Si hace falta la fase 3 (corrección de deriva), guía de implementación
- Nuevo módulo `a2/scan_matching.py` con `match(grid, pose_odom, pts, hit) -> (pose_corr, score)`:
  1. `occ = grid.occupied_mask()`.
  2. `D = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * grid.res`, la distancia en metros al obstáculo más cercano. Se puede recalcular cada ~1 s, no en cada paso.
  3. Para cada pose candidata (x ± 0.10 m en pasos de 0.025, y igual, θ ± 3° en pasos de 0.5°), transformar los puntos con `hit=True` y sumar `exp(-D[celda]² / (2·0.05²))` (*likelihood field*, Thrun §6.4; equivalente al scan matching de Cartographer, diap. 3.4-7). Vectorizado con numpy.
  4. Devolver la mejor pose. Aceptarla solo si mejora la puntuación de la odometría en más de un 5–10 % y el mapa ya tiene bastantes celdas ocupadas (no en los primeros segundos).
- EKF en `a2/odometry.py`, diapositiva 3.3-21:
  - Predicción en `update()` con `F` y `V` de la diap. 3.3-31/32 y `Q ∝ diag(k·|Δφ_r|, k·|Δφ_l|)`.
  - Corrección con `z = pose_corr`, `H = I₃`, `R = diag(0.03², 0.03², 0.02²)`. Normalizar la innovación angular con `wrap_angle`.
  - Después, `set_pose()` con la media corregida.
- En `scripts/a2_mapping.py`: antes de `grid.update`, `pose = ekf.correct(match(...))`. Añadir el flag `--correct` para comparar con y sin corrección en la memoria.
- Probarlo primero con `scripts/a2_fakesim.py`. Para provocar deriva, añadir en `World.step` un factor de deslizamiento en una rueda (p. ej. `self.qr += self.wr*self.dt*1.02`).

### 0.6 Memoria (entrega PDF, domingo 20/12)
**Borrador ya redactado en `docs/MEMORIA_BORRADOR.md`.**
- Introducción, entorno, odometría, mapa, arquitectura, fronteras + A*, parámetros, código externo y referencias están escritos.
- Faltan los huecos `[PENDIENTE: …]`, que dependen de las pruebas en CoppeliaSim: calibración, deriva, resultados, figuras y comentario crítico.
- Pasarlo a Word o Google Docs con el formato de la memoria de la A1 y exportarlo a PDF.

Estructura (la del borrador), siguiendo lo que pide el enunciado:
1. Portada con los nombres de los dos integrantes.
2. Introducción y objetivo.
3. Restricciones: no se usa la pose del simulador y solo el Hokuyo (D0).
4. Método:
   - odometría (D2, diap. 3.3);
   - mapa log-odds (D3; Thrun cap. 9, diap. 3.1/3.4);
   - arquitectura híbrida y máquina de estados (D5, diap. 2.1);
   - fronteras + A* (D6; Yamauchi, diap. 4.1);
   - formato de salida (D4).
5. Decisiones de diseño con su justificación: las D0–D7 de este plan, las tablas comparativas de la sección 10 y **la tabla de justificaciones y fuentes de la sección 11**, que incluye los huecos pendientes.
6. Pruebas:
   - tabla con los parámetros y métricas de cada `map.json`;
   - figuras de `map_traj.png` y de la evolución en `snapshots/`;
   - curva de cobertura (área frente a tiempo, campo `coverage` del JSON).
7. Comentario crítico:
   - deriva de la odometría;
   - obstáculos bajos que el lidar no ve;
   - el seguimiento de paredes sin criterio de fin frente a las fronteras;
   - limitaciones del inflado en puertas.
8. Conclusiones y mejoras: corrección de deriva o SLAM con cierre de bucles (Cartographer), modelo de sónar de Moravec y Elfes, elección de fronteras por ganancia de información, etc.
9. Código externo y referencias. Hay que indicar el origen y el propósito (sección 8). Las fórmulas y diapositivas exactas para citar están en **`docs/RESUMEN_DIAPOSITIVAS.md`**.
10. Apéndice con el código (`a2/` y `scripts/a2_mapping.py`) como texto.

El enunciado permite añadir el código como apéndice y dice que se pueden pedir escenas o ficheros complementarios. El simulador falso **no** es un resultado de la práctica; como mucho, mencionarlo como herramienta de depuración.

## 1. Qué pide el enunciado (`slides/Enunciado Practica A2. Construcción de mapas.pdf`)
- Ampliar el controlador de la práctica A1 con alguna característica que mejore la exploración y evite que el robot quede atrapado en zonas o habitaciones.
- Construir un **mapa de ocupación probabilístico**: prior 0.5 y actualización de las celdas atravesadas por cada haz hasta el obstáculo.
- Guardar el mapa como **array y/o imagen de mapa de bits**. Se reutilizará en la A3 (planificación de caminos libre de colisión).
- Se permite cualquier librería, pero **hay que citar el origen y el propósito** del código externo. Se espera que el grupo implemente la funcionalidad.
- Memoria: método, **todas las decisiones de diseño**, **resultados de todas las pruebas en distintos escenarios con sus parámetros**, comentario crítico, conclusiones y mejoras.

## 2. Restricciones confirmadas por el usuario
- **PROHIBIDO usar cualquier función de CoppeliaSim que dé la posición u orientación del robot durante la simulación**: `getObjectPosition`, `getObjectPose`, `getObjectOrientation`, `getObjectMatrix` y `getObjectVelocity` sobre el robot, etc. `scripts/avoid.tangent.bug.py` las usa, así que **no sirve como base**.
- Permitido: **encoders** (`sim.getJointPosition` de los motores), las velocidades ordenadas, el **lidar** (en marco del sensor o del robot) y `sim.getSimulationTime()`. En general, cualquier cosa salvo la posición del robot.
- Escena de prueba: **solo `scenes/pioneer-lidar-hokuyo.ttt`**. El usuario decidió el 18/12 usar un único lidar; ver D0.
- Basarse en las **diapositivas** de `slides/`. Usar los repositorios externos (PythonRobotics) solo como apoyo.
- Controlador base: el entregado en la A1. Su código está en `slides/Practica_1_Andres_Chen_y_Jose_Herce.pdf` y no en el repo:
  ```python
  def avoid(readings):              # seguimiento de la pared IZQUIERDA (sónares 0 y 1)
      front = min(readings[2:6]); front_left = readings[1]; left = readings[0]
      if front < 0.25: return -0.8, +0.3          # gira a la derecha casi parado
      if min(front_left, left) > 1.0: return 0.5, 0.1   # sin pared: curva a la izquierda
      error = min(front_left, left) - 0.25
      return 1.0 + error, 1.0 - error             # (w_r, w_l)
  ```
  Mejoras que la A1 dejó pendientes: una máquina de estados (avanzar recto → seguir pared), suavizar los giros y meter "error" o aleatoriedad para explorar.

## 3. Datos técnicos verificados (de las escenas `.ttt` descomprimidas)
### Robot P3DX
- Radio de rueda **r = 0.0975 m**; separación entre ruedas **b = 0.331 m** (motores en y = ±0.1655). 0.381 m es la anchura del chasis, no la separación.
- El eje de las ruedas está **4.45 cm por delante** del origen del robot. El lidar está en (0, 0, z) del robot sin rotación, así que respecto al punto medio del eje queda en (−0.0445, 0).
- Orientación (yaw) de los sónares 0–15: +90, +50, +30, +10, −10, −30, −50, −90, −90, −130, −150, −170, +170, +150, +130, +90. Están a ≈ 0.21 m de altura.
- Pose inicial en ambas escenas: (1.0, −1.5), yaw ≈ −150°. **No usarla en el código**. El mapa se expresa en el marco de la pose inicial (0, 0, 0).

### Lidar Hokuyo (`pioneer-lidar-hokuyo.ttt`, recomendado para mapear)
- `robot.get_lidar()` → **684 distancias** (rangeData=true): 342 de `sensor1` (centrado en −60°) seguidas de 342 de `sensor2` (centrado en +60°). FOV ≈ 240° (120° por sensor), con espaciado angular uniforme.
- Los haces sin impacto valen ≈ **5.0 m** (alcance máximo). Se tratan como libres hasta el alcance y **sin celda ocupada**.
- **PENDIENTE de verificar en el simulador:** el sentido del orden de los haces y el FOV exacto. FOV con `sim.getObjectFloatParam(sensor, sim.visionfloatparam_perspective_angle)`. Orden: comparar el haz a +90° con el sónar 0 y el haz a −90° con el sónar 7. Si es antihorario, `θ_k = −120° + (k+0.5)·240°/684`.
- Plano de barrido a ≈ 0.31 m: no ve obstáculos más bajos (patas, sofá…). Comentarlo en la memoria.

### Lidar SICK (`pioneer-lidar-sick.ttt`): DESCARTADO (ver D0); se conserva como justificación
- `get_lidar()` → lista plana `[x0,y0,z0, x1,…]` en el marco del dummy `ref`, equivalente al marco del robot: 270 haces en 270°, alcance 4 m.
- **Solo incluye impactos a menos de 4 m**: los haces sin retorno se descartan, así que se pierde información de espacio libre. Los puntos están espaciados uniformemente en la imagen, no en ángulo, pero eso da igual porque vienen en XY.
- En el primer paso la señal no existe, así que hay que tolerar una lista vacía o una excepción. Las señales desaparecen al parar la simulación.

## 4. Decisiones de diseño
### D0. Un solo lidar: Hokuyo (decidido el 18/12)
- El Hokuyo devuelve una distancia por haz, **incluidos los haces sin impacto** (valor 5 m), que aportan espacio libre. Tiene 684 haces, 240° y alcance de 5 m.
- El SICK solo publica los impactos a menos de 4 m, como puntos xyz, y descarta los haces sin retorno.
  - En la prueba con el simulador falso, una habitación vista a través de una puerta quedó casi sin espacio libre y apareció una frontera inalcanzable.
  - Para usarlo habría que inferir haces libres en los huecos angulares, lo que es una hipótesis adicional. Se probó y funcionaba, pero se eliminó al descartar el SICK.
- El campo de visión de 270° del SICK no compensa, porque el robot hace un giro inicial de 360°.
- Única tarea pendiente: verificar el orden de los haces con `scripts/a2_calibrate_lidar.py` y pasarlo con `--lidar-order`.

### D1. Simulación síncrona
`coppelia.sim.setStepping(True)` antes de `start_simulation()` y `coppelia.sim.step()` en cada iteración, dentro de un `try/finally` que pare el robot, pare la simulación y haga `setStepping(False)`. Así encoders, lidar y mapa corresponden al mismo paso (dt = 50 ms por defecto). No hace falta modificar `core/`.

### D2. Estimación de pose = odometría por encoders (diap. 3.3, 28–32)
```python
dl = r*wrap(ql - ql_prev); dr = r*wrap(qr - qr_prev)   # articulaciones cíclicas en [-π, π]
ds, dth = (dr + dl)/2, (dr - dl)/b
x += ds*cos(th + dth/2); y += ds*sin(th + dth/2); th = wrap(th + dth)
```
- La pose obtenida es la del punto medio del eje. Para el lidar hay que aplicar el desplazamiento (−0.0445, 0).
- No se integran las velocidades ordenadas, que es peor porque ignora la dinámica y los choques. Se puede mencionar como alternativa en la memoria.
- Validación visual: el script de la escena ya dibuja la trayectoria real. La estimada se dibuja con `sim.addDrawingObject` y se comparan a ojo, **sin leer la pose real en el código**.

### D3. Mapa de ocupación log-odds (Thrun et al., *Probabilistic Robotics*, cap. 9; diap. 3.1-11, 3.3-2/6, 3.4-5/6)
- Rejilla numpy `float32` de **30 × 30 m con celdas de 0.05 m** (600 × 600), centrada en la pose inicial.
  - 5 cm es la resolución de Cartographer (diap. 3.4-1).
  - Con esa celda el robot (≈ 0.5 m) ocupa unas 10 celdas (criterios de la diap. 3.1-8).
- Actualización: `l ← l + l_inv − l0` con `l0 = 0` (prior 0.5). Valores iniciales: **l_occ = +0.85** y **l_free = −0.4**. Se recorta a **[−5, 5]** (p_min/p_max, diap. 3.4-5) para que el mapa no se sature y pueda corregirse.
- Regla de cada haz (diap. 3.4-6): la celda del impacto se marca **ocupada**; las celdas atravesadas entre el sensor y el impacto, excluyendo las de impacto, se marcan **libres**. En cada barrido se usan conjuntos únicos para no actualizar una celda dos veces.
- Trazado de rayos: **implementación propia de Bresenham** (Bresenham 1965), vectorizada o por muestreo con numpy. Se puede tomar como referencia `bresenham()` de PythonRobotics `Mapping/lidar_to_grid_map/lidar_to_grid_map.py` (licencia MIT), citándolo.
- Rendimiento: actualizar solo si el robot se ha movido más de 5 cm o ha girado más de 3°, o cada N pasos.
- Probabilidad: `p = 1 − 1/(1 + e^l)`. Umbrales: libre si p < 0.35, ocupada si p > 0.65 y desconocida si nunca se ha observado (l == 0).
- Los sónares se usan **solo para la evitación reactiva**, no para mapear. El modelo de cono de Moravec y Elfes queda como mejora opcional.

### D4. Formato de salida (compatible con la A3)
- `maps/<escena>_<fecha>.npz`: `np.savez_compressed(logodds=..., resolution=0.05, origin=...)`.
- `maps/<escena>_<fecha>.png`: escala de grises de la probabilidad, como la figura del enunciado (blanco libre, negro ocupado, gris desconocido).
- `maps/<escena>_<fecha>.pgm` + `.yaml` en formato ROS map_server (https://wiki.ros.org/map_server):
  - Valores: 254 libre, 0 ocupado, 205 desconocido.
  - Aplicar `np.flipud` al guardar.
  - YAML con `image`, `resolution`, `origin: [x, y, 0]`, `negate: 0`, `occupied_thresh: 0.65` y `free_thresh: 0.196`.
- Guardar también la trayectoria estimada y capturas del mapa cada N segundos, que sirven como figuras para la memoria.

### D5. Arquitectura de control híbrida (diap. 2.1-8, 2.1-13, 2.1-30)
Capas por prioridad, al estilo de la subsunción:
1. **Seguridad** (sónares): si el frente está por debajo de 0.25 m, se aplica la maniobra de la A1. Con un atasco se hace la recuperación descrita abajo.
2. **Exploración deliberativa**: objetivo en una frontera, camino con A* y seguimiento del camino. Ver D6.
3. **Seguimiento de pared A1**: es el comportamiento por defecto cuando no hay camino válido.
4. **Mapeo**: se ejecuta en paralelo en cada paso.

Máquina de estados, que es la mejora pendiente de la A1:
- `AVANZAR`: recto hasta encontrar un obstáculo.
- `SEGUIR_PARED`: el controlador de la A1.
- `IR_A_FRONTERA`: seguir el camino calculado con A*.
- `RECUPERAR`: retroceder y girar un ángulo aleatorio (esquema *Noise* de Arkin, diap. 2.1-18).
- `FIN`: no quedan fronteras; se guarda el mapa y se para.

Detección de atasco:
- Desplazamiento odométrico menor de 5 cm en 5 s, o
- frente bloqueado de forma persistente, o
- ninguna celda nueva descubierta en T segundos mientras sigue la pared (bucle alrededor de una isla).

Ojo: si el robot empuja una pared, las ruedas patinan y la odometría acumula error, así que conviene detectarlo pronto.

### D6. Exploración por fronteras + A* (Yamauchi 1997; diap. 1.5-37, 4.1-16/23/37/45)
- Fronteras: celdas libres con algún vecino desconocido en 8-conectividad. Se agrupan con `cv2.connectedComponents` y se descartan los grupos de menos de unas 8 celdas.
- Espacio de configuración: obstáculos dilatados por el radio del robot más un margen, 0.25 + 0.10 m ≈ 7 celdas (suma de Minkowski, diap. 4.1-16). Se usa `cv2.dilate`. Lo desconocido no se atraviesa.
- Elección del objetivo: la frontera alcanzable más cercana. Una pasada de BFS/Dijkstra (wavefront) desde el robot da las distancias a todas las fronteras. Después se aplica **A\*** con conectividad 8 y heurística octil (diap. 4.1-37/45, costes 1 y 1.414 de la diap. 4.1-23).
  - El A* se implementa en el proyecto. `PathPlanning/AStar` de PythonRobotics sirve solo como referencia: recibe listas de obstáculos y es lento con mapas reales.
  - **Se reutilizará en la A3.**
- Seguimiento del camino: waypoints cada ≈ 0.3 m y control proporcional del rumbo, `ω = k·error_ángulo`, reduciendo la velocidad cuando el error es grande. El waypoint se da por alcanzado a menos de 0.15 m. Es el uso de un Bug o comportamiento reactivo entre subobjetivos del plan global (diap. 1.5-37).
- Replanificar cada ≈ 2 s, o si el camino atraviesa una celda que se ha vuelto ocupada.
  - Al replanificar se prefiere el objetivo actual (histéresis: su coste se multiplica por 0.7), para no oscilar entre fronteras.
- Si ninguna frontera es alcanzable, se **reintenta el A* con una celda menos de inflado** (puertas estrechas; los sónares protegen del roce).
- Lista negra:
  - Una frontera que falla 3 veces, o en la que se agota el tiempo (15 s + 3 × longitud / v), pasa a la lista negra.
  - Si solo quedan fronteras inalcanzables, el robot sigue la pared con la A1 durante 15 s y vuelve a intentarlo. Tras 4 intentos termina con el motivo "solo quedan fronteras inalcanzables".
- Criterio de fin: no quedan fronteras válidas. Es una ventaja frente al seguimiento de paredes puro, que no tiene criterio de parada.

### D7. Corrección de la deriva (opcional, fase 3; diap. 3.3-21 EKF y 3.4-7 scan matching)
- Medida: **scan matching contra el mapa** al estilo de Cartographer, `argmin_ξ Σ (1 − S(T_ξ h_k))²` (diap. 3.4-7).
  - Implementación sencilla: búsqueda correlativa en una rejilla pequeña de poses alrededor de la odometría (±10 cm, ±3°).
  - Puntuación: suma de `exp(−D²/2σ²)` en los extremos de los haces, con `D = cv2.distanceTransform` de las celdas no ocupadas. Referencias: Thrun §6.4 *likelihood field*; Olson, ICRA 2009.
  - Solo se acepta la corrección si la puntuación mejora claramente y la corrección es pequeña, porque en pasillos el problema degenera.
- Fusión con un **EKF** (diap. 3.3-21, modelo del P3DX en las diap. 3.3-31/32):
  - Predicción con los encoders: `F` y `V` de la diapositiva, `Q` proporcional al giro de las ruedas.
  - Corrección con `z = pose del scan matching` y `H = I` (3×3), `R` ≈ diag(0.03², 0.03², 0.02²).
  - Son las cinco ecuaciones de la diapositiva 21.
- Solo se implementa si en las pruebas de la fase 1 aparecen paredes dobles o un desplazamiento visible del mapa. En cualquier caso, la memoria compara el mapa con y sin corrección.
- Descartados por tiempo y aplicabilidad:
  - EKF-SLAM con landmarks: no hay landmarks.
  - FastSLAM o filtro de partículas sobre rejilla (diap. 3.2-8/14).
  - Graph SLAM con cierre de bucles (Cartographer, diap. 3.2-15/37 y 3.4-8/11).
  - AMCL, que necesita el mapa conocido de antemano.
  - El ICP de PythonRobotics (`SLAM/ICPMatching/icp_matching.py`): falla si N≠M, no rechaza outliers y no acepta estimación inicial. Como mucho se reutiliza `svd_motion_estimation`.

## 5. Dependencias
- Ya en `pyproject.toml`: `coppeliasim-zmqremoteapi-client`, `numpy` y `opencv-python`. **No hacen falta dependencias nuevas**: OpenCV cubre la dilatación (`cv2.dilate`), las componentes conexas (`cv2.connectedComponents`), la transformada de distancia (`cv2.distanceTransform`), el guardado PNG/PGM (`cv2.imwrite`) y la visualización en vivo (`cv2.imshow` + `waitKey(1)`).
- Opcional: `matplotlib`, para las figuras de la memoria.
- No usar `PythonRobotics/requirements.txt`: fija versiones que ya exigen Python ≥ 3.12. Las funciones se copian con atribución (licencia MIT).
- Descartados: `roboticstoolbox-python` (demasiadas dependencias; puede servir en la A3), `open3d`/`small_gicp` (3D), BreezySLAM (no está en PyPI) y el plugin OMPL de CoppeliaSim (usa la geometría real de la escena).

## 6. Estructura de código propuesta
No se modifica `core/` (es el código del profesor). Se crea el paquete `a2/` y se añade a `[tool.setuptools] packages = ["core", "a2"]` en `pyproject.toml`; después se ejecuta otra vez `pip install -e .`.
- `a2/odometry.py`: odometría por encoders (D2) y, más adelante, el EKF (D7).
- `a2/lidar.py`: convierte las distancias del Hokuyo en puntos en el marco del robot más un indicador de "impacto" por haz.
- `a2/occupancy_grid.py`: clase `OccupancyGrid` con world↔grid, `update(pose, puntos, impactos)`, `probability()`, `save_npz/png/pgm_yaml()` y Bresenham.
- `a2/frontiers.py`: detección y agrupación de fronteras y espacio de configuración inflado.
- `a2/astar.py`: A* de 8 vecinos con heurística octil sobre un array booleano (reutilizable en la A3).
- `a2/controller.py`: FSM (D5), `avoid` de la A1, seguimiento del camino y recuperación.
- `scripts/a2_mapping.py`: bucle principal (D1). Argumentos principales: `--mode explore|wall` (`wall` = solo la A1 mejorada), `--res`, `--l-occ`, `--l-free`, `--robot-radius`, `--lidar-order`, `--max-time`, `--show` y `--name`.
- `scripts/a2_calibrate_lidar.py`: imprime FOV, orden de haces y comparativa con los sónares 0 y 7 (tarea pendiente de la sección 3).
- `maps/`: mapas generados, que **sí se versionan** porque son la entrada de la A3.

## 6b. Estado de la implementación (18/12)
- **Hecho:** fases 0, 1 y 2 en código:
  - `a2/odometry.py`, `a2/lidar.py` (solo Hokuyo), `a2/occupancy_grid.py`, `a2/astar.py`, `a2/frontiers.py`, `a2/controller.py`.
  - `scripts/a2_mapping.py` y `scripts/a2_calibrate_lidar.py`.
  - El paquete `a2` está registrado en `pyproject.toml`.
  - Los parámetros están como constantes al principio de `a2/controller.py` y como argumentos de `scripts/a2_mapping.py` (`--help`).
- Salidas de cada ejecución en `maps/<nombre>/`:
  - `map.npz`, `map.png`, `map_traj.png`, `map.pgm` + `map.yaml` (ROS).
  - `map.json` con parámetros, métricas, estadísticas de la máquina de estados y curva de cobertura.
  - `snapshots/tNNNN.png`, una captura cada 30 s.
- **Probado SOLO con un simulador 2D falso, no con CoppeliaSim.** CoppeliaSim no estaba instalado en el equipo de desarrollo.
  - El simulador falso tiene un mundo de 12 × 8 m con 3 habitaciones, el Hokuyo y los sónares por trazado de rayos, y encoders. Sustituye `Coppelia` y `P3DX` dentro de `a2_mapping`. Está en el repo como `scripts/a2_fakesim.py`.
  - Resultados: con fronteras + A*, el mundo completo (≈ 94 m²) en 170–230 s simulados, sin colisiones y terminando por "no quedan fronteras", con varias semillas. Con el modo `wall`, 75 m² en 400 s.
  - La pose final estimada coincidía con la real con un error de ≈ 6 cm. En el simulador falso no hay deslizamiento, así que en CoppeliaSim la deriva será mayor.
- **Pendiente en CoppeliaSim:**
  1. `python scripts/a2_calibrate_lidar.py` para fijar `--lidar-order`.
  2. `python scripts/a2_mapping.py --show` y comprobar que el mapa sale sin paredes dobles. Si salen, pasar a la fase 3 (D7).
  3. Ajustar velocidades y umbrales.
  4. Ejecutar las comparativas de la sección 8.

## 7. Fases y calendario (entrega el domingo 20/12)
1. **Fase 0 (viernes)**: entorno (`python -m venv .venv`, `pip install -e .`, CoppeliaSim 4.10), calibración del lidar, actualización de `AGENTS.md` con la restricción de la pose y la referencia a este plan.
2. **Fase 1 (viernes y sábado), mínimo entregable**: odometría, mapa log-odds y A1 con FSM y anti-atasco. Guardado del mapa. Probado en las dos escenas.
3. **Fase 2 (sábado), recomendada**: fronteras, A* y seguimiento del camino, con la A1 como capa reactiva.
4. **Fase 3 (sábado noche, si sobra tiempo)**: scan matching y EKF (D7).
5. **Memoria (domingo)**: ver la sección 8.

## 8. Pruebas y métricas para la memoria
- En cada ejecución se registra: escena, parámetros (resolución, l_occ, l_free, umbrales, velocidades), tiempo de simulación, % de celdas conocidas sobre el tiempo, longitud recorrida, nº de objetivos de frontera, nº de recuperaciones y si terminó por falta de fronteras.
- Comparativas propuestas:
  - A1 pura frente a A1 + FSM frente a fronteras + A*.
  - Celdas de 0.05 frente a 0.10 m.
  - Con y sin corrección de deriva (si se implementa la fase 3).
- No hay verdad terreno numérica (no se puede leer la pose). La evaluación es cualitativa: mapa frente a la vista cenital de la escena, trayectoria estimada frente a la dibujada por la escena, y coherencia al volver a zonas ya vistas (paredes dobles).
- Citas obligatorias del código y los métodos externos:
  - PythonRobotics (MIT): Bresenham y A* como referencia.
  - Thrun et al. (2005), cap. 9 y §6.4.
  - Yamauchi (1997).
  - Bresenham (1965).
  - Hess et al. (2016), Cartographer.
  - Moravec y Elfes (1985).
  - ROS map_server.

## 9. Preguntas abiertas
- ¿La A3 dará objetivos en coordenadas del mundo? Si es así, habrá que alinear el mapa con el mundo y preguntar al profesor si se puede usar la pose inicial conocida (1.0, −1.5, −150°) solo para esa transformación.
- ~~Nivel de exploración y corrección de deriva~~: **confirmado el 18/12**.
  - Exploración: **fronteras + A\*** (fase 2) sobre el mínimo entregable de la fase 1.
  - Corrección de deriva: **solo si hace falta** (fase 3, si aparecen paredes dobles con la odometría pura).

## 10. Comparativa de alternativas (resumen para entender y justificar)
**Localización**
| Opción | Diapositivas | Aporta | Coste | Decisión |
|---|---|---|---|---|
| Odometría (encoders) | 3.3-28/33, 3.2-20/24 | Sencilla; deriva acumulativa | Bajo | **Base** |
| Odometría + scan matching + EKF | 3.3-21, 3.4-7 | Corrige la deriva usando el propio mapa | Medio | Fase 3 opcional |
| EKF-SLAM con landmarks | 3.3 | Requiere landmarks puntuales | Alto | Descartada |
| Filtro de partículas / FastSLAM | 3.2-8/14 | Robusto y multimodal | Alto | Descartada |
| Graph SLAM / Cartographer | 3.2-15/37, 3.4 | Cierre de bucles, el mejor mapa | Muy alto | Descartada (mencionar como mejora) |

**Exploración**
| Opción | Diapositivas | Aporta | Problema |
|---|---|---|---|
| Seguir pared (A1) | 1.5-6/11 | Recorre perímetros | No llega al centro, da vueltas alrededor de islas, no tiene fin |
| A1 + FSM + wander/noise | 2.1-13/18 | Barata, sale de bucles al azar | Sin garantía ni criterio de fin |
| Tangent Bug hacia subobjetivos | 1.5-28/37 | Navegación local robusta | Necesita objetivos: se combina con fronteras |
| **Fronteras + A*** | 4.1, Yamauchi | Sistemática, termina sola, reutiliza el mapa y A* sirve para la A3 | Más código (~200 líneas) |

## 11. Justificaciones para la memoria (lista de comprobación)
### 11.1 Decisiones con justificación y fuente
| Decisión | Justificación | Fuente para citar |
|---|---|---|
| Odometría por encoders | La regla de la asignatura prohíbe usar la pose del simulador. El modelo del P3DX con (ω_r, ω_l) está en las diapositivas. Es mejor que integrar las velocidades ordenadas, que ignoran la dinámica y los choques | Diap. 3.3-28/32; 3.2-20/24 (deriva) |
| Mapa probabilístico log-odds | Lo pide el enunciado (probabilidad por celda, prior 0.5). Log-odds convierte Bayes en una suma | Enunciado; diap. 3.1-11, 3.3-2/6; Thrun cap. 9 |
| Celda ocupada en el impacto y libres en el rayo | Regla de Cartographer | Diap. 3.4-6 |
| Recorte a [−5, 5] | Evita saturar las celdas y permite corregirlas | Diap. 3.4-5 (p_min/p_max) |
| Celdas de 5 cm | Resolución de Cartographer; el robot ocupa unas 10 celdas; precisión frente a coste | Diap. 3.4-1, 3.1-8 |
| Trazado de rayos tipo Bresenham | Método clásico (DDA vectorizado, mismas celdas) | Bresenham 1965; PythonRobotics (MIT) |
| Solo el Hokuyo | Incluye los haces libres y tiene 684 haces; el SICK pierde el espacio libre | D0 |
| Arquitectura híbrida con FSM | La reactiva da seguridad y la deliberativa explora; capas evitar → vagar → explorar → mapear. Es la mejora propuesta en la A1 | Diap. 2.1-8/13/30; memoria A1 |
| Fronteras frente a seguir paredes | Seguir paredes no llega al centro, da vueltas a islas y no tiene fin; las fronteras son sistemáticas y terminan solas | Diap. 1.5-6/11; Yamauchi 1997 |
| A* con conectividad 8 y heurística octil | Óptimo y admisible; reutilizable en la A3 | Diap. 4.1-23/37/45 |
| Inflado de obstáculos | Robot puntual por suma de Minkowski | Diap. 4.1-16/18 |
| Reactivo entre subobjetivos del plan | Combinación propuesta en las diapositivas | Diap. 1.5-37 |
| Giro y retroceso aleatorios ante atascos | Esquemas *Noise* (Arkin) y *wander* (Brooks) | Diap. 2.1-13/18 |
| Corrección de deriva solo si hace falta | Coste frente a beneficio. Descartados EKF-SLAM (no hay landmarks), FastSLAM y Graph SLAM (coste) | Diap. 3.2, 3.3-21, 3.4-7; sec. 10 |
| Salida en PGM + YAML | Formato estándar, compatible con la A3, recomendado por el enunciado | Enunciado; ROS map_server |

### 11.2 Huecos que hay que cubrir (sobre todo con pruebas en CoppeliaSim)
1. **Parámetros elegidos a ojo** (por ahora, "valor típico"):
   - l_occ = 0.85 y l_free = −0.4;
   - umbrales 0.35/0.65;
   - radio de inflado 0.30 m;
   - velocidades;
   - `NOINFO_TIME` = 30 s.

   → Se justifican con las comparativas de la sec. 0.3 paso 6 (0.05 frente a 0.10 m, l_occ/l_free, `wall` frente a `explore`) y su tabla de resultados.
2. **Todavía no hay evidencia experimental real.** Las cifras del simulador falso (94 m² en 174 s, 75 m² en el modo `wall`, unos 6 cm de error de pose) **no deben usarse en la memoria**. Hay que repetirlas en CoppeliaSim.
3. **La decisión sobre la fase 3** solo se justifica con el mapa real: hay paredes dobles o no las hay.
4. **Elecciones menores**, una línea cada una en la memoria:
   - frontera más cercana en lugar de mayor ganancia de información (sencillez, Yamauchi; la otra va como mejora);
   - planificar a 10 cm (rendimiento de A* en Python);
   - histéresis de 0.7 (evita oscilar entre fronteras);
   - giro inicial de 360° (el Hokuyo solo cubre 240°).
5. **Referencias externas que no están en las diapositivas** (Thrun, Yamauchi, Bresenham, Moravec-Elfes, Hess et al.): verificar los datos bibliográficos antes de citarlas.
