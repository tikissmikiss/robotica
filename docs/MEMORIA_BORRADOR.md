# A2. Construcción de mapas — BORRADOR DE LA MEMORIA

> **Instrucciones (borrar al pasar a limpio).**
> - Borrador en Markdown para pasarlo a Word o Google Docs con el mismo formato que la memoria de la A1 (`slides/Practica_1_Andres_Chen_y_Jose_Herce.pdf`) y exportarlo a PDF.
> - Las partes que no dependen de las pruebas ya están redactadas. Lo marcado **[PENDIENTE: …]** se rellena con los resultados de CoppeliaSim (ver `docs/PLAN_A2.md`, sec. 0.3).
> - Tablas y figuras: `python scripts/a2_report.py` genera en `maps/report/` las tablas (`tabla_resultados.md/.csv`), la curva `cobertura.png` y el mosaico `mapas.png`. Cada ejecución tiene además su `map_traj.png` y su carpeta `snapshots/`.
> - **No usar resultados del simulador falso** (`results/`).
> - Verificar los datos bibliográficos de la sección 9 antes de entregar.

---

**Portada:** 2026 · A2. Construcción de mapas · MUIA – Robots Autónomos · Andres Chen Luo y Jose Herce Preciado

## 1. Introducción
El objetivo de esta práctica es ampliar el controlador de navegación de la práctica A1 para que el Pioneer 3-DX explore de forma autónoma el entorno simulado en CoppeliaSim sin quedar atrapado en zonas o habitaciones, y construya durante la exploración un **mapa de ocupación probabilístico**. El mapa se guarda como array y como imagen de mapa de bits para reutilizarlo en la práctica A3 (planificación de caminos).

El sistema desarrollado combina tres elementos:
1. una estimación de la pose del robot por **odometría de encoders**;
2. un **mapa de ocupación log-odds** actualizado con el lidar Hokuyo;
3. el **controlador de seguimiento de paredes de la A1**, ampliado con mejoras para explorar.

La planificación de caminos sobre el mapa es el objeto de la práctica A3 y queda fuera del alcance de esta.

## 2. Entorno y restricciones
- CoppeliaSim 4.10 Edu, escena `scenes/pioneer-lidar-hokuyo.ttt`, cliente Python mediante la ZMQ Remote API (paquete `core` del repositorio de la asignatura).
- Código propio en el paquete `a2/` y en el script `scripts/a2_mapping.py`.
- **Restricción de la asignatura:** no se puede usar ninguna función del simulador que devuelva la posición u orientación del robot. Toda la información de pose procede de los encoders de las ruedas (`sim.getJointPosition` de los motores). El lidar entrega distancias en el marco del propio sensor.
- La simulación se ejecuta en **modo síncrono** (`sim.setStepping(True)` y `sim.step()`). En cada paso de 50 ms se leen los encoders, los sónares y el lidar correspondientes al mismo instante; después se actualizan el mapa y el control y se avanza un paso.

### 2.1 Elección del sensor
El repositorio incluye dos escenas con lidar. Se eligió el **Hokuyo** frente al SICK:

| | Hokuyo | SICK |
|---|---|---|
| Datos | 684 distancias, una por haz | Puntos x, y, z |
| Haces sin obstáculo | Se publican (valor 5 m) y aportan espacio libre | Se descartan |
| Alcance / FOV | 5 m / 240° | 4 m / 270° |

Con el SICK, las zonas sin obstáculos a menos de 4 m (por ejemplo, una habitación vista a través de una puerta) no se marcan como libres. El mayor campo de visión del SICK no compensa, porque el robot hace un giro inicial de 360°.

[PENDIENTE: resultado de la calibración (`scripts/a2_calibrate_lidar.py`): orden de los haces y FOV medido.]

## 3. Estimación de la pose: odometría
Se usa el modelo cinemático del robot diferencial de las diapositivas del tema 3.3 (diap. 28–32), en forma incremental a partir del giro medido de cada rueda:

- Δs_l = r · Δφ_l y Δs_r = r · Δφ_r. Los ángulos de articulación son cíclicos, así que la diferencia se normaliza a [−π, π).
- Δs = (Δs_r + Δs_l) / 2 y Δθ = (Δs_r − Δs_l) / b.
- x ← x + Δs·cos(θ + Δθ/2); y ← y + Δs·sin(θ + Δθ/2); θ ← θ + Δθ.

Los parámetros se obtuvieron de la geometría de la escena: radio de rueda **r = 0.0975 m** y separación entre ruedas **b = 0.331 m**. El eje está 4.45 cm por delante del origen del robot, donde va montado el lidar, y la implementación tiene en cuenta ese desplazamiento.

El mapa se expresa en el marco de la pose inicial del robot, (0, 0, 0).

Integrar los encoders es preferible a integrar las velocidades ordenadas: mide el giro real de las ruedas tras la dinámica. Aun así, la odometría acumula error con los deslizamientos y los giros sobre sí mismo (diap. 3.2-20/24).

[PENDIENTE: valoración de la deriva observada en CoppeliaSim. ¿Paredes dobles al volver a zonas ya vistas? ¿Fue necesaria la corrección por scan matching + EKF (diap. 3.3-21, 3.4-7)? Si se implementó, describirla aquí y comparar los mapas con y sin corrección.]

## 4. Mapa de ocupación
### 4.1 Representación
Rejilla de 30 × 30 m con celdas de **0.05 m** (600 × 600), centrada en la pose inicial. Cada celda guarda la log-odds de ocupación, l = log(p / (1 − p)), con prior p = 0.5 (l₀ = 0, desconocido), como en la diap. 3.1-11.

La resolución de 5 cm es la que usa Cartographer (diap. 3.4-1). Con ella el robot, de unos 0.5 m, ocupa unas diez celdas: es un compromiso entre precisión y coste (criterios de la diap. 3.1-8).

### 4.2 Actualización
Para cada barrido del lidar, y siguiendo la regla de impactos y fallos de Cartographer (diap. 3.4-6):
- la celda donde termina un haz con impacto se actualiza como **ocupada**, l ← l + l_occ;
- todas las celdas atravesadas por el haz entre el sensor y el extremo, excluidas las de impacto, se actualizan como **libres**, l ← l + l_free;
- los haces sin impacto (alcance máximo) solo aportan espacio libre.

Es la actualización bayesiana recursiva (diap. 3.3-2/6) expresada en log-odds, en la que el producto de probabilidades se convierte en una suma (Thrun et al., cap. 9). Valores: l_occ = 0.85 (p ≈ 0.70) y l_free = −0.4 (p ≈ 0.40). Se recorta a [−5, 5] para que las celdas no se saturen y puedan corregirse (p_min/p_max, diap. 3.4-5).

Las celdas atravesadas se calculan con un **DDA entero** que recorre una celda por paso a lo largo del eje mayor y redondea el otro eje. Así visita las mismas celdas que el algoritmo de Bresenham, salvo en los empates. Está vectorizado con numpy para procesar los 684 haces a la vez. El barrido solo se integra cuando el robot se ha movido más de 5 cm o ha girado más de 3°.

La probabilidad se recupera como p = 1 − 1/(1 + eˡ). Una celda se considera libre si p < 0.35 y ocupada si p > 0.65.

### 4.3 Formato de salida
Para cada ejecución se guarda:
- `map.npz`: log-odds, celdas observadas, resolución, origen, trayectoria y umbrales libre/ocupado;
- `map.png`: probabilidad en escala de grises (`map_traj.png`: igual, con la trayectoria estimada);
- `map.pgm` + `map.yaml`: formato de mapas de ROS map_server (254 libre, 0 ocupado, 205 desconocido), directamente utilizable para planificar en la A3. El YAML lleva los umbrales por defecto de ROS (0.65 / 0.196), con los que el gris 205 se lee como desconocido y no como libre.

## 5. Controlador
El punto de partida es el **controlador de la A1, sin cambios**. Sigue la pared izquierda con los sónares 0 y 1 a unos 0.25 m mediante una corrección proporcional, y gira a la derecha casi parado si el frente (sónares 2–5) está a menos de 0.25 m.

Al reutilizarlo se vio que su rama "sin pared" (`min(front_left, left) > 1.0`) nunca se ejecuta: `get_sonar()` devuelve como máximo 1.0 m cuando no detecta nada. Sin pared actúa la corrección proporcional con error 0.75 (w_r = 1.75, w_l = 0.25 rad/s), que gira a la izquierda buscando la pared en un círculo cerrado de unos 0.22 m de radio. Si el robot arranca sin una pared a menos de 1 m a su izquierda, gira en círculos sin avanzar. Se ha mantenido el código tal como se entregó y se ha documentado.

El mapa se actualiza en cada paso con independencia del controlador.

### 5.1 Mejora 1: avanzar hasta encontrar una pared
La primera mejora es la que ya proponía la memoria de la A1: una **máquina de estados finitos** con un estado AVANZAR, que lleva al robot hasta una pared, y otro SEGUIR_PARED, que aplica la A1 (diap. 2.1-13). Así el robot ya no gira en círculos cuando no tiene una pared cerca.

Pasa a SEGUIR_PARED si hay un obstáculo delante (sónares 2–5) a menos de 0.5 m, o a un lado (sónares 0–1 o 6–7) a menos de 0.25 m.

Al dejar de ver la pared no se vuelve a AVANZAR. Al llegar de frente a una pared, la A1 gira y la deja en el lado contrario al que sigue, fuera de los sónares que mira; volver a AVANZAR en ese momento haría que el robot se marchara antes de llegar a seguirla.

### 5.2 Mejora 2: vagar en AVANZAR
En AVANZAR el robot no va recto: avanza a 0.15 m/s y cada 2–5 s (al azar) elige una velocidad de giro al azar entre −0.3 y +0.3 rad/s. Es el comportamiento *wander* (diap. 2.1-13), un caso del esquema *Noise* de Arkin (diap. 2.1-18). Así la pared a la que llega, y por tanto el recorrido, cambia de una ejecución a otra.

### 5.3 Mejora 3: seguir la pared por el lado más cercano
La A1 solo sigue la pared izquierda: con una pared a la derecha tendría que dar la vuelta para ponerla a su izquierda. Al encontrar la pared, el controlador elige el lado en que el obstáculo está más cerca: sónares 0–3 (izquierda) frente a 4–7 (derecha). En caso de empate elige la izquierda, como la A1.

Para seguir la pared derecha se reutiliza la A1 sin cambios: se reflejan los sónares (el sónar i pasa a ser el 7 − i, izquierda ↔ derecha), se aplica la A1 y se intercambian las velocidades de las ruedas.

### 5.4 Mejora 4: suavizar los giros y la velocidad
Era otra mejora pendiente de la A1. Su controlador salta de golpe de avanzar (1.0, 1.0 rad/s en las ruedas) a girar casi parado (−0.8, +0.3) cuando tiene una pared delante. En el robot real esos saltos hacen patinar las ruedas, y el deslizamiento es justo lo que la odometría no puede medir: la pose deriva y el mapa se deforma (diap. 3.2-20/24).

La orden de cualquier estado se convierte a velocidad lineal v y angular ω, y se limita cuánto pueden cambiar por segundo: 0.3 m/s² y 1.5 rad/s². Se limitan v y ω, y no cada rueda por separado, para que un giro se suavice sin cambiar de sentido. El cambio de seguir la pared a girar ante un obstáculo pasa a durar unos 0.4 s; en ese tiempo el robot avanza unos 2 cm más, con margen frente a los 0.25 m a los que gira la A1.

[PENDIENTE: comparar en CoppeliaSim la deriva y el mapa con y sin suavizado, si da tiempo.]

### 5.5 Máquina de estados completa

| Estado | Comportamiento | Transiciones |
|---|---|---|
| AVANZAR (inicial) | Avanza a 0.15 m/s con giros al azar de ±0.3 rad/s cada 2–5 s | → SEGUIR_PARED si hay un obstáculo delante a menos de 0.5 m o a un lado a menos de 0.25 m; el lado se fija entonces |
| SEGUIR_PARED | Controlador de la A1 por el lado más cercano: el original por la izquierda o reflejado por la derecha | — |

Las órdenes de ambos estados pasan por el suavizado de la mejora 4. No hay estado final: cada ejecución dura un tiempo fijo (`--max-time`), y se guarda el mapa al terminar.

Limitación: una vez en la pared, el robot la sigue hasta el final, así que puede repetir el mismo perímetro o dar vueltas a una isla sin descubrir nada nuevo. [PENDIENTE: valorar en CoppeliaSim cuánto de la escena recorre.]

[PENDIENTE, si se quiere contar el proceso: alternativas probadas y descartadas para salir de la pared (ver D5 en `docs/PLAN_A2.md`).]
## 6. Decisiones de diseño
[Resumir aquí la tabla de la sección 11.1 de `docs/PLAN_A2.md`: decisión, justificación y diapositiva o referencia. También las alternativas descartadas de la sección 10: EKF-SLAM sin landmarks, FastSLAM, Graph SLAM o Cartographer por coste, y el SICK.]

### 6.1 Parámetros
Todos están en `a2/params.py`. Los que tienen argumento también se pueden cambiar al ejecutar `scripts/a2_mapping.py`.

| Parámetro | Valor | Constante (argumento) |
|---|---|---|
| Celda del mapa | 0.05 m | `MAP_RESOLUTION` (`--res`) |
| l_occ / l_free / recorte | 0.85 / −0.4 / ±5 | `L_OCC` (`--l-occ`), `L_FREE` (`--l-free`), `L_MIN`/`L_MAX` |
| Umbrales libre / ocupado | p < 0.35 / p > 0.65 | `FREE_PROB` / `OCC_PROB` |
| Integración de un barrido | tras 5 cm o 3° | `SCAN_MIN_MOVE` / `SCAN_MIN_TURN` |
| Distancia a la pared (A1) | 0.25 m | `a1_wall_follow()` en `a2/controller.py` |
| Velocidad en AVANZAR | 0.15 m/s | `FORWARD_SPEED` |
| Vagar: giro máximo / cada cuánto | ±0.3 rad/s / 2–5 s | `WANDER_TURN_MAX` / `WANDER_PERIOD` |
| Pared encontrada (delante / lateral) | < 0.5 m / < 0.25 m | `WALL_FOUND_FRONT` / `WALL_FOUND_SIDE` |
| Aceleración máxima lineal / angular | 0.3 m/s² / 1.5 rad/s² | `MAX_LINEAR_ACCEL` / `MAX_ANGULAR_ACCEL` |
| Semilla del azar (vagar) | — | `--seed` |
| Duración de cada ejecución | 600 s | `--max-time` |

[PENDIENTE: añadir los parámetros de las mejoras y actualizar con los valores finales tras los ajustes en CoppeliaSim.]

## 7. Pruebas y resultados
[PENDIENTE. Para cada prueba: objetivo, parámetros, resultado y comentario.]
- **Tabla de resultados:** pegar `maps/report/tabla_resultados.md`.
- **Figura 1:** vista cenital de la escena (captura de CoppeliaSim) frente al mapa final de la mejor ejecución (`map.png`).
- **Figura 2:** evolución del mapa, 3–4 imágenes de `snapshots/`.
- **Figura 3:** curva de cobertura (`maps/report/cobertura.png`): A1 pura frente a la A1 con las mejoras.
- **Figura 4:** mosaico de mapas (`maps/report/mapas.png`) con la comparativa de resolución y de l_occ/l_free.

Pruebas mínimas:
1. A1 pura con los parámetros por defecto.
2. A1 con cada mejora, durante el mismo tiempo.
3. Celdas de 0.05 m frente a 0.10 m.
4. l_occ/l_free por defecto frente a valores más agresivos (1.2/−0.6).
5. Si se implementa, con y sin corrección de deriva.

## 8. Comentario crítico, conclusiones y mejoras
[PENDIENTE: comentar con los resultados reales. Puntos que conviene tratar:]
- **Deriva de la odometría:** dónde aparece (giros, choques) y su efecto en el mapa (paredes dobles), sin cierre de bucles.
- **Obstáculos por debajo del plano del lidar** (≈ 0.31 m): patas de la mesa, sofá… Los detectan los sónares, pero no quedan en el mapa.
- **Controlador de la A1:** su rama "sin pared" nunca se ejecuta (sec. 5), y sin pared el robot describe círculos cerrados de ≈ 0.22 m.
- **Limitaciones del seguimiento de paredes:** no llega al centro de las habitaciones, puede dar vueltas a una isla y no sabe cuándo ha terminado. Qué resuelve cada mejora y qué no; en particular, que el robot no deja nunca la pared que encuentra.
- **Coste computacional** en Python (modo síncrono).

**Mejoras propuestas:**
- exploración dirigida por el mapa (fronteras con planificación de caminos), que corresponde a la A3;
- corrección de la deriva por scan matching contra el mapa + EKF (diap. 3.3-21, 3.4-7);
- SLAM con cierre de bucles (Graph SLAM o Cartographer, diap. 3.2/3.4);
- fusión de los sónares en el mapa (modelo de Moravec y Elfes);
- mapa de costes con la distancia a los obstáculos (brushfire, diap. 3.1-52) para la A3.

## 9. Código externo y referencias
**Código externo:** todos los algoritmos del paquete `a2/` son propios: odometría, mapa log-odds, trazado de rayos y controlador. Librerías usadas solo como operaciones auxiliares:
- **numpy:** almacenamiento del mapa y cálculo vectorizado.
- **OpenCV** (`opencv-python`): lectura, escritura y visualización de imágenes.
- **matplotlib:** solo para la gráfica de cobertura de esta memoria (`scripts/a2_report.py`).
- **coppeliasim-zmqremoteapi-client** y el paquete `core` del repositorio de la asignatura: comunicación con CoppeliaSim.

Se ha usado como referencia, sin copiarlo literalmente:
- PythonRobotics (A. Sakai, licencia MIT, https://github.com/AtsushiSakai/PythonRobotics): la función `bresenham` de `Mapping/lidar_to_grid_map`, algoritmo de referencia del trazado de rayos.
- Formato PGM/YAML de ROS map_server (https://wiki.ros.org/map_server), para la compatibilidad con la A3.

[Si finalmente se copia código, indicar origen y propósito.]

**Referencias** (verificar los datos):
- Diapositivas de la asignatura: temas 2.1, 3.1, 3.2, 3.3 y 3.4 (ver `docs/RESUMEN_DIAPOSITIVAS.md`).
- S. Thrun, W. Burgard, D. Fox. *Probabilistic Robotics*. MIT Press, 2005 (cap. 9, Occupancy Grid Mapping).
- J. E. Bresenham. "Algorithm for computer control of a digital plotter". *IBM Systems Journal* 4(1), 1965.
- W. Hess, D. Kohler, H. Rapp, D. Andor. "Real-time loop closure in 2D LIDAR SLAM". ICRA 2016.
- H. Moravec, A. Elfes. "High resolution maps from wide angle sonar". ICRA 1985.
- R. A. Brooks. "A robust layered control system for a mobile robot". *IEEE J. Robotics and Automation* 2(1), 1986.

## Apéndice: código fuente
[Incluir como texto, en este orden:
- `scripts/a2_mapping.py` (bucle principal);
- `a2/controller.py`;
- `a2/params.py`, `a2/odometry.py`, `a2/lidar.py`, `a2/occupancy_grid.py`, `a2/map_io.py`.

Opcionales, porque son auxiliares: `a2/run_recorder.py`, `scripts/a2_calibrate_lidar.py` y `scripts/a2_report.py`. El simulador falso (`scripts/a2_fakesim.py`) no forma parte de la práctica.]
