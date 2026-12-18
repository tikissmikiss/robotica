# A2. Construcción de mapas — BORRADOR DE LA MEMORIA

> **Instrucciones (borrar al pasar a limpio).**
> - Borrador en Markdown para pasarlo a Word o Google Docs con el mismo formato que la memoria de la A1 (`slides/Practica_1_Andres_Chen_y_Jose_Herce.pdf`) y exportarlo a PDF.
> - Las partes que no dependen de las pruebas ya están redactadas. Lo marcado **[PENDIENTE: …]** se rellena con los resultados de CoppeliaSim (ver `docs/PLAN_A2.md`, sec. 0.3).
> - Tablas y figuras: `python scripts/a2_report.py` genera en `maps/report/` las tablas (`tabla_resultados.md/.csv`), la curva `cobertura.png` y el mosaico `mapas.png`. Cada ejecución tiene además su `map_traj.png` y su carpeta `snapshots/`.
> - **No usar resultados del simulador falso** (`results/`).
> - Verificar los datos bibliográficos de la sección 10 antes de entregar.

---

**Portada:** 2026 · A2. Construcción de mapas · MUIA – Robots Autónomos · Andres Chen Luo y Jose Herce Preciado

## 1. Introducción
El objetivo de esta práctica es ampliar el controlador de navegación de la práctica A1 para que el Pioneer 3-DX explore de forma autónoma el entorno simulado en CoppeliaSim sin quedar atrapado en zonas o habitaciones, y construya durante la exploración un **mapa de ocupación probabilístico**. El mapa se guarda como array y como imagen de mapa de bits para reutilizarlo en la práctica A3 (planificación de caminos).

El sistema desarrollado combina cuatro elementos:
1. una estimación de la pose del robot por **odometría de encoders**;
2. un **mapa de ocupación log-odds** actualizado con el lidar Hokuyo;
3. una estrategia de **exploración por fronteras con planificación A\***;
4. el **controlador de seguimiento de paredes de la A1** como capa reactiva, todo coordinado por una máquina de estados finitos.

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

Las celdas atravesadas se calculan con un **DDA entero** que recorre una celda por paso a lo largo del eje mayor, el mismo conjunto de celdas que el algoritmo de Bresenham. Está vectorizado con numpy para procesar los 684 haces a la vez. El barrido solo se integra cuando el robot se ha movido más de 5 cm o ha girado más de 3°.

La probabilidad se recupera como p = 1 − 1/(1 + eˡ). Una celda se considera libre si p < 0.35 y ocupada si p > 0.65.

### 4.3 Formato de salida
Para cada ejecución se guarda:
- `map.npz`: log-odds, celdas observadas, resolución, origen y trayectoria;
- `map.png`: probabilidad en escala de grises;
- `map.pgm` + `map.yaml`: formato de mapas de ROS map_server (254 libre, 0 ocupado, 205 desconocido), directamente utilizable para planificar en la A3.

## 5. Arquitectura de control
Se adopta una **arquitectura híbrida** (diap. 2.1-30): una capa reactiva garantiza la seguridad y una capa deliberativa usa el mapa para explorar. Sigue la descomposición por comportamientos "evitar obstáculos → vagar → explorar → construir mapas" de la diap. 2.1-8, con arbitraje por prioridades al estilo de la subsunción (Brooks; diap. 2.1-10/13).

La coordinación se hace con una **máquina de estados finitos**, que era la primera mejora propuesta en la memoria de la A1:

| Estado | Comportamiento | Transiciones |
|---|---|---|
| GIRO_INICIAL | Una vuelta completa sobre sí mismo (el Hokuyo cubre 240°) | → PLANIFICAR |
| PLANIFICAR | Elige una frontera y planifica con A* | → IR_A_FRONTERA, SEGUIR_PARED (sin camino), FIN (sin fronteras) |
| IR_A_FRONTERA | Sigue el camino con control de rumbo | → PLANIFICAR (objetivo alcanzado, frontera desaparecida, camino bloqueado o replanificación cada 2 s), SEGUIR_PARED (obstáculo frontal < 0.25 m) |
| SEGUIR_PARED | **Controlador de la A1** durante 3 s (seguridad) o 15 s (sin camino) | → PLANIFICAR |
| RECUPERAR | Retrocede si hay espacio detrás y gira un ángulo aleatorio (esquema *Noise* de Arkin, diap. 2.1-18) | → PLANIFICAR |
| FIN | Para el robot y guarda el mapa | — |

Desde cualquier estado de movimiento se pasa a RECUPERAR si se detecta un **atasco**: menos de 5 cm de desplazamiento y menos de 0.3 rad de giro en 5 s.

El controlador de la A1 se conserva sin cambios: sigue la pared izquierda con los sónares 0 y 1, gira a la derecha si el frente está a menos de 0.25 m y busca pared si no la detecta a menos de 1 m.

Como referencia, también se implementó un modo **`wall`**: la A1 con máquina de estados, sin planificación. Tiene tres estados:
- **AVANZAR:** recto hasta encontrar un obstáculo.
- **SEGUIR_PARED:** el controlador de la A1.
- **SALIR_DE_PARED:** si en 30 s no se descubren al menos 0.25 m² nuevos (por ejemplo, dando vueltas a una isla), gira un ángulo aleatorio de 90–180° y vuelve a AVANZAR.

## 6. Exploración por fronteras y A*
- **Fronteras** (Yamauchi, 1997): celdas libres con algún vecino desconocido. Se agrupan por componentes conexas de 8-conectividad y se descartan los grupos menores de 0.4 m.
- **Espacio de configuración:** los obstáculos se dilatan con un radio de 0.30 m, de modo que el robot se puede tratar como un punto (suma de Minkowski, diap. 4.1-16/18). Lo desconocido no es transitable. Para que A* sea rápido en Python, la planificación usa una rejilla reducida de 0.10 m.
- **Selección del objetivo:** para las seis fronteras más próximas se calcula el camino con **A\*** (8-conectividad, costes 1 y √2, heurística octil admisible; diap. 4.1-23/37/45) y se elige la de **camino más corto**.
  - Al replanificar se favorece el objetivo actual (su coste se multiplica por 0.7) para no oscilar entre fronteras.
  - Si ninguna es alcanzable, se reintenta con una celda menos de inflado (puertas estrechas).
  - Las fronteras que fallan repetidamente, o en las que se agota el tiempo, pasan a una lista negra.
- **Seguimiento del camino:** punto objetivo a 0.35 m por delante sobre el camino y control proporcional del rumbo (v ≤ 0.25 m/s; giro sobre sí mismo si el error supera 0.9 rad). La capa reactiva de sónares actúa entre subobjetivos, como proponen las diapositivas de algoritmos Bug (diap. 1.5-37).
- **Criterio de fin:** no quedan fronteras alcanzables. Esta es la principal ventaja frente al seguimiento de paredes, que no sabe cuándo ha terminado.

## 7. Decisiones de diseño
[Resumir aquí la tabla de la sección 11.1 de `docs/PLAN_A2.md`: decisión, justificación y diapositiva o referencia. También las alternativas descartadas de la sección 10: EKF-SLAM sin landmarks, FastSLAM, Graph SLAM o Cartographer por coste, el SICK, y el seguimiento de paredes puro.]

### 7.1 Parámetros
| Parámetro | Valor | Dónde |
|---|---|---|
| Celda del mapa | 0.05 m | `--res` |
| l_occ / l_free / recorte | 0.85 / −0.4 / ±5 | `--l-occ`, `--l-free` |
| Umbrales libre / ocupado | p < 0.35 / p > 0.65 | `a2/occupancy_grid.py` |
| Radio de inflado | 0.30 m | `--robot-radius` |
| Rejilla de planificación | 0.10 m | `Explorer(plan_factor=2)` |
| Tamaño mínimo de frontera | 0.40 m | `Explorer(min_frontier)` |
| Velocidad máx. / giro máx. | 0.25 m/s / 0.9 rad/s | `a2/controller.py` |
| Replanificación | cada 2 s | `REPLAN_PERIOD` |
| Detección de atasco | < 5 cm y < 0.3 rad en 5 s | `STUCK_*` |
| Modo `wall`: salir de la pared | 30 s sin +0.25 m² | `NOINFO_*` |

[PENDIENTE: actualizar con los valores finales tras los ajustes en CoppeliaSim.]

## 8. Pruebas y resultados
[PENDIENTE. Para cada prueba: objetivo, parámetros, resultado y comentario.]
- **Tabla de resultados:** pegar `maps/report/tabla_resultados.md`.
- **Figura 1:** vista cenital de la escena (captura de CoppeliaSim) frente al mapa final de la mejor ejecución (`map.png`).
- **Figura 2:** evolución del mapa, 3–4 imágenes de `snapshots/`.
- **Figura 3:** curva de cobertura (`maps/report/cobertura.png`): fronteras + A* frente al modo `wall`.
- **Figura 4:** mosaico de mapas (`maps/report/mapas.png`) con la comparativa de resolución y de l_occ/l_free.

Pruebas mínimas:
1. Exploración con los parámetros por defecto.
2. Modo `wall` (A1 con máquina de estados) durante el mismo tiempo.
3. Celdas de 0.05 m frente a 0.10 m.
4. l_occ/l_free por defecto frente a valores más agresivos (1.2/−0.6).
5. Si se implementa, con y sin corrección de deriva.

## 9. Comentario crítico, conclusiones y mejoras
[PENDIENTE: comentar con los resultados reales. Puntos que conviene tratar:]
- **Deriva de la odometría:** dónde aparece (giros, choques) y su efecto en el mapa (paredes dobles), sin cierre de bucles.
- **Obstáculos por debajo del plano del lidar** (≈ 0.31 m): patas de la mesa, sofá… Los cubre la capa de sónares, pero no quedan en el mapa.
- **Seguimiento de paredes frente a fronteras:** cobertura, tiempo y criterio de fin.
- **Inflado y puertas estrechas:** compromiso entre seguridad y alcanzabilidad.
- **Elección de la frontera más cercana:** puede generar recorridos de ida y vuelta.
- **Coste computacional** en Python (modo síncrono).

**Mejoras propuestas:**
- corrección de la deriva por scan matching contra el mapa + EKF (diap. 3.3-21, 3.4-7);
- SLAM con cierre de bucles (Graph SLAM o Cartographer, diap. 3.2/3.4);
- fusión de los sónares en el mapa (modelo de Moravec y Elfes);
- selección de fronteras por ganancia de información;
- mapa de costes con la distancia a los obstáculos (brushfire, diap. 3.1-52) para la A3.

## 10. Código externo y referencias
**Código externo:** todo el código del paquete `a2/` es propio. Se ha usado como referencia, sin copiarlo literalmente:
- PythonRobotics (A. Sakai, licencia MIT, https://github.com/AtsushiSakai/PythonRobotics): la función `bresenham` de `Mapping/lidar_to_grid_map` (algoritmo de referencia del trazado de rayos) y `PathPlanning/AStar` (estructura del A*).
- Formato PGM/YAML de ROS map_server (https://wiki.ros.org/map_server), para la compatibilidad con la A3.

[Si finalmente se copia código, indicar origen y propósito.]

**Referencias** (verificar los datos):
- Diapositivas de la asignatura: temas 1.5, 2.1, 3.1, 3.2, 3.3, 3.4 y 4.1 (ver `docs/RESUMEN_DIAPOSITIVAS.md`).
- S. Thrun, W. Burgard, D. Fox. *Probabilistic Robotics*. MIT Press, 2005 (cap. 9, Occupancy Grid Mapping).
- B. Yamauchi. "A frontier-based approach for autonomous exploration". IEEE CIRA, 1997.
- J. E. Bresenham. "Algorithm for computer control of a digital plotter". *IBM Systems Journal* 4(1), 1965.
- W. Hess, D. Kohler, H. Rapp, D. Andor. "Real-time loop closure in 2D LIDAR SLAM". ICRA 2016.
- H. Moravec, A. Elfes. "High resolution maps from wide angle sonar". ICRA 1985.
- P. E. Hart, N. J. Nilsson, B. Raphael. "A formal basis for the heuristic determination of minimum cost paths". *IEEE Trans. SSC* 4(2), 1968.
- R. A. Brooks. "A robust layered control system for a mobile robot". *IEEE J. Robotics and Automation* 2(1), 1986.

## Apéndice: código fuente
[Incluir como texto: `a2/odometry.py`, `a2/lidar.py`, `a2/occupancy_grid.py`, `a2/astar.py`, `a2/frontiers.py`, `a2/controller.py` y `scripts/a2_mapping.py`.]
