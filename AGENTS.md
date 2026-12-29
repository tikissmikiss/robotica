# AGENTS.md

Repositorio de la asignatura de robótica para controlar un Pioneer 3-DX en el simulador CoppeliaSim mediante la ZMQ Remote API. Es un fork de `jdlope/robotica` (`origin` = `tikissmikiss/robotica`).

**Responde siempre al usuario en castellano.**

## Práctica A2 (mapas de ocupación): leer primero `docs/a2/PLAN_A2.md`
- **PROHIBIDO usar cualquier función de CoppeliaSim que dé la posición u orientación del robot** durante la simulación: `getObjectPosition`, `getObjectPose`, `getObjectOrientation`, `getObjectMatrix` y `getObjectVelocity` sobre el robot, etc.
  - La pose se estima con odometría de encoders (`sim.getJointPosition` de los motores).
  - `scripts/avoid.tangent.bug.py` incumple esta regla; no usarlo como base.
- El código de la A2 está en el paquete `a2/`, registrado en `pyproject.toml`; si cambia la lista de paquetes, hay que repetir `pip install -e .`.
  - Todos los parámetros ajustables están en `a2/params.py`. El mapa de ficheros está en la sección 6 de `docs/a2/PLAN_A2.md`.
  - **Sin planificación de caminos** (A*, fronteras con objetivo, seguimiento de caminos): es la tarea de la práctica A3 (D6 del plan).
  - El controlador está en `a2/controller.py`: la A1 sin cambios (`wall_follow_left`, y su reflejo `wall_follow_right`) dentro de una máquina de estados (`Controller`). Las mejoras se añaden de una en una, probándolas con el simulador falso y anotándolas en D5 del plan.
  - **Prima la legibilidad**: nombres descriptivos y documentación breve. `a2/controller.py` empieza con la tabla de estados y transiciones; mantenla al día.
  - **Los comentarios, docstrings y textos de `--help` solo documentan el funcionamiento y el uso**: qué hace, entradas y salidas, unidades y cómo se ejecuta.
    - Nada de decisiones de diseño, historia ni referencias (artículos, secciones del plan, carpetas de `maps/` o fechas): eso va en `docs/a2/PLAN_A2.md`.
    - El código va tal cual en el apéndice de la memoria (decisión del usuario, 20/12).
  - **Sin fragmentar de más**: un fichero por tema (no por clase o función), de unas 80–300 líneas. No crear ficheros de unas pocas decenas de líneas ni subpaquetes nuevos sin necesidad.
  - Script principal: `scripts/a2_mapping.py`.
  - Calibración del lidar: `scripts/a2_calibrate_lidar.py`.
  - Prueba sin CoppeliaSim: `python scripts/a2_fakesim.py [--show]`. Guarda en `results/simulation_<fecha_hora>/`, que está en `.gitignore`. Es un simulador 2D falso que ejecuta el mismo `main()`. Sirve para depurar la lógica; no sustituye a la prueba en CoppeliaSim.
  - Material para la memoria: `python scripts/a2_report.py`. Lee `maps/*/map.json` y escribe en `maps/report/` las tablas, la curva de cobertura y el mosaico de mapas. Necesita `pip install -e ".[report]"`.
    - Con `--runs maps/a maps/b --out docs/a2/evidencias/<tema>` genera la comparación de solo esas ejecuciones.
  - Vista cenital de la escena: `python scripts/a2_scene_topview.py`.
  - Evaluación de los mapas contra la escena (precisión, celdas fantasma o paredes dobles, cobertura de paredes): `python scripts/a2_evaluate.py maps/a maps/b --out docs/a2/evidencias/<tema>`.
  - Cada ejecución guarda `raw_log.npz` (encoders y barridos). `python scripts/a2_replay.py maps/<ejecución> --name <nuevo> [--occ-max-range …]` reconstruye el mapa con otros parámetros sin CoppeliaSim; con los mismos parámetros sale idéntico. Así se comparan parámetros del mapa sobre el mismo recorrido.
  - Simular siempre con `--show` (el usuario quiere ver el mapa), también en el simulador falso. En el portátil, CoppeliaSim con la vista 3D lo apagó varias veces por temperatura: usar `--no-render` y no lanzar cálculos pesados mientras simula.
  - Mapa definitivo para la A3: `maps/final/`. Figuras que justifican cada decisión: `docs/a2/evidencias/` (las de `docs/a2/evidencias/fakesim/` son solo historial de depuración).
  - Borrador de la memoria: `docs/a2/MEMORIA_BORRADOR.md`, completo desde el 19/12. La memoria generada (Word y PDF) está en `memoria/`; el generador no está en el repositorio, por decisión del usuario. Ver `docs/a2/PLAN_A2.md`, sec. 0.0. **La memoria no menciona el simulador falso**: si una decisión se tomó con él y necesita evidencia, se genera en CoppeliaSim. **Tampoco cita las diapositivas** ni dice «lo visto en clase» o «en la asignatura»: basta con nombrar el algoritmo, y solo se cita un artículo cuando se ha tomado de él algo concreto (ver `docs/a2/PLAN_A2.md`, sec. 0.0). **Es autocontenida**, porque el profesor no tiene el repositorio: sin rutas, carpetas de `maps/`, nombres internos de las ejecuciones ni referencias al plan. Las ejecuciones van como E1–E15; la correspondencia con `maps/` está en `docs/a2/PLAN_A2.md`, sec. 0.0.
- Solo se usa el lidar Hokuyo (`scenes/pioneer-lidar-hokuyo.ttt`).
- Los mapas generados van a `maps/` y se versionan, porque son la entrada de la práctica A3.
- Todas las decisiones de diseño se registran en `docs/a2/PLAN_A2.md`.

## Práctica A3 (planificación de caminos): leer primero `docs/a3/PLAN_A3.md`
- Entrega: 22/01/2027. Enunciado traducido en la sec. 1 del plan. Resumen de las diapositivas de planificación (4.1, 4.2 y lo útil de 3.1, 1.5 y 2.1), con su número: `docs/a3/RESUMEN_DIAPOSITIVAS.md`.
- Entrada principal: el mapa de la A2, `maps/final/map.npz` (`a2.load_map()`). Las celdas desconocidas son obstáculo (decisión del usuario, 29/12).
- Se repite el procedimiento de la A2: decisiones en el plan, figuras en `docs/a3/evidencias/`, borrador de la memoria en `docs/a3/MEMORIA_BORRADOR.md` y memoria en Word y PDF. Valen las mismas reglas de código y de memoria que en la A2, salvo que el plan diga otra cosa.
- Código en el paquete `a3/` y en `scripts/a3_*.py`; imágenes de los mundos de Wikimedia en `worlds/`, con su licencia. El mapa de ficheros está en D3 del plan, y el calendario, en su sec. 7.
- CoppeliaSim es opcional (solo si sobra tiempo).
- Todas las decisiones de diseño se registran en `docs/a3/PLAN_A3.md`.

## Instalación y ejecución
- Instalación: `pip install -e .`. El paquete se llama `coppeliasim_core`, pero se importa como `core`. Los scripts y notebooks hacen `from core import Coppelia, P3DX`, así que fallan si el paquete no está instalado.
- Nada funciona sin una instancia de CoppeliaSim abierta con una escena cargada (`scenes/*.ttt`, CoppeliaSim 4.10). `Coppelia()` se conecta al instanciarse y se bloquea o falla si el simulador no está abierto.
- No hay tests, linters ni CI. El comportamiento de los controladores no se puede verificar sin el simulador. Como mucho, comprueba la sintaxis con `python -m py_compile scripts/<fichero>.py`.
- Los scripts se ejecutan desde la raíz del repositorio: `python scripts/avoid.py`. El `python avoid.py` del README está desactualizado.
- `notebooks/S1_acrobot-neat.ipynb` no usa CoppeliaSim. Necesita `neat-python`, `scipy` y `matplotlib`, que no están en `pyproject.toml`. Además, carga `S1_neat-ff.cfg` con una ruta relativa, así que hay que ejecutarlo desde `notebooks/`.

## Arquitectura
- `core/coppelia.py`, clase `Coppelia`: gestiona la conexión con `start_simulation()`, `is_running()` y `stop_simulation()`. Al arrancar pone los idle FPS a 0 y al parar los restaura, así que esas dos llamadas deben ir siempre emparejadas.
- `core/p3dx.py`, clase `P3DX(sim, robot_id, use_camera=False, use_lidar=False)`: los objetos de la escena se buscan en `/{robot_id}/leftMotor`, `/ultrasonicSensor[i]` (16 sónares), `/camera` y `/lidar`. El alias del robot en la escena debe ser `PioneerP3DX`.
  - `set_wheel_velocities(w_r, w_l)` recibe primero la **rueda derecha**. `set_speed(left, right)` está obsoleto.
  - `get_sonar()` devuelve 16 distancias en metros. Si un sónar no detecta nada, devuelve `SONAR_MAX` (1.0). Los sensores 3 y 4 apuntan hacia delante.
  - La cámara y el lidar solo están disponibles si se pasa el flag `use_*` correspondiente.
- Todos los scripts siguen el mismo patrón: `Coppelia()` → `P3DX(coppelia.sim, 'PioneerP3DX')` → `start_simulation()` → `while is_running(): leer → calcular → set_wheel_velocities` → `stop_simulation()`. El bucle termina al parar la simulación desde la interfaz de CoppeliaSim.

## Convenciones
- `scripts/avoid.py` es el ejemplo de referencia del repositorio original. Los ficheros `avoid.<nombre>.<variante>.py` son variantes propias o de alumnos (por ejemplo, `avoid.jose.ok.py` y `avoid.tangent.bug.py`). Los experimentos nuevos van en un fichero de variante nuevo, sin tocar el de referencia.
- Los comentarios del código y el material de la asignatura están en castellano, con tildes. Mantén la codificación UTF-8 y la cabecera GPL de los ficheros fuente.
- Los cambios visibles para el usuario se anotan en `CHANGELOG.md` (formato Keep a Changelog). En cada release se sube la `version` de `pyproject.toml`.
- `slides/` contiene los PDF de la asignatura y `Temario.txt`. Son solo material de consulta.
