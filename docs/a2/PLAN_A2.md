# Plan Práctica A2 — Construcción de mapas (MUIA Robots Autónomos)

> Este plan recoge la investigación y las decisiones de diseño para que cualquier agente o equipo pueda continuar el trabajo.
> Ubicación: `docs/a2/PLAN_A2.md`. Hay que mantenerlo actualizado cuando cambie una decisión.
> Fecha: 18/12/2026; última actualización: 20/12/2026. **Entrega: domingo 20/12/2026** (memoria PDF en Moodle).

## 0. CÓMO CONTINUAR EN OTRO EQUIPO (leer primero)

### 0.0 Estado al cambiar de equipo (19/12, noche): solo queda la memoria
**El código y las pruebas están terminados.** El usuario está satisfecho con el mapa final. Lo que queda es redactar la memoria a partir de `docs/a2/MEMORIA_BORRADOR.md`.

1. **Preparar el equipo:**
   ```bash
   git pull
   source .venv/bin/activate          # o crear el entorno (0.2)
   pip install -e ".[report]"         # a2 + matplotlib para las figuras
   ```
   CoppeliaSim no hace falta para la memoria. Todas las figuras y tablas están en el repositorio y se regeneran sin él (punto 4).
2. **Mapa definitivo para la A3:** `maps/final/`, copia de `maps/c2_final_seed2` (paso 7 de 0.3). Contra la escena da 99.9 % de precisión, 0 celdas fantasma y 97.9 % de las paredes cubiertas (D8).
3. **Memoria:** generada el 19/12 (noche) en `memoria/`, en Word (`.docx`) y PDF (44 páginas desde el 20/12, unas 25 de texto y el resto del apéndice de código). Sale del borrador `docs/a2/MEMORIA_BORRADOR.md`, con portada en el formato de la A1, índice y las 11 figuras con pie, numeradas por orden de aparición. El generador **no está en el repositorio** (decisión del usuario), sino en el portátil de José: `~/muia/robots_autonomos/herramientas/a2_build_memoria.py`. Para cambiar la memoria se edita el borrador y se regenera: desde la raíz del repo y con el entorno activado, `python ~/muia/robots_autonomos/herramientas/a2_build_memoria.py`. Así el Word y el PDF salen siempre del mismo texto; con `--out DIR` se generan en otra carpeta, sin tocar `memoria/`. El primer generador estaba en `/tmp` y se perdió al reiniciar el equipo (19/12, 23:45). El actual se reconstruyó el 20/12 y reproduce la memoria del commit `b640c4f`: el Word es idéntico salvo la fecha, y el PDF tiene el mismo texto y las 45 páginas iguales píxel a píxel. Falta:
   - revisar la propuesta de conclusiones (sec. 8);
   - abrir el Word, actualizar el índice si no lo hace solo y exportar el PDF definitivo desde Word;
   - ~~verificar las referencias (sec. 9)~~: hecho el 20/12 contra los textos originales (los artículos en las webs de sus autores y el libro en PDF). Están en formato APA (7.ª ed., en castellano), con páginas y DOI; las citas del texto llevan el año y, en el libro, la sección o la tabla. La búsqueda en dos niveles se presenta como «basada en la de Olson (2009)», porque es una versión simplificada: solo afina alrededor de la mejor pose gruesa.
   - **Regla:** la memoria no menciona el simulador falso ni las pruebas de velocidad, salvo la del vídeo (×3).
   - **Regla** (decisión del usuario, 19/12, noche): la memoria no cita las diapositivas ni usa expresiones como «lo visto en clase» o «en la asignatura». Basta con nombrar el algoritmo (EKF, Bug1, GraphSLAM…). Solo se cita un artículo o libro cuando se ha tomado de él algo concreto, y son cuatro casos: la función de coste del scan matching (Hess et al., 2016), la búsqueda en dos niveles (Olson, 2009), el *likelihood field* y el grosor α/2 del modelo inverso del sensor (Thrun et al., §6.4 y tabla 9.2). Excepción (decisión del usuario, 20/12): la mejora propuesta de añadir los sónares al mapa cita el modelo de cono de Moravec y Elfes (1985), con su referencia en la sec. 10 de la memoria (datos verificados en Crossref). También se citan (decisión del usuario, 20/12) el software de Cartographer, porque el `max_range` no está en las diapositivas ni en Hess et al. sino en su código (`local_trajectory_builder_2d.cc`, versión 2.0.0 de 2021), y la memoria de la A1 (Chen Luo y Herce Preciado, 2026), de la que salen el controlador base y las mejoras 1 y 4. Las referencias a diapositivas de este plan son solo internas.
   - **Regla** (decisión del usuario, 20/12): en el código, los comentarios, docstrings y textos de `--help` solo documentan el funcionamiento y el uso. No mencionan decisiones de diseño, historia ni referencias (artículos, secciones de este plan, carpetas de `maps/` o fechas): todo eso está aquí. El apéndice de la memoria es el código tal cual: los 9 ficheros de `APPENDIX` del generador (desde el 20/12 incluye `a2/__init__.py`, al que remite la licencia de los demás), que son los que lista el borrador. El 20/12 se resumió así la documentación de `a2/` y de `scripts/a2_*.py` sin cambiar el código (mismo árbol sintáctico), y la memoria pasó de 45 a 44 páginas con el cuerpo idéntico.
   - **Regla** (decisión del usuario, 20/12): la memoria es **autocontenida**, porque el profesor no tendrá el repositorio. No contiene nada que solo se pueda revisar en él: rutas, carpetas de `maps/`, nombres internos de las ejecuciones, este plan, `AGENTS.md` ni nada de la coordinación entre el usuario, el asistente y los agentes. Cuenta qué se hizo, cómo, qué problemas surgieron, cómo se resolvieron y qué decisiones se tomaron. Puede nombrar las herramientas auxiliares (calibración, vista cenital, evaluación, reproducción, tablas y figuras) y decir qué hacen, pero su código no va en el apéndice.
   - **Regla** (decisión del usuario, 20/12): la memoria no menciona que la rama «sin pared» de la A1 nunca se ejecuta (ver D5), porque es intrascendente para la A2. Solo describe lo que hace la A1 sin una pared cerca (gira en círculos), que es lo que justifica la mejora 1, y dice que las mejoras se añaden alrededor de la A1 sin modificarla.
   - **Regla** (decisión del usuario, 20/12): la memoria es breve, clara y concisa, con términos simples («subir/bajar la probabilidad de ocupación», no «liberar» ni «rebajar»). El 20/12 se revisó entera con ese criterio, sin cambiar ningún dato ni las tablas de datos. Se definen barrido, haz, impacto y rayo donde aparecen por primera vez (secs. 2.1 y 4.2) y se dice cómo se numeran los sónares (sec. 5). Las notas de la tabla de resultados pasan a una lista por columnas, la lista E1–E15 se resume y los borrados de paredes van en una tabla (sec. 7.2); se quitan las repeticiones entre secciones. Las URL van como enlaces, para que el PDF no las divida por sílabas.
   - **Estructura** (decisión del usuario, 20/12): la memoria cuenta primero el diseño final (secs. 3–5), luego cómo se prueba (sec. 6) y después los resultados agrupados por problema (sec. 7), y cada resultado se cuenta una sola vez. La tabla de decisiones va después de los resultados, como resumen (sec. 8), y los parámetros pasan al apéndice A. Las figuras se renumeraron por orden de aparición: la de las celdas de 0.10 m pasó a ser la 4, y las de paredes dobles, alcance, mejora 5 y cierre de la vuelta, la 5–8. Ver 0.6.
   - **Ejecuciones E1–E15** (20/12): la memoria numera las ejecuciones por orden cronológico, el de su tabla de resultados:

     | E | Carpeta | E | Carpeta | E | Carpeta |
     |---|---|---|---|---|---|
     | E1 | `prueba1` | E6 | `a5_res010` | E11 | `b2_alcance3_seed2` |
     | E2 | `prueba2_corr` | E7 | `a5_locc12` | E12 | `b3_vuelta396_seed2` |
     | E3 | `prueba3_alterna` | E8 | `a5_gain5` | E13 | `b4_cierre_vuelta_seed2` |
     | E4 | `prueba4_alterna` | E9 | `a5_seed2` | E14 | `c1_completo_seed2` |
     | E5 | `a5_nocorr` | E10 | `b1_alcance3` | E15 | `c2_final_seed2` (= `maps/final`) |

     Las reproducciones de `a2_replay.py` no tienen número. La memoria las presenta como configuraciones del mapa sobre los datos de E10 (`b1_alcance_inf`, `b1_margen03`, `b1_protegido_m01`), E13 (`b4_alcance_inf`, `b4_margen03`) y E14 (`c1_alcance_inf`, `c1_protegido`, `c1_protegido_m01`, `c1_repeticion`). La misma lista está en `RUNS` del generador. Con ella monta las figuras de mapas: todos los de una figura, recortados a la misma zona para que tengan la misma escala. A las imágenes de evaluación y de evolución les quita el rótulo con el nombre interno, y la figura 10 la dibuja con matplotlib a partir de `coverage` de cada `map.json`. Las secciones 5.5 (mejora 5) y 5.6 (máquina de estados completa) se intercambiaron ese día, y las tablas no van numeradas (decisiones del usuario).
   - **Fórmulas** (19/12, noche): en el borrador se escriben en LaTeX, `$…$` en línea y `$$…$$` aparte, y GitHub las muestra. En el Word son ecuaciones nativas de Word y en el PDF, imágenes vectoriales dibujadas con matplotlib. Por eso solo vale el TeX que entiende matplotlib (no `\nolimits`, `\lvert` ni `\tfrac`). Si se edita el Word a mano, las fórmulas nuevas se insertan con su editor de ecuaciones.
   - **Vídeo:** <https://youtu.be/jkASDbWPeQ8>, enlazado en las secciones 1 y 7. Se grabó con la configuración final, la semilla 2 y `--speed-scale 3`. La memoria lo presenta como la comprobación de que el mapeado sigue siendo fiable con el robot más rápido (decisión del usuario), con la evidencia en `docs/a2/evidencias/video_x3/`: el mapa es idéntico celda a celda al de la prueba a ×3 sin dibujar la escena (99.7 / 0.1 / 98.0) y el rumbo corregido sube de 3.5 a 14.7 rad. Las demás pruebas de velocidad (×2, ×4 y ×6; falla con ×6) no van en la memoria y están fuera del repositorio, en `results/velocidad/` de este equipo.
4. **Dónde está cada cosa:**
   - Historia de cada decisión, con su evidencia: D5 (controlador; mejora 5 con el cierre de vuelta y el criterio de parada), D7 (corrección de deriva) y **D8 (paredes dobles: diagnóstico, modelo del sensor, borrado de paredes)**. Tabla de justificaciones: 11.1.
   - Figuras: `docs/a2/evidencias/<tema>/` (`evaluacion.md` + una figura por mapa) y `maps/report/` (tabla general, cobertura y mosaico). Las de `docs/a2/evidencias/fakesim/` no van en la memoria.
   - Ejecuciones: `maps/<nombre>/`, con `map.json`, capturas y, desde `b1_alcance3`, los datos en bruto (`raw_log.npz`). Las carpetas sin `raw_log.npz` cuyo `map.json` tiene `replayed_from` son reproducciones de `a2_replay.py` sobre los datos de otra ejecución.
   - Regenerar las figuras:
     - `python scripts/a2_report.py [--runs … --out …]`;
     - `python scripts/a2_evaluate.py maps/a maps/b --out docs/a2/evidencias/<tema>`;
     - `python scripts/a2_replay.py maps/<ejecución> --name <nuevo> [parámetros]`, que reconstruye un mapa sin CoppeliaSim.
5. **Si hay que volver a simular** (no debería hacer falta):
   - usar siempre `--show` y, en un portátil, `--no-render`;
   - con la vista 3D, el portátil de José se apagó tres veces por temperatura (99 °C) el 19/12. Allí se usó un vigilante fuera del repositorio (`/tmp/opencode/tools/thermal_guard.sh`), que pasa a `powerprofilesctl set power-saver` por encima de 90 °C y vuelve a `balanced` por debajo de 75 °C;
   - no lanzar cálculos pesados mientras simula;
   - la configuración por defecto es la del mapa final: `python scripts/a2_mapping.py --seed 2 --max-time 900 --show --no-render`, que termina sola hacia los 633 s.

### 0.1 Estado al cambiar de equipo (18/12; historial)
- El código de la fase 1 (odometría, mapa log-odds y guardado) está escrito (sección 6b) y **solo se ha probado con el simulador falso** `scripts/a2_fakesim.py`.
- **El 18/12 se eliminó la planificación de caminos** (fronteras + A*): es la tarea de la práctica A3 y queda fuera del alcance de la A2 (decisión del usuario). El controlador es ahora **el de la A1, sin cambios**. Las mejoras para explorar se añadirán poco a poco sobre él (D5).
- **19/12: puesta en marcha en CoppeliaSim 4.10** (0.3), en el equipo de José:
  - lidar calibrado (`ccw`, ángulos exactos corregidos);
  - `maps/prueba1` (odometría pura): paredes dobles → **fase 3 implementada** (scan matching + EKF, 0.5), y `maps/prueba2_corr` sale con paredes nítidas;
  - el robot daba vueltas a una isla → **mejora 5** del controlador (D5): cambiar de pared en cada vuelta completa;
  - Ctrl+C robusto.
- En el equipo de José había un stash (18/12) con trabajo anterior a la reorganización del código. Por decisión del usuario, **no era válido** lo que contradijera este plan. Solo se recuperaron la comprobación del lidar con los paquetes de los sensores de visión, el arreglo del Ctrl+C y la puntuación vectorizada del *likelihood field*. Se descartó el 19/12; no está en el repositorio.
- **Regla para la memoria (usuario, 19/12):** no se menciona el simulador falso. Si una decisión se tomó con él y necesita evidencia, la evidencia se genera en CoppeliaSim. Las del simulador falso están en `docs/a2/evidencias/fakesim/` solo como historial de depuración.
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
   Debe terminar por tiempo máximo, o antes si cierra una vuelta interior y otra exterior (criterio de parada, D5). Es solo una prueba de depuración: los resultados de la práctica son los de CoppeliaSim.
   - Los resultados se guardan en `results/simulation_<AAAAMMDD_HHMMSS>/` en la raíz del proyecto, sea cual sea el directorio actual.
   - `results/` está en `.gitignore`: son pruebas de depuración, no resultados de la práctica.
   - Los mapas reales de CoppeliaSim van en `maps/` y sí se versionan.

### 0.3 Puesta en marcha en CoppeliaSim (en este orden)
Todo se ejecuta desde la raíz del repo con CoppeliaSim abierto y **`scenes/pioneer-lidar-hokuyo.ttt`** cargada, con la simulación parada. Los scripts la arrancan y la paran ellos mismos.

Para abrir CoppeliaSim con la escena desde la terminal (ruta del equipo de José; adaptarla en otro equipo):
```bash
~/muia/robots_autonomos/coppelia/CoppeliaSim_Edu_V4_10_0_rev0_Ubuntu24_04/coppeliaSim.sh \
    "$PWD/scenes/pioneer-lidar-hokuyo.ttt"
```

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
   - Si ninguna coincide, o el FOV no es 120° por sensor, ajustar `LIDAR_FOV` en `a2/params.py` o `beam_angles()` en `a2/lidar.py`.
   - **Resultado (19/12, CoppeliaSim 4.10):** `--lidar-order` = **`ccw`** (el valor por defecto); FOV medido = **120° por sensor** (240° en total), 684 datos.
     - La comparación con los sónares no fue concluyente: no había pared a menos de 1 m a los lados y sónar (0.21 m) y lidar (0.31 m) están a distinta altura y en distinto punto del robot.
     - Por eso el script hace además una comprobación concluyente: lee los paquetes de los dos sensores de visión (x, y, z y distancia de cada haz), los pasa al marco del lidar con la montura fija de cada sensor (`getObjectMatrix(sensor, lidar)`; no es la pose del robot) y compara la dirección de cada haz con `beam_angles()`. Las distancias de los paquetes coinciden con `lidarData`.
     - Ángulos medidos: el haz 0 a −120°, los haces 341 y 342 a 0° y el último a +120°, con un paso de 0.3519° = 120°/341. Es decir, cada sensor tiene 342 haces **con los extremos incluidos** y el haz de 0° aparece dos veces.
     - El modelo anterior, `−120° + (k+0.5)·240°/684`, tenía hasta 0.175° de error (1.5 cm a 5 m). Se corrigió `beam_angles()` en `a2/lidar.py` (y el simulador falso usa ahora los mismos ángulos): error 0.000° con `ccw`, 179.8° con `cw` y 120° con `halves-swapped`.
3. **Primera ejecución**: `python scripts/a2_mapping.py --show --name prueba1`.
   - Se abre una ventana OpenCV con el mapa: trayectoria en azul y flecha roja para la pose.
   - Cada 30 s imprime el área conocida y la pose estimada.
   - Termina por `--max-time` (600 s por defecto), al parar la simulación en CoppeliaSim o con Ctrl+C. Desde el 19/12 (tarde), también al cerrar una vuelta interior y otra exterior (`--stop-after-loops`, D5). **En todos los casos guarda el mapa** en `maps/prueba1/`.
   - Ctrl+C solo activa una bandera y el bucle termina al acabar el paso en curso; un segundo Ctrl+C aborta. Antes, el Ctrl+C podía cortar una llamada ZMQ a medias: el socket quedaba roto, no se paraba la simulación y, como se intentaba parar el robot antes de guardar, tampoco se guardaba el mapa (corregido el 19/12; ahora se guarda primero el mapa).
4. **Revisar `maps/prueba1/map_traj.png`** y comparar con la vista cenital de la escena. El mapa aparece girado ≈ −150° porque su marco es la pose inicial del robot; es lo esperado.
   - **Paredes dobles o desplazadas al volver a una zona ya vista** → la odometría deriva: hay que implementar la fase 3 (D7, sección 0.5).
   - **Paredes nítidas** → la odometría basta. Documentarlo en la memoria y no implementar la fase 3.
   - **Mapa con forma de abanico o simétrico respecto a lo esperado** → el orden de los haces está mal: volver al paso 2.
   - **Resultado (19/12, `maps/prueba1`, `--seed 1`, 600 s, odometría pura, controlador A1 + mejoras 1–4):**
     - A t = 90 s el mapa está limpio (`snapshots/t0090.png`). A los 600 s aparecen **paredes dobles**: varias copias del contorno exterior giradas unos grados entre sí (`map_traj.png`). La deriva es sobre todo angular: el robot gira 74 rad en 600 s.
     - → **Hace falta la fase 3** (D7, guía 0.5).
     - Controlador: a los 5.6 s pasa a `SEGUIR_PARED_DER` y ya no sale. Sigue por la derecha el tramo central del tabique horizontal, que es una isla (tiene huecos en los dos extremos), y le da vueltas durante los 600 s. El área se estanca: 48 m² a 90 s y 57 m² a 600 s, con 53.9 m recorridos. Es la limitación anotada en D5 ("puede dar vueltas a una isla"). → Mejora 5 de D5.
   - **Resultado con la fase 3 (19/12, `maps/prueba2_corr`, misma semilla y mismo controlador; trayectoria idéntica, 53.9 m):**
     - **Paredes simples y nítidas.** Las vueltas sucesivas a la isla se superponen en la trayectoria estimada, mientras que en `prueba1` se separaban. Comparación: `docs/a2/evidencias/fase3_correccion/mapas.png`.
     - Se corrigieron 1533 de 1536 barridos (3 al principio, con el mapa vacío). Corrección máxima en un barrido: 4.6 cm y 0.7°. Corrección acumulada: 15.9 m y 3.4 rad (195°), lo que da una idea de la deriva que habría acumulado la odometría pura.
     - Área: 52.0 m² con corrección frente a 57.1 m² sin ella. Los ≈ 5 m² de más de `prueba1` eran copias giradas del contorno, fuera de la escena.
     - Duración: 621 s reales para 600 s simulados (`prueba1`: 376 s), pero inflada porque a la vez se ejecutaban pruebas del simulador falso. Medida sin carga: 649 s reales por 900 s simulados con corrección (`prueba4_alterna`) frente a 594 s sin ella (`a5_nocorr`). La corrección cuesta ≈ 27 ms por barrido.
   - **Resultado con la mejora 5 (19/12, `maps/prueba3_alterna`, `--seed 1 --max-time 900`, con corrección):**
     - Deja la isla a los 118.7 s (vuelta "interior"), encuentra el contorno exterior a los 126.5 s y lo sigue por la izquierda **pasando por todas las habitaciones**. A los 345.8 s cuenta una vuelta "exterior" y cambia de pared.
     - El mapa queda completo: todas las paredes y tabiques de la escena, con paredes simples (`docs/a2/evidencias/mejora5_cambiar_de_pared/mapas.png`). 74.6 m recorridos; 2207 de 2210 barridos corregidos, con un máximo de 5.4 cm y 1.3°.
     - El área conocida (52.3 m²) apenas cambia respecto a `prueba2_corr` (52.0 m²): desde la isla central, el lidar (5 m) ya veía casi toda la escena de 10 × 5 m. La diferencia está en la calidad: en `prueba2_corr` muchas paredes solo se veían de lejos y de refilón; en `prueba3_alterna` se ven todas de cerca, enteras y por las dos caras. **El área no basta como métrica**; hay que comparar las figuras.
     - Problema: tras el cambio de pared de los 345.8 s, al acabar el giro de 90° había un obstáculo delante y a los 0.05 s volvió a engancharse a la misma pared exterior. Después dio otra vuelta al contorno hasta los 900 s (las poses de t = 150 s y t = 660 s coinciden: una vuelta al contorno tarda ≈ 510 s).
     - Cambio: en `CAMBIAR_DE_PARED` el robot sigue girando mientras haya un obstáculo delante (< `WALL_FOUND_FRONT`), hasta 270° (`WALL_EXIT_MAX_TURN`). En el simulador falso los resultados no cambian (5 semillas, 900 s): allí nunca había un obstáculo delante al salir. Se comprueba en `maps/prueba4_alterna`.
     - Nota: el giro acumulado a lo largo del contorno no es monótono. Rodear la punta de un tabique suma ±180° y cada esquina ∓90°, así que los ±360° pueden alcanzarse antes de completar la vuelta (aquí, a los 220 s de una vuelta de 510 s). No es un problema: el objetivo es no repetir la misma pared indefinidamente.
   - **Resultado con el giro hasta tener el frente libre (19/12, `maps/prueba4_alterna`, misma semilla, 900 s):** hasta los 345.8 s es idéntico a `prueba3_alterna`.
     - Después sigue girando hasta tener el frente libre (349.7 s), avanza y a los 362.3 s encuentra **otra** pared, que sigue por la derecha.
     - 4 cambios de pared (1 isla, 3 contorno exterior), alternando lados y zonas.
     - Mapa completo y nítido: 52.6 m², 73.8 m recorridos, 2286 de 2289 barridos corregidos (máximo 5.1 cm y 2.6°).
     - Comparación: `docs/a2/evidencias/mejora5_cambiar_de_pared/mapas.png` (`prueba2_corr`, `prueba3_alterna`, `prueba4_alterna` y `a5_seed2`). Vista cenital de la escena: `docs/a2/evidencias/escena_cenital.png`, generada con `python scripts/a2_scene_topview.py` (sensor de visión ortográfico temporal, que no lee la pose del robot).
     - **Con esto el mapa ya es una representación correcta de la escena**: todas las paredes, tabiques y obstáculos altos, sin paredes dobles. Candidatos a `maps/final/`: `prueba3_alterna` o `prueba4_alterna`.
5. **Ajustes** si el comportamiento no es bueno (tabla de 0.4).
6. **Comparativas para la memoria** (sección 8). Comandos:
   ```bash
   python scripts/a2_mapping.py --name a1_005 --res 0.05
   python scripts/a2_mapping.py --name a1_010 --res 0.10
   python scripts/a2_mapping.py --name a1_locc12 --l-occ 1.2 --l-free -0.6
   ```
   Cuando haya mejoras del controlador, repetir con cada una para compararlas con la A1 pura.
   - **Hecho el 19/12** con el controlador final (A1 + mejoras 1–5), `--seed 1 --max-time 900` y corrección, salvo que se indique otra cosa. Comparar siempre con `maps/prueba4_alterna`, que tiene los parámetros por defecto:
     | Ejecución | Cambio | Resultado |
     |---|---|---|
     | `a5_nocorr` | `--no-correct` | **Paredes dobles** y copias giradas del contorno, como en `prueba1`. 56.0 m² frente a 52.6 m²: el área de más es mapa "inventado" fuera de la escena (curva de cobertura). Confirma la fase 3 con el controlador final. Hay 3 cambios de pared en vez de 4, porque el controlador usa el rumbo estimado y este cambia |
     | `a5_res010` | `--res 0.10` | Mapa válido pero más basto: paredes de 10 cm, escalonadas, y algún tramo engrosado. 30 barridos sin corregir al principio, porque el mínimo de 200 celdas ocupadas equivale a 4 veces más superficie. Corrección máxima de 12.5 cm. Se mantienen los 5 cm |
     | `a5_locc12` | `--l-occ 1.2 --l-free -0.6` | Casi igual que con los valores por defecto; algunas paredes interiores algo más continuas. No hay ruido apreciable, así que los valores por defecto (0.85/−0.4) bastan |
     | `a5_gain5` | `--match-min-gain 0.05` | Criterio de la guía 0.5: solo 12 de 2292 barridos corregidos y paredes dobles. Justifica corregir en cada barrido (0.5, cambio 1) |
     | `a5_seed2` | `--seed 2` | Empieza directamente en el contorno exterior; 2 cambios de pared (exteriores); mapa completo y nítido (51.3 m²). La mejora 5 funciona con otro recorrido. Caso límite a los 355.7 s: gira los 270° máximos sin encontrar el frente libre y se engancha a la pared que tiene delante (por el otro lado). No se cambia |
   - Figuras de cada comparación (con `a2_report.py --runs … --out …`): `docs/a2/evidencias/fase3_correccion/`, `fase3_umbral_5/`, `mejora5_cambiar_de_pared/` y `parametros_mapa/`. Cada carpeta tiene `mapas.png`, `cobertura.png` y la tabla.
   - Material generado (`python scripts/a2_report.py`): `maps/report/tabla_resultados.md/.csv`, a la que se añadieron las columnas de mejoras, corrección, semilla, cambios de pared y barridos corregidos; `maps/report/cobertura.png` y `maps/report/mapas.png`.
   - **El área conocida satura en ≈ 52 m²** (la escena mide 10 × 5 m) en todas las ejecuciones con corrección antes de los 100–250 s, porque el lidar ve casi toda la escena desde el centro. Las que siguen creciendo después son las que no tienen corrección: la curva de cobertura mide aquí la deriva, no la exploración. La calidad del mapa se compara en las figuras.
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
   - **Hecho el 19/12:** `maps/final/` es una copia de `maps/prueba4_alterna`: el código actual, con los parámetros por defecto y el mapa más completo y nítido. En su `map.json`, `copied_from` indica de dónde viene. Se puede sustituir por `prueba3_alterna` o `a5_locc12` si se prefiere.
   - **Sustituido el 19/12 (tarde):** el usuario no estaba conforme con las paredes dobles de `prueba4_alterna` (11 % de celdas fantasma, D8). `maps/final/` es ahora una copia de `maps/c2_final_seed2`: código y parámetros por defecto actuales (alcance de 3 m, márgenes, cierre de vuelta por posición y criterio de parada), `--seed 2`. Terminó sola a los 632.8 s con 99.9 % de precisión, 0 celdas fantasma y 97.9 % de las paredes cubiertas (`docs/a2/evidencias/completo/`). La copia no incluye `raw_log.npz`, que sigue en `maps/c2_final_seed2/`.

### 0.4 Síntomas y ajustes
Todos los parámetros están en **`a2/params.py`**, agrupados y comentados. Algunos también se pueden cambiar con argumentos de `scripts/a2_mapping.py` (`--help`).

| Síntoma | Dónde tocar |
|---|---|
| Repite siempre el mismo perímetro | Es lo esperado: no deja nunca la pared (D5). Probar con otra `--seed`: vagar le hace llegar a otra pared |
| Choca con obstáculos bajos | El lidar (a 0.31 m de altura) no ve patas de mesas ni el sofá; los sónares sí. Comentarlo en la memoria |
| Mapa con "ruido" de celdas ocupadas sueltas | Bajar `--l-occ` o subir `OCC_PROB` |
| Va muy lento en tiempo real | Es normal en modo síncrono, porque cada paso espera al Python. `--show` cuesta |
| `getFloatArrayProperty` falla | La escena abierta no es la del Hokuyo, o el lidar no se llama `/PioneerP3DX/lidar` |
| El robot gira en sentido contrario al esperado | Comprobar que `set_wheel_velocities(w_r, w_l)` recibe primero la rueda **derecha** |

### 0.5 Fase 3 (corrección de deriva): implementada el 19/12
Se implementó porque `maps/prueba1` salió con paredes dobles (0.3, paso 4). Se sigue la guía de abajo, con los cambios de esta lista. Cada cambio tiene su evidencia.
- **Ficheros:**
  - `a2/scan_matching.py`, clase `MapMatcher`: `match(grid, pose, puntos_con_impacto)` devuelve la pose corregida o `None`.
  - `a2/odometry.py`: `Odometry` propaga la covarianza del EKF en cada `update()` y tiene `correct(z)`.
  - `a2/lidar.py`: `LidarMapper.add_scan(ranges, odometry)` alinea el barrido con el mapa *antes* de `grid.update`, corrige la odometría con el EKF e integra el barrido con la pose corregida. Devuelve esa pose.
  - `scripts/a2_mapping.py`: flag `--correct/--no-correct`. Va **activado por defecto**, porque la prueba 1 demostró que hace falta; `--no-correct` da la odometría pura para compararlas en la memoria.
  - Parámetros: `MATCH_*` y `EKF_*` en `a2/params.py`. Estadísticas de cada ejecución: campo `matcher` de `map.json`.
- **Cambio 1. Criterio de aceptación.** La guía decía "aceptar solo si mejora la puntuación de la odometría en más de un 5–10 %". Ahora se corrige **en cada barrido**, salvo que la mejor pose tenga una puntuación media menor que `MATCH_MIN_SCORE` = 0.3 (encaje no fiable: zona nueva u obstáculo movido) o que el mapa o el barrido tengan pocos datos.
  - Evidencia (simulador falso, `--slip 0.02 --seed 4`, 300 s): con el umbral del 5 % solo se aceptaron 49 de 671 barridos. El error de un barrido (≈ 0.17° de giro) es demasiado pequeño para superar ese umbral, así que se acumulaba. El mapa se integraba deformado y el *matcher* acababa alineando con un mapa ya deformado. La pose final quedó a **3.3 m y 54°** de la real (área "inventada": 85.7 m² frente a ≈ 72).
  - Con la corrección en cada barrido, la misma prueba termina a **0.24 m y 3.6°** (72.7 m²) y la semilla 1 a 0.14 m y 3.4° (73.9 m²). Sin deslizamiento, el error es de 1.8 cm y 0.4°.
  - Es lo que hace Cartographer: alinear cada barrido con el submapa (diap. 3.4-7).
  - **Evidencia en CoppeliaSim** (`maps/a5_gain5`: `--match-min-gain 0.05`, por lo demás igual que `prueba4_alterna`, 900 s): solo se corrigieron **12 de 2292 barridos** (2277 rechazados por no mejorar un 5 %). El mapa sale con **paredes dobles**, casi como sin corrección: 54.6 m² frente a 52.6 m² de `prueba4_alterna` y 56.0 m² de `a5_nocorr`. Figura: `docs/a2/evidencias/fase3_umbral_5/mapas.png` (corregir siempre, umbral del 5 %, sin corrección).
  - El umbral se conserva como parámetro (`MATCH_MIN_GAIN`, `--match-min-gain`, 0 por defecto) para poder reproducir esta comparación.
- **Cambio 2. Búsqueda en dos niveles.** Primero la rejilla gruesa de la guía (±10 cm en pasos de 2.5 cm, ±3° en pasos de 0.5°: 1053 poses). Después, una fina alrededor de la mejor (± medio paso grueso, en pasos de 0.5 cm y 0.1°: 125 poses). Así la corrección no queda cuantizada a 2.5 cm y 0.5°, que es más que el error de un barrido. Es la búsqueda correlativa multirresolución de Olson (ICRA 2009).
- **Cambio 3. Campo de distancias en cada llamada** (la guía proponía recalcularlo cada ~1 s): en 600 × 600 celdas, `distanceTransform` + `exp` cuestan ≈ 5.5 ms, así que no compensa complicar el código con una caché.
  - Coste total: ≈ 27 ms por barrido (búsqueda gruesa 19 ms, en `float32`).
- **EKF:** como en la guía. `Q = diag(k|Δφ_r|, k|Δφ_l|)` con k = `EKF_WHEEL_NOISE` = 0.002 rad²/rad, y `R = diag(0.03², 0.03², 0.02²)`. El estado es el punto medio del eje, y la medida (pose del lidar) se pasa a ese punto.
- **Evidencias:**
  - `docs/a2/evidencias/fakesim/fase3_slip2.png`: simulador falso con un 2 % de deslizamiento. De izquierda a derecha: sin corrección (semilla 1), con corrección (semilla 1) y con corrección sin deslizamiento (semilla 4).
  - Resultados en CoppeliaSim: ver el paso 4 de 0.3 y la sección 6b.

Guía original:
- Nuevo módulo `a2/scan_matching.py` con `match(grid, pose_odom, pts, hit) -> (pose_corr, score)`:
  1. `occ = grid.occupied_mask()`.
  2. `D = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * grid.res`, la distancia en metros al obstáculo más cercano. Se puede recalcular cada ~1 s, no en cada paso.
  3. Para cada pose candidata (x ± 0.10 m en pasos de 0.025, y igual, θ ± 3° en pasos de 0.5°), transformar los puntos con `hit=True` y sumar `exp(-D[celda]² / (2·0.05²))` (*likelihood field*, Thrun §6.4; equivalente al scan matching de Cartographer, diap. 3.4-7). Vectorizado con numpy.
  4. Devolver la mejor pose. Aceptarla solo si mejora la puntuación de la odometría en más de un 5–10 % y el mapa ya tiene bastantes celdas ocupadas (no en los primeros segundos).
- EKF en `a2/odometry.py`, diapositiva 3.3-21:
  - Predicción en `update()` con `F` y `V` de la diap. 3.3-31/32 y `Q ∝ diag(k·|Δφ_r|, k·|Δφ_l|)`.
  - Corrección con `z = pose_corr`, `H = I₃`, `R = diag(0.03², 0.03², 0.02²)`. Normalizar la innovación angular con `wrap_angle`.
  - Después, `set_pose()` con la media corregida.
- En `a2/lidar.py`, dentro de `LidarMapper.add_scan()` y antes de `grid.update`: corregir la pose con `match(...)` y el EKF, y devolver la pose corregida. En `scripts/a2_mapping.py`, pasarla a `odometry.set_pose()`. Añadir el flag `--correct` para comparar con y sin corrección en la memoria.
- Probarlo primero con `scripts/a2_fakesim.py`. Para provocar deriva, añadir en `World.step` un factor de deslizamiento en una rueda (p. ej. `self.q_right += self.w_right * DT * 1.02`).

### 0.6 Memoria (entrega PDF, domingo 20/12)
**Borrador completo en `docs/a2/MEMORIA_BORRADOR.md`** (19/12, noche): todas las secciones están redactadas con los resultados de CoppeliaSim, y las conclusiones son una propuesta. Lo que queda está en 0.0, punto 3.

Estructura (la del borrador desde el 20/12, opción A elegida por el usuario: diseño final, cómo se prueba y resultados por problema), que cubre lo que pide el enunciado:
1. Portada con los nombres de los dos integrantes, e índice.
2. Introducción y objetivo (sec. 1).
3. Entorno y restricciones: no se usa la pose del simulador, solo el Hokuyo y esquema del bucle (sec. 2).
4. Método, en su versión final: estimación de la pose (sec. 3), mapa log-odds con los ajustes del modelo del sensor y formato de salida (sec. 4) y controlador: la A1 y sus mejoras (sec. 5). Cada decisión remite con una frase al resultado que la justifica.
5. Cómo se ha probado: ejecuciones E1–E15, evaluación contra la escena y reproducción con los datos en bruto (sec. 6).
6. Resultados: tabla de las 15 ejecuciones y evaluación, y luego un apartado por problema (deriva, tamaño de celda y log-odds, paredes dobles y borradas, robot atrapado en la isla, cuándo se completa una vuelta, mapa final y vídeo, área conocida) (sec. 7).
7. Decisiones de diseño: tabla resumen con dónde se explica cada una, y alternativas descartadas (sec. 8).
8. Comentario crítico, conclusiones y mejoras (sec. 9).
9. Código externo y referencias (sec. 10).
10. Apéndice A, parámetros; apéndice B, el código (`a2/` y `scripts/a2_mapping.py`) como texto.

El enunciado permite añadir el código como apéndice y dice que se pueden pedir escenas o ficheros complementarios. El simulador falso **no** es un resultado de la práctica y **no se menciona** en la memoria (regla del usuario, 0.1).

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
- Controlador base: el entregado en la A1 (`slides/Practica_1_Andres_Chen_y_Jose_Herce.pdf`). Está copiado sin cambios en `a2/controller.py` como `wall_follow_left()`:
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
- **Verificado en el simulador (19/12, 0.3 paso 2):** orden antihorario (`ccw`), FOV de 120° por sensor y extremos incluidos: `θ_k = −120° + k·120°/341` para k = 0…341 (`sensor1`) y `θ_k = (k−342)·120°/341` para k = 342…683 (`sensor2`).
- Plano de barrido a ≈ 0.31 m: no ve obstáculos más bajos (patas, sofá…). Comentarlo en la memoria.

### Lidar SICK (`pioneer-lidar-sick.ttt`): DESCARTADO (ver D0); se conserva como justificación
- `get_lidar()` → lista plana `[x0,y0,z0, x1,…]` en el marco del dummy `ref`, equivalente al marco del robot: 270 haces en 270°, alcance 4 m.
- **Solo incluye impactos a menos de 4 m**: los haces sin retorno se descartan, así que se pierde información de espacio libre. Los puntos están espaciados uniformemente en la imagen, no en ángulo, pero eso da igual porque vienen en XY.
- En el primer paso la señal no existe, así que hay que tolerar una lista vacía o una excepción. Las señales desaparecen al parar la simulación.

## 4. Decisiones de diseño
### D0. Un solo lidar: Hokuyo (decidido el 18/12)
- El Hokuyo devuelve una distancia por haz, **incluidos los haces sin impacto** (valor 5 m), que aportan espacio libre. Tiene 684 haces, 240° y alcance de 5 m.
- El SICK solo publica los impactos a menos de 4 m, como puntos xyz, y descarta los haces sin retorno.
  - En la prueba con el simulador falso, una habitación vista a través de una puerta quedó casi sin espacio libre.
  - Para usarlo habría que inferir haces libres en los huecos angulares, lo que es una hipótesis adicional. Se probó y funcionaba, pero se eliminó al descartar el SICK.
- El campo de visión de 270° del SICK no compensa la pérdida del espacio libre.
- El orden de los haces (`ccw`) y sus ángulos exactos se verificaron el 19/12 con `scripts/a2_calibrate_lidar.py` (0.3, paso 2).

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
- Trazado de rayos: **implementación propia** equivalente a Bresenham (Bresenham 1965), en `OccupancyGrid._cells_before_end()`.
  - Es un DDA entero: da un paso por celda a lo largo del eje mayor del rayo y redondea el otro eje. Así visita las mismas celdas que Bresenham, salvo en los empates.
  - Se calcula para todos los haces a la vez con numpy.
  - Referencia citada: `bresenham()` de PythonRobotics `Mapping/lidar_to_grid_map/lidar_to_grid_map.py` (licencia MIT).
- Rendimiento: un barrido solo se integra si el robot se ha movido más de 5 cm o ha girado más de 3° desde el anterior (`SCAN_MIN_MOVE`/`SCAN_MIN_TURN`, aplicado en `LidarMapper`, `a2/lidar.py`).
- Probabilidad: `p = 1 − 1/(1 + e^l)`. Umbrales: libre si p < 0.35 y ocupada si p > 0.65. Desconocida si nunca se ha observado; se lleva aparte, en la máscara `observed`.
- Los sónares se usan **solo para la evitación reactiva**, no para mapear. El modelo de cono de Moravec y Elfes queda como mejora opcional.

### D4. Formato de salida (compatible con la A3)
Implementado en `a2/map_io.py` (`save_map`/`load_map`). Cada ejecución guarda en `maps/<nombre>/`:
- `map.npz`: `logodds`, `observed`, `resolution`, `origin` (esquina inferior izquierda, en metros), `trajectory` y los umbrales `free_prob`/`occ_prob`. Se vuelve a cargar con `a2.load_map()`.
- `map.png`: escala de grises de la probabilidad, como la figura del enunciado (blanco libre, negro ocupado, gris desconocido). `map_traj.png` es igual, con la trayectoria estimada en azul.
- **Sin salida para ROS** (decisión del usuario, 19/12, noche): hasta entonces se guardaba también `map.pgm` + `map.yaml`, el formato de mapas de ROS. No usamos ROS, y el enunciado solo recomienda, por compatibilidad con la A3, «que los datos se almacenen en un array o que se genere un fichero en un formato gráfico de mapa de bits»: `map.npz` y `map.png`. Se quitó del código (`a2/map_io.py`) y se borraron los 50 ficheros de `maps/`. La A3 carga `map.npz` con `a2.load_map()`, que ya tiene la resolución y el origen.
- Además, `map.json` con métricas y `snapshots/` con capturas del mapa cada 30 s, que sirven como figuras para la memoria (`a2/run_recorder.py`).

### D5. Controlador: el de la A1, ampliado poco a poco (diap. 2.1)
- **Estado (18/12):** `a2/controller.py` contiene el controlador de la A1 sin cambios (`wall_follow_left`), su reflejo para la pared derecha (`wall_follow_right`) y las mejoras (`Controller`, abajo). Hasta el 20/12 se llamaban `a1_wall_follow_left` y `a1_wall_follow_right`. La A1 sigue la pared izquierda con los sónares 0 y 1 y gira a la derecha si el frente está a menos de 0.25 m. El mapeo se hace en cada paso, independiente del controlador (`LidarMapper`).
- **Comportamiento de la A1 pura** (simulador falso, semilla 4, 400 s): el robot gira en círculos de ≈ 0.22 m de radio en el punto de salida y el mapa se queda en 33.9 m², lo que el lidar ve desde allí.
  - Causa: la rama "sin pared" de la A1 (`min(front_left, left) > 1.0`) nunca se ejecuta, porque `get_sonar()` devuelve como máximo 1.0 (`SONAR_MAX` en `core/p3dx.py`).
  - Sin pared actúa la corrección proporcional con error 0.75: w_r = 1.75 y w_l = 0.25 rad/s, es decir, v ≈ 0.10 m/s y ω ≈ 0.44 rad/s.
  - Se conserva el código tal como se entregó, con un comentario. Va en el comentario crítico de la memoria.
  - En CoppeliaSim pasará lo mismo si el robot arranca sin pared a menos de 1 m a su izquierda.
- **Mejoras:** se añaden una a una. Cada una se prueba en el simulador falso y aquí se anota qué problema resuelve y su efecto en la cobertura. Ninguna puede usar planificación de caminos (D6).
  - El controlador tiene azar (vagar en `AVANZAR`): `--seed` lo fija. En el simulador falso fija también el ruido del lidar.
  - **Versión actual (19/12):** A1 + mejoras 1 a 5. Las mejoras 1 a 4 se probaron en CoppeliaSim en `maps/prueba1` y `maps/prueba2_corr`; la 5, en `maps/prueba3_alterna`.
  1. **Máquina de estados `AVANZAR` → `SEGUIR_PARED`** (`Controller` en `a2/controller.py`). Es la mejora que dejó pendiente la A1.
     - Pasa a `SEGUIR_PARED` con un obstáculo delante (sónares 2–5) a menos de 0.5 m (`WALL_FOUND_FRONT`) o a un lado (sónares 0–1 o 6–7) a menos de 0.25 m (`WALL_FOUND_SIDE`).
     - No se vuelve a `AVANZAR` al perder la pared, por lo aprendido en la versión anterior (abajo).
     - Resultado con `AVANZAR` recto y siempre por la izquierda (simulador falso, 400 s): **33.9 → 74.0 m²**, 0 choques. Desde t ≈ 150 s repetía el perímetro de las dos habitaciones de la derecha: la habitación grande se veía con el lidar, pero el robot no entraba.
  2. **Vagar en `AVANZAR`** (el usuario lo llama "deriva"; no confundir con la deriva de la odometría). Esquema *wander/noise*, diap. 2.1-13/18. Avanza a 0.15 m/s (`FORWARD_SPEED`) y cada 2–5 s (`WANDER_PERIOD`, al azar) elige un giro al azar en ±0.3 rad/s (`WANDER_TURN_MAX`). La pared a la que llega, y por tanto el recorrido, cambia con cada ejecución.
  3. **Seguir la pared por el lado más cercano.** Al encontrar la pared se elige el lado con el obstáculo más cerca: sónares 0–3 (izquierda) frente a 4–7 (derecha); en caso de empate, la izquierda, como la A1.
     - La A1 por la derecha es `wall_follow_right`: refleja los sónares (i → 7 − i), aplica la A1 sin cambios e intercambia las ruedas.
     - Así no tiene que dar la vuelta para poner a su izquierda una pared que encuentra a la derecha.
  4. **Suavizar los giros y la velocidad** (pendiente de la memoria de la A1; añadida por decisión del usuario el 18/12, sin probar). La A1 salta de golpe de avanzar (1.0, 1.0) a girar casi parado (−0.8, +0.3), y esos saltos hacen patinar las ruedas en el robot real y aumentan la deriva de la odometría.
     - `Controller._smooth` convierte la orden de cualquier estado a (v, ω) y limita cuánto cambian por segundo: 0.3 m/s² (`MAX_LINEAR_ACCEL`) y 1.5 rad/s² (`MAX_ANGULAR_ACCEL`). Se limitan v y ω, y no cada rueda, para que un giro se suavice sin cambiar de sentido.
     - El cambio de seguir recto (v ≈ 0.10 m/s) a girar ante una pared (ω ≈ −0.32 rad/s) pasa a tardar ≈ 0.4 s (8 pasos) en vez de 1. En ese tiempo el robot avanza ≈ 2 cm más hacia la pared, con margen frente a los 0.25 m a los que gira la A1.
     - El robot arranca parado y acelera hasta la velocidad de `AVANZAR` en ≈ 0.5 s.
  5. **Cambiar de pared en cada vuelta completa** (19/12; petición del usuario, que quería que siguiera la pared exterior; la alternancia es idea suya).
     - Problema (CoppeliaSim, `maps/prueba1` y `maps/prueba2_corr`): el robot se engancha al tramo central del tabique horizontal, que es una isla, y le da vueltas los 600 s. El mapa se queda en 52–57 m².
     - Fundamento (topológico): siguiendo una pared por la derecha, al rodear una isla el robot gira hacia la pared, −360° por vuelta. Al recorrer el contorno de la habitación gira hacia el otro lado, +360°. Por la izquierda es al revés. El giro acumulado desde que empezó a seguir la pared, calculado con el rumbo de la odometría (corregida), dice cuándo ha dado una vuelta completa y si era a una pared interior o a la exterior. No necesita el mapa ni planificar.
     - Comportamiento: en `SEGUIR_PARED`, al llegar a ±360° (`WALL_LOOP_TURN`) pasa a `CAMBIAR_DE_PARED`. Gira 90° en el sitio hacia el lado contrario de la pared (`WALL_EXIT_TURN`) y vuelve a `AVANZAR`. Durante 4 s (`WALL_EXIT_CLEAR`) no reacciona a obstáculos laterales, solo a los de delante, para no volver a engancharse a la misma pared. Así alterna paredes interiores y el contorno exterior, siempre en bucle. `map.json` guarda las vueltas de cada tipo (`wall_loops`) y las transiciones.
     - Si la A1 pierde la pared, gira en círculos de ≈ 0.22 m hacia el lado de la pared. Eso también cuenta como vuelta "interior" a los 360°, y el robot vuelve a `AVANZAR`: es justo lo que conviene.
     - **Margen del 10 % (19/12, decisión del usuario): `WALL_LOOP_TURN` = 396°** (`--wall-loop-turn`, en grados; las ejecuciones anteriores usaban 360°). Con 360° y `--seed 2` (`maps/b2_alcance3_seed2`, interrumpida a 728 s) el robot cambió de pared dos veces en el contorno exterior (355 s y 618 s) y se quedó entre las dos habitaciones de abajo: no recorrió el pasillo de arriba. Como el giro acumulado no es monótono (ver 0.3, paso 4), los 360° se alcanzan a veces antes de cerrar la vuelta; el margen lo retrasa, aunque no lo garantiza. **Resultado (`maps/b3_vuelta396_seed2`, mismo recorrido): no cambia nada.** El primer cambio llega a 358.9 s, frente a 355.0 s con 360°, en el mismo sitio: bajando por la pared derecha, justo antes de doblar la punta del tabique y volver al pasillo. Ahí el giro crece deprisa (esquinas y punta del tabique), así que cualquier umbral parecido se cruza en el mismo punto. Figura: `docs/a2/evidencias/mejora5_cierre_vuelta/evaluacion_b3_vuelta396_seed2.png`. Comprobado el 20/12 con `transitions` de `map.json` y la pose de cada captura, pasada a la escena con el registro de la evaluación: los segundos cambios (618.55 s en `b2_alcance3_seed2` y 625.75 s en `b3_vuelta396_seed2`) son en la habitación izquierda, no junto a esa punta. En las dos el robot deja el pasillo antes de los 90 s. `b2_alcance3_seed2` no vuelve a él antes de detenerse; `b3_vuelta396_seed2` vuelve entre los 840 y los 870 s. La memoria lo cuenta así (sec. 5.5 y lista de pruebas).
    - **Cierre de la vuelta por posición (19/12, propuesta aceptada por el usuario; `--loop-closure`, por defecto).** Al pasar a `SEGUIR_PARED` se guarda el punto de inicio (odometría corregida, no el simulador). La vuelta está completa cuando el robot se ha alejado más de `WALL_LOOP_LEAVE` = 1 m de ese punto, ha vuelto a menos de `WALL_LOOP_CLOSE` = 0.5 m y lleva un giro acumulado de al menos `WALL_LOOP_MIN_TURN` = 270°. Este mínimo descarta pasar junto al inicio por el otro lado de un tabique fino, con ≈ 180°. El signo del giro sigue diciendo si era una isla o el contorno. Último recurso, si la vuelta no se cierra nunca: `WALL_LOOP_MAX_TURN` = 720°. `--no-loop-closure` reproduce el criterio anterior. Simulador falso (solo depuración): con las semillas 1 y 2, los cambios pasan a 431 s y a 498/767 s, sin choques. CoppeliaSim, `maps/b4_cierre_vuelta_seed2` (semilla 2): el primer cambio pasa de 359 s a 485 s, después de recorrer todo el contorno exterior, pasillo incluido. A 634 s cierra una vuelta a la isla del tabique central. El mapa mejora de 92.0 / 2.9 / 80.0 a 99.2 / 0.4 / 86.2 (precisión / fantasma / cobertura de paredes, D8). Figura `docs/a2/evidencias/mejora5_cierre_vuelta/evaluacion_b4_cierre_vuelta_seed2.png`: trayectoria de azul (inicio) a rojo (final).
    - **Criterio de parada (19/12, decisión del usuario; `--stop-after-loops`, por defecto).** La ejecución termina cuando el robot ha cerrado, volviendo al punto de inicio, una vuelta a una pared interior y otra al contorno exterior, en cualquier orden (`Controller.explored_both()`). Las vueltas del último recurso (720°) no cuentan, porque suelen ser giros en círculo sin pared. `map.json` guarda `closed_loops` y `end_reason` = "vueltas interior y exterior completadas". `--max-time` sigue siendo el tope.
    - Primera versión: solo se dejaban las islas, con un umbral de 300°. En el simulador falso no hubo ningún falso positivo en el contorno exterior (5 semillas, 400 s; `docs/a2/evidencias/fakesim/mejora5_solo_islas_400s.png`). Después se cambió a la alternancia en los dos sentidos con 360°, por petición del usuario.
     - Simulador falso, 900 s, 5 semillas, con corrección: 91.6, 70.4, 91.5, 91.6 y 70.6 m² (de ≈ 94), 0 choques. Hubo de 1 a 3 cambios de pared por ejecución, casi todos al completar el contorno exterior. Las dos semillas de ≈ 70 m² no llegaron a entrar en una habitación (`docs/a2/evidencias/fakesim/mejora5_alterna_900s.png`).
     - Cambio en el simulador falso que se descubrió al probarla: con la semilla 1, el robot se quedaba encajado contra la punta de un tabique de 10 cm (4450 pasos con choque; `docs/a2/evidencias/fakesim/sonar_un_rayo_atasco.png`). Cada sónar falso era un solo rayo y la punta cabía entre los rayos de ±10°. Ahora cada sónar es un cono de ±10° (5 rayos, el mínimo), como los sensores de proximidad de la escena. No afecta a CoppeliaSim.
     - Resultado en CoppeliaSim: ver 0.3, paso 4 (`maps/prueba3_alterna`).
  - **Probado y eliminado** (18/12, decisiones del usuario):
     - *Salida con giro aleatorio de 90–180°* cuando el mapa no crecía 0.25 m² en 30 s (con `AVANZAR` recto, siempre por la izquierda). No aportaba área (74.0 m², 5 semillas): tras cada salida se enganchaba a otra pared de la misma zona.
     - *Salida hacia el hueco más libre del lidar* (> 3 m en ±10°, tras 10 s en la pared, sin volver hacia donde llegó; idea del Tangent Bug). 77.6 m² de media (66.8–86.4, 5 semillas, 600 s). Con 2 semillas acababa dando vueltas a la columna redonda de la habitación grande. Al usuario no le gustó cómo navegaba.
     - *Salida cuando el mapa no crecía, girando 90° y alternando el lado de la siguiente pared.* Se quitó sin llegar a probarla.
     - *Criterio de fin*: paraba el robot si el mapa no crecía 0.25 m² en 120 s; las 5 semillas terminaban solas a los 278–295 s. La ejecución termina por `--max-time` (600 s por defecto) o al parar la simulación.
  - Limitación de las mejoras 1–4 (resuelta con la 5): una vez en la pared la seguía hasta el final, así que podía repetir el mismo perímetro o dar vueltas a una isla.
  - Pendiente: detección de atascos y maniobra de escape, es decir, retroceder y girar un ángulo aleatorio (esquema *Noise* de Arkin, diap. 2.1-18).
- **Lo aprendido en la versión anterior** (commit `999ffd2`, modo `wall` con las tres mejoras):
  - En el simulador falso cubría ≈ 74 de los 94 m² en 400 s.
  - Salía de la pared si el mapa no crecía 0.25 m² en 30 s, girando 90–180° a la derecha.
  - Volver a `AVANZAR` al dejar de ver la pared con los sónares 0–5 **empeoraba** la cobertura: al llegar de frente a una pared, la A1 gira a la izquierda y la deja a la derecha, fuera de esos sónares. El robot se marchaba antes de seguirla.
  - El atasco se detectaba como menos de 5 cm de desplazamiento y menos de 0.3 rad de giro en 5 s.
- Ojo: si el robot empuja una pared, las ruedas patinan y la odometría acumula error, así que conviene detectarlo pronto.

### D6. Planificación de caminos: fuera del alcance (decidido el 18/12)
- La planificación de caminos es la tarea de la práctica A3, así que en la A2 no se usa: ni A*, ni fronteras con objetivo, ni seguimiento de caminos.
- Una versión anterior exploraba por fronteras (Yamauchi 1997) con A* sobre el propio mapa. Se eliminó por esta decisión.
  - Su código está en el commit `999ffd2` (`a2/astar.py`, `a2/frontiers.py`, `a2/controller.py`), por si sirve de punto de partida para la A3.
- En la memoria, la exploración dirigida por el mapa se menciona solo como trabajo futuro (A3).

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
- **Decisión del 19/12: implementada**, porque `maps/prueba1` mostró paredes dobles. Implementación, cambios respecto a la guía y evidencias en 0.5; resultado en CoppeliaSim en 0.3, paso 4.
  - Sin cierre de bucles: el mapa es coherente localmente, pero su marco puede derivar despacio respecto al mundo.
  - **¿Es SLAM?** Sí, en sentido amplio: estima a la vez la pose y el mapa (diap. 3.2-1), por filtrado (diap. 3.2-15). Equivale al SLAM local (*front-end*) de Cartographer (diap. 3.4-7). No es un SLAM completo: el EKF solo estima la pose (el mapa no está en su estado y se trata como conocido al alinear) y no hay cierre de bucles (diap. 3.2-25/37, 3.4-8/11). Así se explica en la memoria (sec. 3.1).
- Descartados por tiempo y aplicabilidad:
  - EKF-SLAM con landmarks: no hay landmarks.
  - FastSLAM o filtro de partículas sobre rejilla (diap. 3.2-8/14).
  - Graph SLAM con cierre de bucles (Cartographer, diap. 3.2-15/37 y 3.4-8/11).
  - AMCL, que necesita el mapa conocido de antemano.
  - El ICP de PythonRobotics (`SLAM/ICPMatching/icp_matching.py`): falla si N≠M, no rechaza outliers y no acepta estimación inicial. Como mucho se reutiliza `svd_motion_estimation`.

### D8. Paredes dobles en el mapa definitivo (19/12): diagnóstico y corrección
El usuario no estaba conforme con `maps/final` (copia de `prueba4_alterna`): tenía tramos de pared dibujados dos veces, desplazados 20–25 cm. Plan acordado: (1) limitar el alcance de los impactos que marcan ocupado; (2) guardar los datos en bruto para reconstruir el mapa sin repetir la simulación; (3) si da tiempo, cierre de bucles con un grafo de poses. Guardar evidencias de cada paso.

**Métrica objetiva (`scripts/a2_evaluate.py`).** Evaluación posterior, sobre los ficheros: no se ejecuta durante la simulación ni lee la pose del robot. El mapa se registra (transformación rígida) sobre la vista cenital de la escena (`docs/a2/evidencias/escena_cenital.png`) con el mismo *likelihood field* del scan matching. Se mide:
- **precisión:** % de celdas ocupadas a menos de 7.5 cm de un obstáculo real;
- **fantasma:** % de celdas a más de 10 cm, es decir, paredes dobles;
- **cobertura de paredes:** % de la pared real con una celda ocupada cerca.

Línea base de todas las ejecuciones anteriores: `docs/a2/evidencias/evaluacion_linea_base/`. `prueba4_alterna` = `final`: 84.9 % / 11.1 % / 96.5 %. La mejor era `a5_seed2`: 98.2 % / 0.3 % / 97.4 %. El recorrido influye mucho.

**Diagnóstico (`docs/a2/evidencias/paredes_dobles/`).**
- `evolucion_final.png`: el muro norte y el tramo izquierdo del tabique se dibujan primero vistos de lejos (antes de 480 s) y otra vez, desplazados, al pasar cerca (540–600 s).
- `calibracion_lidar.txt` (`a2_calibrate_lidar.py`, comprobación 5): el lidar no es la causa. Sobre un muro recto, la desviación media es de −0.2 a +0.5 cm y el percentil 90 no pasa de 2 cm, incluso a 3.5–5 m y con incidencias de 12–16°.
- Causa: el error de pose (sobre todo de rumbo) en el momento de ver la pared. Un error de rumbo de 2° desplaza un impacto a 5 m unos 17 cm. El scan matching solo busca en ±10 cm/±3° y el mapa escrito no se corrige nunca (no hay cierre de bucles), así que las dos copias se quedan.

**Paso 2, hecho antes de evaluar el 1 para comparar sobre los mismos datos.** `raw_log.npz` en cada ejecución (`RawLog`, `a2/run_recorder.py`) guarda los encoders de cada paso y cada barrido integrado (float32, ~5.5 MB en 900 s). `scripts/a2_replay.py` repite el mismo cálculo (odometría, scan matching, EKF, log-odds) con otros parámetros. Con los mismos parámetros, el mapa sale idéntico celda a celda (comprobado con `b1_alcance3`). La reproducción guarda `scan_poses.npz`, que `a2_evaluate.py` usa para saber qué barridos marcaron cada celda fantasma (`origen_<nombre>.md`).

**Paso 1: alcance de los impactos que marcan ocupado (`OCC_MAX_RANGE` = 3 m, `--occ-max-range`).** Como el alcance máximo de Cartographer (diap. 3.4-7).
- Primera versión: los impactos lejanos se trataban como haces sin impacto y liberaban el rayo hasta la celda anterior al impacto. **Error:** sus últimas celdas caían a menudo sobre paredes ya marcadas de cerca (error de pose pequeño, rayos rasantes) y las borraban poco a poco, porque faltaba el +L_OCC del impacto que lo compensaba. El usuario lo vio en vivo ("se borran píxeles negros cuando se leen de lejos").
- Corrección: el rayo de un impacto lejano solo libera hasta `FAR_HIT_FREE_MARGIN` = 0.3 m antes del impacto (`--far-margin`).
- Resultados sobre los mismos datos (reproducciones de `a2_replay.py`), con precisión / fantasma / cobertura de paredes:

  | Datos | Sin límite | 3 m, sin margen | 3 m + margen 0.3 m |
  |---|---|---|---|
  | `b1_alcance3` (semilla 1, mismo recorrido que `final`) | 85.4 / 9.2 / 96.6 | 87.1 / 7.8 / 76.3 | **99.5 / 0.1 / 90.4** |
  | `b4_cierre_vuelta_seed2` (semilla 2, recorre toda la escena) | 97.3 / 0.6 / 95.1 | 99.2 / 0.4 / 86.2 | **99.4 / 0.3 / 96.7** |

- Origen (`docs/a2/evidencias/paso1_alcance_ocupado/origen_b1_alcance_inf.md`): sin límite, casi todos los impactos en celdas fantasma son de 2–5 m y de 60–180 s, cuando el mapa tiene aún pocas paredes con las que alinear. Con el límite y el margen, solo quedan 2 celdas.
- Por qué el margen también reduce las celdas fantasma, y no solo el borrado: el scan matching alinea contra las paredes del propio mapa. Si los rayos lejanos borran paredes buenas, la corrección de la pose empeora y se crean copias desplazadas. Es el acoplamiento entre localización y mapa propio del SLAM.
- La cobertura de `b1` (90.4 %) es menor porque con la semilla 1 el robot nunca entra en la habitación de arriba a la derecha: sus paredes quedan siempre a más de 3 m.
- Evidencias: `docs/a2/evidencias/paso1_alcance_ocupado/` (semilla 1) y `.../seed2/` (semilla 2): `evaluacion.md` y una figura por mapa (verde = sobre una pared real; rojo = fantasma).

**Borrado de paredes visto en vivo (19/12).** Con el límite de 3 m y el margen, el usuario seguía viendo que se borraban píxeles negros lejanos. `a2_replay.py` cuenta las celdas ocupadas que dejan de estarlo tras cada barrido y atribuye cada borrado al primer tipo de rayo que las cruza, con su distancia al extremo del haz.
- Todas las celdas borradas eran pared real (100 % a menos de 7.5 cm), con una mediana de 81 impactos cercanos antes de borrarse: eran paredes bien asentadas. El mapa final no las pierde, porque se recuperan al volver a verlas, pero en vivo se ven parpadear.
- **Rayos de impactos lejanos:** los rayos casi rasantes van casi paralelos a la pared y la atraviesan mucho antes del impacto (con 5° de incidencia y 3 cm de error, hasta ~0.9 m antes), así que el margen no bastaba. Corrección: no rebajan celdas ya ocupadas (`FAR_HIT_KEEP_OCCUPIED`, `--far-keep-occupied`). Una medida lejana no debe borrar lo que escribió una cercana. Sus borrados pasan de 304 a 0.
- **Rayos de impactos cercanos (la mayoría):** el 73 % de sus borrados (1346) están a menos de 10 cm del extremo del haz. Es la celda de la superficie: por el error de pose y la discretización, el impacto cae a veces una celda detrás y el rayo cruza la celda de la pared. Corrección: el rayo de un impacto cercano solo libera hasta `HIT_FREE_MARGIN` = 0.1 m antes (`--hit-margin`). Es el grosor de obstáculo α/2 del modelo inverso del sensor (Thrun, *Probabilistic Robotics*, tabla 9.2); hasta ahora era α = 1 celda. Sus borrados bajan de 1324 a 709, y ya ninguno está en la celda de la superficie: quedan los de los rayos casi rasantes (mediana, 18 cm antes del extremo).
- **Haces sin impacto (5 m):** rozan puntas de tabiques y esquinas. Se dejan así; quitarlos haría que no se liberara el espacio abierto.
- Resultados (`docs/a2/evidencias/borrado_paredes/evaluacion.md`, mismos datos):

  | Datos | Configuración | Borrados | Precisión / fantasma / cobertura |
  |---|---|---|---|
  | `c1_completo_seed2` | 3 m + margen 0.3 m | 2051 | 100.0 / 0.0 / 97.6 |
  | | + no rebajar ocupadas | 1738 | 100.0 / 0.0 / 97.7 |
  | | + margen de 0.1 m en los cercanos | **1220** (−40 %) | 99.9 / 0.0 / 97.9 |
  | `b1_alcance3` (semilla 1) | 3 m + margen 0.3 m | 2833 | 99.5 / 0.1 / 90.4 |
  | | + las dos correcciones | **1711** (−40 %) | 99.7 / 0.2 / 90.5 |

  Atribución por tipo de rayo: segunda tabla de `docs/a2/evidencias/borrado_paredes/evaluacion.md` (la calcula `a2_replay.py`). El borrado no desaparece del todo: quedan los rayos rasantes cercanos y los haces sin impacto. Las paredes más persistentes no conservan más copias fantasma (2 → 3 celdas).

**Paso 3 (cierre de bucles con un grafo de poses): no se hace (19/12, decisión del usuario).** Con los pasos 1 y 2 y el recorrido nuevo, el mapa final ya no tiene paredes dobles (0 celdas fantasma), y el usuario está satisfecho con él. Queda como mejora propuesta en la memoria (sec. 8).

**Recorrido (mejora 5, ver D5).** Con la semilla 2 el robot no volvía al pasillo. El margen del 10 % en el giro no cambió nada y se pasó al cierre de vuelta por posición, más el criterio de parada. Evidencias: `docs/a2/evidencias/mejora5_cierre_vuelta/`.

## 5. Dependencias
- Ya en `pyproject.toml`: `coppeliasim-zmqremoteapi-client`, `numpy` y `opencv-python`. **No hacen falta dependencias nuevas**: OpenCV cubre el guardado PNG (`cv2.imwrite`), la visualización en vivo (`cv2.imshow` + `waitKey(1)`) y, si se hace la fase 3, la transformada de distancia (`cv2.distanceTransform`).
- Opcional: `matplotlib`, para las figuras de la memoria (`pip install -e ".[report]"`).
- No usar `PythonRobotics/requirements.txt`: fija versiones que ya exigen Python ≥ 3.12. Las funciones se copian con atribución (licencia MIT).
- Descartados: `roboticstoolbox-python` (demasiadas dependencias; puede servir en la A3), `open3d`/`small_gicp` (3D) y BreezySLAM (no está en PyPI).

## 6. Estructura del código
No se modifica `core/` (es el código del profesor). El paquete `a2` está en `[tool.setuptools] packages` de `pyproject.toml`; si se cambia esa lista, hay que repetir `pip install -e .`.

Prima la legibilidad: un fichero por tema (sin fragmentar de más), nombres descriptivos y todos los parámetros en `a2/params.py`. Los comentarios solo documentan el funcionamiento y el uso (regla de 0.0).

| Fichero | Contenido |
|---|---|
| `a2/params.py` | Parámetros ajustables del robot, el lidar y el mapa, agrupados y comentados |
| `a2/odometry.py` | `Odometry`: pose por encoders (D2), que es también la predicción del EKF, y `correct()` (D7); `wrap_angle` |
| `a2/scan_matching.py` | `MapMatcher`: scan matching del barrido contra el mapa (likelihood field + búsqueda correlativa en dos niveles; D7, 0.5) |
| `a2/lidar.py` | Hokuyo: `beam_angles`/`BEAM_ORDERS` (orden de los haces), `hokuyo_to_points` (distancias → puntos del marco del robot) y `LidarMapper` (cuándo integrar un barrido en el mapa) |
| `a2/occupancy_grid.py` | `OccupancyGrid`: log-odds, trazado de rayos y máscaras libre/ocupado/desconocido (D3) |
| `a2/map_io.py` | `save_map`/`load_map` (npz y png; D4) e imágenes del mapa con la trayectoria |
| `a2/run_recorder.py` | `RunRecorder`: trayectoria, curva de cobertura, capturas, vista en vivo y `map.json` |
| `a2/controller.py` | Controlador: la A1 sin cambios (`wall_follow_left`, y `wall_follow_right` para la pared derecha) y las mejoras (`Controller`, máquina de estados con su tabla al principio; D5) |
| `scripts/a2_mapping.py` | Bucle principal (D1): encoders → odometría → mapa → controlador → ruedas |
| `scripts/a2_calibrate_lidar.py` | FOV, orden de los haces y comparación con los sónares (sección 0.3) |
| `scripts/a2_fakesim.py` | Simulador 2D falso para depurar sin CoppeliaSim |
| `scripts/a2_report.py` | Tablas, curva de cobertura y mosaico de mapas para la memoria (todas las ejecuciones de `maps/` o las de `--runs`) |
| `scripts/a2_scene_topview.py` | Vista cenital de la escena abierta en CoppeliaSim (`docs/a2/evidencias/escena_cenital.png`) |

- Argumentos de `scripts/a2_mapping.py`: `--res`, `--size`, `--l-occ`, `--l-free`, `--lidar-order`, `--max-time` (600 s por defecto), `--snapshot`, `--out`, `--name`, `--show` y `--seed` (azar del controlador; en `scripts/a2_fakesim.py` fija también el ruido del lidar).
- `maps/`: mapas generados, que **sí se versionan** porque son la entrada de la A3.
  - `maps/final/`: el mapa definitivo para la A3; `maps/report/`: tablas y figuras de `a2_report.py`.
- `docs/a2/evidencias/`: figuras que justifican las decisiones (fase 3, mejora 5, vista cenital), citadas en 0.5, D5 y 0.3.

## 6b. Estado de la implementación (19/12)
- **Hecho:** odometría, mapa log-odds, guardado y registro de ejecuciones (ficheros en la sección 6).
  - El 18/12 se reorganizó el código para que sea fácil de leer y se eliminó la planificación de caminos (D6).
  - El controlador es la A1 con cinco mejoras: `AVANZAR` → `SEGUIR_PARED`, vagar en `AVANZAR`, seguir la pared por el lado más cercano, suavizar los giros y la velocidad, y cambiar de pared en cada vuelta completa (D5).
  - 19/12: fase 3 (scan matching + EKF, `a2/scan_matching.py`, 0.5), ángulos exactos del lidar y Ctrl+C robusto.
- Salidas de cada ejecución en `maps/<nombre>/`:
  - `map.npz`, `map.png` y `map_traj.png`.
  - `map.json` con parámetros, métricas, curva de cobertura, estadísticas del scan matching (`matcher`) y vueltas a paredes (`wall_loops`).
  - `snapshots/tNNNN.png`, una captura cada 30 s.
- Evidencias de las decisiones (figuras para la memoria): `docs/a2/evidencias/`; qué muestra cada una, en 0.5 y en D5.
- **En CoppeliaSim (19/12):** calibración (0.3, paso 2), `maps/prueba1`, `maps/prueba2_corr` y `maps/prueba3_alterna` (0.3, paso 4).
- **Simulador 2D falso** (`scripts/a2_fakesim.py`): mundo de 12 × 8 m (≈ 94 m² libres) con 3 habitaciones, el Hokuyo y los sónares (en cono) por trazado de rayos, y encoders, con un deslizamiento opcional (`--slip`). Sustituye `Coppelia` y `P3DX` dentro de `a2_mapping`. Resultados históricos:
  - A1 pura (semilla 4, 400 s): gira en círculos en el punto de salida; 33.9 m², 0 choques (D5).
  - A1 + mejora 1: 74.0 m², 0 choques; el mapa deja de crecer a los ≈ 150 s (D5).
  - A1 + mejora 1 + salida aleatoria (eliminada): 74.0 m² de media (5 semillas).
  - A1 + mejora 1 + salida hacia el hueco más libre (eliminada): 77.6 m² de media (66.8–86.4, 5 semillas, 600 s). Con 2 de las 5 semillas quedaba dando vueltas a una columna (D5).
  - A1 + mejoras 1–4 (semilla 4, 300 s): 72.0 m², 0 choques.
  - A1 + mejoras 1–5 con corrección (900 s, 5 semillas): 70.4–91.6 m², 0 choques (D5, mejora 5).
  - Fase 3 con un 2 % de deslizamiento: ver 0.5.
- **Hecho en CoppeliaSim (19/12):** las comparativas de la sección 8 (0.3, paso 6) y el mapa definitivo `maps/final/` (0.3, paso 7).
- **Pendiente:**
  1. Opcional: comparar con y sin suavizado (mejora 4). Haría falta un flag `--no-smooth`, que aún no existe.
  2. Terminar la memoria (`docs/a2/MEMORIA_BORRADOR.md`) y pasarla a PDF.

## 7. Fases y calendario (entrega el domingo 20/12)
1. **Fase 0 (viernes)**: entorno (`python -m venv .venv`, `pip install -e .`, CoppeliaSim 4.10), calibración del lidar, actualización de `AGENTS.md` con la restricción de la pose y la referencia a este plan.
2. **Fase 1 (viernes y sábado), mínimo entregable**: odometría, mapa log-odds y guardado del mapa, con la A1 como controlador.
3. **Fase 2 (sábado)**: mejoras del controlador de la A1, una a una (D5), sin planificación de caminos (D6).
4. **Fase 3 (sábado noche, si sobra tiempo)**: scan matching y EKF (D7).
5. **Memoria (domingo)**: ver la sección 8.

## 8. Pruebas y métricas para la memoria
- En cada ejecución se registra (`map.json`): parámetros (resolución, l_occ, l_free, orden de los haces), motivo de fin, tiempo de simulación, área conocida frente al tiempo, longitud recorrida y giro acumulado.
- Comparativas propuestas:
  - A1 pura frente a la A1 con cada mejora.
  - Celdas de 0.05 frente a 0.10 m.
  - l_occ/l_free por defecto frente a valores más agresivos.
  - Con y sin corrección de deriva (si se implementa la fase 3).
- No hay verdad terreno numérica (no se puede leer la pose). La evaluación es cualitativa: mapa frente a la vista cenital de la escena, trayectoria estimada frente a la dibujada por la escena, y coherencia al volver a zonas ya vistas (paredes dobles).
- Citas obligatorias del código y los métodos externos:
  - PythonRobotics (MIT): Bresenham como referencia.
  - Thrun et al. (2005), cap. 9 y §6.4.
  - Bresenham (1965).
  - Hess et al. (2016), Cartographer.
  - Moravec y Elfes (1985).

## 9. Preguntas abiertas
- ¿La A3 dará objetivos en coordenadas del mundo? Si es así, habrá que alinear el mapa con el mundo y preguntar al profesor si se puede usar la pose inicial conocida (1.0, −1.5, −150°) solo para esa transformación.
- ~~Nivel de exploración y corrección de deriva~~:
  - Exploración: el 18/12 se decidió primero fronteras + A*, y ese mismo día se cambió. La planificación de caminos es de la A3 (D6); en la A2 se amplía la A1 con mejoras reactivas (D5).
  - Corrección de deriva: **solo si hace falta** (fase 3, si aparecen paredes dobles con la odometría pura).

## 10. Comparativa de alternativas (resumen para entender y justificar)
**Localización**
| Opción | Diapositivas | Aporta | Coste | Decisión |
|---|---|---|---|---|
| Odometría (encoders) | 3.3-28/33, 3.2-20/24 | Sencilla; deriva acumulativa | Bajo | **Base** |
| Odometría + scan matching + EKF | 3.3-21, 3.4-7 | Corrige la deriva usando el propio mapa. Es SLAM incremental (diap. 3.2-1, familia de filtrado de la 3.2-15), equivalente al SLAM local de Cartographer, sin cierre de bucles y sin el mapa en el estado del filtro | Medio | **Implementada** (fase 3, 19/12) |
| EKF-SLAM con landmarks | 3.3 | Requiere landmarks puntuales | Alto | Descartada |
| Filtro de partículas / FastSLAM | 3.2-8/14 | Robusto y multimodal | Alto | Descartada |
| Graph SLAM / Cartographer | 3.2-15/37, 3.4 | Cierre de bucles, el mejor mapa | Muy alto | Descartada (mencionar como mejora) |

**Exploración**
| Opción | Diapositivas | Aporta | Problema | Decisión |
|---|---|---|---|---|
| Seguir pared (A1) | 1.5-6/11 | Recorre perímetros | No llega al centro, da vueltas alrededor de islas, no tiene fin; sin pared cerca gira en círculos | **Base** |
| A1 + FSM + wander/noise | 2.1-13/18 | Barata, sale de bucles al azar | Sin garantía de verlo todo; el criterio de fin (una vuelta interior y otra exterior) no la da | **Implementada** (mejoras 1–5, D5) |
| Fronteras + A* | 4.1, Yamauchi | Sistemática y termina sola | Es planificación de caminos | Fuera del alcance: A3 (D6) |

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
| Controlador de la A1 como base | Lo pide el enunciado (ampliar el controlador de la A1) | Enunciado; memoria A1 |
| Sin planificación de caminos | Es la tarea de la A3 | Enunciado A3; D6 |
| Mejora 1: avanzar → seguir pared | La A1 sin pared cerca gira en círculos sin avanzar; avanzar hasta encontrar una pared lo evita. Era la mejora pendiente de la memoria de la A1 | Memoria A1; diap. 2.1-13 (comportamientos y arbitraje) |
| Mejora 2: vagar en AVANZAR | Ir siempre recto lleva siempre a la misma pared; pequeños giros al azar varían a qué pared llega y, por tanto, el recorrido | Diap. 2.1-13/18 (*wander*, esquema *Noise* de Arkin) |
| Mejora 3: seguir la pared por el lado más cercano | La A1 solo sigue la pared izquierda; con la pared a la derecha tendría que dar la vuelta. La A1 por la derecha es la misma función con los sónares reflejados | Diap. 1.5-6 (seguir paredes) |
| Mejora 4: suavizar giros y velocidad | Los saltos bruscos de la A1 hacen patinar las ruedas, y el deslizamiento es la principal fuente de error de la odometría, que deforma el mapa (paredes dobles). Limitar las aceleraciones lineal y angular lo reduce | Memoria A1 (mejora pendiente); diap. 3.2-20/24 (la deriva de la odometría produce mapas incoherentes) |
| Mejora 5: cambiar de pared en cada vuelta completa (±360°) | En CoppeliaSim el robot daba vueltas a una isla los 600 s. El giro acumulado siguiendo una pared distingue una isla (hacia la pared) del contorno exterior (hacia fuera); en ambos casos se cambia de pared y así se alternan paredes interiores y exteriores | Diap. 1.5-6/11 (seguir paredes, sus limitaciones), 2.1-13/18 (FSM de comportamientos); `maps/prueba1`, `maps/prueba3_alterna` |
| Corrección de deriva (scan matching contra el mapa + EKF) | Hizo falta: `maps/prueba1` con paredes dobles y `maps/prueba2_corr` nítido. Descartados EKF-SLAM (no hay landmarks), FastSLAM y Graph SLAM (coste) | Diap. 3.2, 3.3-21, 3.4-7; Thrun §6.4; Olson 2009; sec. 10 y 0.5 |
| Corregir en cada barrido (no solo si mejora un 5 %) | Con el umbral, el error pequeño de cada barrido se acumulaba y el mapa se deformaba (3.3 m y 54° de error en el simulador falso; 0.24 m y 3.6° corrigiendo siempre) | Diap. 3.4-7 (Cartographer alinea cada barrido); 0.5 |
| Alcance de 3 m para marcar ocupado | Las paredes vistas solo de lejos se duplicaban con el error de rumbo (11 % de celdas fantasma en `prueba4_alterna`, 0.1 % con el límite) | Diap. 3.4-7 (alcance máximo de Cartographer); D8 |
| Rayos lejanos: margen de 0.3 m y sin rebajar ocupadas; rayos cercanos: margen de 0.1 m | Los rayos borraban paredes ya marcadas; el 73 % de los borrados cercanos eran la celda de la superficie | Thrun, tabla 9.2 (grosor α/2); D8 |
| Vuelta completa por cierre de posición; fin al cerrar una vuelta interior y otra exterior | El giro acumulado no es monótono y el robot no volvía al pasillo (`b2`, `b3`); criterio de parada sin planificación | D5 (mejora 5), D8 |
| Salida como array (`map.npz`) e imagen (`map.png`) | Lo recomienda el enunciado por compatibilidad con la A3 (D4) | Enunciado |

### 11.2 Huecos que hay que cubrir (sobre todo con pruebas en CoppeliaSim)
1. **Parámetros elegidos a ojo** (por ahora, "valor típico"): l_occ = 0.85 y l_free = −0.4, y los umbrales 0.35/0.65. Los de las mejoras se añadirán según se implementen.

   → Se justifican con las comparativas de la sec. 0.3 paso 6 (0.05 frente a 0.10 m, l_occ/l_free) y su tabla de resultados.
2. **Todavía no hay evidencia experimental real.** Las cifras del simulador falso **no deben usarse en la memoria**. Hay que repetirlas en CoppeliaSim.
3. **La decisión sobre la fase 3** solo se justifica con el mapa real: hay paredes dobles o no las hay.
4. **Referencias externas que no están en las diapositivas** (Thrun, Bresenham, Moravec-Elfes, Hess et al.): verificar los datos bibliográficos antes de citarlas.
