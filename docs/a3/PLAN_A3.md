# Plan Práctica A3 — Planificación de caminos (MUIA Robots Autónomos)

> Este plan recoge la investigación y las decisiones de diseño para que cualquier agente o equipo pueda continuar el trabajo.
> Ubicación: `docs/a3/PLAN_A3.md`. Hay que mantenerlo actualizado cuando cambie una decisión.
> Fecha: 29/12/2026. **Entrega: viernes 22/01/2027** (convocatoria extraordinaria: 24/06/2027).
> Se sigue el mismo procedimiento que en la A2 (`docs/a2/PLAN_A2.md`): plan con las decisiones y su evidencia, borrador de la memoria en Markdown, figuras en `docs/a3/evidencias/` y memoria generada en Word y PDF.

## 0. Estado y cómo continuar (leer primero)
- **29/12:** documentación de la A2 movida a `docs/a2/`; diapositivas de planificación analizadas en `docs/a3/RESUMEN_DIAPOSITIVAS.md` (temas 4.1 y 4.2, más lo útil de 3.1, 1.5 y 2.1). Plan cerrado con el usuario: algoritmos (D0), mundos (D1), métricas y protocolo (D2), estructura del código (D3) y calendario (sec. 7). Siguiente paso: fase F0. Todavía no hay código.

## 1. Qué pide el enunciado (`slides/Enunciado Practica A3. Planificación de caminos.pdf`, traducido)
- **En pocas palabras:** construir un sistema de planificación de caminos para robots que sea interesante. Herramientas y lenguaje libres; se recomienda partir de las prácticas anteriores. El algoritmo también es libre.
- **Entrada:** una representación del espacio (por ejemplo, un png o un array), un punto de inicio y uno final.
- **Salida:** una imagen del espacio y del camino (basta una gráfica).
- No hace falta simulador: la práctica se centra en planificar, no en navegar, aunque se puede usar.
- Si se usa un algoritmo ya implementado, el esfuerzo debe ir a probarlo y analizarlo.
- Se puede entregar el código y el documento juntos en un notebook.
- **Recomendaciones:**
  - la búsqueda en grafos tradicional y sencilla es poco exigente de implementar: probar algo más interesante;
  - varios «mundos» de ejemplo, con el resultado para distintos inicios y metas en cada uno. **Hay que incluir el mapa o los mapas de la A2**, y se anima a añadir otros, por ejemplo:
    - <https://commons.wikimedia.org/wiki/File:Maze01-01.png>
    - <https://commons.wikimedia.org/wiki/File:Labirinto_003.svg>
    - <https://commons.wikimedia.org/wiki/File:Casa_dei_Dioscuri_map.svg>
    - <https://commons.wikimedia.org/wiki/File:Planta_de_El_Prado.png>
  - análisis crítico del planificador.
- **Entrega:** el código y un documento breve que describa el planificador con instrucciones para probarlo. Si se usa código existente, el documento debe separar CLARAMENTE el trabajo propio del anterior o ajeno.
- **Evaluación:** eficiencia y originalidad del planificador y calidad del análisis crítico.
- Dudas: a Nik (N. Swoboda).

## 2. Decisiones del usuario
- **29/12:**
  - **CoppeliaSim:** solo si sobra tiempo. La práctica se centra en planificar sobre imágenes y arrays; seguir el camino en CoppeliaSim con la localización de la A2 queda como extra.
  - **Celdas desconocidas del mapa de la A2: obstáculo.** El camino solo pasa por zonas observadas y libres.
  - **Entrega: memoria Word/PDF**, como la A2: borrador en `docs/a3/MEMORIA_BORRADOR.md`, figuras, apéndice de código y generador fuera del repositorio.
  - **Carpetas:** `docs/a2/` para la A2 y `docs/a3/` para la A3.
  - **Regla de elección de algoritmos:**
    - se priorizan los algoritmos que aparecen en las diapositivas;
    - lo que no aparece en ellas no se descarta, pero la memoria cita la fuente de donde se ha sacado;
    - si un algoritmo que no aparece es una variante de uno que sí aparece, se implementan los dos y se comparan.
  - **D\* Lite: posible ampliación**, no parte del núcleo. Hay dos escenarios posibles: una simulación con un mapa desconocido, en la que el robot explora y planifica a la vez, o un mapa conocido al que se le añade ruido aleatorio.
- **Reglas heredadas de la A2** (salvo que el usuario decida otra cosa; ver `docs/a2/PLAN_A2.md`, sec. 0.0 y `AGENTS.md`):
  - la memoria es autocontenida, breve y clara; no cita las diapositivas ni dice «en clase»; nombra los algoritmos y solo cita los artículos de los que se toma algo concreto;
  - los comentarios, docstrings y `--help` solo documentan el funcionamiento y el uso;
  - prima la legibilidad; un fichero por tema, de unas 80–300 líneas.

## 3. Datos de partida
- **Mapa de la A2:** `maps/final/map.npz`, que se carga con `a2.load_map()` (devuelve un `OccupancyGrid` con la log-odds `L`, `observed`, `origin` y `res`).
  - Rejilla de 600 × 600 celdas de 0.05 m; origen (−15, −15) m. Su marco es la pose inicial del robot, (0, 0, 0), girado ≈ 150° respecto a la vista cenital de la escena.
  - Zona observada: ≈ 223 × 184 celdas (11.2 × 9.2 m). 18 404 celdas libres (p < 0.35) y 1 675 ocupadas (p > 0.65); 81 observadas sin clasificar; el resto, desconocidas.
  - También hay `maps/final/map.png` (grises: blanco libre, negro ocupado, gris desconocido).
- **Robot P3DX:** chasis de 0.381 m de ancho; mide unos 0.5 m (`docs/a2/PLAN_A2.md`, sec. 3). **Pendiente:** medir el radio para dilatar los obstáculos.
- **Mundos de Wikimedia:** pendiente comprobar sus licencias y convertirlos a rejilla (resolución que se les asigna en metros por píxel).

## 4. Decisiones de diseño
### D0. Algoritmos (decidido por el usuario el 29/12)
- **Base común:** espacio de configuraciones con los obstáculos dilatados por el radio del robot (4.1-16–18), calculado con el *brushfire* (3.1-52).
- **Búsqueda en rejilla:** una sola implementación de la búsqueda general (4.1-25), con la que salen **Dijkstra, voraz, A\*** (heurísticas Manhattan, octil y euclídea) y **A\* ponderado** (4.1-32–53).
  - **Rejilla de 4 y de 8 vecinos** (4.1-23; decisión del usuario, 29/12): Manhattan con 4 vecinos es su caso correcto (4.1-45); con 8 sobreestima las diagonales y sirve de ejemplo de heurística no admisible (4.1-52).
- **Transformada de distancia / wavefront** (4.2-3–16): es Dijkstra lanzado desde la meta y sin parar al llegar al inicio, con costes 1 y √2 (4.2-14). Lo que aporta frente a Dijkstra es el experimento de eficiencia con muchos inicios y la misma meta.
- **Posprocesado del camino con atajos rectos** (4.2-63; decisión del usuario, 29/12), aplicado a **A\*, PRM y RRT**. Permite comparar Theta* con «A* más posprocesado», como hace el artículo de Theta*, y que los caminos del muestreo no se comparen en zigzag. Usa la misma comprobación de línea de visión que Theta*, PRM y RRT.
- **Theta\* frente a A\***: Theta* no aparece en las diapositivas, así que se cita su fuente (Nash, Daniel, Koenig y Felner, 2007).
- **PRM** (4.2-58–64).
- **RRT con sesgo hacia la meta** (4.2-65–71).
- **RRT\* frente a Informed RRT\***: RRT* solo se nombra en las diapositivas (4.2-70–71), así que los detalles se citan de Karaman y Frazzoli (2011); Informed RRT* no aparece (Gammell, Srinivasa y Barfoot, 2014).
- **Voronoi con brushfire** (3.1-50–53).
- **Quadtree y framed quadtree** (3.1-13–24; la diap. 24 remite a Yahja et al., *Framed-Quadtree Path Planning for Mobile Robots Operating in Sparse Environments*).
- **Coherencia del conjunto** (revisada el 29/12): las variantes forman cadenas completas (A* → Theta*; RRT → RRT* → Informed RRT*; quadtree → framed quadtree). PRM, Voronoi y el quadtree buscan sobre su grafo con A* y Dijkstra. Para comparar la seguridad de Voronoi con los demás, la distancia mínima a los obstáculos será una métrica, y la dilatación llevará el mismo margen para todos (se decide con las métricas).
- **No se incluyen:** RRT-Connect, ALT, el frente de onda doble, Lazy Theta*, Jump Point Search, las Compressed Path Databases, BFS y DFS, el grafo de visibilidad, la descomposición en celdas y BSP, los campos de potencial e Hybrid A*.
- **Ampliaciones posibles:** D* Lite (sec. 2) y seguir el camino en CoppeliaSim.
- **Pendiente:** verificar los datos bibliográficos de las fuentes antes de citarlas en la memoria.
- Candidatos analizados y su funcionamiento: sec. 5.

### D1. Mundos de prueba (decidido por el usuario el 29/12)
- **Mundos:** el mapa de la A2 y los cuatro de Wikimedia que propone el enunciado. No hay mundos sintéticos:
  - los callejones sin salida de los laberintos son los mínimos locales de la búsqueda voraz (4.1-39);
  - las puertas, a escala real y con la dilatación, son los pasos estrechos del muestreo (4.2-64 y 70);
  - las galerías del Prado son el espacio abierto del framed quadtree.

  | Mundo | Fichero y licencia | Preparación | Escala inicial (por medir) |
  |---|---|---|---|
  | Mapa de la A2 | `maps/final/map.npz`, propio | Ninguna; lo desconocido es obstáculo | 5 cm/celda |
  | Laberinto rectangular | `Maze01-01.png`, 164 × 84, 1 bit; CC BY-SA 3.0, de User:ZeroOne (GFDL migrada); hay versión SVG | Borrar las flechas de entrada y salida, que contarían como pared | ≈ 10 cm/px (pasillos de ≈ 1.3 m) |
  | Laberinto circular | `Labirinto_003.svg`, 430 × 430; dominio público (vector de McSush, original de 1893) | Rasterizarlo (weasyprint dibuja el SVG; luego `pdftoppm`) | ≈ 10 cm/px |
  | Casa dei Dioscuri (Pompeya) | `Casa_dei_Dioscuri_map.svg`, 588 × 473; CC BY-SA 3.0, de MaxViol (it:User:M.violante) | Rasterizarlo; los contornos finos de los estanques quedan como obstáculo | ≈ 10 cm/px |
  | El Prado | `Planta_de_El_Prado.png`, 426 × 118, RGBA; dominio público, de José-Manuel Benito | Quitar los rótulos y sus líneas; los muros discontinuos se cierran con la dilatación si sus huecos son menores que el robot | ≈ 0.5 m/px (edificio de ≈ 200 m) |

- **Metros reales y el P3DX en todos los mundos:** a cada imagen se le asigna una escala creíble, se pasa a una rejilla de **5 cm** y se dilatan los obstáculos con el radio del robot.
- **Inicios y metas: solo elegidos a mano**, con sentido en cada mundo (por ejemplo, de la entrada a la salida del laberinto, o entre puertas del Prado).
- **Resolución:** 5 cm en todos los mundos, más un **barrido a 5, 10 y 20 cm** para ver cómo crece el coste de planificar con el tamaño de la rejilla (3.1-12). El Prado a 5 cm tiene ≈ 4 millones de celdas.
- Las licencias CC BY-SA obligan a citar al autor en la memoria, junto a la figura.

### D2. Métricas y protocolo de las pruebas (decidido por el usuario el 29/12)
- **Pares elegidos a mano, en grupos:** en cada mundo, varios inicios hacia la misma meta (por ejemplo, 2 metas con 3–4 inicios cada una), para que se vea la ventaja del wavefront: un solo cálculo por meta.
- **Algoritmos aleatorios** (PRM, RRT, RRT* e Informed RRT*): **20 semillas por par** y un **número fijo de muestras** como presupuesto, que es reproducible y no depende del equipo.
- **Métricas:**
  - calidad: **longitud** (m) y **exceso sobre el camino más corto** encontrado en ese par por cualquier planificador; **giro total** (rad); **distancia mínima y media a los obstáculos** (la seguridad de 4.1-19);
  - eficiencia: **tiempo**, separando el preproceso (PRM, wavefront, Voronoi, quadtree) de la consulta, como mediana de varias repeticiones en el mismo equipo; **nodos expandidos y nodos en memoria** (4.1-40); **comprobaciones de línea de visión** (Theta*, muestreo y posprocesado);
  - muestreo: **porcentaje de éxitos** con el presupuesto fijo y **curva del coste frente a las muestras** de RRT* e Informed RRT*.
- **Dilatación con el radio circunscrito del P3DX, ≈ 0.3 m**: cubre el robot en cualquier orientación, así que el camino es seguro aunque gire en el sitio. Es el mismo en todos los mundos y algoritmos. **Pendiente:** medirlo en la escena respecto al punto que sigue el camino (el punto medio del eje de las ruedas, 4.45 cm por delante del origen del robot).
  - Comprobado en el mapa de la A2 (29/12): con 0.3 m, el espacio libre sigue siendo una sola zona conectada, de 27.3 m² (46.0 m² sin dilatar); también con 0.35 m (24.2 m²). Se llega a todas las habitaciones.
  - En los mundos de Wikimedia, la escala que se asigne debe dejar las puertas y los pasillos más anchos que 0.6 m.

### D3. Estructura del código (decidido por el usuario el 29/12)
- Mismas reglas que en la A2: un fichero por tema, de unas 80–300 líneas; comentarios, docstrings y `--help` solo con el funcionamiento y el uso; el código va tal cual en el apéndice de la memoria.
- **Paquete `a3/`** (hay que añadirlo a los paquetes de `pyproject.toml` y repetir `pip install -e .`):

  | Fichero | Contenido |
  |---|---|
  | `a3/worlds.py` | Carga de los cinco mundos (`npz` de la A2, PNG y SVG rasterizados), escala, limpieza de rótulos y flechas, remuestreo a 5, 10 o 20 cm y grupos de pares inicio-meta |
  | `a3/cspace.py` | Brushfire (transformada de distancia), dilatación con el radio del robot, línea de visión con DDA y distancia de un camino a los obstáculos |
  | `a3/graph_search.py` | **Una sola búsqueda general sobre cualquier grafo** (Dijkstra, voraz, A*, A* ponderado). La rejilla de 4 u 8 vecinos es un grafo más, como los de PRM, Voronoi y quadtree. Incluye el wavefront |
  | `a3/theta_star.py` | Theta* y el posprocesado con atajos |
  | `a3/sampling.py` | PRM, RRT, RRT* e Informed RRT* (si pasa de ~300 líneas, PRM va aparte) |
  | `a3/roadmaps.py` | Grafo de Voronoi sobre el brushfire, quadtree y framed quadtree |
  | `a3/metrics.py` | Longitud, giro, distancia a los obstáculos y contadores de esfuerzo |
  | `a3/plot.py` | Imagen del mapa con el camino |
  | `scripts/a3_plan.py` | Programa principal: mundo, inicio, meta y planificador → imagen y métricas |
  | `scripts/a3_benchmark.py` | Todas las combinaciones de planificador, par y semilla → tablas y figuras en `docs/a3/evidencias/` |
  | `worlds/` | Las cuatro imágenes de Wikimedia, versionadas, con un fichero de autoría y licencias |

- **Rendimiento:** Python y numpy (OpenCV para la transformada de distancia, como en la A2). Se mide primero y, si las pruebas resultan inasumibles (Dijkstra en El Prado a 5 cm rondará el minuto), se decide cómo acelerar.
- **Vecinos más cercanos del muestreo:** implementación propia con distancias vectorizadas en numpy, sin código ajeno.

## 5. Candidatos analizados (29/12)
| Algoritmo | Diapositivas | Idea | A favor | En contra |
|---|---|---|---|---|
| Dijkstra / A* / A* ponderado | 4.1-32–54 | Cola de prioridad por g / g + h (octil) / g + w·h | Completo y óptimo en la rejilla | Solo 8 rumbos (zigzag); poco interesante según el enunciado |
| Transformada de distancia / wavefront (NF1) | 4.2-3–16 | Distancias a la meta en todo el mapa; bajar por la pendiente | Sirve para cualquier inicio; no hay que replanificar si se corrige la localización | Recorre todo el mapa; 8 rumbos |
| Compressed Path Databases | 4.2-17–18 | Primer movimiento precalculado entre todos los pares, comprimido | Consultas casi instantáneas | Preproceso y memoria enormes |
| D* Lite | 4.2-22–51 | Búsqueda hacia atrás que repara el camino al cambiar costes (g y rhs) | Mapas incompletos o cambiantes; Field D* en Marte | Más delicado; solo luce con cambios en el mapa |
| PRM | 4.2-58–64 | Red de configuraciones aleatorias unidas con sus vecinos; consulta con A* | Muchas consultas; espacios grandes | Pasos estrechos; grafo desconectado; caminos ineficientes |
| RRT / RRT-Connect / RRT* | 4.2-65–71 | Árbol aleatorio desde el inicio; RRT* recablea y converge al óptimo | Cualquier ángulo; muchas dimensiones | Aleatorio; pasos estrechos; en 2D suele ganar A* |
| Voronoi + brushfire | 3.1-50–53 | Esqueleto del espacio libre a igual distancia de dos obstáculos | Caminos más seguros | Largos; ramas falsas con ruido |
| Grafo de visibilidad | 3.1-45–49 | Vértices de los obstáculos unidos si se ven | Óptimo euclídeo exacto | Necesita polígonos; pegado a los obstáculos |
| Quadtree / framed quadtree | 3.1-13–24 | Cuadrados libres de tamaño variable como nodos | Pocos nodos en zonas abiertas | Caminos subóptimos; más código |
| Theta* / Lazy Theta* | — | A* que hereda el padre del padre si hay línea de visión | Casi óptimo en cualquier ángulo; pocos giros | No garantiza el óptimo; roza las esquinas dilatadas |
| Jump Point Search | — | Saltos en línea recta hasta vecinos forzados | Mismo camino que A*, muchas menos expansiones | Solo coste uniforme |
| Hybrid A* | 4.1-7–12 (C-space x, y, θ) | Búsqueda en (x, y, θ) con arcos del vehículo | Caminos que el vehículo puede seguir | El P3DX gira en el sitio: poca ganancia |
| Campos de potencial | 2.1-14–15 | Atracción de la meta y repulsión de los obstáculos | Sencillos | Mínimos locales: no es completo |

## 7. Fases y calendario (aprobado por el usuario el 29/12; entrega el 22/01/2027)
| Fase | Fechas | Qué |
|---|---|---|
| F0 | 29–30/12 | Mundos (`worlds/`, `a3/worlds.py`), espacio de configuraciones, métricas e imagen de salida |
| F1 | 31/12–4/1 | Búsqueda general (Dijkstra, voraz, A*, ponderado; 4 y 8 vecinos), wavefront, Theta* y posprocesado |
| F2 | 5–9/1 | PRM, RRT, RRT* e Informed RRT* |
| F3 | 10–12/1 | Voronoi, quadtree y framed quadtree |
| F4 | 13–16/1 | Pruebas completas, barrido de resoluciones, figuras y tablas |
| F5 | 17–21/1 | Borrador de la memoria, generador, revisión y PDF |
| — | Si sobra tiempo | D* Lite y seguir el camino en CoppeliaSim |

## 9. Preguntas abiertas
- Si se ejecuta el camino en CoppeliaSim: ¿sigue prohibido leer la pose del robot del simulador, como en la A2? Por defecto, sí.
- Licencias de los mapas de Wikimedia, para incluirlos en la memoria.
