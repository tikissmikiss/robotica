# Resumen de las diapositivas útiles para la A3 (planificación de caminos)

> Material de apoyo para decidir los algoritmos y redactar la memoria. Se complementa con `docs/a3/PLAN_A3.md` (decisiones y justificaciones).
> Se generó leyendo los PDF de `slides/` el 29/12/2026. En los temas de N. Swoboda (1.5, 3.1, 4.1 y 4.2), la diapositiva n es la página n del PDF.
> La memoria no cita las diapositivas (regla heredada de la A2): solo nombra los algoritmos y cita los artículos de los que se tome algo concreto.

## 4.1 Robot Path Planning, parte 1: espacio de configuraciones, búsqueda en grafos y A* (N. Swoboda, 54 diap.)
- **Diap. 6–9, espacio de configuraciones (C-space):** una dimensión por grado de libertad. Robot con ruedas: (x, y, θ); θ no es euclídea (da la vuelta en 2π, diap. 8).
- **Diap. 11–13:** C-free excluye obstáculos y poses inválidas; puede haber restricciones en las transiciones (robots no holónomos, diap. 12). Planificar es unir inicio y meta en C-free con una curva continua que respete las restricciones.
- **Diap. 16–18, robot puntual:** suponer robot omnidireccional y puntual en 2D, **dilatando los obstáculos con el radio del robot (suma de Minkowski)**. Cambiar el tamaño del robot cambia C-free (diap. 18).
- **Diap. 19, propiedades deseables:** *soundness* (sin colisiones), completitud, optimalidad (longitud, tiempo, curvatura, energía, **seguridad máxima**…) y complejidad en tiempo y memoria. → Criterios del análisis crítico.
- Diap. 20–21: representaciones discretas (mapas topológicos, rejillas, quadtrees); en un mapa topológico con regiones convexas basta una búsqueda en grafo con puntos de paso en las fronteras.
- **Diap. 23, la rejilla como grafo:** 4 u 8 vecinos, aristas de coste 1 y 1.414; las celdas ocupadas no tienen aristas.
- Diap. 24–25: búsqueda general en grafos (listas *open* y *closed*, padre de cada nodo); lo que cambia entre algoritmos es cómo se elige el nodo de *open*.
- Diap. 26–28: profundidad (pila); no sirve para caminos en rejillas.
- Diap. 29–31: anchura (cola); óptima con costes uniformes, lenta.
- **Diap. 32–34, Dijkstra:** cola de prioridad por g; siempre da un camino más corto con costes positivos.
- Diap. 35: búsqueda informada o heurística.
- Diap. 36–39, voraz (*greedy best-first*): prioridad = h; rápida, pero cae en mínimos locales y no es óptima.
- **Diap. 37, heurísticas:** Manhattan `D1(dx+dy)`; diagonal `D1·max + (D2−D1)·min`; **octil `max(dx,dy) + (√2−1)·min(dx,dy)`**; euclídea.
- **Diap. 40–47, A\*** (Hart, Nilsson y Raphael, 1968, para Shakey): `f = g + h`; completo, óptimo y óptimamente eficiente con h admisible; su inconveniente es la memoria. Admisible: no sobreestima; consistente: `h(x) ≤ d(x,y) + h(y)` (diap. 42–43). Diap. 44: efecto de h (0 = Dijkstra; > coste real = más rápido y no óptimo; ≫ = voraz). **Diap. 45: con 8 vecinos, heurística octil** (la euclídea no encaja con los movimientos de la rejilla). Diap. 46: h puede elegirse en tiempo de ejecución. Diap. 47: pseudocódigo.
- Diap. 48–53: resultados de A* frente a Dijkstra y voraz, con distintas heurísticas y con h ×0.5 y ×2 (A* ponderado).
- **Diap. 54, mejoras de rendimiento de A\*:** reducir el grafo, heurística más precisa (**ALT: A\*, landmarks y desigualdad triangular**), cola de prioridad más rápida o aproximada, cachear h.

## 4.2 Robot Path Planning, parte 2: wavefront, búsqueda dinámica y muestreo (N. Swoboda, 72 diap.)
- **Diap. 3–13, transformada de distancia a la meta:** precalcular la distancia de cada celda a la meta empezando por la meta (de ahí *wavefront*). Con incertidumbre en el mapa, se umbraliza qué es libre (diap. 3). Ejemplo con 8 movimientos y costes 1 y √2 (diap. 4–7); visualización como montañas con la meta en el valle (diap. 9–11); algoritmo simple iterativo (diap. 12). **Diap. 13:** con las distancias, planificar es bajar por la pendiente; se puede parar al asignar distancia al inicio.
- **Diap. 14–15, wavefront:** lista de celdas que pueden cambiar, desde la meta; Dijkstra si los costes no son uniformes, wavefront (búsqueda en anchura) si lo son; cada celda se visita una vez. Diap. 15: **frente de onda doble** (desde el inicio y desde la meta).
- **Diap. 16, ventajas e inconvenientes:** no hay que replanificar si se corrige la localización del robot; el coste crece con la rejilla; los tramos solo tienen 8 rumbos posibles.
- **Diap. 17–18, Compressed Path Databases (CPD; Botea y Harabor, 2013):** precalcular el camino más corto entre todos los pares (APSP); la tabla del primer movimiento hacia cada celda se comprime aprovechando las regiones homogéneas.
- **Diap. 19–21, cambios en el entorno:** obstáculos nuevos, errores de los sensores o mapa vacío. Replanificar desde cero es costoso; la búsqueda incremental reutiliza la anterior (ejecutar, esperar cambios, actualizar el plan). Diap. 21: el robot solo ve sus 8 celdas vecinas.
- **Diap. 22–23, D\*** (Stentz, 1994; *Dynamic A\**): Dijkstra hacia atrás desde la meta; al encontrar un obstáculo, replanificación parcial; los nodos entran y salen de *open* varias veces.
- **Diap. 24–33, D\* Lite** (Koenig y Likhachev, 2002, a partir de LPA*): búsqueda A* hacia atrás más búsqueda incremental. `g(s)` aproxima el coste a la meta; `h(start, s)`, el coste desde el robot. Clave `[min(g,rhs) + h, min(g,rhs)]`, con el segundo valor para desempatar (diap. 26). `rhs(s) = min(c(s,s') + g(s'))`, el valor «a un paso» (diap. 29); celda inconsistente si `g ≠ rhs`: sobreconsistente (`g > rhs`, el camino se abarata) o infraconsistente (`g < rhs`, se encarece: `g = ∞` y se reencolan los predecesores y la propia celda) (diap. 31). Avance: `start = argmin(c(start,s') + g(s'))` (diap. 32). Pseudocódigo (diap. 33).
- Diap. 34–48: ejemplo paso a paso en una rejilla 3 × 6 con un obstáculo descubierto al moverse. Diap. 42–43: con el nuevo inicio cambian todas las h y las claves (la versión final lo evita con un término *k_m*).
- **Diap. 50–51, observaciones:** vale para cualquier grafo; funciona mejor con cambios cerca del robot; según los cambios, repetir A* puede bastar; variantes (Focused D*, Anytime D*); **Field D\* en los rovers de Marte**; con pequeños cambios sirve para explorar un entorno desconocido.
- Diap. 52: espacios de estados continuos (polígonos, primitivas geométricas).
- **Diap. 53, planificación por muestreo:** para C-spaces complejos o de muchas dimensiones; no garantizan encontrar solución en un tiempo acotado, pero sí que la solución es correcta; **no representan el espacio, solo deciden si una configuración choca**. Diap. 54–57: brazos (C-space de un brazo de dos eslabones), el brazo del Curiosity, motores de coches.
- **Diap. 58–64, PRM:** fase de aprendizaje (configuraciones libres al azar, unidas con sus k vecinos si el planificador local encuentra camino) y fase de consulta (unir inicio y meta y buscar en el grafo, por ejemplo con A*). Diap. 63: muestreo heurístico en zonas difíciles (pasos estrechos), cuasialeatorio o en rejilla; posprocesar el camino. Diap. 64: rápido en espacios grandes, una sola fase de aprendizaje para todas las consultas, probabilísticamente completo; caminos ineficientes, problemas en zonas difíciles, grafo posiblemente desconectado.
- **Diap. 65–71, RRT** (LaValle y Kuffner): para una sola consulta, sin el preproceso del PRM; árbol desde el inicio; pseudocódigo con `q_rand`, `q_near` y paso `Δq` (diap. 67). Diap. 70: rápido, probabilísticamente completo, **variantes asintóticamente óptimas**; caminos ineficientes y problemas en zonas difíciles. **Diap. 71, variantes:** sesgo hacia la meta, **RRT-Connect** (dos árboles y pasos largos), **RRT\*** (recableado).
- Diap. 72, más retos: entornos dinámicos predecibles, obstáculos negativos (agujeros), varios robots, robots flexibles.

## Otros temas con material de planificación
- **3.1 Representaciones del espacio (N. Swoboda):**
  - diap. 10–12: rejillas y occupancy grids (0.5 = desconocido); inconveniente: planificar es costoso en entornos grandes;
  - diap. 13–23: **quadtree**; diap. 24: framed quadtree (celdas pequeñas alrededor de las grandes para caminos mejores);
  - diap. 25–35: BSP y KD-tree (regiones convexas: las rectas dentro de una región no chocan);
  - diap. 37–40: mapas topológicos y *roadmaps*; diap. 40: un mapa topológico puede construirse desde un quadtree;
  - diap. 41–44: **descomposición en celdas** (verticales desde los vértices de los obstáculos);
  - diap. 45–49: **grafo de visibilidad** y su versión reducida (rectas de soporte y de separación); da el camino recto más corto, pero pasa pegado a los obstáculos (diap. 49);
  - **diap. 50–53: grafo de Voronoi generalizado**, construido sobre la rejilla con **brushfire** (diap. 52); maximiza la distancia a los obstáculos; puede ser demasiado conservador y dar caminos largos (diap. 53).
- **1.5 Navegación reactiva con algoritmos Bug:** diap. 36: completos y fáciles, pero solo usan las lecturas recientes; **diap. 37: con un mapa global, sirven para ir de subobjetivo en subobjetivo de un plan**; diap. 38: suponen robot puntual y sensor de 360°.
- **2.1 Arquitecturas de control (J. de Lope; la diapositiva n es la página n+1 del PDF, con repeticiones):** diap. 14–15: **campos de potencial artificial** (atracción de la meta, repulsión de los obstáculos) y sus mínimos locales; diap. 30: enfoque híbrido (planificación deliberativa más capa reactiva).

## No aparece en las diapositivas (habría que citarlo aparte si se usa)
- Planificación en cualquier ángulo: Theta* (Nash, Daniel, Koenig y Felner, 2007) y Lazy Theta* (Nash, Koenig y Tovey, 2010).
- Jump Point Search (Harabor y Grastien, 2011).
- Informed RRT* (Gammell, Srinivasa y Barfoot, 2014); RRT* (Karaman y Frazzoli, 2011), que las diapositivas solo nombran.
- Hybrid A* (Dolgov, Thrun, Montemerlo y Diebel, 2008).
- HPA* (Botea, Müller y Schaeffer, 2004).
