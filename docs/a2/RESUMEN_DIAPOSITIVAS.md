# Resumen de las diapositivas útiles para la A2 (con fórmulas y páginas)

> Material de apoyo para redactar la memoria. Se complementa con `docs/a2/PLAN_A2.md` (decisiones y justificaciones).
> Se generó leyendo los PDF de `slides/` el 18/12/2026.

**Cómo citar las páginas.** Se cita por el número de diapositiva del pie ("n / N").
- En los temas de N. Swoboda (1.5, 3.1, 4.1), la diapositiva n es la página n del PDF.
- En los de J. de Lope (2.1, 3.2, 3.3, 3.4), la portada no está numerada, así que la página del PDF es n+1. Hay más desfase en las diapositivas repetidas por animaciones: 3.3 (2, 3, 11 y 33) y 2.1 (14, 23 y 29).

**No aparece en las diapositivas** y hay que citarlo aparte (verificar los datos bibliográficos):
- la actualización log-odds y el modelo inverso de sensor: Thrun, Burgard y Fox, *Probabilistic Robotics*, cap. 9;
- Bresenham (1965), *IBM Systems Journal* 4(1);
- la exploración por fronteras: Yamauchi (1997), IEEE CIRA;
- Moravec y Elfes (1985), ICRA; Elfes (1989), *IEEE Computer* 22(6).

## 3.1 Spatial Representations (N. Swoboda)
- **Diap. 8, criterios para elegir representación** (Siegwart, Nourbakhsh y Scaramuzza):
  - la precisión del mapa debe corresponder a la que necesita el robot;
  - debe corresponder también a lo que dan los sensores;
  - la complejidad repercute en el coste de mapear, localizar y planificar.

  → Justifica la celda de 5 cm.
- Diap. 10: grid binario (0/1).
- **Diap. 11: occupancy grid probabilístico.** Valores próximos a 0 = libre (blanco), próximos a 1 = ocupado (negro) y **0.5 = desconocido (gris)**.
- Diap. 12: ventajas (sencillo, fácil de actualizar) e inconvenientes (memoria, resolución, coste de planificar).
- Diap. 13–35: quadtree, BSP y KD-tree. Diap. 37–53: mapas topológicos y Voronoi. **Diap. 52: brushfire sobre el grid** (mapa de distancias).

## 3.2 SLAM (J. de Lope, figuras de MATLAB / B. Douglas)
- Diap. 1: SLAM = localización + mapeo simultáneos. Diap. 3: la odometría como medida relativa.
- Diap. 8–14: filtro de partículas y AMCL (necesita un mapa conocido).
- **Diap. 15: dos familias**, filtrado (EKF, partículas) y optimización (pose graph).
- **Diap. 20–24: la deriva de la odometría produce mapas incoherentes** → comentario crítico.
- Diap. 25–37: grafo de poses y cierre de bucles; diap. 37: efecto de una asociación errónea.
- Diap. 41: Probabilistic Occupancy Grid (negro ocupado, blanco libre, gris desconocido).

## 3.3 Filtro de Kalman (J. de Lope)
- Diap. 2, Bayes: `p(x|z) = η · p(z|x) · p(x)`.
- Diap. 4, creencia: `bel(x_t) = p(x_t | z_{1:t}, u_{1:t})`.
- **Diap. 6, filtro de Bayes recursivo:**
  - predicción: `bel⁻(x_t) = ∫ p(x_t|x_{t−1},u_t) bel(x_{t−1}) dx_{t−1}`;
  - corrección: `bel(x_t) = η p(z_t|x_t) bel⁻(x_t)`.

  → Base formal de la actualización bayesiana de cada celda.
- Diap. 12, KF:
  - `μ⁻ = Aμ + Bu`; `Σ⁻ = AΣAᵀ + Q`;
  - `K = Σ⁻Cᵀ(CΣ⁻Cᵀ + R)⁻¹`;
  - `μ = μ⁻ + K(z − Cμ⁻)`; `Σ = (I − KC)Σ⁻`.
- **Diap. 21, EKF:**
  - `μ⁻ = f(μ,u)`;
  - `Σ⁻ = FΣFᵀ + VQVᵀ`;
  - `K = Σ⁻Hᵀ(HΣ⁻Hᵀ + R)⁻¹`;
  - `μ = μ⁻ + K(z − h(μ⁻))`;
  - `Σ = (I − KH)Σ⁻`.
- Diap. 24: KF/EKF/UKF/partículas. Para incertidumbre unimodal, EKF o UKF.
- **Diap. 28–32: modelo del Pioneer 3-DX con control (ω_r, ω_l):**
  - `x_t = x + r(ω_r+ω_l)/2 · cosθ Δt`
  - `y_t = y + r(ω_r+ω_l)/2 · sinθ Δt`
  - `θ_t = θ + r(ω_r−ω_l)/b · Δt`
  - `F = [[1,0,−r(ω_r+ω_l)/2 sinθΔt],[0,1,r(ω_r+ω_l)/2 cosθΔt],[0,0,1]]`
  - `V = [[r/2 cosθΔt, r/2 cosθΔt],[r/2 sinθΔt, r/2 sinθΔt],[rΔt/b, −rΔt/b]]`
  - `Q = R = diag(0.05², 0.05²)`, `Σ₀ = diag(0.01, 0.01, 0.01)`, `H = [[1,0,0],[0,1,0]]`.
  - Las diapositivas no dan r ni b. Valores medidos de la escena: **r = 0.0975 m, b = 0.331 m**.
- **Diap. 33, resultados con el P3DX** (200 pasos): RMSE de posición 0.250 m con odometría frente a 0.078 m con EKF; θ 0.097 frente a 0.110 rad.
- Diap. 35, referencias: Thrun et al. *Probabilistic Robotics*; Kalman 1960; Smith et al. 1962; Julier y Uhlmann 2004; Faragher 2012.

## 3.4 The Cartographer (J. de Lope)
- **Diap. 1:** SLAM 2D en tiempo real con **mapas de 5 cm de resolución**.
- **Diap. 4:** transformación del scan al mapa, `T_ξ p = R(θ)·p + [x; y]`.
- **Diap. 5:** *probability grids* acotados a [p_min, p_max].
- **Diap. 6: regla de actualización.** Para cada impacto, la celda más cercana entra en el conjunto *hit*. Para cada fallo, las celdas atravesadas por el rayo entre el origen y el punto, excluyendo las de *hit*, entran en el conjunto *miss*.
- **Diap. 7: scan matching**, `argmin_ξ Σ_k (1 − S(T_ξ h_k))²` (S = interpolación bicúbica del submapa). Base de la fase 3.
- Diap. 8–11: cierre de bucles (Sparse Pose Adjustment) y branch-and-bound.
- Diap. 13, referencia: Hess, Kohler, Rapp y Andor, "Real-time loop closure in 2D LIDAR SLAM", ICRA 2016.

## 1.5 Reactive Navigation with Bug Algorithms (N. Swoboda)
- **Diap. 6:** objetivos sin localización: **seguir paredes o líneas** (la A1).
- Diap. 9–11: Naive Bug y su bucle. Comportamientos básicos: ir a la meta y seguir el contorno.
- Diap. 13–15: Bug1. Diap. 17–21: Bug2 (M-line). Diap. 24, cotas:
  - `Bug1 ≤ d + 1.5Σ perímetros`;
  - `Bug2 ≤ d + 0.5Σ(intersecciones × perímetro)`.
- Diap. 28–35: Tangent Bug (sensor de alcance de 360°, discontinuidades).
- **Diap. 37: con un mapa global, los Bug sirven para ir de subobjetivo en subobjetivo de un plan** → fronteras + A* con capa reactiva.
- Diap. 36 y 38: limitaciones (solo usan las lecturas más recientes; robot puntual).

## 2.1 Arquitecturas de control (J. de Lope)
- Diap. 4–7: enfoque deliberativo (sentir → modelar → planificar → actuar) y sus críticas.
- **Diap. 8: enfoque reactivo por comportamientos, con capas "Evitar obstáculos → Vagar → Explorar → Construir mapas"**. Es la estructura de esta práctica.
- **Diap. 10–13: subsunción de Brooks** (inhibición, supresión). Nivel 0: runaway/avoid. Nivel 1: **wander**.
- Diap. 14–15: campos de potencial y sus mínimos locales.
- **Diap. 18: esquemas motores de Arkin.** Incluye *Noise*: "vector aleatorio útil para la exploración de nuevas zonas y para salir de mínimos locales" → estado `RECUPERAR`.
- Diap. 23–29: Behavior Trees (la subsunción como Fallback, diap. 29).
- **Diap. 30: enfoque híbrido**, reactivo más modelos del entorno para planificar → justifica la arquitectura del controlador.
- Referencias: Brooks 1986, 1990 y 1991; Arkin; Colledanchise y Ögren 2018.

## 4.1 Path Planning parte 1 (N. Swoboda)
- **Diap. 16–18:** robot puntual dilatando los obstáculos (suma de Minkowski) → inflado.
- Diap. 20: los occupancy grids son una representación válida para planificar.
- **Diap. 23: el grid como grafo**, costes 1 (ortogonal) y 1.414 (diagonal); las celdas ocupadas no tienen aristas.
- Diap. 32–34: Dijkstra. **Diap. 37, heurísticas:** Manhattan, diagonal, **octil `max(dx,dy) + (√2−1)·min(dx,dy)`** y euclídea.
- **Diap. 40–47: A\*.** `f = g + h`; admisible si no sobreestima; consistente si `h(x) ≤ d(x,y) + h(y)`. **Diap. 45: con 8-conectividad, octil.**
- Diap. 2: la parte 2 trata Wavefront y la planificación por muestreo.
- Referencias: Hart, Nilsson y Raphael 1968; Choset et al.; notas de A. Patel.

## Dónde aparece cada estrategia de exploración
| Estrategia | Diapositivas |
|---|---|
| Capas evitar / vagar / explorar / mapear | 2.1-8 |
| Wander sobre avoid | 2.1-13 |
| Noise (exploración y mínimos locales) | 2.1-18 |
| Seguimiento de paredes | 1.5-6, 1.5-11 |
| Bug como capa local entre subobjetivos | 1.5-37 |
| A* sobre el grid | 4.1-23/54 |
| Fronteras (Yamauchi) | **no está en las diapositivas**, cita externa |
