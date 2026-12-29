# A2. Construcción de mapas — BORRADOR DE LA MEMORIA

> **Instrucciones (borrar al pasar a limpio).**
> - Borrador en Markdown para pasarlo a Word o Google Docs con el mismo formato que la memoria de la A1 (`slides/Practica_1_Andres_Chen_y_Jose_Herce.pdf`) y exportarlo a PDF.
> - **Estado (19/12, noche):** todo el texto está redactado con los resultados de CoppeliaSim, y las conclusiones son una propuesta para revisar. La memoria generada a partir de este borrador, con portada, índice, figuras y apéndice de código, está en `memoria/` (Word y PDF; ver `docs/a2/PLAN_A2.md`, sec. 0.0). Cada afirmación tiene su evidencia en `maps/` o `docs/a2/evidencias/`, y su historia completa en `docs/a2/PLAN_A2.md` (D5, D7 y D8).
> - Tablas y figuras: `python scripts/a2_report.py` genera en `maps/report/` las tablas (`tabla_resultados.md/.csv`), la curva `cobertura.png` y el mosaico `mapas.png`. Cada ejecución tiene además su `map_traj.png` y su carpeta `snapshots/`.
> - **No mencionar el simulador falso** (`scripts/a2_fakesim.py`, `results/`) ni usar sus resultados: todas las evidencias de la memoria son de CoppeliaSim (`maps/`, `docs/a2/evidencias/`).

---

**Portada:** 2026 · A2. Construcción de mapas · MUIA – Robots Autónomos · Andres Chen Luo y Jose Herce Preciado

## 1. Introducción
El objetivo de esta práctica es ampliar el controlador de la práctica A1 para que el Pioneer 3-DX explore por sí solo la escena simulada en CoppeliaSim, sin quedarse atrapado en ninguna zona, y construya a la vez un **mapa de ocupación probabilístico**. El mapa se guarda como array y como imagen de mapa de bits, para usarlo en la práctica A3 (planificación de caminos), que queda fuera de esta.

El sistema tiene tres partes, que se describen en su versión final:
1. la estimación de la pose del robot por **odometría de encoders**, corregida con el propio mapa (sec. 3);
2. un **mapa de ocupación log-odds** que se actualiza con el lidar Hokuyo (sec. 4);
3. el **controlador de seguimiento de paredes de la A1**, con cinco mejoras para explorar (sec. 5).

La sec. 6 explica cómo se han hecho las pruebas y cómo se evalúan los mapas. La sec. 7 presenta los resultados, agrupados por los problemas que aparecieron y cómo se resolvieron. La sec. 8 resume las decisiones de diseño, y la sec. 9 recoge la valoración crítica y las conclusiones. El mapa final coincide con la escena: el 99.9 % de sus celdas ocupadas está sobre un obstáculo real, no tiene paredes dobles y cubre el 97.9 % de las paredes.

Vídeo de una ejecución completa, con el robot al triple de velocidad: <https://youtu.be/jkASDbWPeQ8> (sec. 7.6).

## 2. Entorno y restricciones
- **Simulador:** CoppeliaSim 4.10 Edu, con la escena `scenes/pioneer-lidar-hokuyo.ttt`. El programa, en Python, se comunica con el simulador mediante la ZMQ Remote API (paquete `core` del repositorio de la práctica, <https://github.com/jdlope/robotica>).
- **Escena** (figura 1a): mide 10 × 5 m. Un tabique horizontal con dos aberturas separa el pasillo (abajo, donde empieza el robot) de dos habitaciones (arriba), que se comunican por el hueco que deja un tabique vertical. El tramo central del tabique horizontal no toca ninguna otra pared: es una *isla*, a la que el robot puede dar vueltas.
- **Restricción de la práctica:** no se puede usar ninguna función del simulador que dé la posición u orientación del robot. La pose se estima solo con los encoders de las ruedas (`sim.getJointPosition` de los motores), y el lidar da distancias medidas desde el propio sensor.
- **Código propio:** el paquete `a2/` y el programa principal, `scripts/a2_mapping.py`, que están en el apéndice B. Para las pruebas se hicieron además herramientas auxiliares, cuyo código no se incluye: la calibración del lidar (sec. 2.1), la vista cenital de la escena y la evaluación de los mapas (sec. 6.1), la reproducción de una ejecución con sus datos en bruto (sec. 6.2) y la generación de tablas y figuras.

### 2.1 Elección del sensor
Cada lectura del lidar, o *barrido*, es un conjunto de haces. Cada haz da la distancia al primer obstáculo que encuentra (su *impacto*) o, si no encuentra ninguno, su alcance máximo. El repositorio de la práctica trae dos escenas con lidar, y se eligió la del **Hokuyo**:

| | Hokuyo | SICK |
|---|---|---|
| Datos | 684 distancias, una por haz | Puntos x, y, z |
| Haces sin impacto | Se publican (valor 5 m) y aportan espacio libre | Se descartan |
| Alcance / campo de visión | 5 m / 240° | 4 m / 270° |

Como el SICK descarta los haces sin impacto, el espacio libre que cruzan no llega al mapa: por ejemplo, una habitación vista a través de una puerta, sin obstáculos a menos de 4 m. Su mayor campo de visión no compensa esa pérdida.

**Calibración del lidar.** El Hokuyo de la escena está formado por dos sensores de visión de 120° cada uno. Su señal `lidarData` trae 684 distancias, 342 de cada sensor, pero no el ángulo de cada haz. Para obtenerlo se leyeron los datos de los propios sensores de visión, que dan (x, y, z, distancia) de cada haz, y se pasaron al marco del lidar con la posición fija de cada sensor en el robot (no es la pose del robot). Las distancias coinciden con `lidarData`, y los ángulos muestran que:
- los haces van en sentido antihorario, de −120° a +120° (primero el sensor derecho);
- cada sensor tiene 342 haces **con los extremos incluidos**, separados 120°/341 = 0.3519°, así que el haz de 0° aparece dos veces.

Suponer 684 haces equiespaciados en 240° daba hasta 0.175° de error (unos 1.5 cm a 5 m); con los ángulos medidos, el error es 0.000°.

**Error de las distancias.** Se ajustó una recta a los impactos sobre la pared recta más cercana (con RANSAC y mínimos cuadrados): el 90 % de los impactos se desvía menos de 2 cm de ella, incluso entre 3.5 y 5 m.

### 2.2 Esquema del sistema
En cada paso de la simulación, el programa principal:
1. lee los encoders y actualiza la pose con la odometría (sec. 3);
2. si toca añadir un barrido al mapa (sec. 4.2), lee el lidar, corrige la pose alineando el barrido con el mapa (sec. 3.1) y añade el barrido al mapa con la pose corregida (sec. 4);
3. lee los sónares, y el controlador calcula con ellos y con la pose la velocidad de cada rueda (sec. 5);
4. avanza la simulación un paso (`sim.step()`).

La simulación va en modo síncrono (`sim.setStepping(True)`), en pasos de 50 ms: mientras no se avanza, está detenida, así que todas las lecturas de un paso son del mismo instante.

## 3. Estimación de la pose: odometría
Se usa el modelo cinemático del robot diferencial. En cada paso se mide cuánto ha girado cada rueda, $\Delta\varphi_l$ y $\Delta\varphi_r$, y se actualiza la pose $(x, y, \theta)$:

$$\Delta s_l = r\,\Delta\varphi_l, \qquad \Delta s_r = r\,\Delta\varphi_r$$

$$\Delta s = \frac{\Delta s_r + \Delta s_l}{2}, \qquad \Delta\theta = \frac{\Delta s_r - \Delta s_l}{b}$$

$$x \leftarrow x + \Delta s\,\cos\left(\theta + \frac{\Delta\theta}{2}\right), \qquad y \leftarrow y + \Delta s\,\sin\left(\theta + \frac{\Delta\theta}{2}\right), \qquad \theta \leftarrow \theta + \Delta\theta$$

Los ángulos de las articulaciones son cíclicos, así que $\Delta\varphi_l$ y $\Delta\varphi_r$ se normalizan a $[-\pi, \pi)$.

El radio de las ruedas, $r$ = **0.0975 m**, y la separación entre ellas, $b$ = **0.331 m**, se tomaron de la geometría de la escena. La odometría da la pose del punto medio del eje de las ruedas; el lidar, montado en el origen del robot, está 4.45 cm por detrás. El mapa toma como origen la pose inicial del robot, (0, 0, 0).

Se integran los encoders, y no las velocidades ordenadas, porque miden el giro real de las ruedas. Aun así, la odometría acumula error cuando las ruedas patinan y en los giros sobre sí mismo. Ese error es sobre todo de orientación y, si no se corrige, duplica las paredes del mapa en poco tiempo (sec. 7.1).

### 3.1 Corrección de la deriva: scan matching contra el mapa + EKF
Antes de añadir cada barrido al mapa, se busca la pose con la que el barrido encaja mejor en el mapa construido hasta ese momento. Es el *scan matching* de Cartographer (Hess et al., 2016): la pose $\xi$ que maximiza
$$\sum_k S(T_\xi\, h_k),$$
donde $h_k$ son los impactos del barrido y $T_\xi$ los lleva al marco del mapa con la pose $\xi$:
- **Puntuación $S$** (*likelihood field*; Thrun et al., 2005, §6.4): $S = \exp(-D^2/2\sigma^2)$, con $D$ la distancia del impacto a la celda ocupada más cercana del mapa y $\sigma = 5$ cm. Vale 1 si el impacto cae sobre una pared del mapa y baja al alejarse de ella. $D$ se obtiene con la transformada de distancia de OpenCV, y $S$ se interpola bilinealmente entre celdas.
- **Búsqueda en dos niveles**, basada en la de Olson (2009): se prueban las 1053 poses de una rejilla de ±10 cm (pasos de 2.5 cm) y ±3° (pasos de 0.5°) alrededor de la odometría, y después una rejilla fina de ±1 cm y ±0.2° (pasos de 0.5 cm y 0.1°) alrededor de la mejor. Se usan como mucho 240 impactos por barrido; cuesta unos 27 ms.
- La corrección se acepta en todos los barridos, salvo si hay pocos datos para alinear (menos de 200 celdas ocupadas en el mapa o menos de 50 impactos en el barrido) o si el encaje no es fiable (puntuación media menor de 0.3). Aceptarla solo cuando mejora la puntuación de la odometría dio peor resultado (sec. 7.1).

La pose encontrada se fusiona con la odometría en un **filtro de Kalman extendido** (EKF): la odometría da la predicción, y el scan matching, la medida $z$. Con $\mu$ la pose estimada y $\Sigma$ su covarianza:
- predicción:
  $$\Sigma \leftarrow F\,\Sigma\,F^\mathrm{T} + V\,Q\,V^\mathrm{T}, \qquad Q = \operatorname{diag}(k\,|\Delta\varphi_r|,\ k\,|\Delta\varphi_l|),$$
  con $F$ y $V$ las jacobianas del modelo del robot diferencial respecto a la pose y al giro de las ruedas, y $k = 0.002$ rad²/rad;
- corrección con $H = I$:
  $$K = \Sigma\,(\Sigma + R)^{-1}, \qquad \mu \leftarrow \mu + K\,(z - \mu), \qquad \Sigma \leftarrow (I - K)\,\Sigma,$$
  con $R = \operatorname{diag}(0.03^2,\ 0.03^2,\ 0.02^2)$.

**Relación con SLAM.** El sistema estima a la vez la pose y el mapa: la pose se corrige con el mapa, y el mapa se construye con la pose corregida. Eso es SLAM (*Simultaneous Localization and Mapping*, localización y mapeado simultáneos) en su forma incremental: la estimación se actualiza barrido a barrido, como en el SLAM local de Cartographer, que alinea cada barrido con su submapa (un mapa local hecho con los últimos barridos) antes de insertarlo. No es un SLAM completo:
- el EKF solo estima la pose: el mapa no forma parte de su estado (a diferencia del EKF-SLAM) y, al alinear, se trata como exacto;
- no hay cierre de bucles (como en GraphSLAM o en el SLAM global de Cartographer): un error que creciera poco a poco no se corregiría al volver a una zona ya vista.

## 4. Mapa de ocupación
### 4.1 Representación
El mapa es una rejilla de 30 × 30 m, de 600 × 600 celdas de **0.05 m**, centrada en la pose inicial. Cada celda guarda la log-odds de estar ocupada, $l = \log(p/(1 - p))$, donde $p$ es su probabilidad de ocupación. Al principio todas las celdas son desconocidas: $p = 0.5$ ($l = 0$).

Es el tamaño de celda de Cartographer: el robot, de unos 0.5 m, mide unas diez celdas de ancho, un compromiso entre precisión y coste. Con celdas de 10 cm, las paredes salen escalonadas (sec. 7.2).

### 4.2 Actualización
Con cada barrido, siguiendo la regla de impactos y fallos (*hits* y *misses*) de Cartographer:
- en la celda del impacto de cada haz, la probabilidad de ocupación sube: $l \leftarrow l + l_\mathrm{occ}$;
- en las celdas que cruza el haz antes del impacto (su *rayo*), baja: $l \leftarrow l + l_\mathrm{free}$;
- un haz sin impacto solo la baja, en todas las celdas que cruza.

Sumar log-odds equivale a aplicar la regla de Bayes en cada medida. Valores: $l_\mathrm{occ} = 0.85$ ($p \approx 0.70$) y $l_\mathrm{free} = -0.4$ ($p \approx 0.40$); con valores mayores, el mapa sale casi igual (sec. 7.2). La log-odds se limita a $[-5, 5]$ para que una celda no se sature y pueda corregirse, como hacen los límites $p_\mathrm{min}$ y $p_\mathrm{max}$ de Cartographer.

Las celdas del rayo se calculan con el algoritmo **DDA** (*Digital Differential Analyzer*), el método clásico para trazar una recta sobre una rejilla: avanza una celda por paso en el eje en que el haz avanza más y redondea la posición en el otro. Visita las mismas celdas que el algoritmo de Bresenham, salvo en los empates, y está vectorizado con numpy para procesar los 684 haces a la vez. Un barrido solo se añade al mapa si el robot se ha movido más de 5 cm o ha girado más de 3° desde el anterior.

La probabilidad se recupera con $p = 1 - 1/(1 + e^{l})$. Una celda es libre si $p < 0.35$ y ocupada si $p > 0.65$.

### 4.3 Ajustes del modelo del sensor
Con la regla anterior, los mapas tenían paredes dobles, que se vieron al compararlos con la escena (sec. 7.3). Se corrigen con tres ajustes, que actúan juntos (sec. 7.3): el primero quita la causa de las paredes dobles, y los otros dos evitan que los rayos borren paredes bien marcadas:
- **Solo los impactos a menos de 3 m marcan ocupado.** De los más lejanos solo se usa el rayo, para bajar la probabilidad, como hace Cartographer con su alcance máximo (`max_range`; The Cartographer Authors, 2021). Un error de orientación desplaza el impacto en proporción a la distancia: 2° a 5 m son 17 cm. Las paredes vistas de lejos con un pequeño error se marcaban fuera de su sitio y ya no se borraban; al pasar cerca, se marcaban otra vez en el sitio correcto: paredes dobles. El lidar no es la causa: el 90 % de sus impactos se desvía menos de 2 cm, incluso entre 3.5 y 5 m (sec. 2.1).
- **Los rayos de los impactos lejanos no pueden borrar paredes.** Con un pequeño error de pose, el rayo cruza a veces la pared en la que termina y baja su probabilidad. Sin el límite de 3 m, el propio impacto la volvía a subir; con el límite, un impacto lejano ya no sube nada, y esos rayos borraban paredes bien marcadas de cerca. Por eso, el rayo de un impacto lejano deja de bajar la probabilidad 0.3 m antes del impacto, y nunca la baja en una celda ya ocupada. El margen solo no basta: un rayo casi paralelo a una pared la cruza mucho antes del impacto.
- **El rayo de un impacto cercano deja de bajar la probabilidad 0.1 m antes del impacto.** Es el grosor de obstáculo $\alpha/2$ del modelo inverso del sensor (Thrun et al., 2005, tabla 9.2). Sin ese margen, un error de pose de una celda basta para que el rayo cruce a veces la celda de la pared y la borre.

El scan matching sí usa todos los impactos, también los lejanos, porque son los que mejor fijan la orientación.

### 4.4 Formato de salida
El enunciado recomienda guardar el mapa como array o como imagen de mapa de bits, por compatibilidad con la A3. Se guardan los dos:
- `map.npz` (array): log-odds, celdas observadas, resolución, origen, trayectoria y umbrales libre/ocupado. La A3 lo cargará con `a2.load_map()`;
- `map.png` (imagen): probabilidad en grises, con blanco libre, negro ocupado y gris desconocido. `map_traj.png` es igual, con la trayectoria estimada.

## 5. Controlador
El punto de partida es el **controlador de la A1** (Chen Luo y Herce Preciado, 2026), que se reutiliza tal cual: las mejoras de las secs. 5.1–5.5 se añaden alrededor de él, sin modificarlo. La A1 sigue la pared izquierda a unos 0.25 m con los sónares 0 y 1 (los sónares 0–7 son los delanteros, numerados de izquierda a derecha). Usa una corrección proporcional: con $e = \min(s_0, s_1) - 0.25$ m, donde $s_0$ y $s_1$ son las distancias de esos dos sónares, ordena $(\omega_r, \omega_l) = (1 + e,\ 1 - e)$ rad/s a las ruedas derecha e izquierda. Si tiene un obstáculo a menos de 0.25 m delante (sónares 2–5), gira a la derecha casi parado: $(\omega_r, \omega_l) = (-0.8,\ 0.3)$ rad/s.

Sin una pared a menos de 1 m a la izquierda, los sónares 0 y 1 dan su valor máximo (1 m), el error es 0.75 ($\omega_r = 1.75$, $\omega_l = 0.25$ rad/s) y el robot gira a la izquierda en un círculo de unos 0.22 m de radio, buscando la pared. Si arranca lejos de las paredes, da vueltas sin avanzar.

### 5.1 Mejora 1: avanzar hasta encontrar una pared
**Problema.** La A1 solo funciona con una pared cerca: si el robot está lejos de las paredes, gira en círculos sin avanzar (sec. 5).

**Solución.** Es la mejora que ya proponía la memoria de la A1: una **máquina de estados finitos** con dos estados:
- **AVANZAR** (estado inicial): el robot avanza hasta encontrar una pared;
- **SEGUIR_PARED**: el robot sigue esa pared con la A1.

El robot pasa de AVANZAR a SEGUIR_PARED cuando tiene un obstáculo a menos de 0.5 m por delante (sónares 2–5) o a menos de 0.25 m a un lado (sónares 0–1 a la izquierda o 6–7 a la derecha).

Una vez en SEGUIR_PARED, no vuelve a AVANZAR aunque deje de ver la pared. Es algo normal: al doblar la punta de un tabique o al girar frente a una pared, la pared sale un momento del alcance de los sónares, y la A1 la recupera girando hacia ella. Si el robot volviera a AVANZAR en ese momento, se alejaría de la pared antes de terminar de seguirla. Para dejar una pared a propósito, la mejora 5 añade un tercer estado (sec. 5.5).

### 5.2 Mejora 2: vagar en AVANZAR
En AVANZAR, el robot no va recto: avanza a 0.15 m/s y, cada 2–5 s (al azar), elige una velocidad de giro al azar entre −0.3 y +0.3 rad/s. Es el comportamiento de vagar (*wander*). Así, la pared a la que llega, y con ella el recorrido, depende de la semilla del generador de números aleatorios: con la misma semilla se repiten los mismos giros.

### 5.3 Mejora 3: seguir la pared por el lado más cercano
La A1 solo sigue paredes por la izquierda: con una pared a la derecha, tendría que dar la vuelta para ponerla a su izquierda. Por eso, al encontrar una pared, el controlador elige el lado en que el obstáculo está más cerca: sónares 0–3 (izquierda) o 4–7 (derecha). Si empatan, elige la izquierda, como la A1.

Para seguir una pared por la derecha se usa la misma A1, en espejo: se intercambian los sónares de los dos lados (el sónar i pasa a ser el 7 − i), se aplica la A1 y se intercambian las velocidades de las ruedas.

### 5.4 Mejora 4: suavizar los giros y la velocidad
Es otra mejora que proponía la memoria de la A1. El controlador de la A1 salta de golpe de avanzar (1.0 rad/s en las dos ruedas) a girar casi parado (−0.8 rad/s la rueda derecha y +0.3 la izquierda) cuando encuentra una pared delante. En un robot real, esos saltos hacen patinar las ruedas, y la odometría no puede medir ese deslizamiento: la pose deriva y el mapa se deforma.

Por eso, la orden de cualquier estado se convierte en velocidad lineal $v$ y angular $\omega$, y se limita cuánto pueden cambiar por segundo: 0.3 m/s² y 1.5 rad/s². Se limitan $v$ y $\omega$, y no cada rueda por separado, para que un giro se suavice sin cambiar de sentido. El paso de seguir la pared a girar ante un obstáculo dura ahora unos 0.4 s; en ese tiempo, el robot avanza unos 2 cm más, poco frente a los 0.25 m a los que empieza a girar. Esta mejora no se ha evaluado por separado, porque todas las ejecuciones la usan.

### 5.5 Mejora 5: cambiar de pared en cada vuelta completa
**Problema.** Con las mejoras 1–4, el robot sigue para siempre la primera pared que encuentra. En las primeras pruebas esa pared era la isla, el tramo central del tabique horizontal, que no toca ninguna otra pared (sec. 2), y el robot le dio vueltas durante toda la ejecución (sec. 7.4).

**Idea.** Al seguir una pared por la derecha, si el robot rodea una isla (una pared interior), gira siempre hacia la pared: −360° por vuelta. Si recorre el contorno exterior, gira hacia el otro lado: +360° por vuelta. Por la izquierda es al revés. Así, el **giro acumulado** desde que empezó a seguir la pared, medido con la pose estimada (sec. 3), indica cuándo ha dado una vuelta completa, y su signo, si ha sido a una isla o al contorno exterior. No hace falta el mapa ni planificar.

**Cambio de pared.** Al completar una vuelta, el robot pasa a un tercer estado, CAMBIAR_DE_PARED: gira en el sitio hacia el lado contrario a la pared, al menos 90° y, mientras tenga un obstáculo delante, hasta 270°. Después vuelve a AVANZAR, sin reaccionar a obstáculos laterales durante 4 s, para no engancharse otra vez a la misma pared.

**Cuándo se ha completado la vuelta.** El giro acumulado no crece de forma regular: rodear la punta de un tabique suma 180° de golpe en un sentido, y cada esquina, 90° en el otro. Por eso, si se cambia de pared al acumular ±360°, a veces se deja la vuelta sin cerrar (sec. 7.5). La vuelta se comprueba **por posición**, como en el algoritmo Bug1, que rodea el obstáculo hasta volver al punto donde lo encontró. Al empezar a seguir la pared se guarda la posición estimada. La vuelta se completa cuando el robot se ha alejado más de 1 m de ese punto y ha vuelto a menos de 0.5 m, con un giro acumulado de al menos 270°. Ese mínimo evita tomar por una vuelta el paso junto al punto de inicio por el otro lado de un tabique fino (≈ 180°). El signo del giro sigue diciendo si era una isla o el contorno. Si la vuelta no se cierra nunca (por ejemplo, si la A1 pierde la pared y da vueltas en círculo), se cambia de pared al acumular 720°, como último recurso.

### 5.6 Máquina de estados completa

| Estado | Comportamiento | Transiciones |
|---|---|---|
| AVANZAR (inicial) | Avanza a 0.15 m/s con giros al azar de hasta ±0.3 rad/s cada 2–5 s | → SEGUIR_PARED si hay un obstáculo a menos de 0.5 m delante o a menos de 0.25 m a un lado (los lados no cuentan en los 4 s que siguen a un cambio de pared). Elige el lado del obstáculo más cercano |
| SEGUIR_PARED | Controlador de la A1: el original si la pared está a la izquierda, o en espejo si está a la derecha | → CAMBIAR_DE_PARED al cerrar una vuelta: tras alejarse más de 1 m del punto donde empezó a seguir la pared, vuelve a menos de 0.5 m con un giro acumulado de al menos 270° (o, como último recurso, acumula 720°) |
| CAMBIAR_DE_PARED | Gira en el sitio a 0.6 rad/s hacia el lado contrario a la pared | → AVANZAR cuando ha girado al menos 90° y tiene el frente libre, o al llegar a 270° |

**Fin de la exploración:** la ejecución termina cuando el robot ha cerrado una vuelta a una pared interior y otra al contorno exterior, en cualquier orden. Las vueltas de último recurso (720°) no cuentan, porque suelen ser giros en círculo sin pared. Hay además un tiempo máximo de simulación, y el mapa se guarda al terminar.

Todas las órdenes pasan por el suavizado de la mejora 4, y el mapa se actualiza en todos los estados.

## 6. Cómo se ha probado
Todas las pruebas se hicieron en CoppeliaSim, con la escena y el modo síncrono de la sec. 2 y el robot en su pose inicial. Se hicieron 15 ejecuciones, E1–E15, numeradas por orden cronológico. Cada una cambia algo respecto a las anteriores: la versión del controlador, la corrección de la deriva, los parámetros del mapa o la semilla del azar (sec. 5.2), que es 1 salvo que se diga otra cosa. Cada ejecución guarda el mapa, la trayectoria, sus parámetros y métricas, y una captura del mapa cada 30 s. La configuración y los resultados de todas están en la tabla de la sec. 7.

### 6.1 Evaluación contra la escena
El área conocida no sirve para juzgar un mapa: un mapa con paredes duplicadas fuera de la escena tiene más área, no menos (sec. 7.7). Por eso, cada mapa se compara con una vista cenital de la escena (figura 1a). La vista se tomó con un sensor de visión ortográfico, colocado solo para esto a 10 m sobre la escena (1 píxel = 1 cm); en ella, las paredes y los objetos se distinguen del suelo por su color. La comparación se hace después de la simulación, sobre los mapas guardados, y no usa la pose del robot. Primero se superpone el mapa a la vista con el giro y el desplazamiento que mejor encajan según el mismo *likelihood field* del scan matching: el mapa está en el marco de la pose inicial del robot, girado unos 150° respecto a la vista cenital (figura 1). Las direcciones del texto (arriba, a la derecha…) se refieren siempre a la vista cenital. Después se mide:
- **precisión:** % de celdas ocupadas a menos de 7.5 cm de un obstáculo real;
- **fantasma:** % de celdas ocupadas a más de 10 cm de cualquier obstáculo, es decir, paredes dobles o copias desplazadas;
- **cobertura de paredes:** % de la longitud de pared real con una celda ocupada a menos de 7.5 cm.

En las figuras de evaluación (1c, 5b, 6 y 8), las celdas ocupadas del mapa van en verde si están a menos de 7.5 cm de un obstáculo real, en amarillo si están a 7.5–10 cm y en rojo si son fantasma; en gris, los obstáculos de la vista cenital, incluido el robot en su pose inicial.

### 6.2 Reproducción con los datos en bruto
Desde E10, cada ejecución guarda también los datos en bruto de los sensores: el ángulo de los encoders en cada paso y cada barrido añadido al mapa. Con ellos, una herramienta de reproducción repite todo el cálculo (odometría, scan matching, EKF y mapa) con otros parámetros; con los mismos, el mapa sale idéntico celda a celda. Así se comparan configuraciones del mapa sobre el mismo recorrido. Una ejecución nueva no serviría: aun con la misma semilla, el recorrido cambiaría, porque la pose estimada depende del mapa (sec. 3.1) y el controlador la usa (sec. 5.5). La reproducción cuenta también las celdas ocupadas que dejan de estarlo tras cada barrido, y qué tipo de rayo las cruzó primero.

## 7. Resultados
La tabla de resultados resume las 15 ejecuciones. Las secs. 7.1–7.5 comentan los resultados por problemas, en el orden de las secs. 3–5; la sec. 7.6 presenta el mapa final y la 7.7, el área conocida.

**Tabla de resultados:**

| Ejecución | Mejoras | Corrección | Semilla | Celda (m) | $l_\mathrm{occ}$ / $l_\mathrm{free}$ | Alcance ocupado | Vuelta completa | Fin | t sim (s) | Área (m²) | t al 90 % (s) | Recorrido (m) | Cambios de pared (int./ext.) | Barridos corregidos |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| E1 | 1–4 | no | 1 | 0.05 | 0.85 / −0.4 | ∞ | — | tiempo | 600 | 57.05 | 165 | 53.9 | — | — |
| E2 | 1–4 | sí | 1 | 0.05 | 0.85 / −0.4 | ∞ | — | tiempo | 600 | 52.01 | 80 | 53.9 | — | 1533/1536 |
| E3 | 1–5 (*) | sí | 1 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 52.30 | 85 | 74.6 | 1/1 | 2207/2210 |
| E4 | 1–5 | sí | 1 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 52.64 | 85 | 73.8 | 1/3 | 2286/2289 |
| E5 | 1–5 | no | 1 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 55.98 | 155 | 74.3 | 1/2 | — |
| E6 | 1–5 | sí | 1 | 0.10 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 54.03 | 90 | 73.7 | 1/3 | 2257/2287 |
| E7 | 1–5 | sí | 1 | 0.05 | 1.2 / −0.6 | ∞ | 360° | tiempo | 900 | 53.21 | 90 | 73.9 | 1/3 | 2286/2289 |
| E8 | 1–5 | sí, con umbral del 5 % | 1 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 54.62 | 95 | 74.3 | 1/2 | 12/2292 |
| E9 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 51.28 | 235 | 73.0 | 0/2 | 2198/2200 |
| E10 | 1–5 | sí | 1 | 0.05 | 0.85 / −0.4 | 3 m (†) | 360° | tiempo | 900 | 51.90 | 85 | 74.3 | 1/2 | 2277/2281 |
| E11 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (†) | 360° | interrumpida | 729 | 50.59 | 230 | 59.0 | 0/2 | 1810/1814 |
| E12 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (†) | 396° | tiempo | 900 | 51.06 | 235 | 72.6 | 0/2 | 2210/2214 |
| E13 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (†) | cierre | tiempo | 900 | 51.20 | 235 | 74.7 | 1/1 | 2208/2212 |
| E14 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (‡) | cierre | 2 vueltas | 633 | 50.60 | 235 | 53.0 | 1/1 | 1547/1551 |
| **E15 (final)** | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (§) | cierre | 2 vueltas | 633 | 50.40 | 235 | 52.9 | 1/1 | 1549/1552 |

Notas de la tabla, por columnas:
- **Mejoras:** (*) versión de la mejora 5 sin el giro hasta tener el frente libre.
- **Corrección:** scan matching + EKF (sec. 3.1).
- **Alcance ocupado:** distancia máxima de los impactos que marcan ocupado (sec. 4.3); ∞, sin límite. (†) Sin margen en los rayos de los impactos lejanos, que borraban paredes (sec. 7.3). (‡) Con el margen de 0.3 m. (§) Configuración final: margen de 0.3 m, los rayos lejanos no bajan la probabilidad de las celdas ocupadas y margen de 0.1 m en los impactos cercanos.
- **Vuelta completa:** por giro acumulado (360° o 396°) o por posición, al cerrar la vuelta («cierre»; sec. 5.5).
- **Fin:** «tiempo», al llegar al tiempo máximo; «2 vueltas», al cerrar una vuelta interior y otra exterior; «interrumpida», detenida a mano a los 729 s, cuando ya se había visto el problema de la sec. 7.5.
- **Área:** superficie conocida al final, la de las celdas observadas al menos una vez. **t al 90 %:** tiempo hasta conocer el 90 % de esa área.
- **Recorrido:** distancia recorrida según la pose estimada.
- **Cambios de pared (int./ext.):** vueltas completas, a una pared interior / al contorno exterior, tras las que el robot cambió de pared.
- **Barridos corregidos:** barridos en los que se aceptó la corrección, del total de barridos añadidos al mapa.

**Evaluación contra la escena** (sec. 6.1) de las ejecuciones principales:

| Ejecución | Precisión (%) | Fantasma (%) | Cobertura de paredes (%) |
|---|---|---|---|
| E1 (sin corrección) | 59.6 | 35.1 | 92.0 |
| E2 (con corrección) | 93.0 | 4.6 | 95.8 |
| E4 (mejora 5) | 84.9 | 11.1 | 96.5 |
| E5 (mejora 5, sin corrección) | 60.4 | 30.8 | 75.0 |
| E9 (semilla 2) | 98.2 | 0.3 | 97.4 |
| **E15 (mapa final)** | **99.9** | **0.0** | **97.9** |

### 7.1 Deriva de la odometría
En E1, solo con odometría y las mejoras 1–4, el mapa estaba limpio a los 90 s, pero a los 600 s tenía **paredes dobles**: varias copias del contorno de la escena, giradas unos grados entre sí (figura 2). Solo el 59.6 % de sus celdas ocupadas está sobre un obstáculo real. El error es sobre todo de orientación: al seguir paredes, el robot gira mucho (74 rad en 600 s), y un error pequeño en cada giro se acumula.

Con la corrección (E2, con la misma semilla y el mismo recorrido que E1), las paredes salen simples y nítidas, y las vueltas a la misma pared se superponen (figura 2): la precisión sube al 93.0 %. Se corrigieron 1533 de 1536 barridos, como mucho 4.6 cm y 0.7° en cada uno. Con la mejora 5 pasa lo mismo: sin corrección (E5), vuelven las paredes dobles (figura 3c).

**Corregir solo si mejora** (E8). Se probó a aceptar la corrección solo si mejoraba en más de un 5 % la puntuación de la odometría. Solo se corrigieron 12 de 2292 barridos, y el mapa salió con paredes dobles, casi como sin corrección (figura 3): un 25.7 % de celdas fantasma, frente al 30.8 % de E5. El error de cada barrido es demasiado pequeño para superar el umbral: se acumula sin corregir, el mapa se deforma y el scan matching acaba encajando con un mapa ya deformado. Por eso se corrige en cada barrido, como hace Cartographer.

### 7.2 Tamaño de celda y log-odds
Con celdas de 0.10 m (E6), el mapa es más basto y las paredes salen escalonadas (figura 4): se mantienen las de 5 cm. Con $l_\mathrm{occ}$ / $l_\mathrm{free}$ = 1.2 / −0.6 (E7), el mapa sale casi igual, porque no hay ruido que filtrar, e incluso algo peor contra la escena (precisión / fantasma / cobertura de paredes: 80.9 / 14.0 / 92.9 %, frente a 84.9 / 11.1 / 96.5 % en E4). Se mantienen los valores de la sec. 4.2.

### 7.3 Paredes dobles y paredes borradas
E4 parecía un buen mapa, pero la evaluación contra la escena mostró paredes dobles: un 11.1 % de celdas fantasma, que en la figura 5b están junto al muro superior, al muro derecho y al tramo derecho del tabique horizontal. Las capturas de E4 (figura 5a) muestran que el muro superior y ese tramo del tabique se dibujan primero vistos de lejos y otra vez, desplazados 20–25 cm, al pasar cerca. La causa es un pequeño error de orientación al ver la pared de lejos: como el scan matching solo busca en ±10 cm / ±3° y no hay cierre de bucles, lo ya escrito en el mapa no se corrige.

Desde E10, solo los impactos a menos de 3 m marcan ocupado (sec. 4.3). La tabla compara, sobre los mismos datos (sec. 6.2), el mapa sin límite de alcance, con el límite y con los márgenes de los rayos (figura 6):

| Datos | Configuración del mapa | Precisión / fantasma / cobertura de paredes (%) | Celdas ocupadas borradas |
|---|---|---|---|
| E10 (semilla 1) | sin límite de alcance | 85.4 / 9.2 / 96.6 | — |
| | 3 m | 87.1 / 7.8 / 76.3 | — |
| | 3 m + margen de 0.3 m en los lejanos | 99.5 / 0.1 / 90.4 | 2833 |
| | + sin bajar la probabilidad de las celdas ocupadas + margen de 0.1 m en los cercanos | 99.7 / 0.2 / 90.5 | 1711 |
| E13 (semilla 2) | sin límite de alcance | 97.3 / 0.6 / 95.1 | — |
| | 3 m | 99.2 / 0.4 / 86.2 | — |
| | 3 m + margen de 0.3 m | 99.4 / 0.3 / 96.7 | — |

Lo que muestra la tabla:
- Sin límite de alcance, el 97 % de los impactos que caen en celdas fantasma están a 2–5 m del robot, y el 98 % son de los primeros 60–180 s, cuando el mapa aún tiene pocas paredes con las que alinear (datos de E10).
- Con el límite de 3 m pero sin margen, la cobertura de paredes cae, porque los rayos lejanos borran paredes.
- Con el margen, además, desaparecen las celdas fantasma: el scan matching alinea contra las paredes del propio mapa, y si se borran paredes buenas, la pose se corrige peor y aparecen copias desplazadas. Localización y mapa dependen uno del otro, como en todo SLAM.
- En E10, la cobertura de paredes se queda en el 90 % porque el robot nunca entra en la habitación derecha, y sus paredes siempre quedan a más de 3 m.

**Borrado de paredes durante el recorrido** (datos de E14). Todas las celdas borradas eran pared real. Dos de los ajustes de la sec. 4.3, que los rayos lejanos no bajen la probabilidad de las celdas ocupadas y que los cercanos dejen de bajarla 0.1 m antes del impacto, reducen los borrados un 40 %, y el mapa resultante apenas cambia (precisión / fantasma / cobertura de paredes: de 100.0 / 0.0 / 97.6 % a 99.9 / 0.0 / 97.9 %):

| Celdas de pared borradas por | Sin los dos ajustes | Con ellos |
|---|---|---|
| Rayos de impactos lejanos | 304 | 0 |
| Rayos de impactos cercanos | 1346 (el 73 %, en la superficie de la pared) | 709 (ninguna en la superficie) |
| Haces sin impacto | 401 | 511 |
| **Total** | **2051** | **1220** |

### 7.4 Robot atrapado en la isla
Con las mejoras 1–4 (E1, E2), el robot se engancha a la isla a los 5.6 s y le da vueltas durante los 600 s. Con la mejora 5, deja la isla y recorre otras paredes (figura 7). E3 y E4 hacen el mismo recorrido hasta los 349 s: dejan la isla a los 119 s y, tras dar la vuelta al contorno exterior, cambian de pared a los 346 s. En E3, sin el giro hasta tener el frente libre, el robot vuelve a engancharse a la misma pared a los 349 s, aunque acaba pasando por las tres zonas. Con ese giro, E4 encuentra otra pared a los 362 s; cambia de pared 4 veces en 900 s, pero solo recorre el pasillo y la habitación izquierda. Con la semilla 2 (E9), el recorrido es otro, pasa por las tres zonas y el mapa es igual de completo.

### 7.5 Cuándo se completa una vuelta
En E3–E11, la vuelta se daba por completa al acumular ±360°. Con la semilla 2 (E11), el robot cambió de pared por primera vez a los 355 s, justo antes de doblar la punta del tabique que lleva al pasillo, y no volvió al pasillo en los 729 s que duró la ejecución. Con un margen del 10 % (396°, E12) pasó lo mismo: el umbral se cruzó en el mismo punto, 4 s después, y el robot no volvió al pasillo hasta pasados los 840 s.

Con la vuelta comprobada por posición (E13, sec. 5.5), el primer cambio de pared pasa de los 359 s de E12 a los 485 s, después de recorrer todo el contorno, pasillo incluido (figura 8). E13 recorre toda la escena y cierra una vuelta al contorno exterior y otra a la isla, lo que llevó al criterio de parada (sec. 5.6). Con él, E14 termina sola a los 633 s, tras cerrar las dos vueltas.

### 7.6 Mapa final y prueba de robustez
E15 es la configuración final, la de E14 con dos ajustes más del modelo del sensor (sec. 4.3): los rayos lejanos no bajan la probabilidad de las celdas ocupadas, y los cercanos dejan de bajarla 0.1 m antes del impacto. Termina sola a los 633 s, tras cerrar las dos vueltas: **99.9 % de precisión, 0 celdas fantasma y 97.9 % de las paredes cubiertas**. **Es el mapa definitivo** (figuras 1 y 9).

**Vídeo** (<https://youtu.be/jkASDbWPeQ8>): una ejecución completa con la configuración final y la semilla 2, que muestra a la vez CoppeliaSim y el mapa en construcción. El robot va al triple de velocidad (velocidades ×3 y aceleraciones ×9, `--speed-scale 3`), para comprobar que el mapa sigue siendo fiable con el robot más rápido. Hace casi el mismo recorrido que E15 y termina a los 225 s simulados. Las ruedas patinan más y la odometría deriva más (el scan matching corrige 14.7 rad de orientación en total, frente a 3.5 rad a la velocidad normal), pero el mapa sale igual de bueno: 99.7 % de precisión, 0.1 % de celdas fantasma y 98.0 % de las paredes cubiertas.

### 7.7 Área conocida
El área conocida es la superficie de las celdas observadas al menos una vez. En las ejecuciones con corrección se estabiliza en 50–54 m² a los 100–250 s, porque desde el centro el lidar (5 m) ve casi toda la escena. Solo siguen creciendo las ejecuciones sin corrección (E1, E5) y E8, que apenas corrige (figura 10): esa área de más es mapa duplicado fuera de la escena. Así, en esta escena el área conocida mide más la deriva que la exploración, y la calidad del mapa se juzga comparándolo con la vista cenital (sec. 6.1). La figura 11 reúne los mapas de las 15 ejecuciones.

Figuras (las monta el generador de la memoria; mapas: `maps/<ejecución>/map_traj.png`, recortados todos a la misma zona; imágenes de evaluación y de evolución, sin su rótulo; la correspondencia E1–E15 con las carpetas de `maps/` está en `docs/a2/PLAN_A2.md`, sec. 0.0):
- **Figura 1:** vista cenital de la escena (`docs/a2/evidencias/escena_cenital.png`) y mapa final (`maps/final/map.png`, copia de E15), con su evaluación (`docs/a2/evidencias/completo/evaluacion_c2_final_seed2.png`). El mapa está en el marco de la pose inicial del robot, así que aparece girado respecto a la vista cenital.
- **Figura 2:** odometría pura frente a corrección de deriva: mapas de E1 y E2.
- **Figura 3:** corregir siempre, con umbral del 5 % y sin corrección: mapas de E4, E8 y E5.
- **Figura 4:** celdas de 0.05 y 0.10 m y l_occ/l_free agresivos: mapas de E4, E6 y E7.
- **Figura 5:** paredes dobles de E4: evolución entre capturas y evaluación contra la escena (`docs/a2/evidencias/paredes_dobles/evolucion_final.png`, `docs/a2/evidencias/evaluacion_linea_base/evaluacion_prueba4_alterna.png`).
- **Figura 6:** alcance de 3 m, sin y con margen, sobre los datos de E10 (`docs/a2/evidencias/paso1_alcance_ocupado/evaluacion_b1_alcance_inf.png`, `evaluacion_b1_alcance3.png` y `evaluacion_b1_margen03.png`).
- **Figura 7:** mejoras 1–4 frente a la mejora 5 y otra semilla: mapas de E2, E3, E4 y E9.
- **Figura 8:** recorrido con la vuelta por giro acumulado (396°, E12) y por posición (E13) (`docs/a2/evidencias/mejora5_cierre_vuelta/evaluacion_b3_vuelta396_seed2.png` y `evaluacion_b4_cierre_vuelta_seed2.png`; trayectoria de azul, al inicio, a rojo, al final).
- **Figura 9:** evolución del mapa final, 4 imágenes de `maps/final/snapshots/` (t = 30, 120, 480 y 630 s).
- **Figura 10:** área conocida frente al tiempo de E1–E15 (de `coverage` en cada `map.json`), por grupos.
- **Figura 11:** mosaico de los mapas de E1–E15.
- La vista cenital se regenera con `python scripts/a2_scene_topview.py`.

## 8. Decisiones de diseño
Resumen de las decisiones, con lo que las justifica y dónde se explican:

| Decisión | Justificación | Fuente o evidencia |
|---|---|---|
| Odometría por encoders | Lo impone la práctica (sec. 2). Mide el giro real de cada rueda, mejor que integrar las velocidades ordenadas, que ignoran la dinámica y los choques | Secs. 2 y 3 |
| Mapa probabilístico log-odds | Lo pide el enunciado (probabilidad por celda, inicial 0.5); en log-odds, aplicar la regla de Bayes es sumar | Enunciado; sec. 4.1 |
| Subir la probabilidad en el impacto y bajarla en el rayo; log-odds limitada a [−5, 5] | Regla de impactos y fallos de Cartographer; el límite evita que las celdas se saturen y permite corregirlas | Sec. 4.2 |
| Celdas de 5 cm | Las de Cartographer; con 10 cm, las paredes salen escalonadas (E6) | Sec. 7.2; figura 4 |
| Solo el Hokuyo | Publica los haces sin impacto (espacio libre); el SICK los descarta | Sec. 2.1 |
| Corrección de deriva: scan matching contra el mapa + EKF | Sin ella, paredes dobles (E1, E5); con ella, paredes simples (E2) | Secs. 3.1 y 7.1; figuras 2 y 3 |
| Corregir en cada barrido | Con un umbral de mejora del 5 %, solo se corrigieron 12 de 2292 barridos y volvieron las paredes dobles (E8). Cartographer también corrige cada barrido | Sec. 7.1; figura 3 |
| Solo los impactos a menos de 3 m marcan ocupado | Un pequeño error de orientación desplaza los impactos lejanos, y las paredes vistas de lejos salían dobles. Sobre los mismos datos, y junto con el margen de 0.3 m, las celdas fantasma bajan del 9.2 % al 0.1 %. Es el alcance máximo (`max_range`) de Cartographer | Secs. 4.3 y 7.3; figuras 5 y 6 |
| Rayos de impactos lejanos: margen de 0.3 m y sin bajar la probabilidad de las celdas ocupadas | Sin ello, borraban las paredes marcadas de cerca (cobertura de paredes del 76 % frente al 90 %) | Secs. 4.3 y 7.3; figura 6 |
| Rayo de un impacto cercano: margen de 0.1 m | Grosor de obstáculo $\alpha/2$ del modelo inverso del sensor; el 73 % de las celdas de pared que borraban estos rayos eran de la superficie | Secs. 4.3 y 7.3 |
| Controlador de la A1 como base, sin planificación de caminos | Lo pide el enunciado; planificar es la tarea de la A3 | Enunciado; sec. 5 |
| Mejoras 1–4 del controlador | Lejos de las paredes, la A1 gira en círculos (1); vagar hace que el recorrido dependa de la semilla (2); seguir la pared por el lado más cercano evita dar la vuelta (3); suavizar evita los saltos de velocidad que hacen patinar las ruedas (4) | Secs. 5.1–5.4; memoria de la A1 |
| Mejora 5: cambiar de pared en cada vuelta completa | El robot daba vueltas a la isla (E1, E2); el signo del giro acumulado distingue una isla del contorno | Secs. 5.5 y 7.4; figura 7 |
| Vuelta completa por posición | Los ±360° se alcanzaban antes de cerrar la vuelta, y el robot tardaba mucho en volver al pasillo (E11, E12). Como en Bug1, la vuelta se cierra al volver al punto de inicio | Secs. 5.5 y 7.5; figura 8 |
| Fin al cerrar una vuelta interior y otra exterior | Criterio de parada sin planificación: para entonces, el robot ha recorrido paredes de los dos tipos | Secs. 5.6 y 7.5 |
| Salida como array (`map.npz`) e imagen (`map.png`) | Lo recomienda el enunciado para la A3. El array conserva la probabilidad, la resolución y el origen; la imagen permite ver el mapa | Enunciado; sec. 4.4 |

**Alternativas descartadas:**
- **EKF-SLAM:** necesita puntos de referencia (*landmarks*), que habría que extraer de cada barrido y asociar entre barridos; aquí casi todo son paredes, que la rejilla representa directamente.
- **Filtro de partículas o FastSLAM sobre rejilla:** más robusto, pero mucho más costoso; la corrección incremental bastó.
- **GraphSLAM o Cartographer completo, con cierre de bucles:** es lo que mejor corrige el error acumulado, pero es mucho más complejo, y en esta escena no hizo falta. Queda como mejora (sec. 9).
- **ICP** (*Iterative Closest Point*, que alinea dos barridos emparejando cada punto con el más cercano del otro) **de PythonRobotics:** exige el mismo número de puntos en los dos barridos, no descarta los puntos atípicos y no admite una estimación inicial.
- **Exploración por fronteras con A\*:** es planificación de caminos, propia de la A3.

Los valores de todos los parámetros están en el apéndice A.

## 9. Comentario crítico, conclusiones y mejoras
- **Deriva de la odometría.** El scan matching con el EKF la corrige en la práctica, con unos 27 ms por barrido, pero sin cierre de bucles: un error que creciera poco a poco no se detectaría, y el robot no se recuperaría si se «perdiera» (un error de más de 10 cm o 3° entre dos barridos), algo que en las pruebas no ocurrió. Las paredes dobles que producía el pequeño error restante se han evitado ajustando el modelo del sensor (sec. 4.3), no corrigiendo el error.
- **El controlador usa la pose estimada** (mejora 5): si cambia la estimación, cambia también el recorrido (E5 frente a E4).
- **Solo se mapea el plano del lidar**, a unos 0.31 m de altura: de las mesas solo quedan las patas, y un obstáculo más bajo no aparecería en el mapa, aunque lo detectarían los sónares, a 0.21 m.
- **Limitaciones del seguimiento de paredes.** El robot no pasa por el centro de las habitaciones; aquí lo compensa el alcance del lidar (5 m). Ni el recorrido ni el criterio de parada garantizan visitar toda la escena: con la semilla 1 y la vuelta por giro acumulado (E4, E10), el robot nunca entra en la habitación derecha y, con el límite de 3 m, sus paredes quedan en parte sin marcar (90 % de cobertura de paredes en E10, frente al 97.9 % del mapa final). Y el criterio de parada pide una sola vuelta a una pared interior: con varias islas, podría terminar sin rodearlas todas. La mejora 5 evita quedarse en una isla, pero la siguiente pared se elige al azar y puede repetirse. Y si al cambiar de pared hay obstáculos en todas direcciones, tras girar 270° el robot se engancha a la pared que tiene delante (E9, t = 356 s).
- **Coste computacional** (Python, modo síncrono y mapa en vivo): 649 s reales por 900 s simulados con corrección (E4), frente a 594 s sin ella (E5); la corrección añade cerca de un 10 %. Sin dibujar la vista 3D de CoppeliaSim (opción `--no-render`; el lidar sigue funcionando), la ejecución final tardó 429 s reales por 633 s simulados.
- **Borrado residual de paredes.** Con los ajustes del modelo del sensor, las celdas de pared que se borran durante el recorrido bajan un 40 % (sec. 7.3). Quedan las que borran los rayos cercanos casi rasantes y los haces sin impacto que rozan las puntas de los tabiques, pero se recuperan al volver a verlas, y el mapa final no las pierde.

**Conclusiones** (propuesta de redacción; revisar):
- Se ha construido un mapa de ocupación probabilístico de la escena sin usar la pose del simulador, solo con los encoders y el lidar. El mapa final coincide con la escena: el 99.9 % de sus celdas ocupadas está sobre un obstáculo real, no tiene paredes dobles y cubre el 97.9 % de las paredes. Se guarda como array y como imagen, listo para la A3.
- La odometría sola no basta: su error de orientación duplica las paredes en poco tiempo. Alinear cada barrido con el propio mapa y fusionar el resultado con la odometría en un EKF (un SLAM incremental, sin cierre de bucles) lo corrige.
- Con la pose corregida, lo que más influye en la calidad del mapa es el modelo del sensor: limitar a 3 m los impactos que marcan ocupado e impedir que los rayos borren las paredes ya marcadas eliminó las paredes dobles que quedaban.
- El controlador de la A1, con cinco mejoras sencillas y sin planificación, explora la escena y sabe cuándo terminar. El recorrido depende del azar: con la semilla 2 pasa por las tres zonas, pero con la semilla 1 y la vuelta por giro acumulado (E4, E10), una habitación queda sin visitar. Explorar guiándose por el mapa es el paso natural de la A3.
- Comparar los mapas con la escena reveló defectos que no se veían a simple vista, como el 11 % de celdas fantasma de E4, y reproducir las ejecuciones con sus datos en bruto permitió comparar configuraciones del mapa sobre el mismo recorrido.

**Mejoras propuestas:**
- explorar guiándose por el mapa (fronteras con planificación de caminos), que corresponde a la A3;
- SLAM con cierre de bucles (GraphSLAM o Cartographer): al volver a una zona ya vista, alinear el barrido con el mapa de entonces en una ventana amplia y añadir esa restricción a un grafo con las poses de los barridos. Optimizar el grafo y reconstruir el mapa con las poses corregidas eliminaría el error acumulado, en vez de evitar que se escriba en el mapa, como hacen los ajustes del modelo del sensor. Se podría hacer después de la simulación, con los datos en bruto que ya guarda cada ejecución;
- añadir los sónares al mapa, con el modelo de cono de Moravec y Elfes (1985), que tiene en cuenta su haz ancho;
- un mapa de costes con la distancia a los obstáculos (algoritmo brushfire) para la A3.

## 10. Código externo y referencias
**Código externo:** todos los algoritmos del paquete `a2/` son propios: odometría, EKF, scan matching, mapa log-odds, trazado de rayos y controlador. Las librerías solo se usan para operaciones auxiliares:
- **numpy:** almacenamiento del mapa y cálculo vectorizado.
- **OpenCV** (`opencv-python`): lectura, escritura y visualización de imágenes, y la transformada de distancia (`cv2.distanceTransform`) del scan matching.
- **matplotlib:** solo para la gráfica del área conocida (figura 10).
- **coppeliasim-zmqremoteapi-client** y el paquete `core` del repositorio de la práctica: comunicación con CoppeliaSim.

Se ha usado como referencia, sin copiarlo literalmente:
- PythonRobotics (A. Sakai, licencia MIT, <https://github.com/AtsushiSakai/PythonRobotics>): la función `bresenham` de `Mapping/lidar_to_grid_map`, como referencia para el trazado de rayos.

[Si finalmente se copia código, indicar origen y propósito.]

**Referencias:**
- Chen Luo, A. y Herce Preciado, J. (2026). *A1. Sistema básico de navegación* [Memoria de la práctica A1]. MUIA – Robots Autónomos.
- Hess, W., Kohler, D., Rapp, H. y Andor, D. (2016). Real-time loop closure in 2D LIDAR SLAM. En *2016 IEEE International Conference on Robotics and Automation (ICRA)* (pp. 1271–1278). IEEE. <https://doi.org/10.1109/ICRA.2016.7487258>
- Moravec, H. y Elfes, A. (1985). High resolution maps from wide angle sonar. En *Proceedings. 1985 IEEE International Conference on Robotics and Automation* (vol. 2, pp. 116–121). IEEE. <https://doi.org/10.1109/ROBOT.1985.1087316>
- Olson, E. B. (2009). Real-time correlative scan matching. En *2009 IEEE International Conference on Robotics and Automation* (pp. 4387–4393). IEEE. <https://doi.org/10.1109/ROBOT.2009.5152375>
- The Cartographer Authors. (2021). *Cartographer* (versión 2.0.0) [Software]. GitHub. <https://github.com/cartographer-project/cartographer>
- Thrun, S., Burgard, W. y Fox, D. (2005). *Probabilistic robotics*. MIT Press.

## Apéndice A: parámetros
Casi todos los parámetros están en `a2/params.py`. Los que tienen argumento se pueden cambiar también al ejecutar `scripts/a2_mapping.py`, y algunos solo existen como argumento. Los dos ficheros están en el apéndice B.

| Parámetro | Valor | Constante (argumento) |
|---|---|---|
| Celda del mapa | 0.05 m | `MAP_RESOLUTION` (`--res`) |
| $l_\mathrm{occ}$ / $l_\mathrm{free}$ / recorte | 0.85 / −0.4 / ±5 | `L_OCC` (`--l-occ`), `L_FREE` (`--l-free`), `L_MIN` / `L_MAX` |
| Umbrales libre / ocupado | $p < 0.35$ / $p > 0.65$ | `FREE_PROB` / `OCC_PROB` |
| Integración de un barrido | tras 5 cm o 3° | `SCAN_MIN_MOVE` / `SCAN_MIN_TURN` |
| Alcance de los impactos que marcan ocupado | 3 m | `OCC_MAX_RANGE` (`--occ-max-range`) |
| Distancia antes del impacto a la que el rayo deja de bajar la probabilidad: impacto cercano / lejano | 0.1 m / 0.3 m | `HIT_FREE_MARGIN` (`--hit-margin`) / `FAR_HIT_FREE_MARGIN` (`--far-margin`) |
| Los rayos lejanos no bajan la probabilidad de las celdas ocupadas | sí | `FAR_HIT_KEEP_OCCUPIED` (`--far-keep-occupied`) |
| Distancia a la pared (A1) | 0.25 m | `wall_follow_left()` en `a2/controller.py` |
| Velocidad en AVANZAR | 0.15 m/s | `FORWARD_SPEED` |
| Vagar: giro máximo / cada cuánto | ±0.3 rad/s / 2–5 s | `WANDER_TURN_MAX` / `WANDER_PERIOD` |
| Pared encontrada (delante / lateral) | < 0.5 m / < 0.25 m | `WALL_FOUND_FRONT` / `WALL_FOUND_SIDE` |
| Aceleración máxima lineal / angular | 0.3 m/s² / 1.5 rad/s² | `MAX_LINEAR_ACCEL` / `MAX_ANGULAR_ACCEL` |
| Vuelta completa: alejarse / volver / giro mínimo / último recurso | 1 m / 0.5 m / 270° / 720° | `WALL_LOOP_LEAVE` / `WALL_LOOP_CLOSE` / `WALL_LOOP_MIN_TURN` / `WALL_LOOP_MAX_TURN` (`--loop-closure`) |
| Vuelta completa por giro acumulado, sin cierre por posición | 360° | `WALL_LOOP_TURN` (`--no-loop-closure`, `--wall-loop-turn`) |
| Fin al cerrar una vuelta interior y otra exterior | activado | `--stop-after-loops` |
| Cambio de pared: giro de salida / giro máximo | 90° / 270° | `WALL_EXIT_TURN` / `WALL_EXIT_MAX_TURN` |
| Cambio de pared: velocidad de giro / tiempo sin mirar los lados | 0.6 rad/s / 4 s | `WALL_EXIT_SPEED` / `WALL_EXIT_CLEAR` |
| Scan matching: rejilla gruesa | ±10 cm en pasos de 2.5 cm, ±3° en pasos de 0.5° | `MATCH_XY_SPAN` / `MATCH_XY_STEP`, `MATCH_TH_SPAN` / `MATCH_TH_STEP` |
| Scan matching: rejilla fina | pasos de 0.5 cm y 0.1° | `MATCH_FINE_XY_STEP` / `MATCH_FINE_TH_STEP` |
| Scan matching: $\sigma$ / puntuación mínima / impactos usados | 5 cm / 0.3 / ≤ 240 | `MATCH_SIGMA` / `MATCH_MIN_SCORE` / `MATCH_MAX_POINTS` |
| Scan matching: datos mínimos para alinear | 200 celdas ocupadas / 50 impactos | `MATCH_MIN_OCCUPIED` / `MATCH_MIN_HITS` |
| Scan matching: mejora mínima para corregir | 0 (corregir siempre) | `MATCH_MIN_GAIN` (`--match-min-gain`) |
| EKF: ruido de encoders $k$ / desviaciones típicas de $R$ | 0.002 rad²/rad / (3 cm, 3 cm, 0.02 rad) | `EKF_WHEEL_NOISE` / `EKF_MEASUREMENT_STD` |
| Corrección de deriva | activada | `--correct` / `--no-correct` |
| Semilla del azar (vagar) | 1 o 2 (2 en el mapa final) | `--seed` |
| Tiempo máximo de simulación | 600–900 s | `--max-time` |
| Factor de velocidad | 1 (3 en el vídeo) | `SPEED_SCALE` (`--speed-scale`) |

## Apéndice B: código fuente
[Incluir como texto, en este orden:
- `scripts/a2_mapping.py` (bucle principal);
- `a2/controller.py`;
- `a2/params.py`, `a2/odometry.py`, `a2/scan_matching.py`, `a2/lidar.py`, `a2/occupancy_grid.py`, `a2/map_io.py`, `a2/__init__.py`.

Opcionales, porque son auxiliares: `a2/run_recorder.py`, `scripts/a2_calibrate_lidar.py`, `scripts/a2_replay.py`, `scripts/a2_evaluate.py`, `scripts/a2_report.py` y `scripts/a2_scene_topview.py`. No incluir `scripts/a2_fakesim.py`.]
