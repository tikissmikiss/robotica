# A2. Construcción de mapas — BORRADOR DE LA MEMORIA

> **Instrucciones (borrar al pasar a limpio).**
> - Borrador en Markdown para pasarlo a Word o Google Docs con el mismo formato que la memoria de la A1 (`slides/Practica_1_Andres_Chen_y_Jose_Herce.pdf`) y exportarlo a PDF.
> - **Estado (19/12, noche):** todo el texto está redactado con los resultados de CoppeliaSim, y las conclusiones son una propuesta para revisar. La memoria generada a partir de este borrador, con portada, índice, figuras y apéndice de código, está en `memoria/` (Word y PDF; ver `docs/PLAN_A2.md`, sec. 0.0). Cada afirmación tiene su evidencia en `maps/` o `docs/evidencias/`, y su historia completa en `docs/PLAN_A2.md` (D5, D7 y D8).
> - Tablas y figuras: `python scripts/a2_report.py` genera en `maps/report/` las tablas (`tabla_resultados.md/.csv`), la curva `cobertura.png` y el mosaico `mapas.png`. Cada ejecución tiene además su `map_traj.png` y su carpeta `snapshots/`.
> - **No mencionar el simulador falso** (`scripts/a2_fakesim.py`, `results/`) ni usar sus resultados: todas las evidencias de la memoria son de CoppeliaSim (`maps/`, `docs/evidencias/`).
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

Vídeo de una ejecución completa, con el robot al triple de velocidad: <https://youtu.be/jkASDbWPeQ8> (sec. 7).

## 2. Entorno y restricciones
- CoppeliaSim 4.10 Edu, escena `scenes/pioneer-lidar-hokuyo.ttt`, cliente Python mediante la ZMQ Remote API (paquete `core` del repositorio de la práctica, https://github.com/jdlope/robotica).
- La escena (figura 1a) mide 10 × 5 m. Un tabique horizontal con dos aberturas separa un pasillo, abajo, donde empieza el robot, de dos habitaciones, arriba, que se comunican por el hueco que deja un tabique vertical. El tramo central del tabique horizontal no toca ninguna otra pared: es una *isla* a la que se puede dar la vuelta.
- Código propio: el paquete `a2/` y el programa principal, `scripts/a2_mapping.py`, que se incluyen en el apéndice. Para las pruebas se implementaron además herramientas auxiliares, cuyo código no se incluye: la calibración del lidar (sec. 2.1), la vista cenital de la escena y la evaluación de los mapas contra ella (sec. 7.1), la reproducción de una ejecución a partir de sus datos en bruto (sec. 7.2) y la generación de las tablas y figuras de resultados.
- **Restricción de la práctica:** no se puede usar ninguna función del simulador que devuelva la posición u orientación del robot. Toda la información de pose procede de los encoders de las ruedas (`sim.getJointPosition` de los motores). El lidar entrega distancias en el marco del propio sensor.
- La simulación se ejecuta en **modo síncrono** (`sim.setStepping(True)` y `sim.step()`). En cada paso de 50 ms se leen los encoders y los sónares, y también el lidar cuando toca integrar un barrido (sec. 4.2), todos del mismo instante; después se actualizan la pose, el mapa y el control, y se avanza un paso.

### 2.1 Elección del sensor
El repositorio de la práctica incluye dos escenas con lidar. Se eligió el **Hokuyo** frente al SICK:

| | Hokuyo | SICK |
|---|---|---|
| Datos | 684 distancias, una por haz | Puntos x, y, z |
| Haces sin obstáculo | Se publican (valor 5 m) y aportan espacio libre | Se descartan |
| Alcance / FOV | 5 m / 240° | 4 m / 270° |

Con el SICK, las zonas sin obstáculos a menos de 4 m (por ejemplo, una habitación vista a través de una puerta) no se marcan como libres. El mayor campo de visión del SICK no compensa esa pérdida de espacio libre.

**Calibración del lidar.** El Hokuyo de la escena está formado por dos sensores de visión de 120° cada uno (FOV medido: 120.0°), y la señal que publica en la escena, `lidarData`, contiene 684 distancias, 342 de cada sensor. Para conocer el ángulo exacto de cada haz no basta comparar con los sónares: estos solo ven hasta 1 m y están a otra altura y en otra posición del robot, y en la prueba no hubo coincidencia concluyente. Por eso se leyeron los paquetes de los propios sensores de visión, que contienen (x, y, z, distancia) de cada haz en el marco del sensor, y se pasaron al marco del lidar con la montura fija de cada sensor (no es la pose del robot). Las distancias coinciden con `lidarData` y los ángulos muestran que:
- los datos van en sentido antihorario, de −120° a +120° (primero el sensor derecho);
- cada sensor tiene 342 haces **con los extremos incluidos**, separados 120°/341 = 0.3519°, de modo que el haz de 0° aparece dos veces.

El modelo inicial (684 haces equiespaciados en 240°) tenía hasta 0.175° de error, unos 1.5 cm a 5 m; con el modelo corregido el error es 0.000°.

También se midió la precisión de las distancias sobre la pared recta más cercana, ajustando una recta a sus impactos con RANSAC y mínimos cuadrados. La desviación respecto a la recta es menor de 2 cm en el 90 % de los impactos, incluso entre 3.5 y 5 m.

## 3. Estimación de la pose: odometría
Se usa el modelo cinemático del robot diferencial, en forma incremental a partir del giro medido de cada rueda, $\Delta\varphi_l$ y $\Delta\varphi_r$:

$$\Delta s_l = r\,\Delta\varphi_l, \qquad \Delta s_r = r\,\Delta\varphi_r$$

$$\Delta s = \frac{\Delta s_r + \Delta s_l}{2}, \qquad \Delta\theta = \frac{\Delta s_r - \Delta s_l}{b}$$

$$x \leftarrow x + \Delta s\,\cos\left(\theta + \frac{\Delta\theta}{2}\right), \qquad y \leftarrow y + \Delta s\,\sin\left(\theta + \frac{\Delta\theta}{2}\right), \qquad \theta \leftarrow \theta + \Delta\theta$$

Los ángulos de articulación son cíclicos, así que $\Delta\varphi_l$ y $\Delta\varphi_r$ se normalizan a $[-\pi, \pi)$.

Los parámetros se obtuvieron de la geometría de la escena: radio de rueda $r$ = **0.0975 m** y separación entre ruedas $b$ = **0.331 m**. El eje está 4.45 cm por delante del origen del robot, donde va montado el lidar: la odometría integra el movimiento del punto medio del eje y obtiene la pose del lidar desplazándola 4.45 cm hacia atrás.

El mapa se expresa en el marco de la pose inicial del robot, (0, 0, 0).

Integrar los encoders es preferible a integrar las velocidades ordenadas: mide el giro real de las ruedas tras la dinámica. Aun así, la odometría acumula error con los deslizamientos y los giros sobre sí mismo.

**Deriva observada.** En la primera prueba (E1, odometría pura, 600 s; las ejecuciones se numeran E1–E15 y se resumen en la sec. 7), el mapa estaba limpio a los 90 s, pero al final mostraba **paredes dobles**: varias copias del contorno de la escena giradas unos grados entre sí (figura 2). La deriva es sobre todo angular, porque el robot gira mucho al seguir paredes (74 rad en 600 s) y un error pequeño en cada giro se acumula. Por eso hizo falta corregirla.

### 3.1 Corrección de la deriva: scan matching contra el mapa + EKF
Antes de integrar cada barrido en el mapa, se alinea con el mapa construido hasta ese momento. Es el *scan matching* de Cartographer (Hess et al., 2016), que busca la pose $\xi$ que minimiza
$$\sum_k \left(1 - S(T_\xi\, h_k)\right)^2,$$
donde $h_k$ son los extremos de los haces con impacto, que $T_\xi$ lleva al marco del mapa con la pose $\xi$:
- **Puntuación $S$** (*likelihood field*; Thrun et al., 2005, §6.4): $S = \exp(-D^2/2\sigma^2)$, con $D$ la distancia del extremo del haz a la celda ocupada más cercana del mapa (transformada de distancia de OpenCV, interpolada bilinealmente) y $\sigma = 5$ cm.
- **Búsqueda correlativa en dos niveles**, basada en la de Olson (2009): todas las poses de una rejilla de ±10 cm (pasos de 2.5 cm) y ±3° (pasos de 0.5°) alrededor de la odometría (1053 poses), y después una rejilla fina de ± medio paso alrededor de la mejor (pasos de 0.5 cm y 0.1°). Se usan como mucho 240 impactos por barrido; cuesta unos 27 ms.
- El resultado se acepta en cada barrido, salvo que haya pocos datos para alinear (menos de 200 celdas ocupadas en el mapa o de 50 impactos en el barrido) o que la puntuación media sea menor de 0.3 (encaje no fiable).

La pose alineada es la medida $z$ de un **filtro de Kalman extendido** (EKF) cuya predicción es la propia odometría. Con $\mu$ la pose estimada y $\Sigma$ su covarianza:
- predicción:
  $$\Sigma \leftarrow F\,\Sigma\,F^\mathrm{T} + V\,Q\,V^\mathrm{T}, \qquad Q = \operatorname{diag}(k\,|\Delta\varphi_r|,\ k\,|\Delta\varphi_l|),$$
  con $F$ y $V$ las jacobianas del modelo del robot diferencial respecto a la pose y al giro de las ruedas, y $k = 0.002$ rad²/rad;
- corrección con $H = I$:
  $$K = \Sigma\,(\Sigma + R)^{-1}, \qquad \mu \leftarrow \mu + K\,(z - \mu), \qquad \Sigma \leftarrow (I - K)\,\Sigma,$$
  con $R = \operatorname{diag}(0.03^2,\ 0.03^2,\ 0.02^2)$.

El barrido se integra con la pose corregida.

**Relación con SLAM.** Con esta corrección, el sistema estima a la vez la pose y el mapa, que es la definición de SLAM: la pose se corrige con el mapa y el mapa se construye con la pose corregida. Actualiza la estimación barrido a barrido, como los métodos de filtrado (*online SLAM*), y equivale al SLAM local de Cartographer, que alinea cada barrido con el submapa antes de insertarlo. No es un SLAM completo:
- el filtro solo estima la pose; el mapa no forma parte de su estado (a diferencia del EKF-SLAM), y al alinear se trata como conocido, sin incertidumbre;
- no hay cierre de bucles ni optimización del grafo de poses, como en GraphSLAM o en el SLAM global de Cartographer, así que un error que se acumulara lentamente no se corregiría al volver a una zona ya vista.

**Resultado** (E2, misma semilla y trayectoria que E1): paredes simples y nítidas, y las vueltas sucesivas a la misma pared se superponen (figura 2). Se corrigieron 1533 de 1536 barridos, con correcciones de como mucho 4.6 cm y 0.7° por barrido. Sin cierre de bucles, el mapa es coherente localmente, pero su marco podría derivar lentamente respecto al mundo.

Se probó también a aceptar la corrección solo si mejoraba la puntuación de la odometría en más de un 5 % (E8). Solo se corrigieron 12 de 2292 barridos, y el mapa salió con paredes dobles, casi como sin corrección (figura 3). El error de cada barrido es demasiado pequeño para superar el umbral: se acumula sin corregir, el mapa se integra deformado y el alineamiento acaba encajando con un mapa ya deformado. Por eso se corrige en cada barrido, como hace Cartographer.

## 4. Mapa de ocupación
### 4.1 Representación
Rejilla de 30 × 30 m con celdas de **0.05 m** (600 × 600), centrada en la pose inicial. Cada celda guarda la log-odds de ocupación, $l = \log(p/(1 - p))$, con prior $p = 0.5$ ($l_0 = 0$, desconocido).

La resolución de 5 cm es la que usa Cartographer. Con ella el robot, de unos 0.5 m, ocupa unas diez celdas: es un compromiso entre precisión y coste.

### 4.2 Actualización
Para cada barrido del lidar, y siguiendo la regla de impactos y fallos (*hits* y *misses*) de Cartographer:
- la celda donde termina un haz con impacto se actualiza como **ocupada**, $l \leftarrow l + l_\mathrm{occ}$;
- todas las celdas atravesadas por el haz entre el sensor y el extremo, excluidas las de impacto, se actualizan como **libres**, $l \leftarrow l + l_\mathrm{free}$;
- los haces sin impacto (alcance máximo) solo aportan espacio libre.

Es la actualización bayesiana recursiva expresada en log-odds, en la que el producto de probabilidades se convierte en una suma. Valores: $l_\mathrm{occ} = 0.85$ ($p \approx 0.70$) y $l_\mathrm{free} = -0.4$ ($p \approx 0.40$). Se recorta a $[-5, 5]$ para que las celdas no se saturen y puedan corregirse, como los límites $p_\mathrm{min}$ y $p_\mathrm{max}$ de Cartographer.

Las celdas atravesadas se calculan con un **DDA entero** que recorre una celda por paso a lo largo del eje mayor y redondea el otro eje. Así visita las mismas celdas que el algoritmo de Bresenham, salvo en los empates. Está vectorizado con numpy para procesar los 684 haces a la vez. El barrido solo se integra cuando el robot se ha movido más de 5 cm o ha girado más de 3°.

La probabilidad se recupera como $p = 1 - 1/(1 + e^{l})$. Una celda se considera libre si $p < 0.35$ y ocupada si $p > 0.65$.

**Ajustes del modelo del sensor.** Se añadieron al evaluar los mapas contra la escena real (sec. 7.1), y cada uno corrige un defecto medido:
- **Solo los impactos a menos de 3 m marcan ocupado** (`OCC_MAX_RANGE`), como hace Cartographer con su alcance máximo (`max_range`): los puntos más lejanos solo se insertan como espacio libre. Un error de rumbo desplaza el impacto en proporción a la distancia: 2° a 5 m son 17 cm. Las paredes vistas de lejos con un rumbo algo equivocado quedaban escritas para siempre y, al pasar cerca, se dibujaban otra vez en su sitio (paredes dobles, figura 4). El lidar no era la causa: sobre un muro recto, sus impactos se desvían menos de 2 cm incluso a 5 m (sec. 2.1).
- **Los rayos de los impactos lejanos no pueden borrar paredes.** Cada rayo del lidar baja la probabilidad de ocupación de las celdas que cruza y sube la de la celda donde choca. Con un pequeño error de pose, a veces cruza también la pared en la que choca y baja su probabilidad. Antes del límite de 3 m, el propio impacto la volvía a subir; con el límite, un impacto lejano ya no sube nada, y esos rayos borraban paredes que se habían marcado bien al pasar cerca (figura 5). Por eso un rayo lejano deja de bajar la probabilidad 0.3 m antes del impacto y nunca la baja en una celda ya marcada como ocupada. El margen solo no bastaba: un rayo casi paralelo a una pared la cruza mucho antes de llegar al impacto.
- **El rayo de un impacto cercano deja de bajar la probabilidad 0.1 m antes del impacto.** Es el grosor de obstáculo $\alpha/2$ del modelo inverso del sensor (Thrun et al., 2005, tabla 9.2). Con un grosor de una sola celda, un error de pose de una celda bastaba para que el rayo cruzara a veces la celda de la superficie y la borrara.

El scan matching sí usa todos los impactos, también los lejanos, porque son los que mejor fijan el giro.

### 4.3 Formato de salida
El enunciado recomienda, por compatibilidad con la A3, guardar el mapa en un array o en una imagen de mapa de bits. Para cada ejecución se guardan los dos:
- `map.npz` (array): log-odds, celdas observadas, resolución, origen, trayectoria y umbrales libre/ocupado. Se vuelve a cargar con `a2.load_map()`, que es lo que usará la A3;
- `map.png` (mapa de bits): probabilidad en escala de grises, con blanco libre, negro ocupado y gris desconocido (`map_traj.png`: igual, con la trayectoria estimada).

## 5. Controlador
El punto de partida es el **controlador de la A1**, que se reutiliza tal cual: las mejoras de las secciones 5.1–5.5 se añaden alrededor de él, sin modificarlo. Sigue la pared izquierda con los sónares 0 y 1 a unos 0.25 m mediante una corrección proporcional, y gira a la derecha casi parado si el frente (sónares 2–5) está a menos de 0.25 m. Con $e = \min(s_0, s_1) - 0.25$ m, donde $s_0$ y $s_1$ son las distancias de esos dos sónares, ordena $(\omega_r, \omega_l) = (1 + e,\ 1 - e)$ rad/s a las ruedas derecha e izquierda; con el frente a menos de 0.25 m, $(\omega_r, \omega_l) = (-0.8,\ 0.3)$ rad/s.

Sin una pared a menos de 1 m a su izquierda, los sónares 0 y 1 dan su valor máximo (1 m), y la corrección proporcional, con error 0.75 ($\omega_r = 1.75$, $\omega_l = 0.25$ rad/s), hace girar al robot a la izquierda en un círculo cerrado de unos 0.22 m de radio buscando la pared. Si el robot arranca lejos de las paredes, gira en círculos sin avanzar.

El mapa se actualiza con independencia del controlador.

### 5.1 Mejora 1: avanzar hasta encontrar una pared
**Problema.** La A1 solo funciona con una pared cerca: si el robot está lejos de las paredes, gira en círculos sin avanzar (sec. 5).

**Solución.** Es la mejora que ya proponía la memoria de la A1: una **máquina de estados finitos** con dos estados:
- **AVANZAR** (estado inicial): el robot avanza hasta encontrar una pared;
- **SEGUIR_PARED**: el robot sigue esa pared con la A1.

El robot pasa de AVANZAR a SEGUIR_PARED cuando tiene un obstáculo a menos de 0.5 m por delante (sónares 2–5) o a menos de 0.25 m a un lado (sónares 0–1 a la izquierda o 6–7 a la derecha).

Una vez en SEGUIR_PARED, no vuelve a AVANZAR aunque deje de ver la pared. Es algo normal: al doblar la punta de un tabique o al girar frente a una pared, la pared sale un momento del alcance de los sónares, y la A1 la recupera girando hacia ella. Si el robot volviera a AVANZAR en ese momento, se alejaría de la pared antes de terminar de seguirla. Para dejar una pared a propósito, la mejora 5 añade un tercer estado (sec. 5.5).

### 5.2 Mejora 2: vagar en AVANZAR
En AVANZAR el robot no va recto: avanza a 0.15 m/s y cada 2–5 s (al azar) elige una velocidad de giro al azar entre −0.3 y +0.3 rad/s. Es el comportamiento *wander*: un esquema de ruido (*noise*) que añade giros al azar al movimiento. Así la pared a la que llega, y por tanto el recorrido, cambia de una ejecución a otra. Los giros salen de un generador de números aleatorios con semilla: con la misma semilla se repite la secuencia de giros.

### 5.3 Mejora 3: seguir la pared por el lado más cercano
La A1 solo sigue la pared izquierda: con una pared a la derecha tendría que dar la vuelta para ponerla a su izquierda. Al encontrar la pared, el controlador elige el lado en que el obstáculo está más cerca: sónares 0–3 (izquierda) frente a 4–7 (derecha). En caso de empate elige la izquierda, como la A1.

Para seguir la pared derecha se reutiliza la A1 sin cambios: se reflejan los sónares (el sónar i pasa a ser el 7 − i, izquierda ↔ derecha), se aplica la A1 y se intercambian las velocidades de las ruedas.

### 5.4 Mejora 4: suavizar los giros y la velocidad
Era otra mejora pendiente de la A1. Su controlador salta de golpe de avanzar (1.0 rad/s en las dos ruedas) a girar casi parado (−0.8 rad/s la rueda derecha y +0.3 la izquierda) cuando tiene una pared delante. En el robot real esos saltos hacen patinar las ruedas, y el deslizamiento es justo lo que la odometría no puede medir: la pose deriva y el mapa se deforma.

La orden de cualquier estado se convierte a velocidad lineal $v$ y angular $\omega$, y se limita cuánto pueden cambiar por segundo: 0.3 m/s² y 1.5 rad/s². Se limitan $v$ y $\omega$, y no cada rueda por separado, para que un giro se suavice sin cambiar de sentido. El cambio de seguir la pared a girar ante un obstáculo pasa a durar unos 0.4 s; en ese tiempo el robot avanza unos 2 cm más, con margen frente a los 0.25 m a los que gira la A1.

### 5.5 Mejora 5: cambiar de pared en cada vuelta completa
Con las mejoras 1–4, el robot sigue hasta el final la primera pared que encuentra. En E1 y E2 esa pared era la isla (sec. 2), y el robot le dio vueltas durante los 600 s.

La solución usa una propiedad topológica del seguimiento de paredes. Siguiendo una pared por la derecha, al rodear un obstáculo aislado el robot gira siempre hacia la pared, −360° por vuelta. Al recorrer el contorno de la habitación gira hacia el otro lado, +360° por vuelta. Por la izquierda es al revés. Por tanto, el **giro acumulado** desde que empezó a seguir la pared, medido con el rumbo estimado (la odometría corregida por el scan matching), indica cuándo ha dado una vuelta completa y si ha sido a una pared interior o al contorno exterior. No necesita el mapa ni ninguna planificación.

Al completar una vuelta el controlador pasa a un estado CAMBIAR_DE_PARED: gira en el sitio hacia el lado contrario de la pared al menos 90°, y sigue girando mientras tenga un obstáculo delante, hasta 270°. Después vuelve a AVANZAR, sin reaccionar a obstáculos laterales durante 4 s para no engancharse otra vez a la misma pared. Así el robot pasa a otra pared, interior o exterior, en lugar de quedarse dando vueltas a la misma.

En E4 (900 s), con el criterio inicial, que cambiaba de pared al acumular ±360°, el robot deja la isla a los 119 s, recorre el pasillo y la habitación izquierda y cambia de pared 4 veces (figura 6).

**Cuándo se ha completado la vuelta.** El giro acumulado a lo largo del contorno no es monótono: rodear la punta de un tabique suma ±180° de golpe y cada esquina ∓90°. Por eso los ±360° pueden alcanzarse antes de cerrar la vuelta. Con la semilla 2 (E11), el robot cambió de pared por primera vez a los 355 s, justo antes de doblar la punta del tabique que lleva al pasillo, y no volvió a él en los 729 s que duró la ejecución. Un margen del 10 % (396°, E12) no cambió nada: el umbral se cruzaba en el mismo punto, 4 s después, y el robot no volvió al pasillo hasta pasados los 840 s. La solución es comprobar que la vuelta se ha cerrado **por posición**, como en el algoritmo Bug1, que rodea el obstáculo hasta volver al punto donde lo encontró. Al empezar a seguir la pared se guarda el punto de inicio, según la pose estimada. La vuelta está completa cuando el robot se ha alejado más de 1 m de él y ha vuelto a menos de 0.5 m, con un giro acumulado de al menos 270°. Este mínimo descarta pasar junto al inicio por el otro lado de un tabique fino, con ≈ 180°. El signo del giro sigue diciendo si era una isla o el contorno. Si la vuelta no se cierra nunca, por ejemplo cuando la A1 pierde la pared y describe círculos, se cambia como último recurso al acumular 720°. Con este criterio (E13), el primer cambio pasa de 359 s a 485 s, después de recorrer todo el contorno, pasillo incluido (figura 7).

### 5.6 Máquina de estados completa

| Estado | Comportamiento | Transiciones |
|---|---|---|
| AVANZAR (inicial) | Avanza a 0.15 m/s con giros al azar de ±0.3 rad/s cada 2–5 s | → SEGUIR_PARED si hay un obstáculo delante a menos de 0.5 m o a un lado a menos de 0.25 m (los lados no cuentan durante 4 s tras cambiar de pared); el lado se fija entonces |
| SEGUIR_PARED | Controlador de la A1 por el lado más cercano: el original por la izquierda o reflejado por la derecha | → CAMBIAR_DE_PARED al cerrar una vuelta: se ha alejado más de 1 m del punto donde empezó a seguir la pared, ha vuelto a menos de 0.5 m y lleva un giro acumulado de al menos 270° (o, como último recurso, 720°) |
| CAMBIAR_DE_PARED | Gira en el sitio a 0.6 rad/s hacia el lado contrario de la pared | → AVANZAR tras girar 90° con el frente libre (o 270°) |

Las órdenes de todos los estados pasan por el suavizado de la mejora 4. **Fin de la exploración:** la ejecución termina cuando el robot ha cerrado una vuelta a una pared interior y otra al contorno exterior, en cualquier orden; para entonces ha recorrido paredes de los dos tipos. Las vueltas del último recurso (720°) no cuentan, porque suelen ser giros en círculo sin pared. Un tiempo máximo de simulación queda como tope, y el mapa se guarda al terminar.

## 6. Decisiones de diseño
Las decisiones que no impone el enunciado se comprobaron con pruebas (sec. 7):

| Decisión | Justificación | Fuente o evidencia |
|---|---|---|
| Odometría por encoders | Lo impone la restricción de la práctica (sec. 2). El modelo cinemático del robot diferencial con el giro medido de cada rueda es mejor que integrar las velocidades ordenadas, que ignoran la dinámica y los choques | Sec. 2 y 3 |
| Mapa probabilístico log-odds | Lo pide el enunciado (probabilidad por celda, prior 0.5); en log-odds, la regla de Bayes es una suma | Enunciado |
| Ocupada en el impacto, libres en el rayo; recorte a [−5, 5] | Regla de impactos y fallos de Cartographer; el recorte evita saturar las celdas y permite corregirlas | Sec. 4.2 |
| Celdas de 5 cm | Resolución de Cartographer; con 10 cm las paredes salen escalonadas (E6) | Figura 8 |
| Solo el Hokuyo | Publica los haces sin impacto (espacio libre); el SICK los descarta | Sec. 2.1 |
| Corrección de deriva: scan matching contra el mapa + EKF | Sin ella, paredes dobles (E1, E5); con ella, paredes simples (E2) | Sec. 3.1; figuras 2 y 3 |
| Corregir en cada barrido | Con un umbral de mejora del 5 % solo se corrigieron 12 de 2292 barridos y volvieron las paredes dobles (E8); Cartographer también alinea cada barrido | Sec. 3.1; figura 3 |
| Solo los impactos a menos de 3 m marcan ocupado | Un error de rumbo desplaza el impacto en proporción a la distancia; las paredes vistas solo de lejos se duplicaban (sobre los mismos datos, del 9.2 % de celdas fantasma sin límite al 0.1 % con el límite y el margen de los rayos lejanos; sec. 7.1 y 7.2); como el alcance máximo (`max_range`) de Cartographer | Sec. 4.2 y 7.2; figuras 4 y 5 |
| Rayos de impactos lejanos: margen de 0.3 m y sin bajar la probabilidad de las celdas ocupadas | Sin ello, borraban las paredes marcadas de cerca (cobertura de paredes del 76 % frente al 90 %) | Sec. 4.2 y 7.2; figura 5 |
| Rayo de un impacto cercano: margen de 0.1 m | Grosor de obstáculo $\alpha/2$ del modelo inverso del sensor; el 73 % de los borrados de pared eran la celda de la superficie | Sec. 4.2 y 7.2 |
| Controlador de la A1 como base, sin planificación de caminos | Lo pide el enunciado; la planificación es la tarea de la A3 | Enunciado; memoria de la A1 |
| Mejoras 1–4 del controlador | Avanzar hasta una pared, vagar, seguir la pared más cercana y suavizar los giros | Sec. 5.1–5.4 |
| Mejora 5: cambiar de pared en cada vuelta completa | El robot daba vueltas a una isla (E1, E2); el signo del giro acumulado distingue una isla del contorno | Sec. 5.5; figura 6 |
| Vuelta completa por cierre de posición | El giro acumulado no es monótono y llegaba a ±360° antes de cerrar la vuelta; el robot tardaba mucho en volver al pasillo (E11, E12); como en Bug1, la vuelta se cierra al volver al punto de inicio | Sec. 5.5; figura 7 |
| Fin al cerrar una vuelta interior y otra exterior | Criterio de parada sin planificación: para entonces ha recorrido paredes de los dos tipos | Sec. 5.6 |
| Salida como array (`map.npz`) e imagen (`map.png`) | Lo recomienda el enunciado por compatibilidad con la A3. El array conserva la probabilidad, la resolución y el origen; la imagen permite ver el mapa | Enunciado |

**Alternativas descartadas:**
- **EKF-SLAM:** necesita landmarks puntuales, que habría que extraer de cada barrido y asociar entre barridos; aquí casi todo son paredes, que el mapa de rejilla representa directamente.
- **Filtro de partículas o FastSLAM sobre rejilla:** más robusto, pero con un coste muy superior; la corrección incremental bastó.
- **GraphSLAM o Cartographer completo, con cierre de bucles:** es lo que mejor corrige el error acumulado, pero es mucho más complejo y, con la corrección incremental y los ajustes del modelo del sensor, no hizo falta en esta escena. Queda como mejora (sec. 8).
- **ICP de PythonRobotics:** exige el mismo número de puntos en los dos barridos, no rechaza los atípicos y no admite una estimación inicial.
- **Exploración por fronteras con A\*:** es planificación de caminos, propia de la A3.
- **Lidar SICK:** pierde el espacio libre (sec. 2.1).

### 6.1 Parámetros
Casi todos están en `a2/params.py`; los que tienen argumento también se pueden cambiar al ejecutar `scripts/a2_mapping.py`, y algunos solo existen como argumento. Los dos ficheros están en el apéndice.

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
| EKF: ruido de encoders $k$ / $R$ | 0.002 rad²/rad / (3 cm, 3 cm, 0.02 rad) | `EKF_WHEEL_NOISE` / `EKF_MEASUREMENT_STD` |
| Corrección de deriva | activada | `--correct` / `--no-correct` |
| Semilla del azar (vagar) | 1 o 2 (2 en el mapa final) | `--seed` |
| Tiempo máximo de simulación | 600–900 s | `--max-time` |
| Factor de velocidad | 1 (3 en el vídeo) | `SPEED_SCALE` (`--speed-scale`) |

## 7. Pruebas y resultados
Todas las pruebas se hicieron en CoppeliaSim 4.10 con la escena `pioneer-lidar-hokuyo.ttt` (sec. 2), en modo síncrono, con el robot en su pose inicial de la escena. Se usó la semilla 1 salvo que se indique otra cosa. Las ejecuciones se numeran E1–E15 por orden cronológico. Cada ejecución guarda el mapa, la trayectoria, sus parámetros y métricas, y una captura del mapa cada 30 s.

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

(*) Versión de la mejora 5 sin el giro hasta tener el frente libre.
(†) Sin margen en los rayos de los impactos lejanos, que borraban paredes (sec. 7.2). (‡) Con el margen de 0.3 m. (§) Configuración final: margen de 0.3 m, los rayos lejanos no bajan la probabilidad de las celdas ocupadas y margen de 0.1 m antes de los impactos cercanos. "Vuelta completa": giro acumulado (360° o 396°) o cierre por posición (sec. 5.5). "Fin": "tiempo", al llegar al tiempo máximo; "2 vueltas", al cerrar una vuelta interior y otra exterior; "interrumpida", detenida a mano a los 729 s, cuando ya se había producido el problema de la sec. 5.5. "Área": superficie conocida al final (celdas observadas, libres u ocupadas). "t al 90 %": tiempo hasta conocer el 90 % de esa área. "Recorrido": distancia recorrida según la pose estimada. "Cambios de pared": vueltas completas, a una pared interior o al contorno exterior, tras las que cambió de pared. "Barridos corregidos": barridos en los que se aceptó la corrección, del total de barridos integrados.

Pruebas, en el orden en que se hicieron:
- **E1. Odometría pura con las mejoras 1–4.** El robot se engancha a los 5.6 s a la isla y le da vueltas hasta el final. El mapa está limpio a los 90 s, pero a los 600 s tiene **paredes dobles**: copias del contorno giradas unos grados (figura 2). → Hace falta la corrección de deriva (sec. 3.1).
- **E2. Con corrección.** Misma trayectoria; paredes simples y nítidas, y vueltas superpuestas (figura 2). → La corrección funciona. El robot sigue atrapado en la isla. → Mejora 5.
- **E3 y E4. Mejora 5.** El robot deja la isla y recorre otras paredes (figura 6): E3 pasa por las tres zonas y E4, por el pasillo y la habitación izquierda. En E3 volvía a engancharse a la misma pared tras cambiar (t = 349 s); con el giro hasta tener el frente libre, E4 cambia a otra (t = 362 s). E4 parecía un buen mapa, pero la evaluación contra la escena (sec. 7.1) mostró paredes dobles: un 11 % de celdas fantasma.
- **E5. Sin corrección, con la mejora 5.** Vuelven las paredes dobles. → La corrección es necesaria también con la mejora 5.
- **E6. Celdas de 0.10 m** (figura 8). Mapa más basto, con paredes de 10 cm escalonadas. → Se mantienen los 5 cm.
- **E7. $l_\mathrm{occ}$ / $l_\mathrm{free}$ = 1.2 / −0.6.** Mapa casi igual. → Los valores por defecto bastan: no hay ruido que filtrar.
- **E8. Corrección solo si mejora un 5 %.** Solo 12 barridos corregidos y paredes dobles. → Se corrige en cada barrido (sec. 3.1).
- **E9. Semilla 2.** Otro recorrido, que empieza en el contorno exterior y pasa por las tres zonas, y un mapa igual de completo. → La mejora 5 funciona también con otra semilla.
- **E10. Alcance de 3 m para marcar ocupado** (misma semilla que E4). Comparado sobre los mismos datos (sec. 7.2), las celdas fantasma bajan, pero los rayos lejanos borran paredes. → Margen de 0.3 m y no bajar la probabilidad de las celdas ocupadas (sec. 4.2).
- **E11 y E12. Semilla 2 y vuelta completa por giro acumulado** (360° y 396°). El robot deja el pasillo antes de los 90 s y no vuelve a él: E11 se detuvo a los 729 s sin que hubiera vuelto, y en E12 vuelve pasados los 840 s (sec. 5.5). → Cierre de la vuelta por posición.
- **E13. Cierre de la vuelta por posición.** Recorre toda la escena y cierra una vuelta exterior y otra a la isla. → Criterio de parada.
- **E14. Criterio de parada y margen de 0.3 m en los rayos lejanos.** Termina sola a los 633 s, tras cerrar las dos vueltas. Con sus datos se mide el borrado de paredes (sec. 7.2).
- **E15. Configuración final:** la de E14, con los rayos lejanos sin bajar la probabilidad de las celdas ocupadas y el margen de 0.1 m en los cercanos. Termina sola a los 632.8 s, tras cerrar las dos vueltas: **99.9 % de precisión, 0 celdas fantasma y 97.9 % de las paredes cubiertas** (sec. 7.1). **Es el mapa definitivo** (figuras 1 y 9).

**Vídeo** (<https://youtu.be/jkASDbWPeQ8>): una ejecución completa con la configuración final y la semilla 2, con CoppeliaSim y el mapa en construcción a la vez. En ella el robot va al triple de velocidad (velocidades ×3 y aceleraciones ×9, `--speed-scale 3`), para comprobar que el mapeado sigue siendo fiable con el robot más rápido. Hace prácticamente el mismo recorrido que el mapa final y termina a los 225 s simulados. Las ruedas patinan más y la odometría deriva más (el scan matching corrige 14.7 rad de rumbo en total, frente a 3.5 rad a la velocidad normal), pero el mapa sale igual de bueno: 99.7 % de precisión, 0.1 % de celdas fantasma y 98.0 % de las paredes cubiertas.

### 7.1 Evaluación contra la escena
El área conocida no sirve para juzgar el mapa (ver abajo), así que cada mapa se compara con la vista cenital de la escena (figura 1a). Esta imagen se tomó con un sensor de visión ortográfico colocado temporalmente a 10 m sobre la escena, con 1 píxel = 1 cm; en ella, las paredes y los objetos se distinguen del suelo por su color. La evaluación es posterior, sobre los mapas guardados: no se ejecuta durante la simulación y no usa la pose del robot. El mapa se registra sobre la vista cenital con una transformación rígida, maximizando el mismo *likelihood field* del scan matching. Se mide:
- **precisión:** % de celdas ocupadas a menos de 7.5 cm de un obstáculo real;
- **fantasma:** % de celdas ocupadas a más de 10 cm de cualquier obstáculo, es decir, paredes dobles o copias desplazadas;
- **cobertura de paredes:** % de la longitud de pared real con una celda ocupada a menos de 7.5 cm.

| Ejecución | Precisión (%) | Fantasma (%) | Cobertura de paredes (%) |
|---|---|---|---|
| E1 (sin corrección) | 59.6 | 35.1 | 92.0 |
| E2 (con corrección) | 93.0 | 4.6 | 95.8 |
| E4 (mejora 5) | 84.9 | 11.1 | 96.5 |
| E5 (mejora 5, sin corrección) | 60.4 | 30.8 | 75.0 |
| E9 (semilla 2) | 98.2 | 0.3 | 97.4 |
| **E15 (mapa final)** | **99.9** | **0.0** | **97.9** |

Las figuras de evaluación (1c, 4b, 5 y 7) pintan en verde las celdas ocupadas a menos de 7.5 cm de un obstáculo real, en amarillo las que están entre 7.5 y 10 cm y en rojo las fantasma; en gris, los obstáculos de la vista cenital, entre ellos el propio robot en su pose inicial. Salvo en la figura 4b, encima va la trayectoria: de azul (inicio) a rojo (final) o, en las figuras 5a y 5c, en azul y en magenta donde los barridos marcaron celdas fantasma.

**Diagnóstico de las paredes dobles.** La evolución de E4 entre capturas (figura 4a) muestra que el muro superior y un tramo del tabique horizontal se dibujan primero vistos de lejos y otra vez, desplazados 20–25 cm, al pasar cerca. El lidar no es la causa (sec. 2.1): sobre un muro recto, la desviación de los impactos es menor de 2 cm incluso a 3.5–5 m. La causa es un error de rumbo pequeño al ver la pared de lejos, más la deriva residual. El scan matching busca solo en ±10 cm / ±3° y no hay cierre de bucles, así que el mapa ya escrito no se corrige.

### 7.2 Comparar parámetros del mapa sobre el mismo recorrido
Las ejecuciones desde E10 guardan también los datos en bruto de los sensores: el ángulo de los encoders en cada paso y cada barrido integrado. Una herramienta de reproducción repite con ellos el mismo cálculo (odometría, scan matching, EKF y mapa) con otros parámetros; con los mismos, el mapa sale idéntico celda a celda. Así, los parámetros del mapa se comparan sobre el mismo recorrido: en una ejecución nueva, aun con la misma semilla, el recorrido cambiaría, porque el controlador usa la pose estimada (sec. 8).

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
- Sin límite, el 97 % de los impactos que caen en celdas fantasma son de 2–5 m, y el 98 %, de los primeros 60–180 s, cuando el mapa todavía tiene pocas paredes con las que alinear (datos de E10).
- Con el límite de 3 m pero sin margen, la cobertura de paredes cae porque los rayos lejanos borran paredes.
- Con el margen, las celdas fantasma también desaparecen. El scan matching alinea contra las paredes del propio mapa: si se borran paredes buenas, la pose se corrige peor y se crean copias desplazadas. Es el acoplamiento entre localización y mapa propio del SLAM.
- La cobertura de paredes de E10 queda en el 90 % porque en ese recorrido el robot nunca entra en la habitación derecha: sus paredes siempre quedan a más de 3 m.

**Borrado de paredes durante el recorrido** (datos de E14). La reproducción cuenta también las celdas ocupadas que dejan de estarlo tras cada barrido y las atribuye al primer tipo de rayo que las cruza. Todas eran pared real. Sin los ajustes, los rayos lejanos borraban 304 celdas, los cercanos 1346 (el 73 % en la celda de la superficie) y los haces sin impacto, 401. Al no dejar que los rayos lejanos bajen la probabilidad de las celdas ocupadas, los primeros pasan a 0. Con el margen de 0.1 m, los segundos bajan a 709 y ya ninguno está en la superficie; los de los haces sin impacto quedan en 511. En total, de 2051 a 1220 borrados (−40 %), con el mismo mapa final: 99.9 / 0.0 / 97.9.

**Sobre el área conocida** (superficie de las celdas observadas, libres u ocupadas): en las ejecuciones con corrección se estabiliza en 50–54 m² antes de los 100–250 s, porque desde el centro el lidar (5 m) ve casi toda la escena. Solo siguen creciendo las ejecuciones sin corrección (E1, E5) y E8, que apenas corrige (figura 10): esa área de más es mapa duplicado fuera de la escena. En esta escena, el área conocida mide la deriva más que la exploración, y la calidad se juzga comparando los mapas con la vista cenital. La figura 11 reúne los mapas de las quince ejecuciones.

Figuras (las monta el generador de la memoria; mapas: `maps/<ejecución>/map_traj.png`, recortados todos a la misma zona; imágenes de evaluación y de evolución, sin su rótulo; la correspondencia E1–E15 con las carpetas de `maps/` está en `docs/PLAN_A2.md`, sec. 0.0):
- **Figura 1:** vista cenital de la escena (`docs/evidencias/escena_cenital.png`) y mapa final (`maps/final/map.png`, copia de E15), con su evaluación (`docs/evidencias/completo/evaluacion_c2_final_seed2.png`). El mapa está en el marco de la pose inicial del robot, así que aparece girado respecto a la vista cenital.
- **Figura 2:** odometría pura frente a corrección de deriva: mapas de E1 y E2.
- **Figura 3:** corregir siempre, con umbral del 5 % y sin corrección: mapas de E4, E8 y E5.
- **Figura 4:** paredes dobles de E4: evolución entre capturas y evaluación contra la escena (`docs/evidencias/paredes_dobles/evolucion_final.png`, `docs/evidencias/evaluacion_linea_base/evaluacion_prueba4_alterna.png`).
- **Figura 5:** alcance de 3 m, sin y con margen, sobre los datos de E10 (`docs/evidencias/paso1_alcance_ocupado/evaluacion_b1_alcance_inf.png`, `evaluacion_b1_alcance3.png` y `evaluacion_b1_margen03.png`).
- **Figura 6:** mejoras 1–4 frente a la mejora 5 y otra semilla: mapas de E2, E3, E4 y E9.
- **Figura 7:** recorrido con la vuelta por giro acumulado (396°, E12) y por cierre de posición (E13) (`docs/evidencias/mejora5_cierre_vuelta/evaluacion_b3_vuelta396_seed2.png` y `evaluacion_b4_cierre_vuelta_seed2.png`; trayectoria de azul, al inicio, a rojo, al final).
- **Figura 8:** celdas de 0.05 y 0.10 m y l_occ/l_free agresivos: mapas de E4, E6 y E7.
- **Figura 9:** evolución del mapa final, 4 imágenes de `maps/final/snapshots/` (t = 30, 120, 480 y 630 s).
- **Figura 10:** área conocida frente al tiempo de E1–E15 (de `coverage` en cada `map.json`), por grupos.
- **Figura 11:** mosaico de los mapas de E1–E15.
- La vista cenital se regenera con `python scripts/a2_scene_topview.py`.

## 8. Comentario crítico, conclusiones y mejoras
- **Deriva de la odometría.** Es sobre todo angular: el seguimiento de paredes gira mucho (74 rad en 600 s) y un error pequeño por giro se acumula. Sin corrección, el mapa se estropea en poco tiempo. El scan matching contra el propio mapa + EKF la elimina en la práctica, con unos 27 ms por barrido. No hay cierre de bucles: el mapa es coherente, pero si el error se acumulara lentamente no habría forma de detectarlo. Tampoco hay forma de recuperarse si el robot se "pierde" (corrección mayor de ±10 cm / ±3° entre barridos); en las pruebas no ocurrió. El error residual de rumbo sí producía paredes dobles en las paredes vistas solo de lejos (sec. 7.1). Se ha evitado en el modelo del sensor (alcance de 3 m para marcar ocupado), no corrigiendo el mapa: lo que lo resolvería de raíz es el cierre de bucles.
- **El controlador usa la pose estimada** (mejora 5). Por eso un cambio en la estimación (con o sin corrección) cambia también el recorrido (E5 frente a E4).
- **Solo se mapea el plano del lidar** (≈ 0.31 m de altura): de las mesas solo quedan las patas, y un obstáculo más bajo no aparecería en el mapa, aunque lo detectarían los sónares, que están a 0.21 m.
- **Limitaciones del seguimiento de paredes:** no pasa por el centro de las habitaciones (aquí el lidar de 5 m lo compensa). El recorrido no garantiza visitar toda la escena, y el criterio de parada tampoco lo comprueba: con la semilla 1 (E4, E10), el robot nunca entra en la habitación derecha, y con el límite de 3 m sus paredes quedan en parte sin marcar (90 % de cobertura de paredes en E10, frente al 97.9 % del mapa final). La mejora 5 evita quedarse en una isla, pero la siguiente pared se elige al azar y puede repetirse. Si al cambiar de pared hay obstáculos en todas direcciones, tras girar 270° se engancha a la pared que tiene delante (E9, t = 356 s).
- **Coste computacional** en Python y en modo síncrono, con la vista en vivo: 649 s reales por 900 s simulados con corrección (E4) frente a 594 s sin ella (E5). La corrección añade un ≈ 10 %. Sin dibujar la vista 3D de CoppeliaSim (opción `--no-render`; el lidar sigue funcionando), la ejecución final tardó 429 s reales por 633 s simulados.
- **Borrado residual de paredes.** Con los ajustes del modelo del sensor, las celdas de pared que se borran durante el recorrido (y se recuperan al volver a verlas) bajan un 40 %. Quedan las que borran los rayos cercanos casi rasantes y los haces sin impacto que rozan las puntas de los tabiques. El mapa final no las pierde.

**Conclusiones** (propuesta de redacción; revisar):
- Se ha construido un mapa de ocupación probabilístico de la escena sin usar la pose del simulador, solo con los encoders y el lidar. El mapa final coincide con la escena real: el 99.9 % de sus celdas ocupadas está sobre un obstáculo real, no hay paredes dobles y cubre el 97.9 % de las paredes. Se guarda como array y como imagen de mapa de bits, listo para la A3.
- La odometría sola no basta: su deriva angular duplica las paredes en poco tiempo. Alinear cada barrido con el propio mapa y fusionarlo con un EKF (un SLAM incremental, sin cierre de bucles) la corrige en la práctica.
- Con la pose corregida, lo que más afecta a la calidad del mapa es el modelo del sensor. Limitar a 3 m los impactos que marcan ocupado y no dejar que los rayos borren las paredes ya marcadas eliminó las paredes dobles residuales.
- El controlador de la A1, con cinco mejoras sencillas y sin planificación, explora la escena y sabe cuándo terminar. El recorrido depende del azar: con la semilla 2 pasa por las tres zonas, pero con la semilla 1 una habitación queda sin visitar. La exploración dirigida por el mapa es el paso natural de la A3.
- La evaluación contra la escena detectó defectos que a simple vista no se veían, como el 11 % de celdas fantasma de E4, y la reproducción con los mismos datos permitió comparar configuraciones del mapa sin que cambiara el recorrido.

**Mejoras propuestas:**
- exploración dirigida por el mapa (fronteras con planificación de caminos), que corresponde a la A3;
- SLAM con cierre de bucles (GraphSLAM o Cartographer). Al volver a una zona ya vista, se alinearía el barrido con el mapa de entonces en una ventana amplia, y la restricción resultante se añadiría a un grafo con las poses de los barridos. Optimizar el grafo y reconstruir el mapa con las poses corregidas eliminaría el error acumulado, en vez de evitar que se escriba como hacen los ajustes del modelo del sensor. Con los datos en bruto que ya guarda cada ejecución, se podría hacer después de la simulación, sin repetirla;
- fusión de los sónares en el mapa (modelo de Moravec y Elfes);
- mapa de costes con la distancia a los obstáculos (algoritmo brushfire) para la A3.

## 9. Código externo y referencias
**Código externo:** todos los algoritmos del paquete `a2/` son propios: odometría, EKF, scan matching, mapa log-odds, trazado de rayos y controlador. Librerías usadas solo para operaciones auxiliares:
- **numpy:** almacenamiento del mapa y cálculo vectorizado.
- **OpenCV** (`opencv-python`): lectura, escritura y visualización de imágenes, y la transformada de distancia (`cv2.distanceTransform`) del scan matching.
- **matplotlib:** solo para la gráfica del área conocida (figura 10).
- **coppeliasim-zmqremoteapi-client** y el paquete `core` del repositorio de la práctica: comunicación con CoppeliaSim.

Se ha usado como referencia, sin copiarlo literalmente:
- PythonRobotics (A. Sakai, licencia MIT, https://github.com/AtsushiSakai/PythonRobotics): la función `bresenham` de `Mapping/lidar_to_grid_map`, algoritmo de referencia del trazado de rayos.

[Si finalmente se copia código, indicar origen y propósito.]

**Referencias:**
- Hess, W., Kohler, D., Rapp, H. y Andor, D. (2016). Real-time loop closure in 2D LIDAR SLAM. En *2016 IEEE International Conference on Robotics and Automation (ICRA)* (pp. 1271–1278). IEEE. <https://doi.org/10.1109/ICRA.2016.7487258>
- Olson, E. B. (2009). Real-time correlative scan matching. En *2009 IEEE International Conference on Robotics and Automation* (pp. 4387–4393). IEEE. <https://doi.org/10.1109/ROBOT.2009.5152375>
- Thrun, S., Burgard, W. y Fox, D. (2005). *Probabilistic robotics*. MIT Press.

## Apéndice: código fuente
[Incluir como texto, en este orden:
- `scripts/a2_mapping.py` (bucle principal);
- `a2/controller.py`;
- `a2/params.py`, `a2/odometry.py`, `a2/scan_matching.py`, `a2/lidar.py`, `a2/occupancy_grid.py`, `a2/map_io.py`.

Opcionales, porque son auxiliares: `a2/run_recorder.py`, `scripts/a2_calibrate_lidar.py`, `scripts/a2_replay.py`, `scripts/a2_evaluate.py`, `scripts/a2_report.py` y `scripts/a2_scene_topview.py`. No incluir `scripts/a2_fakesim.py`.]
