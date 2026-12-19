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
- CoppeliaSim 4.10 Edu, escena `scenes/pioneer-lidar-hokuyo.ttt` (10 × 5 m, figura 1), cliente Python mediante la ZMQ Remote API (paquete `core` del repositorio de la práctica, https://github.com/jdlope/robotica).
- Código propio en el paquete `a2/` y en el script `scripts/a2_mapping.py`.
- **Restricción de la práctica:** no se puede usar ninguna función del simulador que devuelva la posición u orientación del robot. Toda la información de pose procede de los encoders de las ruedas (`sim.getJointPosition` de los motores). El lidar entrega distancias en el marco del propio sensor.
- La simulación se ejecuta en **modo síncrono** (`sim.setStepping(True)` y `sim.step()`). En cada paso de 50 ms se leen los encoders, los sónares y el lidar correspondientes al mismo instante; después se actualizan el mapa y el control y se avanza un paso.

### 2.1 Elección del sensor
El repositorio incluye dos escenas con lidar. Se eligió el **Hokuyo** frente al SICK:

| | Hokuyo | SICK |
|---|---|---|
| Datos | 684 distancias, una por haz | Puntos x, y, z |
| Haces sin obstáculo | Se publican (valor 5 m) y aportan espacio libre | Se descartan |
| Alcance / FOV | 5 m / 240° | 4 m / 270° |

Con el SICK, las zonas sin obstáculos a menos de 4 m (por ejemplo, una habitación vista a través de una puerta) no se marcan como libres. El mayor campo de visión del SICK no compensa esa pérdida de espacio libre.

**Calibración del lidar** (`scripts/a2_calibrate_lidar.py`). El Hokuyo de la escena está formado por dos sensores de visión de 120° cada uno (FOV medido: 120.0°), y `lidarData` contiene 684 distancias, 342 de cada sensor. Para conocer el ángulo exacto de cada haz no basta comparar con los sónares: estos solo ven hasta 1 m y están a otra altura y en otra posición del robot, y en la prueba no hubo coincidencia concluyente. Por eso se leyeron los paquetes de los propios sensores de visión, que contienen (x, y, z, distancia) de cada haz en el marco del sensor, y se pasaron al marco del lidar con la montura fija de cada sensor (no es la pose del robot). Las distancias coinciden con `lidarData` y los ángulos muestran que:
- los datos van en sentido antihorario, de −120° a +120° (primero el sensor derecho);
- cada sensor tiene 342 haces **con los extremos incluidos**, separados 120°/341 = 0.3519°, de modo que el haz de 0° aparece dos veces.

El modelo inicial (684 haces equiespaciados en 240°) tenía hasta 0.175° de error, unos 1.5 cm a 5 m; con el modelo corregido el error es 0.000°.

## 3. Estimación de la pose: odometría
Se usa el modelo cinemático del robot diferencial (Siegwart et al., 2011, cap. 5), en forma incremental a partir del giro medido de cada rueda:

- Δs_l = r · Δφ_l y Δs_r = r · Δφ_r. Los ángulos de articulación son cíclicos, así que la diferencia se normaliza a [−π, π).
- Δs = (Δs_r + Δs_l) / 2 y Δθ = (Δs_r − Δs_l) / b.
- x ← x + Δs·cos(θ + Δθ/2); y ← y + Δs·sin(θ + Δθ/2); θ ← θ + Δθ.

Los parámetros se obtuvieron de la geometría de la escena: radio de rueda **r = 0.0975 m** y separación entre ruedas **b = 0.331 m**. El eje está 4.45 cm por delante del origen del robot, donde va montado el lidar, y la implementación tiene en cuenta ese desplazamiento.

El mapa se expresa en el marco de la pose inicial del robot, (0, 0, 0).

Integrar los encoders es preferible a integrar las velocidades ordenadas: mide el giro real de las ruedas tras la dinámica. Aun así, la odometría acumula error con los deslizamientos y los giros sobre sí mismo (Siegwart et al., 2011, cap. 5).

**Deriva observada.** En la primera prueba en CoppeliaSim (`prueba1`, odometría pura, 600 s) el mapa estaba limpio a los 90 s, pero al final mostraba **paredes dobles**: varias copias del contorno de la escena giradas unos grados entre sí (figura 2). La deriva es sobre todo angular, porque el robot gira mucho al seguir paredes (74 rad en 600 s) y un error pequeño en cada giro se acumula. Por eso hizo falta corregirla.

### 3.1 Corrección de la deriva: scan matching contra el mapa + EKF
Antes de integrar cada barrido en el mapa, se alinea con el mapa construido hasta ese momento. Es el *scan matching* de Cartographer (Hess et al., 2016), que busca la pose ξ que minimiza Σ_k (1 − S(T_ξ h_k))², donde h_k son los extremos de los haces con impacto:
- **Puntuación S** (*likelihood field*, Thrun et al., §6.4): S = exp(−D²/2σ²), con D la distancia del extremo del haz a la celda ocupada más cercana del mapa (transformada de distancia de OpenCV, interpolada bilinealmente) y σ = 5 cm.
- **Búsqueda correlativa en dos niveles** (Olson, 2009): todas las poses de una rejilla de ±10 cm (pasos de 2.5 cm) y ±3° (pasos de 0.5°) alrededor de la odometría (1053 poses), y después una rejilla fina de ± medio paso alrededor de la mejor (pasos de 0.5 cm y 0.1°). Se usan como mucho 240 impactos por barrido; cuesta unos 27 ms.
- El resultado se acepta en cada barrido, salvo que el mapa tenga aún pocas celdas ocupadas o que la puntuación media sea menor de 0.3 (encaje no fiable).

La pose alineada es la medida z de un **filtro de Kalman extendido** (EKF; Thrun et al., cap. 3) cuya predicción es la propia odometría:
- predicción: Σ ← F Σ Fᵀ + V Q Vᵀ, con F y V las jacobianas del modelo del robot diferencial respecto a la pose y al giro de las ruedas, y Q = diag(k|Δφ_r|, k|Δφ_l|), k = 0.002 rad²/rad;
- corrección con H = I: K = Σ(Σ + R)⁻¹, μ ← μ + K(z − μ), Σ ← (I − K)Σ, con R = diag(0.03², 0.03², 0.02²).

El barrido se integra con la pose corregida.

**Relación con SLAM.** Con esta corrección, el sistema estima a la vez la pose y el mapa, que es la definición de SLAM (Thrun et al., cap. 10): la pose se corrige con el mapa y el mapa se construye con la pose corregida. Actualiza la estimación barrido a barrido, como los métodos de filtrado (*online SLAM*), y equivale al SLAM local de Cartographer, que alinea cada barrido con el submapa antes de insertarlo (Hess et al., 2016). No es un SLAM completo:
- el filtro solo estima la pose; el mapa no forma parte de su estado (a diferencia del EKF-SLAM), y al alinear se trata como conocido, sin incertidumbre;
- no hay cierre de bucles ni optimización del grafo de poses, como en GraphSLAM (Thrun et al., cap. 11) o en el SLAM global de Cartographer, así que un error que se acumulara lentamente no se corregiría al volver a una zona ya vista.

Se probó también a aceptar la corrección solo si mejoraba la puntuación de la odometría en más de un 5 % (`a5_gain5`). Solo se corrigieron 12 de 2292 barridos, y el mapa salió con paredes dobles, casi como sin corrección (figura 3, `docs/evidencias/fase3_umbral_5/mapas.png`). El error de cada barrido es demasiado pequeño para superar el umbral: se acumula sin corregir, el mapa se integra deformado y el alineamiento acaba encajando con un mapa ya deformado. Por eso se corrige en cada barrido, como hace Cartographer.

**Resultado en CoppeliaSim** (`prueba2_corr`, misma semilla y trayectoria que `prueba1`): paredes simples y nítidas, y las vueltas sucesivas a la misma pared se superponen (figura 2). Se corrigieron 1533 de 1536 barridos, con correcciones de como mucho 4.6 cm y 0.7° por barrido. Sumadas dan 15.9 m y 195°, una idea de lo que habría derivado la odometría pura. Sin cierre de bucles, el mapa es coherente localmente, pero su marco podría derivar lentamente respecto al mundo.

## 4. Mapa de ocupación
### 4.1 Representación
Rejilla de 30 × 30 m con celdas de **0.05 m** (600 × 600), centrada en la pose inicial. Cada celda guarda la log-odds de ocupación, l = log(p / (1 − p)), con prior p = 0.5 (l₀ = 0, desconocido), como en el algoritmo de mapas de ocupación de Thrun et al. (cap. 9).

La resolución de 5 cm es la que usa Cartographer (Hess et al., 2016). Con ella el robot, de unos 0.5 m, ocupa unas diez celdas: es un compromiso entre precisión y coste.

### 4.2 Actualización
Para cada barrido del lidar, y siguiendo la regla de impactos y fallos (*hits* y *misses*) de Cartographer (Hess et al., 2016):
- la celda donde termina un haz con impacto se actualiza como **ocupada**, l ← l + l_occ;
- todas las celdas atravesadas por el haz entre el sensor y el extremo, excluidas las de impacto, se actualizan como **libres**, l ← l + l_free;
- los haces sin impacto (alcance máximo) solo aportan espacio libre.

Es la actualización bayesiana recursiva expresada en log-odds, en la que el producto de probabilidades se convierte en una suma (Thrun et al., cap. 9). Valores: l_occ = 0.85 (p ≈ 0.70) y l_free = −0.4 (p ≈ 0.40). Se recorta a [−5, 5] para que las celdas no se saturen y puedan corregirse, como los límites p_min/p_max de Cartographer.

Las celdas atravesadas se calculan con un **DDA entero** que recorre una celda por paso a lo largo del eje mayor y redondea el otro eje. Así visita las mismas celdas que el algoritmo de Bresenham, salvo en los empates. Está vectorizado con numpy para procesar los 684 haces a la vez. El barrido solo se integra cuando el robot se ha movido más de 5 cm o ha girado más de 3°.

La probabilidad se recupera como p = 1 − 1/(1 + eˡ). Una celda se considera libre si p < 0.35 y ocupada si p > 0.65.

**Ajustes del modelo del sensor.** Se añadieron al evaluar los mapas contra la escena real (sec. 7.1), y cada uno corrige un defecto medido:
- **Solo los impactos a menos de 3 m marcan ocupado** (`OCC_MAX_RANGE`), como hace Cartographer con su alcance máximo (`max_range`): los puntos más lejanos solo se insertan como espacio libre. Un error de rumbo desplaza el impacto en proporción a la distancia: 2° a 5 m son 17 cm. Las paredes vistas de lejos con un rumbo algo equivocado quedaban escritas para siempre y, al pasar cerca, se dibujaban otra vez en su sitio (paredes dobles, figura 4). El lidar no era la causa: sobre un muro recto, sus impactos se desvían menos de 2 cm incluso a 5 m.
- **Los rayos de esos impactos lejanos solo liberan** hasta 0.3 m antes del impacto, y nunca rebajan una celda que ya está ocupada. Sin esto, borraban las paredes que se habían marcado de cerca (figura 5): faltaba el +l_occ del impacto que compensaba la resta del rayo. Los rayos casi rasantes atraviesan la pared mucho antes del impacto, así que el margen solo no bastaba. Una medida lejana, menos fiable, no debe borrar lo que escribió una cercana.
- **El rayo de un impacto cercano libera hasta 0.1 m antes del impacto.** Es el grosor de obstáculo α/2 del modelo inverso del sensor (Thrun et al., tabla 9.2), que antes era de una celda. Con un error de pose de una celda, el rayo cruzaba a veces la celda de la superficie y la borraba.

El scan matching sí usa todos los impactos, también los lejanos, porque son los que mejor fijan el giro.

### 4.3 Formato de salida
El enunciado recomienda, por compatibilidad con la A3, guardar el mapa en un array o en una imagen de mapa de bits. Para cada ejecución se guardan los dos:
- `map.npz` (array): log-odds, celdas observadas, resolución, origen, trayectoria y umbrales libre/ocupado. Se vuelve a cargar con `a2.load_map()`, que es lo que usará la A3;
- `map.png` (mapa de bits): probabilidad en escala de grises, con blanco libre, negro ocupado y gris desconocido (`map_traj.png`: igual, con la trayectoria estimada).

## 5. Controlador
El punto de partida es el **controlador de la A1, sin cambios**. Sigue la pared izquierda con los sónares 0 y 1 a unos 0.25 m mediante una corrección proporcional, y gira a la derecha casi parado si el frente (sónares 2–5) está a menos de 0.25 m.

Al reutilizarlo se vio que su rama "sin pared" (`min(front_left, left) > 1.0`) nunca se ejecuta: `get_sonar()` devuelve como máximo 1.0 m cuando no detecta nada. Sin pared actúa la corrección proporcional con error 0.75 (w_r = 1.75, w_l = 0.25 rad/s), que gira a la izquierda buscando la pared en un círculo cerrado de unos 0.22 m de radio. Si el robot arranca sin una pared a menos de 1 m a su izquierda, gira en círculos sin avanzar. Se ha mantenido el código tal como se entregó y se ha documentado.

El mapa se actualiza en cada paso con independencia del controlador.

### 5.1 Mejora 1: avanzar hasta encontrar una pared
La primera mejora es la que ya proponía la memoria de la A1: una **máquina de estados finitos** con un estado AVANZAR, que lleva al robot hasta una pared, y otro SEGUIR_PARED, que aplica la A1. Así el robot ya no gira en círculos cuando no tiene una pared cerca.

Pasa a SEGUIR_PARED si hay un obstáculo delante (sónares 2–5) a menos de 0.5 m, o a un lado (sónares 0–1 o 6–7) a menos de 0.25 m.

Al dejar de ver la pared no se vuelve a AVANZAR. Al llegar de frente a una pared, la A1 gira y la deja en el lado contrario al que sigue, fuera de los sónares que mira; volver a AVANZAR en ese momento haría que el robot se marchara antes de llegar a seguirla.

### 5.2 Mejora 2: vagar en AVANZAR
En AVANZAR el robot no va recto: avanza a 0.15 m/s y cada 2–5 s (al azar) elige una velocidad de giro al azar entre −0.3 y +0.3 rad/s. Es el comportamiento *wander* de la arquitectura de subsunción (Brooks, 1986), un caso del esquema de ruido (*noise*) de los esquemas motores de Arkin (1989). Así la pared a la que llega, y por tanto el recorrido, cambia de una ejecución a otra.

### 5.3 Mejora 3: seguir la pared por el lado más cercano
La A1 solo sigue la pared izquierda: con una pared a la derecha tendría que dar la vuelta para ponerla a su izquierda. Al encontrar la pared, el controlador elige el lado en que el obstáculo está más cerca: sónares 0–3 (izquierda) frente a 4–7 (derecha). En caso de empate elige la izquierda, como la A1.

Para seguir la pared derecha se reutiliza la A1 sin cambios: se reflejan los sónares (el sónar i pasa a ser el 7 − i, izquierda ↔ derecha), se aplica la A1 y se intercambian las velocidades de las ruedas.

### 5.4 Mejora 4: suavizar los giros y la velocidad
Era otra mejora pendiente de la A1. Su controlador salta de golpe de avanzar (1.0, 1.0 rad/s en las ruedas) a girar casi parado (−0.8, +0.3) cuando tiene una pared delante. En el robot real esos saltos hacen patinar las ruedas, y el deslizamiento es justo lo que la odometría no puede medir: la pose deriva y el mapa se deforma (Siegwart et al., 2011, cap. 5).

La orden de cualquier estado se convierte a velocidad lineal v y angular ω, y se limita cuánto pueden cambiar por segundo: 0.3 m/s² y 1.5 rad/s². Se limitan v y ω, y no cada rueda por separado, para que un giro se suavice sin cambiar de sentido. El cambio de seguir la pared a girar ante un obstáculo pasa a durar unos 0.4 s; en ese tiempo el robot avanza unos 2 cm más, con margen frente a los 0.25 m a los que gira la A1.

### 5.5 Máquina de estados completa

| Estado | Comportamiento | Transiciones |
|---|---|---|
| AVANZAR (inicial) | Avanza a 0.15 m/s con giros al azar de ±0.3 rad/s cada 2–5 s | → SEGUIR_PARED si hay un obstáculo delante a menos de 0.5 m o a un lado a menos de 0.25 m (los lados no cuentan durante 4 s tras cambiar de pared); el lado se fija entonces |
| SEGUIR_PARED | Controlador de la A1 por el lado más cercano: el original por la izquierda o reflejado por la derecha | → CAMBIAR_DE_PARED al cerrar una vuelta: se ha alejado más de 1 m del punto donde empezó a seguir la pared, ha vuelto a menos de 0.5 m y lleva un giro acumulado de al menos 270° (o, como último recurso, 720°) |
| CAMBIAR_DE_PARED | Gira en el sitio a 0.6 rad/s hacia el lado contrario de la pared | → AVANZAR tras girar 90° con el frente libre (o 270°) |

Las órdenes de todos los estados pasan por el suavizado de la mejora 4. **Fin de la exploración:** la ejecución termina cuando el robot ha cerrado una vuelta a una pared interior y otra al contorno exterior, en cualquier orden; para entonces ha recorrido paredes de los dos tipos. Las vueltas del último recurso (720°) no cuentan, porque suelen ser giros en círculo sin pared. `--max-time` queda como tope, y el mapa se guarda al terminar.

### 5.6 Mejora 5: cambiar de pared en cada vuelta completa
Con las mejoras 1–4, el robot sigue hasta el final la primera pared que encuentra. En CoppeliaSim (`prueba1`, `prueba2_corr`) esa pared era el tramo central del tabique horizontal, que no toca ninguna otra pared (una isla), y el robot le dio vueltas durante los 600 s.

La solución usa una propiedad topológica del seguimiento de paredes. Siguiendo una pared por la derecha, al rodear un obstáculo aislado el robot gira siempre hacia la pared, −360° por vuelta. Al recorrer el contorno de la habitación gira hacia el otro lado, +360° por vuelta. Por la izquierda es al revés. Por tanto, el **giro acumulado** desde que empezó a seguir la pared, medido con el rumbo de la odometría, indica cuándo ha dado una vuelta completa y si ha sido a una pared interior o al contorno exterior. No necesita el mapa ni ninguna planificación.

Al completar una vuelta el controlador pasa a un estado CAMBIAR_DE_PARED: gira en el sitio hacia el lado contrario de la pared al menos 90°, y sigue girando mientras tenga un obstáculo delante, hasta 270°. Después vuelve a AVANZAR, sin reaccionar a obstáculos laterales durante 4 s para no engancharse otra vez a la misma pared. Así el robot alterna paredes interiores y el contorno exterior, en bucle.

En CoppeliaSim (`prueba4_alterna`, 900 s), con la primera versión, que cambiaba al acumular ±360°, el robot deja la isla a los 119 s, recorre el contorno exterior pasando por todas las habitaciones y cambia de pared 4 veces (figura 6).

**Cuándo se ha completado la vuelta.** El giro acumulado a lo largo del contorno no es monótono: rodear la punta de un tabique suma ±180° de golpe y cada esquina ∓90°. Por eso los ±360° pueden alcanzarse antes de cerrar la vuelta. Con otra semilla (`b2_alcance3_seed2`), el robot cambiaba de pared dos veces justo antes de doblar la punta del tabique que lleva al pasillo, y nunca volvía a recorrerlo. Un margen del 10 % (396°, `b3_vuelta396_seed2`) no cambió nada: el umbral se cruzaba en el mismo punto, 4 s después. La solución es comprobar que la vuelta se ha cerrado **por posición**, como en el algoritmo Bug1, que rodea el obstáculo hasta volver al punto donde lo encontró (Lumelsky y Stepanov, 1987). Al empezar a seguir la pared se guarda el punto de inicio (odometría corregida). La vuelta está completa cuando el robot se ha alejado más de 1 m de él y ha vuelto a menos de 0.5 m, con un giro acumulado de al menos 270°. Este mínimo descarta pasar junto al inicio por el otro lado de un tabique fino, con ≈ 180°. El signo del giro sigue diciendo si era una isla o el contorno. Si la vuelta no se cierra nunca, por ejemplo cuando la A1 pierde la pared y describe círculos, se cambia como último recurso al acumular 720°. Con este criterio (`b4_cierre_vuelta_seed2`), el primer cambio pasa de 359 s a 485 s, después de recorrer todo el contorno, pasillo incluido (figura 7: `docs/evidencias/mejora5_cierre_vuelta/`).

## 6. Decisiones de diseño
Cada decisión se tomó con una prueba en CoppeliaSim (sec. 7) y se apoya en la bibliografía (sec. 9):

| Decisión | Justificación | Fuente |
|---|---|---|
| Odometría por encoders | Lo impone la restricción de la práctica (sec. 2). El modelo cinemático del robot diferencial con el giro medido de cada rueda es mejor que integrar las velocidades ordenadas, que ignoran la dinámica y los choques | Siegwart et al., cap. 5 |
| Mapa probabilístico log-odds | Lo pide el enunciado (probabilidad por celda, prior 0.5); en log-odds, la regla de Bayes es una suma | Enunciado; Thrun et al., cap. 9 |
| Ocupada en el impacto, libres en el rayo; recorte a [−5, 5] | Regla de impactos y fallos de Cartographer; el recorte evita saturar las celdas y permite corregirlas | Hess et al. (Cartographer) |
| Celdas de 5 cm | Resolución de Cartographer; con 10 cm las paredes salen escalonadas (`a5_res010`) | Hess et al. (Cartographer); figura 8 |
| Solo el Hokuyo | Publica los haces sin impacto (espacio libre); el SICK los descarta | Sec. 2.1 |
| Corrección de deriva: scan matching contra el mapa + EKF | Sin ella, paredes dobles (`prueba1`, `a5_nocorr`); con ella, paredes simples (`prueba2_corr`) | EKF (Thrun et al., cap. 3); likelihood field (Thrun et al., §6.4); Olson (2009); Hess et al.; figura 2 |
| Corregir en cada barrido | Con un umbral de mejora del 5 % solo se corrigieron 12 de 2292 barridos y volvieron las paredes dobles (`a5_gain5`) | Hess et al. (Cartographer alinea cada barrido); figura 3 |
| Solo los impactos a menos de 3 m marcan ocupado | Un error de rumbo desplaza el impacto en proporción a la distancia; las paredes vistas solo de lejos se duplicaban (11 % de celdas fantasma en `prueba4_alterna`, 0.1 % con el límite) | Alcance máximo de Cartographer (`max_range`); figuras 4 y 5 |
| Rayos de impactos lejanos: margen de 0.3 m y sin rebajar celdas ocupadas | Sin ello, borraban las paredes marcadas de cerca (cobertura del 76 % frente al 90 %) | Sec. 4.2 y 7.2; figura 5 |
| Rayo de un impacto cercano: margen de 0.1 m | Grosor de obstáculo α/2 del modelo inverso del sensor; el 73 % de los borrados de pared eran la celda de la superficie | Thrun, tabla 9.2; sec. 7.2 |
| Controlador de la A1 como base, sin planificación de caminos | Lo pide el enunciado; la planificación es la tarea de la A3 | Enunciado; memoria de la A1 |
| Mejoras 1–4 del controlador | Avanzar hasta una pared, vagar, seguir la pared más cercana y suavizar (sec. 5.1–5.4) | Brooks (1986) y Arkin (1989), para vagar; Siegwart et al., cap. 5, para el deslizamiento |
| Mejora 5: cambiar de pared en cada vuelta completa | El robot daba vueltas a una isla (`prueba1`); el signo del giro acumulado distingue una isla del contorno | Seguimiento de paredes de los algoritmos Bug (Lumelsky y Stepanov, 1987); figura 6 |
| Vuelta completa por cierre de posición | El giro acumulado no es monótono y llegaba a ±360° antes de cerrar la vuelta; el robot no volvía al pasillo (`b2`, `b3`) | Bug1 (Lumelsky y Stepanov, 1987); sec. 5.6; figura 7 |
| Fin al cerrar una vuelta interior y otra exterior | Criterio de parada sin planificación: para entonces ha recorrido paredes de los dos tipos | Sec. 5.5 |
| Salida como array (`map.npz`) e imagen (`map.png`) | Lo recomienda el enunciado por compatibilidad con la A3. El array conserva la probabilidad, la resolución y el origen; la imagen permite ver el mapa | Enunciado |

**Alternativas descartadas** (comparativa completa en `docs/PLAN_A2.md`, sec. 10):
- **EKF-SLAM:** necesita landmarks puntuales, y la escena no los tiene.
- **Filtro de partículas o FastSLAM sobre rejilla** (Thrun et al., cap. 13): más robusto, pero con un coste muy superior; la corrección incremental bastó.
- **GraphSLAM o Cartographer completo, con cierre de bucles** (Thrun et al., cap. 11; Hess et al., 2016): es lo que mejor corrige el error acumulado, pero su coste no cabía en el plazo. Queda como mejora (sec. 8).
- **ICP de PythonRobotics:** exige el mismo número de puntos en los dos barridos, no rechaza los atípicos y no admite una estimación inicial.
- **Exploración por fronteras con A\*:** es planificación de caminos, propia de la A3.
- **Lidar SICK:** pierde el espacio libre (sec. 2.1).

### 6.1 Parámetros
Todos están en `a2/params.py`. Los que tienen argumento también se pueden cambiar al ejecutar `scripts/a2_mapping.py`.

| Parámetro | Valor | Constante (argumento) |
|---|---|---|
| Celda del mapa | 0.05 m | `MAP_RESOLUTION` (`--res`) |
| l_occ / l_free / recorte | 0.85 / −0.4 / ±5 | `L_OCC` (`--l-occ`), `L_FREE` (`--l-free`), `L_MIN`/`L_MAX` |
| Umbrales libre / ocupado | p < 0.35 / p > 0.65 | `FREE_PROB` / `OCC_PROB` |
| Integración de un barrido | tras 5 cm o 3° | `SCAN_MIN_MOVE` / `SCAN_MIN_TURN` |
| Alcance de los impactos que marcan ocupado | 3 m | `OCC_MAX_RANGE` (`--occ-max-range`) |
| Rayo libre: margen antes de un impacto cercano / lejano | 0.1 m / 0.3 m | `HIT_FREE_MARGIN` (`--hit-margin`) / `FAR_HIT_FREE_MARGIN` (`--far-margin`) |
| Los rayos lejanos no rebajan celdas ocupadas | sí | `FAR_HIT_KEEP_OCCUPIED` (`--far-keep-occupied`) |
| Distancia a la pared (A1) | 0.25 m | `a1_wall_follow()` en `a2/controller.py` |
| Velocidad en AVANZAR | 0.15 m/s | `FORWARD_SPEED` |
| Vagar: giro máximo / cada cuánto | ±0.3 rad/s / 2–5 s | `WANDER_TURN_MAX` / `WANDER_PERIOD` |
| Pared encontrada (delante / lateral) | < 0.5 m / < 0.25 m | `WALL_FOUND_FRONT` / `WALL_FOUND_SIDE` |
| Aceleración máxima lineal / angular | 0.3 m/s² / 1.5 rad/s² | `MAX_LINEAR_ACCEL` / `MAX_ANGULAR_ACCEL` |
| Vuelta completa: alejarse / volver / giro mínimo / último recurso | 1 m / 0.5 m / 270° / 720° | `WALL_LOOP_LEAVE` / `WALL_LOOP_CLOSE` / `WALL_LOOP_MIN_TURN` / `WALL_LOOP_MAX_TURN` (`--loop-closure`) |
| Fin al cerrar una vuelta interior y otra exterior | activado | `--stop-after-loops` |
| Cambio de pared: giro de salida / giro máximo | 90° / 270° | `WALL_EXIT_TURN` / `WALL_EXIT_MAX_TURN` |
| Cambio de pared: velocidad de giro / tiempo sin mirar los lados | 0.6 rad/s / 4 s | `WALL_EXIT_SPEED` / `WALL_EXIT_CLEAR` |
| Scan matching: rejilla gruesa | ±10 cm en pasos de 2.5 cm, ±3° en pasos de 0.5° | `MATCH_XY_SPAN`/`_STEP`, `MATCH_TH_SPAN`/`_STEP` |
| Scan matching: rejilla fina | pasos de 0.5 cm y 0.1° | `MATCH_FINE_XY_STEP` / `MATCH_FINE_TH_STEP` |
| Scan matching: σ / puntuación mínima / impactos usados | 5 cm / 0.3 / ≤ 240 | `MATCH_SIGMA` / `MATCH_MIN_SCORE` / `MATCH_MAX_POINTS` |
| EKF: ruido de encoders k / R | 0.002 rad²/rad / (3 cm, 3 cm, 0.02 rad) | `EKF_WHEEL_NOISE` / `EKF_MEASUREMENT_STD` |
| Corrección de deriva | activada | `--correct` / `--no-correct` |
| Semilla del azar (vagar) | — | `--seed` |
| Duración de cada ejecución | 600–900 s | `--max-time` |

## 7. Pruebas y resultados
Todas las pruebas se hicieron en CoppeliaSim 4.10 con la escena `pioneer-lidar-hokuyo.ttt` (10 × 5 m, tres zonas separadas por tabiques), en modo síncrono, con el robot en su pose inicial de la escena. Se usó la semilla 1 salvo que se indique otra cosa. Cada ejecución guarda en `maps/<nombre>/` el mapa, la trayectoria, `map.json` con los parámetros y métricas, y capturas cada 30 s.

**Tabla de resultados** (`maps/report/tabla_resultados.md`):

| Ejecución | Mejoras | Corrección | Semilla | Celda (m) | l_occ / l_free | Alcance ocupado | Vuelta completa | Fin | t sim (s) | Área (m²) | t al 90 % (s) | Recorrido (m) | Cambios de pared (int./ext.) | Barridos corregidos |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| prueba1 | 1–4 | no | 1 | 0.05 | 0.85 / −0.4 | ∞ | — | tiempo | 600 | 57.05 | 165 | 53.9 | — | — |
| prueba2_corr | 1–4 | sí | 1 | 0.05 | 0.85 / −0.4 | ∞ | — | tiempo | 600 | 52.01 | 80 | 53.9 | — | 1533/1536 |
| prueba3_alterna | 1–5 (*) | sí | 1 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 52.30 | 85 | 74.6 | 1/1 | 2207/2210 |
| prueba4_alterna | 1–5 | sí | 1 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 52.64 | 85 | 73.8 | 1/3 | 2286/2289 |
| a5_nocorr | 1–5 | no | 1 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 55.98 | 155 | 74.3 | 1/2 | — |
| a5_res010 | 1–5 | sí | 1 | 0.10 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 54.03 | 90 | 73.7 | 1/3 | 2257/2287 |
| a5_locc12 | 1–5 | sí | 1 | 0.05 | 1.2 / −0.6 | ∞ | 360° | tiempo | 900 | 53.21 | 90 | 73.9 | 1/3 | 2286/2289 |
| a5_gain5 | 1–5 | sí, con umbral del 5 % | 1 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 54.62 | 95 | 74.3 | 1/2 | 12/2292 |
| a5_seed2 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | ∞ | 360° | tiempo | 900 | 51.28 | 235 | 73.0 | 0/2 | 2198/2200 |
| b1_alcance3 | 1–5 | sí | 1 | 0.05 | 0.85 / −0.4 | 3 m (†) | 360° | tiempo | 900 | 51.90 | 85 | 74.3 | 1/2 | 2277/2281 |
| b2_alcance3_seed2 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (†) | 360° | interrumpida | 729 | 50.59 | 230 | 59.0 | 0/2 | 1810/1814 |
| b3_vuelta396_seed2 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (†) | 396° | tiempo | 900 | 51.06 | 235 | 72.6 | 0/2 | 2210/2214 |
| b4_cierre_vuelta_seed2 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (†) | cierre | tiempo | 900 | 51.20 | 235 | 74.7 | 1/1 | 2208/2212 |
| c1_completo_seed2 | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (‡) | cierre | 2 vueltas | 633 | 50.60 | 235 | 53.0 | 1/1 | 1547/1551 |
| **c2_final_seed2 (final)** | 1–5 | sí | 2 | 0.05 | 0.85 / −0.4 | 3 m (§) | cierre | 2 vueltas | 633 | 50.40 | 235 | 52.9 | 1/1 | 1549/1552 |

(*) Versión de la mejora 5 sin el giro hasta tener el frente libre.
(†) Sin margen en los rayos de los impactos lejanos (primera versión: borraban paredes). (‡) Con el margen de 0.3 m. (§) Configuración final: margen de 0.3 m, los rayos lejanos no rebajan celdas ocupadas y margen de 0.1 m antes de los impactos cercanos. "Vuelta completa": giro acumulado (360° o 396°) o cierre por posición (sec. 5.6). "2 vueltas": la ejecución terminó al cerrar una vuelta interior y otra exterior.

Pruebas, en el orden en que se hicieron:
1. **Odometría pura con las mejoras 1–4 (`prueba1`).** El robot se engancha a los 5.6 s al tramo central del tabique (una isla) y le da vueltas hasta el final. El mapa está limpio a los 90 s, pero a los 600 s tiene **paredes dobles**: copias del contorno giradas unos grados (figura 2). → Hace falta la corrección de deriva (sec. 3.1).
2. **Con corrección (`prueba2_corr`).** Misma trayectoria; paredes simples y nítidas, y vueltas superpuestas (figura 2). → La corrección funciona. El robot sigue atrapado en la isla. → Mejora 5.
3. **Mejora 5 (`prueba3_alterna`, `prueba4_alterna`).** El robot deja la isla y recorre el contorno exterior y todas las zonas (figura 6). En la primera versión volvía a engancharse a la misma pared tras cambiar (t = 349 s); con el giro hasta tener el frente libre, cambia a otra (t = 362 s). `prueba4_alterna` fue el primer mapa definitivo, pero la evaluación contra la escena (sec. 7.1) mostró paredes dobles: un 11 % de celdas fantasma.
4. **Sin corrección con el controlador final (`a5_nocorr`).** Vuelven las paredes dobles. → La corrección es necesaria también con la mejora 5.
5. **Celdas de 0.10 m (`a5_res010`, figura 8).** Mapa más basto, con paredes de 10 cm escalonadas. → Se mantienen los 5 cm.
6. **l_occ / l_free = 1.2 / −0.6 (`a5_locc12`).** Mapa casi igual. → Los valores por defecto bastan: no hay ruido que filtrar.
7. **Corrección solo si mejora un 5 % (`a5_gain5`).** Solo 12 barridos corregidos y paredes dobles. → Se corrige en cada barrido (sec. 3.1).
8. **Otra semilla (`a5_seed2`).** Otro recorrido (empieza en el contorno exterior) y un mapa igual de completo. → El resultado no depende de una semilla concreta.

9. **Alcance de 3 m para marcar ocupado (`b1_alcance3`, misma semilla que `prueba4_alterna`).** Comparado sobre los mismos datos (sec. 7.2), las celdas fantasma bajan, pero los rayos lejanos borran paredes. → Margen de 0.3 m y no rebajar celdas ocupadas (sec. 4.2).
10. **Semilla 2 y vuelta completa por giro acumulado (`b2_alcance3_seed2`, 360°; `b3_vuelta396_seed2`, 396°).** El robot no vuelve al pasillo (sec. 5.6). → Cierre de la vuelta por posición.
11. **Cierre de vuelta por posición (`b4_cierre_vuelta_seed2`).** Recorre toda la escena y cierra una vuelta exterior y otra a la isla central. → Criterio de parada.
12. **Configuración final (`c2_final_seed2`).** Todo lo anterior, con el margen de 0.1 m. Termina sola a los 632.8 s, tras cerrar las dos vueltas: **99.9 % de precisión, 0 celdas fantasma y 97.9 % de las paredes cubiertas.** **Es el mapa definitivo** (`maps/final/`, figuras 1 y 9).

**Vídeo** (<https://youtu.be/jkASDbWPeQ8>): una ejecución completa con la configuración final y la semilla 2, con CoppeliaSim y el mapa en construcción a la vez. En ella el robot va al triple de velocidad (velocidades ×3 y aceleraciones ×9, `--speed-scale 3`), para comprobar que el mapeado sigue siendo fiable con el robot más rápido. Hace prácticamente el mismo recorrido que el mapa final y termina a los 225 s simulados. Las ruedas patinan más y la odometría deriva más (el scan matching corrige 14.7 rad de rumbo en total, frente a 3.5 rad a la velocidad normal), pero el mapa sale igual de bueno: 99.7 % de precisión, 0.1 % de celdas fantasma y 98.0 % de las paredes cubiertas (`docs/evidencias/video_x3/`).

### 7.1 Evaluación contra la escena
El área conocida no sirve para juzgar el mapa (ver abajo), así que cada mapa se compara con la vista cenital de la escena (`scripts/a2_evaluate.py`). Es una evaluación posterior, sobre los ficheros guardados: no se ejecuta durante la simulación y no usa la pose del robot. El mapa se registra sobre la vista cenital con una transformación rígida, maximizando el mismo *likelihood field* del scan matching. Se mide:
- **precisión:** % de celdas ocupadas a menos de 7.5 cm de un obstáculo real;
- **fantasma:** % de celdas ocupadas a más de 10 cm de cualquier obstáculo, es decir, paredes dobles o copias desplazadas;
- **cobertura de paredes:** % de la longitud de pared real con una celda ocupada a menos de 7.5 cm.

| Ejecución | Precisión (%) | Fantasma (%) | Cobertura de paredes (%) |
|---|---|---|---|
| prueba1 (sin corrección) | 59.6 | 35.1 | 92.0 |
| prueba2_corr | 93.0 | 4.6 | 95.8 |
| prueba4_alterna (primer mapa definitivo) | 84.9 | 11.1 | 96.5 |
| a5_nocorr | 60.4 | 30.8 | 75.0 |
| a5_seed2 | 98.2 | 0.3 | 97.4 |
| **c2_final_seed2 (`maps/final`)** | **99.9** | **0.0** | **97.9** |

Tabla completa: `docs/evidencias/evaluacion_linea_base/evaluacion.md`. La figura de cada mapa (`evaluacion_<nombre>.png`) pinta en verde las celdas sobre una pared real y en rojo las fantasma, con la trayectoria encima.

**Diagnóstico de las paredes dobles** (`docs/evidencias/paredes_dobles/`). La evolución de `prueba4_alterna` (`evolucion_final.png`) muestra que el muro norte y un tramo del tabique se dibujan primero vistos de lejos y otra vez, desplazados 20–25 cm, al pasar cerca. El lidar no es la causa (`calibracion_lidar.txt`): sobre un muro recto, la desviación de los impactos es menor de 2 cm incluso a 3.5–5 m. La causa es un error de rumbo pequeño al ver la pared de lejos, más la deriva residual. El scan matching busca solo en ±10 cm / ±3° y no hay cierre de bucles, así que el mapa ya escrito no se corrige.

### 7.2 Comparar parámetros del mapa sobre el mismo recorrido
Cada ejecución guarda los datos en bruto de los sensores (`raw_log.npz`: ángulo de los encoders en cada paso y cada barrido integrado). `scripts/a2_replay.py` repite con ellos el mismo cálculo (odometría, scan matching, EKF y mapa) con otros parámetros. Con los mismos parámetros, el mapa sale idéntico celda a celda. Así, los parámetros del mapa se comparan sin que cambie el recorrido, que depende mucho del azar.

| Datos | Configuración del mapa | Precisión / fantasma / cobertura (%) | Celdas ocupadas borradas |
|---|---|---|---|
| `b1_alcance3` (semilla 1) | sin límite de alcance | 85.4 / 9.2 / 96.6 | — |
| | 3 m | 87.1 / 7.8 / 76.3 | — |
| | 3 m + margen de 0.3 m en los lejanos | 99.5 / 0.1 / 90.4 | 2833 |
| | + no rebajar ocupadas + margen de 0.1 m en los cercanos | 99.7 / 0.2 / 90.5 | 1711 |
| `b4_cierre_vuelta_seed2` (semilla 2) | sin límite de alcance | 97.3 / 0.6 / 95.1 | — |
| | 3 m | 99.2 / 0.4 / 86.2 | — |
| | 3 m + margen de 0.3 m | 99.4 / 0.3 / 96.7 | — |

Evidencias: `docs/evidencias/paso1_alcance_ocupado/` (semilla 1, con el origen de las celdas fantasma en `origen_*.md`), `.../seed2/` y `docs/evidencias/borrado_paredes/`.

**Borrado de paredes durante el recorrido** (`docs/evidencias/borrado_paredes/evaluacion.md`, datos de `c1_completo_seed2`). `a2_replay.py` cuenta las celdas ocupadas que dejan de estarlo tras cada barrido y las atribuye al primer tipo de rayo que las cruza. Todas eran pared real. Sin los ajustes, los rayos lejanos borraban 304 celdas y los cercanos 1346, el 73 % en la celda de la superficie. Al no dejar que los rayos lejanos rebajen celdas ocupadas, los primeros pasan a 0. Con el margen de 0.1 m, los segundos bajan a 709 y ya ninguno está en la superficie. En total, de 2051 a 1220 borrados (−40 %), con el mismo mapa final: 99.9 / 0.0 / 97.9.
- Sin límite, casi todos los impactos que caen en celdas fantasma son de 2–5 m y de los primeros 60–180 s, cuando el mapa todavía tiene pocas paredes con las que alinear.
- Con el límite de 3 m pero sin margen, la cobertura cae porque los rayos lejanos borran paredes.
- Con el margen, las celdas fantasma también desaparecen. El scan matching alinea contra las paredes del propio mapa: si se borran paredes buenas, la pose se corrige peor y se crean copias desplazadas. Es el acoplamiento entre localización y mapa propio del SLAM.
- La cobertura de la semilla 1 queda en el 90 % porque con ese recorrido el robot nunca entra en una de las habitaciones: sus paredes siempre quedan a más de 3 m.

**Sobre el área conocida:** en todas las ejecuciones con corrección satura en ≈ 52 m² antes de los 100–250 s, porque desde el centro el lidar (5 m) ve casi toda la escena. Solo las ejecuciones sin corrección siguen creciendo después (figura 10): esa área de más es mapa duplicado fuera de la escena. En esta escena la cobertura mide la deriva más que la exploración, y la calidad se juzga comparando los mapas con la vista cenital. La figura 11 reúne los mapas de todas las ejecuciones.

Figuras:
- **Figura 1:** vista cenital de la escena (`docs/evidencias/escena_cenital.png`) y mapa final (`maps/final/map.png`, copia de `c2_final_seed2`), con su evaluación (`docs/evidencias/completo/evaluacion_c2_final_seed2.png`). El mapa está en el marco de la pose inicial del robot, así que aparece girado respecto a la vista cenital.
- **Figura 2:** odometría pura frente a corrección de deriva: `prueba1` frente a `prueba2_corr` (`docs/evidencias/fase3_correccion/mapas.png`).
- **Figura 3:** corregir siempre, con umbral del 5 % y sin corrección (`docs/evidencias/fase3_umbral_5/mapas.png`).
- **Figura 4:** paredes dobles del primer mapa definitivo (`prueba4_alterna`): evolución entre capturas y evaluación contra la escena (`docs/evidencias/paredes_dobles/evolucion_final.png`, `docs/evidencias/evaluacion_linea_base/evaluacion_prueba4_alterna.png`).
- **Figura 5:** alcance de 3 m, sin y con margen, sobre los mismos datos (`docs/evidencias/paso1_alcance_ocupado/evaluacion_b1_alcance_inf.png`, `evaluacion_b1_alcance3.png` y `evaluacion_b1_margen03.png`).
- **Figura 6:** mejoras 1–4 frente a la mejora 5 y otra semilla (`docs/evidencias/mejora5_cambiar_de_pared/mapas.png`).
- **Figura 7:** recorrido con la vuelta por giro acumulado (396°) y por cierre de posición (`docs/evidencias/mejora5_cierre_vuelta/evaluacion_b3_vuelta396_seed2.png` y `evaluacion_b4_cierre_vuelta_seed2.png`; trayectoria de azul, al inicio, a rojo, al final).
- **Figura 8:** celdas de 0.05 y 0.10 m y l_occ/l_free agresivos (`docs/evidencias/parametros_mapa/mapas.png`).
- **Figura 9:** evolución del mapa final, 3–4 imágenes de `maps/final/snapshots/` (p. ej. t = 30, 120, 480 y 630 s).
- **Figura 10:** curva de cobertura (`maps/report/cobertura.png`).
- **Figura 11:** mosaico de mapas (`maps/report/mapas.png`).
- La vista cenital se regenera con `python scripts/a2_scene_topview.py`.

## 8. Comentario crítico, conclusiones y mejoras
- **Deriva de la odometría.** Es sobre todo angular: el seguimiento de paredes gira mucho (74 rad en 600 s) y un error pequeño por giro se acumula. Sin corrección, el mapa se estropea en pocos minutos. El scan matching contra el propio mapa + EKF la elimina en la práctica, con unos 27 ms por barrido. No hay cierre de bucles: el mapa es coherente, pero si el error se acumulara lentamente no habría forma de detectarlo. Tampoco hay forma de recuperarse si el robot se "pierde" (corrección mayor de ±10 cm / ±3° entre barridos); en las pruebas no ocurrió. El error residual de rumbo sí producía paredes dobles en las paredes vistas solo de lejos (sec. 7.1). Se ha evitado en el modelo del sensor (alcance de 3 m para marcar ocupado), no corrigiendo el mapa: lo que lo resolvería de raíz es el cierre de bucles.
- **El controlador usa el rumbo estimado** (mejora 5). Por eso un cambio en la estimación (con o sin corrección) cambia también el recorrido (`a5_nocorr` frente a `prueba4_alterna`).
- **Obstáculos por debajo del plano del lidar** (≈ 0.31 m): patas de la mesa, sofá… Los detectan los sónares, pero no quedan en el mapa.
- **Controlador de la A1:** su rama "sin pared" nunca se ejecuta (sec. 5), y sin pared el robot describe círculos cerrados de ≈ 0.22 m. Con la mejora 5, esos círculos cuentan como una vuelta y el robot vuelve a AVANZAR.
- **Limitaciones del seguimiento de paredes:** no pasa por el centro de las habitaciones (aquí el lidar de 5 m lo compensa). El criterio de parada (una vuelta interior y otra exterior) no garantiza haber visto toda la escena: con la semilla 1, el robot nunca entra en una de las habitaciones y sus paredes, siempre a más de 3 m, quedan en parte sin marcar (90 % de cobertura frente al 98 % con la semilla 2). La mejora 5 evita quedarse en una isla, pero la siguiente pared se elige al azar y puede repetirse. Si al cambiar de pared hay obstáculos en todas direcciones, tras girar 270° se engancha a la pared que tiene delante (`a5_seed2`, t = 356 s).
- **Coste computacional** en Python y en modo síncrono, con la vista en vivo: 649 s reales por 900 s simulados con corrección (`prueba4_alterna`) frente a 594 s sin ella (`a5_nocorr`). La corrección añade un ≈ 10 %. Sin dibujar la escena en CoppeliaSim (`--no-render`; el lidar sigue funcionando), la ejecución final tardó 429 s reales por 633 s simulados.
- **Borrado residual de paredes.** Con los ajustes del modelo del sensor, las celdas de pared que se borran durante el recorrido (y se recuperan al volver a verlas) bajan un 40 %. Quedan las que borran los rayos cercanos casi rasantes y los haces sin impacto que rozan las puntas de los tabiques. El mapa final no las pierde.

**Conclusiones** (propuesta de redacción; revisar):
- Se ha construido un mapa de ocupación probabilístico de la escena sin usar la pose del simulador, solo con los encoders y el lidar. El mapa final (`maps/final/`) coincide con la escena real: el 99.9 % de sus celdas ocupadas está sobre un obstáculo real, no hay paredes dobles y cubre el 97.9 % de las paredes. Se guarda como array y como imagen de mapa de bits, listo para la A3.
- La odometría sola no basta: su deriva angular duplica las paredes en pocos minutos. Alinear cada barrido con el propio mapa y fusionarlo con un EKF (un SLAM incremental, sin cierre de bucles) la corrige en la práctica.
- Con la pose corregida, lo que más afecta a la calidad del mapa es el modelo del sensor. Limitar a 3 m los impactos que marcan ocupado y no dejar que los rayos borren las paredes ya marcadas eliminó las paredes dobles residuales.
- El controlador de la A1, con cinco mejoras sencillas y sin planificación, recorre toda la escena y sabe cuándo terminar. El recorrido depende del azar, y con algunas semillas una habitación queda sin visitar; la exploración dirigida por el mapa es el paso natural de la A3.
- Medir los mapas contra la escena y poder reconstruirlos con los mismos datos fue clave para tomar cada decisión con evidencia y no a ojo.

**Mejoras propuestas:**
- exploración dirigida por el mapa (fronteras con planificación de caminos), que corresponde a la A3;
- SLAM con cierre de bucles (GraphSLAM, Thrun et al., cap. 11, o Cartographer, Hess et al., 2016). Al volver a una zona ya vista, se alinearía el barrido con el mapa de entonces en una ventana amplia, y la restricción resultante se añadiría a un grafo con las poses de los barridos. Optimizar el grafo y reconstruir el mapa con las poses corregidas eliminaría el error acumulado, en vez de evitar que se escriba como hacen los ajustes del modelo del sensor. Con los datos en bruto que ya guarda cada ejecución, se podría hacer después de la simulación, sin repetirla;
- fusión de los sónares en el mapa (modelo de Moravec y Elfes);
- mapa de costes con la distancia a los obstáculos (algoritmo brushfire) para la A3.

## 9. Código externo y referencias
**Código externo:** todos los algoritmos del paquete `a2/` son propios: odometría, EKF, scan matching, mapa log-odds, trazado de rayos y controlador. Librerías usadas solo como operaciones auxiliares:
- **numpy:** almacenamiento del mapa y cálculo vectorizado.
- **OpenCV** (`opencv-python`): lectura, escritura y visualización de imágenes, y la transformada de distancia (`cv2.distanceTransform`) del scan matching.
- **matplotlib:** solo para la gráfica de cobertura de esta memoria (`scripts/a2_report.py`).
- **coppeliasim-zmqremoteapi-client** y el paquete `core` del repositorio de la práctica: comunicación con CoppeliaSim.

Se ha usado como referencia, sin copiarlo literalmente:
- PythonRobotics (A. Sakai, licencia MIT, https://github.com/AtsushiSakai/PythonRobotics): la función `bresenham` de `Mapping/lidar_to_grid_map`, algoritmo de referencia del trazado de rayos.

[Si finalmente se copia código, indicar origen y propósito.]

**Referencias** (verificar los datos):
- R. C. Arkin. "Motor schema-based mobile robot navigation". *The International Journal of Robotics Research* 8(4), 1989.
- J. E. Bresenham. "Algorithm for computer control of a digital plotter". *IBM Systems Journal* 4(1), 1965.
- R. A. Brooks. "A robust layered control system for a mobile robot". *IEEE J. Robotics and Automation* 2(1), 1986.
- W. Hess, D. Kohler, H. Rapp, D. Andor. "Real-time loop closure in 2D LIDAR SLAM". ICRA 2016. Parámetros de su implementación (`max_range`, `missing_data_ray_length`): https://google-cartographer.readthedocs.io/en/latest/configuration.html
- V. J. Lumelsky, A. A. Stepanov. "Path-planning strategies for a point mobile automaton moving amidst unknown obstacles of arbitrary shape". *Algorithmica* 2, 1987.
- H. Moravec, A. Elfes. "High resolution maps from wide angle sonar". ICRA 1985.
- E. Olson. "Real-time correlative scan matching". ICRA 2009.
- R. Siegwart, I. R. Nourbakhsh, D. Scaramuzza. *Introduction to Autonomous Mobile Robots*, 2.ª ed. MIT Press, 2011.
- S. Thrun, W. Burgard, D. Fox. *Probabilistic Robotics*. MIT Press, 2005.

## Apéndice: código fuente
[Incluir como texto, en este orden:
- `scripts/a2_mapping.py` (bucle principal);
- `a2/controller.py`;
- `a2/params.py`, `a2/odometry.py`, `a2/scan_matching.py`, `a2/lidar.py`, `a2/occupancy_grid.py`, `a2/map_io.py`.

Opcionales, porque son auxiliares: `a2/run_recorder.py`, `scripts/a2_calibrate_lidar.py`, `scripts/a2_replay.py`, `scripts/a2_evaluate.py`, `scripts/a2_report.py` y `scripts/a2_scene_topview.py`. No incluir `scripts/a2_fakesim.py`.]
