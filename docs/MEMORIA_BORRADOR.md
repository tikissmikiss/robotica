# A2. Construcción de mapas

2026 · MUIA – Robots Autónomos · Andres Chen Luo y Jose Herce Preciado

## 1. Introducción

El Pioneer 3-DX puede dar varias vueltas a la misma pared y dibujarla cada vez en un lugar distinto. También puede dibujarla bien y quedarse allí indefinidamente. Para construir un mapa útil necesitamos resolver los dos problemas, el de situar cada medida y el de decidir por dónde continuar.

En esta práctica ampliamos el seguimiento de paredes de la A1 para explorar una escena de CoppeliaSim y construir un **mapa de ocupación probabilístico**. Al terminar guardamos el mapa como matriz (*array*) y como imagen de mapa de bits para la A3, donde se abordará la planificación de caminos.

Partimos de una primera solución y seguimos su evolución a lo largo de quince ejecuciones, E1–E15. En cada etapa comparamos el resultado con el de la prueba de referencia y usamos los fallos observados para decidir el siguiente cambio.

La [grabación de la exploración](https://youtu.be/jkASDbWPeQ8) muestra el robot al triple de velocidad y el mapa que construye a la vez. La sección 8.2 recoge los resultados de esa prueba adicional.

## 2. Entorno de trabajo y sensores

### 2.1 El robot y la escena

El Pioneer 3-DX es un robot de tracción diferencial. El programa, escrito en Python, se comunica con CoppeliaSim 4.10 Edu mediante la ZMQ Remote API. La práctica exige estimar la posición y la orientación del robot, su **pose**, sin consultar esos valores al simulador.

En la escena de 10 × 5 m de la figura 1, el robot parte del pasillo inferior. Dos aberturas dan acceso a las habitaciones, comunicadas por un hueco junto al tabique vertical. Entre las aberturas queda un tramo de pared aislado, la **isla**. El robot puede rodearla sin llegar al resto de las paredes.

**Figura 1.** Vista cenital de la escena. El robot parte del pasillo, junto a la isla central.

### 2.2 Elección y calibración del lidar

Los sónares guían al robot junto a las paredes. Para dibujarlas usamos un lidar. Cada lectura, o *barrido*, reúne varios haces. Cada haz mide la distancia al primer obstáculo que encuentra, su *impacto*. También interesa saber por dónde ha pasado un haz que no ha encontrado nada.

Las dos escenas disponibles con lidar difieren en la forma de entregar esos datos (tabla 1).

**Tabla 1.** Datos que entregan los dos sensores en las escenas de CoppeliaSim.

| Característica | Hokuyo | SICK |
| --- | --- | --- |
| Datos | 684 distancias, una por haz | Puntos x, y, z |
| Haces sin impacto | Se publican (valor 5 m) y aportan espacio libre | Se descartan |
| Alcance / campo de visión | 5 m / 240° | 4 m / 270° |

Elegimos el **Hokuyo**. Al mirar por una puerta, un haz que atraviesa la habitación sin encontrar un obstáculo permite marcar espacio libre hasta 5 m. El SICK de la otra escena descarta esos haces, aunque su campo de visión sea mayor. En el Hokuyo descartamos las lecturas no finitas y las de 5 cm o menos y tratamos las de 4.9 m en adelante como haces sin impacto.

**Ángulo de cada haz.** El Hokuyo simulado consta de dos sensores de visión de 120°. La señal `lidarData` contiene 342 distancias de cada uno, sin sus ángulos. Para obtenerlos, transformamos las coordenadas de cada punto al marco del lidar con el montaje fijo de los sensores y comprobamos que las distancias coincidían con la señal.

Los haces van de −120° a +120° en sentido antihorario, primero los del sensor derecho. Cada sensor incluye los dos extremos. La separación es 120°/341 = 0.3519° y el haz de 0° aparece dos veces. Repartir uniformemente los 684 haces introducía hasta 0.175° de error, unos 1.5 cm a 5 m. Con la calibración, la diferencia angular fue de 0.000° a la precisión medida.

**Precisión de las distancias.** Ajustamos una recta a los impactos en una pared mediante RANSAC y mínimos cuadrados. Incluso entre 3.5 y 5 m, el 90 % de los puntos se desvió menos de 2 cm de la recta. Esta medida permite distinguir más adelante el error del sensor del que introducimos al situar los impactos en el mapa.

### 2.3 Lectura sincronizada

En modo síncrono, `sim.setStepping(True)` y `sim.step()` permiten avanzar en pasos de 50 ms. En cada paso leemos los encoders de las ruedas y los sónares. Cuando corresponde integrar un barrido, leemos el lidar en ese mismo instante. Actualizamos la pose, incorporamos las medidas al mapa y enviamos la orden de movimiento antes de avanzar el simulador.

## 3. Desarrollo de la primera solución

### 3.1 Del seguimiento de paredes de la A1 a la exploración

La A1 sigue una pared a la izquierda a unos 0.25 m. Los ocho sónares delanteros se numeran del 0 al 7, de izquierda a derecha. Con las lecturas $s_0$ y $s_1$ se calcula el error $e = \min(s_0, s_1) - 0.25$ m. Las velocidades de las ruedas derecha e izquierda son $(\omega_r, \omega_l) = (1 + e,\ 1 - e)$ rad/s. Si los sónares 2–5 detectan un obstáculo a menos de 0.25 m, el robot gira a la derecha casi parado, con $(\omega_r, \omega_l) = (-0.8,\ 0.3)$ rad/s.

Lejos de la pared, ambos sónares izquierdos devuelven 1 m, su valor máximo. El error vale 0.75 y las velocidades son $\omega_r = 1.75$ y $\omega_l = 0.25$ rad/s. El robot busca la pared describiendo un círculo de unos 0.22 m de radio. Si arranca en una zona despejada, puede repetirlo sin encontrar nada.

Conservamos el controlador de la A1 y añadimos a su alrededor cuatro mejoras. La primera y la cuarta ya se proponían en la memoria anterior.

**Mejora 1. Avanzar hasta encontrar una pared.** La máquina de estados arranca en `AVANZAR` y pasa a `SEGUIR_PARED` al detectar un obstáculo a menos de 0.5 m delante (sónares 2–5) o de 0.25 m a un lado (0–1 o 6–7). Desde ese momento actúa la A1. Al doblar la punta de un tabique, la pared desaparece un instante y la A1 la recupera girando. Volver a avanzar en ese instante haría que se alejase antes de completar el giro.

**Mejora 2. Variar la dirección al avanzar.** En `AVANZAR` el robot se mueve a 0.15 m/s y elige al azar una velocidad angular entre −0.3 y +0.3 rad/s cada 2–5 s. Este comportamiento de vagar (*wander*) permite llegar a paredes distintas. Fijar la semilla permite repetir la secuencia de elecciones.

**Mejora 3. Seguir la pared más cercana.** Comparamos el mínimo de los sónares 0–3 con el de los 4–7. En caso de empate elegimos la izquierda. Para seguir por la derecha sin dar media vuelta, intercambiamos cada sónar i con el 7 − i, aplicamos la A1 e intercambiamos las órdenes de las ruedas.

**Mejora 4. Suavizar las órdenes.** Pasar de 1 rad/s en las dos ruedas al giro brusco de la A1 favorece el deslizamiento. Convertimos las órdenes de todos los estados en velocidad lineal $v$ y angular $\omega$. Limitamos sus aceleraciones a 0.3 m/s² y 1.5 rad/s² para suavizar el giro sin invertir su sentido. La transición dura unos 0.4 s y el robot avanza unos 2 cm más, poco frente a los 0.25 m que lo separan del obstáculo.

### 3.2 Estimación de la pose por odometría

Mientras el robot explora, cada impacto debe quedar situado en un marco común. El origen es la pose inicial (0, 0, 0). Leemos el giro real de las ruedas con `sim.getJointPosition` en los dos motores. Las velocidades ordenadas por sí solas no recogen la respuesta de las ruedas ante la dinámica del robot o un choque.

En cada paso normalizamos los incrementos de los encoders $\Delta\varphi_l$ y $\Delta\varphi_r$ al intervalo $[-\pi, \pi)$ porque los ángulos son cíclicos. Con el radio $r$ = 0.0975 m y la separación $b$ = 0.331 m, tomados de la geometría de la escena, calculamos las distancias de las ruedas, el avance medio y el giro.

$$\Delta s_l = r\,\Delta\varphi_l, \qquad \Delta s_r = r\,\Delta\varphi_r$$

$$\Delta s = \frac{\Delta s_r + \Delta s_l}{2}, \qquad \Delta\theta = \frac{\Delta s_r - \Delta s_l}{b}$$

Integramos el avance con la orientación a mitad del paso para actualizar la pose $(x, y, \theta)$ del punto medio del eje de las ruedas.

$$x \leftarrow x + \Delta s\,\cos\left(\theta + \frac{\Delta\theta}{2}\right), \qquad y \leftarrow y + \Delta s\,\sin\left(\theta + \frac{\Delta\theta}{2}\right), \qquad \theta \leftarrow \theta + \Delta\theta$$

El lidar se encuentra en el origen del robot, 4.45 cm por detrás del eje. Al transformar los impactos al marco del mapa tenemos en cuenta ese desplazamiento.

### 3.3 Construcción del mapa de ocupación

La rejilla de 30 × 30 m se centra en la pose inicial. Sus 600 × 600 celdas de **5 cm** dan unas diez celdas para los 0.5 m de ancho del robot, la misma resolución que en Cartographer. Cada celda guarda $l = \log(p/(1 - p))$, la *log-odds* de su probabilidad de ocupación $p$. Al inicio todas son desconocidas, con $p = 0.5$ y $l = 0$.

En esta primera versión aplicamos la regla de impactos y fallos de Cartographer (Hess et al., 2016). Un impacto sube la probabilidad en su celda mediante $l \leftarrow l + l_\mathrm{occ}$. Llamamos *rayo* al tramo que recorre el haz antes del impacto. En las celdas que atraviesa bajamos la probabilidad mediante $l \leftarrow l + l_\mathrm{free}$. Un haz sin impacto solo aporta espacio libre hasta su alcance máximo.

En log-odds, aplicar la regla de Bayes equivale a sumar. Usamos $l_\mathrm{occ} = 0.85$ ($p \approx 0.70$) y $l_\mathrm{free} = -0.4$ ($p \approx 0.40$). Limitamos la suma a $[-5, 5]$ para poder corregir una celda más adelante. Al recuperar $p = 1 - 1/(1 + e^{l})$, clasificamos como libre una celda con $p < 0.35$ y como ocupada una con $p > 0.65$.

El algoritmo **DDA** (*Digital Differential Analyzer*) avanza por el eje de mayor recorrido y redondea la posición en el otro. Salvo en los empates, recorre las mismas celdas que Bresenham. NumPy procesa los 684 haces a la vez mediante operaciones vectorizadas. En cualquier estado añadimos un nuevo barrido al superar 5 cm de avance o 3° de giro desde el anterior.

### 3.4 E1. Dos problemas en la primera ejecución

Probamos el conjunto durante 600 s con la semilla 1. A los 5.6 s el robot encontró la isla y empezó a seguirla por la derecha. A los 90 s ya se distinguía buena parte de la escena. Si hubiésemos terminado entonces, habríamos pasado por alto lo que ocurrió al volver a medir las mismas paredes (figura 2).

**Figura 2.** E1 a los 90 s (izquierda) y a los 600 s (derecha), a la misma escala. La línea azul indica la trayectoria estimada y la marca roja, la pose en cada captura. El mapa se orienta según la pose inicial del robot.

**Un problema de localización.** Al final se veían varias copias del contorno, giradas unos grados entre sí. La suma de los giros del robot en valor absoluto alcanzó 74.3 rad. Un pequeño error de orientación en cada maniobra bastaba para colocar una misma pared en celdas distintas.

**Un problema de exploración.** En los 600 s el robot recorrió 53.9 m sin dejar la isla. El lidar veía más allá de ella, pero el controlador carecía de un criterio para abandonar la primera pared que encontraba.

## 4. Corrección de la deriva

### 4.1 Cómo aprovechar las paredes ya observadas

Conservamos el recorrido repetitivo de E1 para comprobar si podíamos superponer las medidas de vueltas sucesivas. Los encoders registran el giro de las ruedas, pero no el deslizamiento. Las paredes que el lidar vuelve a detectar aportan una segunda referencia.

Un EKF-SLAM con puntos de referencia exigiría extraerlos y asociarlos entre barridos. Un filtro de partículas o una variante de FastSLAM sobre rejilla aumentaría el coste. La versión de ICP de PythonRobotics exigía igual número de puntos, sin estimación inicial ni descarte de puntos atípicos. Optamos por alinear cada barrido directamente con la rejilla y aprovechar la odometría para acotar la búsqueda.

### 4.2 Alineación de cada barrido con el mapa

Antes de añadir un barrido, buscamos la pose que mejor sitúa sus impactos sobre las paredes ya registradas. Como referencia, el *scan matching* de Cartographer (Hess et al., 2016) busca la pose $\xi$ que minimiza el siguiente coste.

$$\sum_k \left(1 - S(T_\xi\, h_k)\right)^2.$$

Cada $h_k$ es un impacto del barrido y $T_\xi$ lo transforma al marco del mapa. La función $S$ puntúa el encaje en ese punto. La cabecera del módulo de alineación recoge este coste de referencia. El cálculo que se usa en las pruebas es más sencillo. La función `_scores` calcula la puntuación media de los impactos y `_search` elige la pose con la **media más alta**.

**Puntuación.** Construimos un campo de verosimilitud (*likelihood field*, Thrun et al., 2005, §6.4). La transformada de distancia de OpenCV da la distancia $D$ a la celda ocupada más próxima. En cada celda calculamos $S = \exp(-D^2/2\sigma^2)$ con $\sigma = 5$ cm. La puntuación vale 1 sobre la pared y baja al alejarse. La interpolamos bilinealmente para puntuar posiciones entre celdas.

**Búsqueda en dos niveles.** Nos basamos en Olson (2009). Alrededor de la predicción probamos 1053 poses en una rejilla de ±10 cm, en pasos de 2.5 cm, y ±3°, en pasos de 0.5°. Afinamos alrededor de la mejor pose gruesa en una ventana de medio paso a cada lado, con pasos de 0.5 cm y 0.1°. Usamos hasta 240 impactos repartidos por el barrido.

Para alinear exigimos al menos 200 celdas ocupadas y 50 impactos. Si la mejor media es inferior a 0.3, conservamos la predicción. En los demás casos aceptamos la medida.

### 4.3 Fusión con la odometría

El **filtro de Kalman extendido** (EKF) mantiene la pose $\mu$ y su covarianza $\Sigma$. En la predicción actualizamos la pose por odometría y propagamos la incertidumbre de los encoders.

$$\Sigma \leftarrow F\,\Sigma\,F^\mathrm{T} + V\,Q\,V^\mathrm{T}, \qquad Q = \operatorname{diag}(k\,|\Delta\varphi_r|,\ k\,|\Delta\varphi_l|).$$

Las matrices $F$ y $V$ son las jacobianas del modelo diferencial respecto a la pose y al giro de las ruedas, respectivamente. El ruido de rueda se modela con $k = 0.002$ rad²/rad.

Tras referir la pose de la alineación al centro del eje, obtenemos una medida directa $z$, con $H = I$. Calculamos la ganancia y corregimos la pose y la covarianza. Normalizamos la diferencia angular al intervalo $[-\pi, \pi)$ antes de aplicar la corrección.

$$K = \Sigma\,(\Sigma + R)^{-1}, \qquad \mu \leftarrow \mu + K\,(z - \mu), \qquad \Sigma \leftarrow (I - K)\,\Sigma.$$

Usamos $R = \operatorname{diag}(0.03^2,\ 0.03^2,\ 0.02^2)$, con desviaciones de 3 cm en cada eje y 0.02 rad en orientación. Solo entonces incorporamos el barrido a la rejilla.

### 4.4 E2. El mismo recorrido con la pose corregida

Repetimos los 600 s de E1 con la misma semilla y el mismo controlador. En ambas pruebas el robot recorrió 53.873 m. Al activar la corrección se aceptaron 1533 de 1536 barridos, con diferencias máximas de 4.6 cm y 0.7° respecto a la predicción. La figura 3 muestra el efecto acumulado de esas pequeñas correcciones.

**Figura 3.** Mismo recorrido alrededor de la isla en E1 (a) y E2 (b). Con la corrección, las sucesivas observaciones del contorno se superponen.

Estimamos a la vez la pose y el mapa. Es una forma incremental de **SLAM** (*simultaneous localization and mapping*). El mapa ayuda a situar el barrido y el barrido corregido actualiza el mapa. El EKF estima únicamente la pose y trata la rejilla como una referencia fija al alinear. Una deriva lenta podría persistir porque no se reajustan poses pasadas al volver a una zona conocida. El cierre global de bucles de GraphSLAM o de Cartographer supondría una complejidad mayor.

Las paredes se veían ahora nítidas. Sin embargo, la trayectoria azul seguía rodeando la isla después de diez minutos. La siguiente prueba debía cambiar el recorrido.

## 5. Mejora de la exploración

### 5.1 Cómo reconocer una vuelta

Para saber cuándo abandonar una pared acumulamos los cambios de orientación desde que el robot empieza a seguirla. Al rodear una isla por la derecha, el giro neto es de −360°. Al seguir por la derecha el contorno exterior es de +360°. Por la izquierda los signos se invierten.

Con el lado de seguimiento y el signo del giro podemos clasificar la pared. Probamos a cambiar de pared al alcanzar una vuelta de giro neto en cualquier sentido. Así aprovechamos la pose estimada sin introducir la planificación de caminos por fronteras y A*, que corresponde a la A3.

### 5.2 E3 y E4. Dejar una pared y encontrar otra

**Mejora 5. Cambiar de pared al completar una vuelta.** Añadimos el estado `CAMBIAR_DE_PARED`. En E3, al alcanzar ±360° de giro acumulado, el robot giraba 90° sobre sí mismo en sentido contrario a la pared. Después volvía a `AVANZAR` e ignoraba durante 4 s los obstáculos laterales para alejarse de ella. Los sónares frontales seguían activos.

**E3. Una salida de 90°.** El primer cambio funcionó. A los 118.65 s el robot dejó la isla. El segundo cambio, a los 345.8 s, reveló un problema. Al acabar de girar tenía un obstáculo delante. Volvió a avanzar a los 349.10 s y a seguir la misma pared a los 349.15 s. La maniobra había durado varios segundos y el avance, un solo paso de simulación.

**E4. Girar hasta despejar el frente.** Mantuvimos el giro mínimo de 90° y prolongamos la maniobra mientras hubiera un obstáculo a menos de 0.5 m delante, con un máximo de 270°. Al igual que en E3, mantuvimos la semilla 1 y un máximo de 900 s. Los recorridos coincidieron hasta los 345.8 s. Esta vez el robot avanzó a partir de los 349.65 s y encontró otra pared a los 362.3 s (figura 4).

**Figura 4.** De izquierda a derecha, trayectorias de E2, E3 y E4. La trayectoria azul queda limitada a la isla en E2. En E3 y E4 sale de ella. El giro prolongado de E4 permite cambiar de pared en la segunda maniobra.

En 900 s, E4 registró cuatro cambios de pared y recorrió el pasillo y la habitación izquierda. El robot nunca entró en la habitación derecha. Aun así, desde el resto de la escena el lidar alcanzaba a dibujar buena parte de sus paredes.

A simple vista el mapa parecía completo. Pero ver una pared desde lejos y dibujarla en el lugar correcto son cosas distintas. Para decidir si E4 era un buen mapa necesitábamos una referencia independiente de la trayectoria.

## 6. Evaluación de la calidad de los mapas

### 6.1 Qué mide la superficie conocida

El área conocida es la superficie de las celdas que han recibido alguna observación. En E1 fue de 57.05 m² y en E2 de 52.01 m², con idéntico recorrido. La deriva había extendido el dibujo de E1 al representar más de una vez la misma pared. Elegir el mapa con mayor área habría premiado ese error.

### 6.2 Comparación con la escena

Una vez terminada cada simulación, alineamos la rejilla con la vista cenital de la figura 1, de 1 cm por píxel. Buscamos una rotación y una traslación comunes a todo el mapa, sin deformarlo. La imagen de referencia se usa solo para evaluar el resultado. Durante la exploración el robot se guía por sus sensores.

**Precisión.** Porcentaje de celdas ocupadas cuyo centro está a 7.5 cm o menos de un obstáculo de la escena. Se dibujan en verde.

**Celdas fantasma.** Porcentaje de celdas ocupadas a más de 10 cm de cualquier obstáculo, en rojo. Las que quedan entre ambos umbrales se dibujan en amarillo. Por eso la precisión y el porcentaje de celdas fantasma pueden sumar menos del 100 %.

**Cobertura de paredes.** Partimos de las paredes de la vista cenital y medimos qué porcentaje de sus píxeles tiene una celda ocupada a menos de 7.5 cm. Así detectamos tramos ausentes incluso cuando las celdas dibujadas están bien situadas.

La tabla 2 aplica estas medidas a las primeras ejecuciones. La corrección de la pose redujo las celdas fantasma de E1 a E2. En E4, aunque el mapa cubría el 96.5 % de las paredes, 224 de sus 2018 celdas ocupadas quedaban lejos de cualquier obstáculo.

**Tabla 2.** Primeras ejecuciones frente a la escena. La cobertura se refiere a las paredes.

| Prueba | Celdas ocupadas | Precisión (%) | Fantasma (%) | Celdas fantasma | Cobertura (%) |
| --- | --- | --- | --- | --- | --- |
| E1 | 2900 | 59.6 | 35.1 | 1019 | 92.0 |
| E2 | 1905 | 93.0 | 4.6 | 87 | 95.8 |
| E3 | 2016 | 89.8 | 6.5 | 132 | 95.8 |
| E4 | 2018 | 84.9 | 11.1 | 224 | 96.5 |

E4 planteaba una pregunta concreta. Si el robot ya corregía su pose en cada barrido, ¿cuándo y dónde se habían dibujado esas 224 celdas?

### 6.3 Por qué seguían apareciendo paredes dobles

Al comparar capturas de E4 vimos que el muro superior y parte del tabique horizontal se habían dibujado dos veces. El robot los registró primero desde lejos y volvió a dibujarlos al acercarse, con un desplazamiento de 20–25 cm (figura 5).

**Figura 5.** E4. En (a), las paredes a los 480 s aparecen en negro, las incorporadas entre 480 y 600 s en rojo y las añadidas hasta los 900 s en azul. En (b), el rojo indica celdas fantasma tras alinear el mapa con los obstáculos de la escena, en gris.

La calibración había dado desviaciones inferiores a 2 cm para el 90 % de los puntos incluso a larga distancia. En cambio, un error angular de solo 2° desplaza un impacto unos 17 cm a 5 m. Si al principio faltan paredes con las que alinear, el error puede quedar grabado en el mapa. El ajuste local de los siguientes barridos no recoloca los anteriores.

### 6.4 E5 a E8. Contraste de las decisiones de diseño

Tomamos E4 como referencia y variamos un factor cada vez, manteniendo la semilla 1 y los 900 s. Como el controlador utiliza el giro estimado para cambiar de pared, una variación de la pose puede modificar también el recorrido.

**E5. Sin corrección.** Al desactivar la alineación con el mapa y el EKF, la precisión cayó al 60.4 % y las celdas fantasma subieron al 30.8 %. Volvieron las copias del contorno observadas en E1. Mantuvimos la corrección.

**E6. Tamaño de celda.** Con celdas de 10 cm las paredes quedaron escalonadas y la precisión bajó al 78.3 %. Conservamos la resolución de 5 cm.

**E7. Peso de los impactos y de los rayos.** Con incrementos de 1.2 y −0.6 el mapa parecía similar, pero el porcentaje de celdas fantasma pasó del 11.1 % al 14.0 %. Mantuvimos 0.85 y −0.4. La figura 6 compara ambos cambios con E4.

**Figura 6.** E4 con celdas de 5 cm (a), E6 con celdas de 10 cm (b) y E7 con mayores incrementos de ocupación y espacio libre (c). En E7 las celdas siguen midiendo 5 cm.

**E8. Exigir una mejora del 5 %.** Probamos a aceptar una corrección solo si la puntuación del encaje superaba en más de un 5 % la de la odometría. Solo se corrigieron 12 de 2292 barridos. Las pequeñas desviaciones se acumularon y el mapa sobre el que se alineaban los nuevos barridos ya estaba deformado (figura 7).

**Figura 7.** De izquierda a derecha, E4 con corrección en cada barrido válido, E5 sin corrección y E8 con un umbral del 5 %. En los dos últimos mapas se repiten tramos del contorno.

En E8, el 25.7 % de las celdas ocupadas eran fantasma. Mantuvimos la corrección siempre que se cumplieran los requisitos de datos y puntuación de la sección 4.2.

### 6.5 E9. Cuánto influye el recorrido

Al cambiar únicamente la semilla de E4 de 1 a 2, el robot recorrió las tres zonas. Con los mismos parámetros del mapa, la precisión llegó al 98.2 %, las celdas fantasma bajaron al 0.3 % y la cobertura de paredes fue del 97.4 %. La diferencia entre E4 y E9 superó la de varios cambios en la rejilla.

El recorrido también reveló un límite de la maniobra de salida. A los 355.7 s el robot empezó a cambiar de pared, agotó los 270° sin despejar el frente y a los 363.65 s volvió de inmediato a seguir una pared.

**Figura 8.** E4 con la semilla 1 (izquierda) y E9 con la semilla 2 (derecha). La trayectoria azul muestra qué paredes pudo observar el robot de cerca en cada caso.

La figura 8 explica por qué la semilla importaba tanto. En E9 el robot se acercó a las paredes de la habitación que en E4 solo había visto de lejos. Para averiguar qué efecto tenía la distancia de los impactos había que poder cambiar el modelo del sensor manteniendo fijo el recorrido.

## 7. Perfeccionamiento del mapa y de la exploración

### 7.1 E10. Separar el efecto del sensor y el del recorrido

**Registro y reproducción.** A partir de E10 guardamos las lecturas de los encoders de cada paso y todos los barridos integrados. Con esos datos podemos volver a calcular la odometría, la alineación, el EKF y la rejilla. Con los mismos parámetros se obtiene el mismo mapa. Al cambiarlos puede variar la pose estimada, pero el movimiento del robot y sus lecturas son los mismos.

E10 fue una nueva ejecución con la semilla 1. Probamos a limitar a **menos de 3 m** los impactos que suben la probabilidad de ocupación, siguiendo la idea del alcance máximo de Cartographer. De los impactos más lejanos aprovechamos el espacio recorrido por el haz. La alineación sigue usando impactos lejanos porque ayudan a fijar la orientación.

Con el registro de E10 reconstruimos también el mapa sin ese límite. El 97 % de los impactos que marcaron celdas fantasma estaba entre 2 y 5 m. En el tiempo, el 98 % de los impactos en celdas fantasma se concentró entre los 60 y los 180 s, cuando todavía había pocas paredes de referencia.

Las reconstrucciones se identifican por la ejecución que aportó los datos. Solo asignamos un número E a una nueva exploración en CoppeliaSim.

### 7.2 El efecto de los rayos lejanos

Al limitar los impactos en E10, la cobertura de paredes cayó al 76.3 %. Con un pequeño error de pose, el rayo de un impacto lejano podía atravesar una pared marcada de cerca y bajar su probabilidad. El impacto, ahora descartado, ya no compensaba esa bajada. Reconstruimos el mapa deteniendo esos rayos 30 cm antes del impacto (tabla 3 y figura 9).

**Tabla 3.** Mismo registro de E10. La fila central corresponde a la ejecución original.

| Configuración | Precisión (%) | Fantasma (%) | Cobertura (%) |
| --- | --- | --- | --- |
| Sin límite adicional | 85.4 | 9.2 | 96.6 |
| 3 m sin margen (E10) | 87.1 | 7.8 | 76.3 |
| 3 m y margen lejano de 0.3 m | 99.5 | 0.1 | 90.4 |

**Figura 9.** Datos de E10 sin límite adicional (a), con 3 m sin margen (b) y con margen de 0.3 m (c). En (a) y (c), el magenta indica barridos que marcaron al menos cinco celdas fantasma. En (b), la trayectoria pasa de azul al inicio a rojo al final.

Con el margen, la cobertura subió al 90.4 % y solo quedaron dos celdas fantasma. Conservar las paredes bien situadas también mejoró la referencia para alinear los barridos. La habitación derecha seguía lejos de la trayectoria.

### 7.3 E11 a E13. Cuándo se ha completado una vuelta

Para acercarnos a las paredes de las tres zonas volvimos a la semilla 2. En E11, E12 y E13 mantuvimos el límite de 3 m **sin margen** de la ejecución E10. Así pudimos estudiar el criterio de cambio de pared sin incorporar todavía el ajuste ensayado en la reconstrucción.

**E11. Giro acumulado de 360°.** Al doblar la punta de un tabique el robot puede girar 180° en un sentido y, en cada esquina, 90° en el contrario. A los 355 s alcanzó el umbral justo antes de doblar la punta que daba acceso al pasillo. Cambió de pared demasiado pronto. Interrumpimos la ejecución a los 728.55 s sin que hubiese vuelto al pasillo.

**E12. Giro acumulado de 396°.** Aumentar un 10 % el umbral retrasó la maniobra hasta los 358.85 s, en el mismo sitio. El robot tardó más de 840 s en volver al pasillo.

**E13. Regreso al punto de inicio.** Como en Bug1, guardamos el punto donde el robot empieza a seguir la pared. Exigimos alejarse más de 1 m, regresar a menos de 0.5 m y acumular al menos 270° de giro neto en valor absoluto. El último requisito evita confundir la vuelta con pasar por la cara opuesta de un tabique fino tras girar unos 180°.

**Figura 10.** Con la semilla 2, E12 cambia de pared al acumular 396° (a) y E13 al regresar al punto de inicio (b). El color de la trayectoria pasa de azul a rojo con el tiempo.

En E13 el primer cambio llegó a los 485 s, después de recorrer todo el contorno, pasillo incluido. El segundo se produjo a los 634.1 s, tras rodear la isla. La prueba continuó hasta los 900 s. Entre E12 y E13, la precisión pasó del 92.0 % al 99.2 % y la cobertura de paredes del 80.0 % al 86.2 % (figura 10).

### 7.4 E14. Parada automática y conservación de las paredes

Antes de combinar los cambios comprobamos el margen de 30 cm sobre el registro de E13 (tabla 4). Esta vez el robot había recorrido toda la escena. La cobertura de paredes pasó del 86.2 % al 96.7 % con los mismos datos.

**Tabla 4.** Mismo registro de E13. La fila central corresponde a la ejecución original.

| Configuración | Precisión (%) | Fantasma (%) | Cobertura (%) |
| --- | --- | --- | --- |
| Sin límite adicional | 97.3 | 0.6 | 95.1 |
| 3 m sin margen (E13) | 99.2 | 0.4 | 86.2 |
| 3 m y margen lejano de 0.3 m | 99.4 | 0.3 | 96.7 |

**E14. Primera ejecución con margen lejano y parada automática.** Mantuvimos la semilla 2 y el cierre por posición. Al completar una vuelta interior y otra exterior, en cualquier orden, el robot ya habría recorrido los dos tipos de pared. Activamos la parada en ese momento. Cerró la primera vuelta a los 484.8 s y la segunda a los 633.15 s, cuando guardó el mapa.

El mapa de E14 alcanzó el 100.0 % de precisión y el 97.6 % de cobertura. Aun así, durante la exploración se veían desaparecer tramos de pared. Para medir ese efecto contamos, después de cada barrido, las celdas ocupadas que dejaban de estarlo. Una misma celda puede borrarse y recuperarse varias veces. Atribuimos cada borrado al primer tipo de rayo que la cruzó. Al contrastarlas con la escena comprobamos que las celdas borradas estaban sobre obstáculos reales.

**Primer ajuste.** Un rayo casi paralelo a una pared puede cruzarla mucho antes de su extremo. El margen de 30 cm no evita ese cruce. Impedimos que los rayos de impactos lejanos bajaran la probabilidad de las celdas ya ocupadas.

**Segundo ajuste.** El 72.7 % de los borrados por impactos cercanos se producía a menos de 10 cm del extremo del haz. Detuvimos esos rayos 10 cm antes del impacto, siguiendo el grosor $\alpha/2$ del modelo inverso del sensor (Thrun et al., 2005, tabla 9.2). La tabla 5 muestra el efecto de añadir los dos ajustes sucesivamente.

**Tabla 5.** Borrados durante tres reconstrucciones del registro de E14.

| Primer rayo que cruza la celda | E14 original | Protección lejana | Ambos ajustes |
| --- | --- | --- | --- |
| Impacto lejano | 304 | 0 | 0 |
| Impacto cercano | 1346 | 1324 | 709 |
| Sin impacto | 401 | 414 | 511 |
| **Total de borrados** | **2051** | **1738** | **1220** |

Los borrados bajaron de 2051 a 1220, un 40.5 %. El resultado final de la reconstrucción fue un 99.9 % de precisión, cero celdas fantasma y un 97.9 % de cobertura. Faltaba comprobarlo con el robot en movimiento.

### 7.5 Funcionamiento del controlador definitivo

El cierre de una vuelta sirve para decidir cuándo cambiar de pared. Es una decisión de movimiento basada en la pose estimada. El mapa se sigue construyendo barrido a barrido, sin corregir retrospectivamente la trayectoria.

La tabla 6 reúne los tres estados del controlador. El signo del giro respecto al lado de seguimiento distingue una isla del contorno exterior. Si el robot pierde la pared y no regresa al punto inicial, forzamos el cambio al acumular 720°. Una salida forzada no cuenta para la parada automática.

**Tabla 6.** Máquina de estados después de las cinco mejoras.

| Estado | Comportamiento | Condición de salida |
| --- | --- | --- |
| `AVANZAR`<br>(inicial) | Avanza a 0.15 m/s y elige un giro de hasta ±0.3 rad/s cada 2–5 s. | Pasa a `SEGUIR_PARED` al detectar un obstáculo a menos de 0.5 m delante o de 0.25 m a un lado. Elige el lado más cercano. Ignora los laterales durante los 4 s posteriores a un cambio. |
| `SEGUIR_PARED` | Sigue la pared con la A1 original a la izquierda o en espejo a la derecha. | Pasa a `CAMBIAR_DE_PARED` al volver a menos de 0.5 m del inicio tras alejarse más de 1 m y girar al menos 270°. A los 720° fuerza el cambio. |
| `CAMBIAR_DE_PARED` | Gira sobre sí mismo a 0.6 rad/s en sentido contrario a la pared. | Vuelve a `AVANZAR` tras girar al menos 90° y despejar el frente, o al llegar a 270°. |

Todas las órdenes pasan por el suavizado de la mejora 4. El proceso termina en cuanto se han cerrado una vuelta interior y otra exterior, o al alcanzar el tiempo máximo de seguridad. En ambos casos se guarda el mapa.

**Comprobación en otro recorrido.** Aplicamos también los dos ajustes de los rayos al registro de E10 con el margen lejano. Los borrados pasaron de 2833 a 1711. La precisión quedó en el 99.7 %, las celdas fantasma en el 0.2 % y la cobertura en el 90.5 %. El modelo del sensor conservaba mejor lo observado, pero seguían faltando las paredes que el robot nunca había visto de cerca.

El apéndice A resume las decisiones y el apéndice B recoge los parámetros. La última prueba debía reunir en una sola ejecución el recorrido con la semilla 2, el cambio de pared por posición, la parada automática y los ajustes que hasta ahora solo habíamos ensayado sobre registros.

## 8. Resultados finales

### 8.1 E15. Construcción y validación del mapa definitivo

En E15 ejecutamos el sistema completo con la semilla 2. Usamos celdas de 5 cm, corrección de la pose en cada barrido válido y un límite de 3 m para marcar ocupación. Los rayos cercanos se detuvieron 10 cm antes del impacto y los lejanos, 30 cm antes, respetando además las celdas ya ocupadas.

El robot recorrió las tres zonas. Cerró el contorno exterior a los 484.4 s y la vuelta a la isla a los 632.8 s. En ese instante terminó la exploración, tras recorrer 52.9 m. La figura 11 muestra cómo fue completando el mapa.

**Figura 11.** Evolución de E15 a los 30, 120, 480 y 630 s. En azul se representa la trayectoria estimada y en rojo la pose en el instante de cada captura.

Se aceptaron 1549 de 1552 barridos para corregir la pose y se observaron 50.40 m². Tres intentos de alineación se descartaron por falta de datos.

Al comparar el mapa de E15 con la escena obtuvimos un **99.9 % de precisión**, **ninguna celda fantasma** entre las 1675 ocupadas y un **97.9 % de cobertura de paredes** (figura 12). El mapa conserva los tramos recuperados con el margen lejano.

**Figura 12.** Vista cenital (a), mapa de E15 en el marco de la pose inicial (b) y superposición tras el ajuste rígido (c). En gris aparecen los obstáculos de referencia, incluido el robot en su posición inicial. Las celdas verdes están a 7.5 cm o menos de un obstáculo y las amarillas, entre ese umbral y 10 cm. No hay celdas rojas.

### 8.2 Comprobación adicional en vídeo

En el [vídeo de la exploración](https://youtu.be/jkASDbWPeQ8) se ven a la vez CoppeliaSim y el mapa en construcción. Usamos la configuración final y la semilla 2, con velocidades ×3 y aceleraciones ×9. Esta prueba adicional terminó a los 224.6 s simulados y se mantiene aparte de la serie E1–E15.

La suma de las correcciones angulares en valor absoluto pasó de 3.5 a 14.7 rad. A pesar de ese aumento, la precisión fue del 99.7 %, las celdas fantasma representaron el 0.1 % y la cobertura de paredes alcanzó el 98.0 %.

### 8.3 Entrega del mapa para la A3

El archivo `map.npz` conserva la rejilla de log-odds, las celdas observadas, la resolución, el origen, la trayectoria y los umbrales de clasificación. La función `a2.load_map()` recupera la rejilla, el origen y la resolución para planificar caminos.

El mapa de bits `map.png` representa el espacio libre en blanco, el ocupado en negro y el desconocido en gris. La imagen `map_traj.png` añade la trayectoria estimada. Las tres salidas corresponden a E15 a velocidad normal.

### 8.4 Comparación de las quince ejecuciones

La tabla 7 reúne las configuraciones y la tabla 8 recoge los resultados de cada recorrido. La tabla 9 permite contrastar los mapas con la escena. El número de ejecución identifica siempre el mismo ensayo en las tres tablas y en las figuras.

**Tabla 7.** Configuración por ejecución. Los pesos son los incrementos por impacto y por rayo, en ese orden.

| Prueba | Mejoras | Corrección | Semilla | Celda (cm) | Pesos | Alcance | Vuelta |
| --- | --- | --- | --- | --- | --- | --- | --- |
| E1 | 1–4 | no | 1 | 5 | 0.85 / −0.4 | 5 m | — |
| E2 | 1–4 | sí | 1 | 5 | 0.85 / −0.4 | 5 m | — |
| E3 | 1–5 | sí | 1 | 5 | 0.85 / −0.4 | 5 m | 360° |
| E4 | 1–5 | sí | 1 | 5 | 0.85 / −0.4 | 5 m | 360° |
| E5 | 1–5 | no | 1 | 5 | 0.85 / −0.4 | 5 m | 360° |
| E6 | 1–5 | sí | 1 | 10 | 0.85 / −0.4 | 5 m | 360° |
| E7 | 1–5 | sí | 1 | 5 | 1.2 / −0.6 | 5 m | 360° |
| E8 | 1–5 | sí (>5 %) | 1 | 5 | 0.85 / −0.4 | 5 m | 360° |
| E9 | 1–5 | sí | 2 | 5 | 0.85 / −0.4 | 5 m | 360° |
| E10 | 1–5 | sí | 1 | 5 | 0.85 / −0.4 | 3 m | 360° |
| E11 | 1–5 | sí | 2 | 5 | 0.85 / −0.4 | 3 m | 360° |
| E12 | 1–5 | sí | 2 | 5 | 0.85 / −0.4 | 3 m | 396° |
| E13 | 1–5 | sí | 2 | 5 | 0.85 / −0.4 | 3 m | cierre |
| E14 | 1–5 | sí | 2 | 5 | 0.85 / −0.4 | 3 m + M | cierre |
| E15 | 1–5 | sí | 2 | 5 | 0.85 / −0.4 | 3 m + F | cierre |

**Mejoras y corrección.** En E3 se usa la maniobra inicial de 90°. Desde E4 el giro puede continuar hasta 270°. La corrección combina alineación con el mapa y EKF. En E8 se exige, además, una mejora superior al 5 %.

**Alcance.** Los 5 m corresponden al propio límite del Hokuyo. Desde E10 solo marcan ocupación los impactos a menos de 3 m. M indica el margen lejano de 0.3 m. F conserva ese margen y añade la protección de celdas ocupadas y el margen cercano de 0.1 m.

**Vuelta.** La cifra en grados indica el umbral de giro acumulado. «Cierre» exige también el regreso al punto inicial. En E1 y E2 todavía no se cambiaba de pared.

**Tabla 8.** Duración, superficie observada, distancia y actividad del controlador en cada ejecución.

| Prueba | Fin | Tiempo (s) | Área (m²) | 90 % (s) | Dist. (m) | Int./ext. | Barridos corregidos |
| --- | --- | --- | --- | --- | --- | --- | --- |
| E1 | límite | 600 | 57.05 | 165 | 53.9 | — | — |
| E2 | límite | 600 | 52.01 | 80 | 53.9 | — | 1533/1536 |
| E3 | límite | 900 | 52.30 | 85 | 74.6 | 1/1 | 2207/2210 |
| E4 | límite | 900 | 52.64 | 85 | 73.8 | 1/3 | 2286/2289 |
| E5 | límite | 900 | 55.98 | 155 | 74.3 | 1/2 | — |
| E6 | límite | 900 | 54.03 | 90 | 73.7 | 1/3 | 2257/2287 |
| E7 | límite | 900 | 53.21 | 90 | 73.9 | 1/3 | 2286/2289 |
| E8 | límite | 900 | 54.62 | 95 | 74.3 | 1/2 | 12/2292 |
| E9 | límite | 900 | 51.28 | 235 | 73.0 | 0/2 | 2198/2200 |
| E10 | límite | 900 | 51.90 | 85 | 74.3 | 1/2 | 2277/2281 |
| E11 | manual | 728.55 | 50.59 | 230 | 59.0 | 0/2 | 1810/1814 |
| E12 | límite | 900 | 51.06 | 235 | 72.6 | 0/2 | 2210/2214 |
| E13 | límite | 900 | 51.20 | 235 | 74.7 | 1/1 | 2208/2212 |
| E14 | vueltas | 633.15 | 50.60 | 235 | 53.0 | 1/1 | 1547/1551 |
| E15 | vueltas | 632.8 | 50.40 | 235 | 52.9 | 1/1 | 1549/1552 |

**Fin y tiempo.** El límite fue de 600 s simulados en E1 y E2 y de 900 s desde E3. E11 se interrumpió a mano. E14 y E15 acabaron al cerrar ambos tipos de vuelta.

**Área y 90 %.** La figura 13 muestra el área conocida. Se indica cuándo alcanzó el 90 % de su valor final. La distancia procede de la trayectoria estimada.

**Int./ext. y barridos.** Se cuentan cambios de pared interiores y exteriores, y correcciones aceptadas sobre intentos de alineación. La raya indica que la función no se usó.

**Figura 13.** Área conocida frente al tiempo. Las curvas de E1 y E5, en rojo, crecen por la deriva. En E15, en negro, el área vuelve a crecer a partir de los 220 s.

**Tabla 9.** Evaluación de las ejecuciones originales contra la escena. La última columna mide la cobertura de paredes.

| Prueba | Celdas ocupadas | Precisión (%) | Fantasma (%) | Celdas fantasma | Cobertura (%) |
| --- | --- | --- | --- | --- | --- |
| E1 | 2900 | 59.6 | 35.1 | 1019 | 92.0 |
| E2 | 1905 | 93.0 | 4.6 | 87 | 95.8 |
| E3 | 2016 | 89.8 | 6.5 | 132 | 95.8 |
| E4 | 2018 | 84.9 | 11.1 | 224 | 96.5 |
| E5 | 2384 | 60.4 | 30.8 | 735 | 75.0 |
| E6 | 869 | 78.3 | 15.4 | 134 | 93.3 |
| E7 | 2057 | 80.9 | 14.0 | 288 | 92.9 |
| E8 | 2475 | 64.8 | 25.7 | 637 | 76.7 |
| E9 | 1790 | 98.2 | 0.3 | 6 | 97.4 |
| E10 | 1283 | 87.1 | 7.8 | 100 | 76.3 |
| E11 | 987 | 99.4 | 0.0 | 0 | 79.4 |
| E12 | 1190 | 92.0 | 2.9 | 35 | 80.0 |
| E13 | 1204 | 99.2 | 0.4 | 5 | 86.2 |
| E14 | 1480 | 100.0 | 0.0 | 0 | 97.6 |
| E15 | 1675 | 99.9 | 0.0 | 0 | 97.9 |

**Precisión y cobertura se complementan.** E11 y E15 terminaron sin celdas fantasma. Sin embargo, en E11 faltaba más de una quinta parte de las paredes. La parada manual y el recorrido incompleto se reflejan en su cobertura del 79.4 %, frente al 97.9 % de E15.

**Qué diferencia a E14 de E15.** Los dos mapas finales se parecen. El principal beneficio de los últimos ajustes se observa durante la construcción, cuando las paredes dejan de borrarse con tanta frecuencia. La comparación sobre los mismos datos de E14 (tabla 5) permite medirlo sin atribuir a los parámetros las pequeñas diferencias entre recorridos.

La figura 14 reúne los quince mapas en el mismo orden que las tablas. La trayectoria azul ayuda a distinguir una zona ausente porque el robot no llegó a ella de una pared que desapareció a pesar de que pasó cerca.

**Figura 14.** Mapas de E1 a E15 con la trayectoria estimada en azul, ordenados por filas y a la misma escala espacial. Cada panel corresponde a una ejecución en CoppeliaSim.

## 9. Discusión y conclusiones

### 9.1 Qué aprendimos de las pruebas

La comparación de E1 y E2 mostró que ajustar la pose en cada barrido permite superponer vueltas sucesivas. En E4 aprendimos que una trayectoria más amplia y un contorno aparentemente completo podían ocultar un 11.1 % de celdas fantasma. Contrastar el mapa con la escena y reconstruirlo sobre registros fijos permitió separar los efectos del recorrido y del modelo del sensor.

El caso de los rayos lejanos resume esa dependencia. Limitar los impactos evitaba dibujar algunas paredes fuera de lugar, pero podía borrar las que se habían situado bien. Al conservarlas recuperamos a la vez tramos del mapa y referencias para orientar los barridos siguientes.

### 9.2 Límites del sistema

**Localización.** La corrección es local. Un error mayor que la ventana de ±10 cm y ±3° entre barridos podría dejar la pose correcta fuera de la búsqueda. Tampoco detectamos necesariamente una deriva lenta. Si el robot volviera a un lugar con un mapa ya deformado, no habría un ajuste global de la trayectoria.

**Exploración.** Las cinco mejoras permiten que el robot abandone una isla y decida cuándo terminar. El seguimiento de paredes rara vez lo lleva al centro de una habitación y la pared siguiente depende de las elecciones aleatorias. Con la semilla 1, E4 y E10 dejaron sin visitar la habitación derecha. Incluso con la semilla 2, E9 agotó el giro de salida en una zona estrecha. Cerrar una vuelta de cada tipo no garantiza cubrir cualquier escena.

**Altura del sensor.** El lidar observa un plano a unos 0.31 m del suelo. De una mesa puede registrar solo las patas. Un obstáculo bajo puede quedar fuera de ese plano aunque lo detecten los sónares, situados a unos 0.21 m.

**Borrados residuales.** Aún se pierden momentáneamente celdas por rayos cercanos casi rasantes y por haces sin impacto que rozan las puntas de los tabiques. Las observaciones posteriores permiten recuperarlas. La evaluación del mapa terminado por sí sola no muestra estos cambios.

**Coste.** Con Python, simulación síncrona y el mapa en pantalla, E4 tardó 649 s reales para simular 900 s, frente a los 594 s de E5. La diferencia es de cerca del 10 %, con unos 27 ms por barrido para la corrección. Sin dibujar la vista 3D de CoppeliaSim y manteniendo activo el lidar, E15 tardó 429 s reales en simular 632.8 s.

### 9.3 Conclusión y mejoras futuras

Con los encoders y el lidar hemos construido un mapa probabilístico sin consultar la pose del simulador. Los sónares guiaron al robot durante la exploración. El mapa elegido para la A3 cubre el 97.9 % de las paredes y sitúa el 99.9 % de sus celdas ocupadas a 7.5 cm o menos de un obstáculo, sin celdas fantasma.

El siguiente paso sería dirigir la exploración hacia las fronteras entre espacio conocido y desconocido. La planificación de caminos de la A3 permitiría acercarse a ellas y emplear un mapa de costes basado en la distancia a los obstáculos.

Para recorridos más largos, un cierre global de bucles con GraphSLAM o Cartographer permitiría reajustar las poses anteriores. Incorporar los sónares con el modelo de Moravec y Elfes ampliaría la detección de obstáculos bajos.

## 10. Código externo y referencias

### 10.1 Implementación y bibliotecas

Implementamos la odometría, el EKF, la alineación de barridos, la rejilla de ocupación, el trazado de rayos y las mejoras del controlador. El apéndice C incluye el programa principal y los siete módulos que intervienen en la exploración y la construcción del mapa.

**Comunicación.** El cliente `coppeliasim-zmqremoteapi-client` y el paquete `core` del [proyecto de partida](https://github.com/jdlope/robotica) proporcionan la conexión con CoppeliaSim y el acceso al Pioneer 3-DX.

**Cálculo.** NumPy almacena la rejilla y permite calcular las actualizaciones de muchos haces a la vez. OpenCV proporciona la transformada de distancia (`cv2.distanceTransform`) para la alineación y las operaciones de lectura, escritura y visualización de imágenes. Matplotlib se utilizó para la curva de la figura 13.

**Trazado de rayos.** Consultamos la función `bresenham` del ejemplo de conversión de lidar a rejilla de [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) (A. Sakai, licencia MIT). La implementación propia utiliza DDA y operaciones vectorizadas.

Para los ensayos desarrollamos herramientas auxiliares de calibración del lidar, obtención de la vista cenital, evaluación contra la escena, reconstrucción a partir de encoders y barridos, y elaboración de tablas y figuras.

### 10.2 Referencias bibliográficas

Hess, W., Kohler, D., Rapp, H. y Andor, D. (2016). Real-time loop closure in 2D LIDAR SLAM. En *2016 IEEE International Conference on Robotics and Automation (ICRA)* (pp. 1271–1278). IEEE. <https://doi.org/10.1109/ICRA.2016.7487258>

Olson, E. B. (2009). Real-time correlative scan matching. En *2009 IEEE International Conference on Robotics and Automation* (pp. 4387–4393). IEEE. <https://doi.org/10.1109/ROBOT.2009.5152375>

Thrun, S., Burgard, W. y Fox, D. (2005). *Probabilistic robotics*. MIT Press.

## Apéndice A. Decisiones de diseño

La tabla 10 vincula cada decisión con la prueba o condición que la motivó.

**Tabla 10.** Decisiones, motivos y referencias al desarrollo y a los resultados.

| Decisión | Justificación | Evidencia |
| --- | --- | --- |
| Hokuyo para el mapa | Conserva las distancias de los haces sin impacto y permite representar el espacio libre. | Sección 2.2, tabla 1 |
| Controlador de la A1 | Se aprovecha el seguimiento de paredes y se reserva la planificación para la A3. | Sección 3.1 |
| Mejoras 1 a 4 | Arrancar lejos de una pared, variar la dirección, seguir por ambos lados y suavizar los giros. | Sección 3.1 |
| Odometría de encoders | Mide el giro real de las ruedas sin consultar la pose del simulador. | Sección 3.2 |
| Rejilla de log-odds | La probabilidad inicial es 0.5. Las observaciones sucesivas se incorporan mediante sumas. | Sección 3.3 |
| Impactos y rayos | Subir la probabilidad en el impacto y bajarla a lo largo del rayo. El recorte a ±5 permite corregir errores. | Sección 3.3 |
| Alineación y EKF | La deriva duplica paredes en E1. Al corregir la pose en E2 las observaciones se superponen. | Figura 3 |
| Mejora 5 | Cambiar de pared permite salir de la isla. El giro prolongado evita repetir la pared de E3. | Figura 4 |
| Celdas de 5 cm | Con 10 cm las paredes quedan escalonadas en E6. | Figura 6 |
| Ajustar cada barrido válido | En E8 el umbral del 5 % solo permitió 12 correcciones de 2292 intentos. | Figura 7 |
| Ocupación a menos de 3 m | Un error de orientación desplaza más los impactos lejanos. Conservarlos para alinear ayuda a fijar el rumbo. | Sección 7.1, figura 9 |
| Cierre por posición | En E11 y E12 el giro neto alcanzó el umbral antes de regresar al punto inicial. | Figura 10 |
| Margen lejano y protección | El margen de 0.3 m recupera paredes. Proteger las celdas ocupadas evita borrados por rayos rasantes lejanos. | Tabla 4 y tabla 5 |
| Margen cercano de 0.1 m | El 72.7 % de los borrados por rayos cercanos ocurría a menos de 10 cm del impacto. | Sección 7.4, tabla 5 |
| Parada automática | Exigir una vuelta interior y otra exterior evita depender de una duración prefijada. | Sección 7.5, tabla 8 |
| Array e imagen | La rejilla conserva los datos para la A3 y la imagen permite revisar el resultado. | Sección 8.3 |

## Apéndice B. Parámetros

La tabla 11 recoge los valores del mapa y de la corrección de la pose. La tabla 12 reúne los del controlador y las opciones de ejecución. Las opciones de línea de comandos se indican entre paréntesis junto a la constante correspondiente.

**Tabla 11.** Mapa de ocupación, alineación de barridos y filtro de Kalman.

| Parámetro | Valor | Constante u opción |
| --- | --- | --- |
| Celda del mapa | 0.05 m | `MAP_RESOLUTION`<br>(`--res`) |
| Incrementos por impacto y por rayo, y recorte | 0.85 / −0.4 / ±5 | `L_OCC` (`--l-occ`)<br>`L_FREE` (`--l-free`)<br>`L_MIN` / `L_MAX` |
| Umbrales libre y ocupado | $p < 0.35$ / $p > 0.65$ | `FREE_PROB`<br>`OCC_PROB` |
| Integración de un barrido | > 5 cm o > 3° | `SCAN_MIN_MOVE`<br>`SCAN_MIN_TURN` |
| Límite para marcar ocupado | < 3 m | `OCC_MAX_RANGE`<br>(`--occ-max-range`) |
| Margen antes del impacto cercano / lejano | 0.1 m / 0.3 m | `HIT_FREE_MARGIN` (`--hit-margin`)<br>`FAR_HIT_FREE_MARGIN` (`--far-margin`) |
| Proteger ocupadas de rayos lejanos | sí | `FAR_HIT_KEEP_OCCUPIED`<br>(`--far-keep-occupied`) |
| Rejilla gruesa | ±10 cm cada 2.5 cm y ±3° cada 0.5° | `MATCH_XY_SPAN`<br>`MATCH_XY_STEP`<br>`MATCH_TH_SPAN`<br>`MATCH_TH_STEP` |
| Rejilla fina | pasos de 0.5 cm y 0.1° | `MATCH_FINE_XY_STEP`<br>`MATCH_FINE_TH_STEP` |
| Desviación / puntuación mínima / impactos | 5 cm / 0.3 / ≤ 240 | `MATCH_SIGMA`<br>`MATCH_MIN_SCORE`<br>`MATCH_MAX_POINTS` |
| Datos mínimos para alinear | 200 celdas ocupadas / 50 impactos | `MATCH_MIN_OCCUPIED`<br>`MATCH_MIN_HITS` |
| Mejora mínima exigida | 0 (5 % en E8) | `MATCH_MIN_GAIN`<br>(`--match-min-gain`) |
| Ruido de rueda y desviaciones de la medida del EKF | 0.002 rad²/rad / (3 cm, 3 cm, 0.02 rad) | `EKF_WHEEL_NOISE`<br>`EKF_MEASUREMENT_STD` |
| Corrección de deriva | activada | `--correct`<br>`--no-correct` |

El límite de 3 m se aplica al actualizar la ocupación. El Hokuyo mantiene su alcance de 5 m para la alineación. Las desviaciones de la medida del EKF se expresan en el orden de las dos coordenadas y la orientación.

**Tabla 12.** Seguimiento de paredes, cambios de estado y condiciones de ejecución.

| Parámetro | Valor | Constante u opción |
| --- | --- | --- |
| Distancia a la pared (A1) | 0.25 m | `wall_follow_left()` |
| Velocidad en AVANZAR | 0.15 m/s | `FORWARD_SPEED` |
| Giro al vagar / intervalo | ±0.3 rad/s / 2–5 s | `WANDER_TURN_MAX`<br>`WANDER_PERIOD` |
| Pared encontrada (delante / lateral) | < 0.5 m / < 0.25 m | `WALL_FOUND_FRONT`<br>`WALL_FOUND_SIDE` |
| Aceleración máxima lineal / angular | 0.3 m/s² / 1.5 rad/s² | `MAX_LINEAR_ACCEL`<br>`MAX_ANGULAR_ACCEL` |
| Alejamiento / regreso / giro mínimo / cambio forzado | > 1 m / < 0.5 m / ≥ 270° / ≥ 720° | `WALL_LOOP_LEAVE`<br>`WALL_LOOP_CLOSE`<br>`WALL_LOOP_MIN_TURN`<br>`WALL_LOOP_MAX_TURN`<br>(`--loop-closure`) |
| Vuelta solo por giro, sin cierre por posición | 360° (396° en E12) | `WALL_LOOP_TURN`<br>(`--no-loop-closure`, `--wall-loop-turn`) |
| Fin al cerrar una vuelta interior y otra exterior | activado | `--stop-after-loops` |
| Giro de salida mínimo / máximo | 90° / 270° | `WALL_EXIT_TURN`<br>`WALL_EXIT_MAX_TURN` |
| Velocidad de giro / tiempo sin detectar los lados | 0.6 rad/s / 4 s | `WALL_EXIT_SPEED`<br>`WALL_EXIT_CLEAR` |
| Semilla del azar (vagar) | 1 o 2 (2 en E15) | `--seed` |
| Tiempo máximo de simulación | 600 o 900 s | `--max-time` |
| Factor de velocidad | 1 (3 en el vídeo) | `SPEED_SCALE`<br>(`--speed-scale`) |

El umbral de giro de 360° o 396° corresponde a las variantes anteriores al cierre por posición. En la configuración definitiva se comprueba la distancia al punto de inicio junto con el giro neto. Los cambios forzados a los 720° se excluyen del criterio de parada.

Las velocidades y los tiempos del controlador corresponden al factor 1 de E1–E15. Para el vídeo se aplicó un factor 3 a las velocidades y se aceleró en la misma proporción el reloj interno del controlador.

## Apéndice C. Código fuente

Se incluye primero el programa principal y después los siete módulos de control, parámetros, odometría, alineación, lectura del lidar, actualización de la rejilla y almacenamiento del mapa.

#### C.1  a2_mapping.py

[scripts/a2_mapping.py](../scripts/a2_mapping.py)

#### C.2  controller.py

[a2/controller.py](../a2/controller.py)

#### C.3  params.py

[a2/params.py](../a2/params.py)

#### C.4  odometry.py

[a2/odometry.py](../a2/odometry.py)

#### C.5  scan_matching.py

[a2/scan_matching.py](../a2/scan_matching.py)

#### C.6  lidar.py

[a2/lidar.py](../a2/lidar.py)

#### C.7  occupancy_grid.py

[a2/occupancy_grid.py](../a2/occupancy_grid.py)

#### C.8  map_io.py

[a2/map_io.py](../a2/map_io.py)
