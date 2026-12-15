# Decisiones de pruebas-esp32

<!-- Movido desde CLAUDE.md (2026-10-22), sin cambios de texto. -->

- PlatformIO + Arduino core 2.0.17, placa `esp32-s3-devkitc-1` con N16R8 (`qio_opi`, 16 MB).
- Driver `MPU9250` propio, compartido por `symlink://` (no se copia).
- micro-ROS Agent (Jazzy) compilado desde el código fuente en `~/microros_ws`: no hay paquete apt.
- Publisher reliable con timeout de 10 ms. No se publica sin hora sincronizada. DLPF de 20 Hz contra el aliasing.
- Solo orientación: la posición no se integra del acelerómetro porque deriva. La altura necesita otro sensor.
- `autoRebuildAutocompleteIndex: false` en el workspace, para que VS Code no rompa el build de micro-ROS.
- WiFi: `AGENT_IP` fija en `include/wifi_config.h` (no versionado); cambiar de PC o de IP exige recompilar `-e wifi`.
- Roles: en modo normal Codex solo revisa (`codex exec --sandbox read-only`). Si el límite semanal de Claude Code se agota, Codex puede editar y hacer commits (modo respaldo) hasta que se reinicie. Ver "Roles" y "Continuidad entre agentes" en `AGENTS.md`: revisar `git log` antes de asumir continuidad de contexto.
  (Desde 2026-10-22 "Roles" y "Continuidad entre agentes" están en `CLAUDE.md` y `notas/FLUJO.md`;
  `AGENTS.md` es un symlink a `CLAUDE.md`.)

## Decisiones que están dentro de la bitácora (copiadas de `BITACORA.md`)

- GPS: `05-gps-ros2 -e serial` no se probó: se decidió usar solo WiFi. La protoboard daba falsos contactos: el GPS va conectado directo a la S3.
- J1: **decisión del usuario (2026-10-02): rango −45° (horario) / +135° (antihorario) desde el cero al costado** (no los ±75° de la E4); `ie`/`is` deshabilitados porque invertirían los límites asimétricos.
- J1 (`12`, 2026-10-30): **cero al frente del robot, rango −30° (hacia el mástil de la visión, choca a −38°) / +90°**, decisión del usuario (reemplaza la de arriba en `12` y `17`; `10` sigue con la vieja). Velocidad máxima 30 °/s (el usuario no quiso subirla).
- Brazo (2026-10-30, noche): **el cero de J1, J2 y J3 es la pose con los tres finales de carrera apretados**, + = alejarse de cada uno (reemplaza el cero al frente de J1 de esa mañana). J1 0–118°, J2 0–97°, J3 0–113° y la franja del cuatro barras `q2 − 25° ≤ q3 ≤ q2 + 7,5°`. Un solo final de carrera por articulación (el homing da la referencia; el otro lado, límites de software).
- J2 y J3 se controlan **juntas** (`19`): una activa y la otra sostenida por su lazo; después, movimientos coordinados (llegan juntas; la franja es convexa, así el camino recto queda adentro). `13`/`14` quedan como historia.
- `17`: la barra de J3 al revés (arriba = el codo sube) a pedido del usuario; J1 frena con rampa al soltar; joystick desde el celular con `--host 0.0.0.0` solo en una red de confianza.
- J1: Kalman probado offline y descartado; Ki 4 en vez del diseño (8,44) por el juego de la correa.
- J3 (5840): PWM a 1 kHz (rinde 2-3 veces más que a 20 kHz con el IBT-2); feedforward asimétrico con compensación de gravedad; rango de trabajo −12° a +25° (límite de arriba bajado a +28°).
- J2 (5840 en el IBT-2): `FRENO_EN_REPOSO = true` (el sin fin no se autobloquea con el peso); dither ±3 % (la mejor prueba).
- `10` (2026-10-10): sale el L298N y el encoder 38S6G5; los tres motores pasan a 36-555 con encoder SCX-555, un IBT-2 por articulación, EN común en el GPIO 23.
- `12`–`14` (2026-10-20): J1 con `FRENO_EN_REPOSO = true` (con el EN común, rueda libre suelta J2/J3); **VCC de los IBT-2 del brazo a 5 V, decisión del usuario**; si uno falla en `dg` o en el paso 0, probar ese con VCC a 3V3.
- `12` (2026-10-26): J1 sigue a **20 kHz** aunque a 1 kHz arranca con la mitad del duty (10 % contra 20 %): no chilla y zona muerta, arranque y ganancias están medidos a 20 kHz. J2/J3 (`13`, `14`, `17`) a 1 kHz: a 20 kHz J2 no arrancaba con menos de 40 %.
- `19` (2026-10-31): **J2 y J3 a 20 kHz, decisión del usuario** (reemplaza el 1 kHz de `13`/`14` en `19`): con la
  fuente a la bornera, J2 va y sostiene bien a 20 kHz (error ≤ 0,20°, duty de sostener estable) y no pita; el 40 %
  del 26/10 fue con la fuente por el adaptador XT60 de contacto malo. Zona muerta y arranque, a medir de nuevo a 20 kHz.
- `19`/`20` (2026-10-31): plan de 6 fases para preparar el test de repetibilidad estilo ISO 9283. **Freno dentro de
  la banda (`fb`) prendido por defecto** (al llegar, duty 0: quieto y sin ruido); **modelo de gravedad (`gm`) apagado**
  (a 20 kHz la fricción sostiene el brazo y el modelo empeoraba J2). Homing siempre despacio y desde el mismo lado,
  cero en el flanco (el golpe giraba los finales de carrera).
- `20` (2026-10-31): carpeta nueva **`20-brazo-coordinado`** para el control conjunto (19 queda como banco de
  pruebas); **J1 entra con su homing** (orden J3 → J2 → J1); el mismo controlador para las tres
  (`lib/Articulacion`); **llegada siempre con el ángulo creciendo** (+) en las tres; **J1 0–90° PROVISORIO** hasta
  medirlo con el brazo estirado; **J1 se autobloquea** (al llegar frena, como `12`); la **zona prohibida** (la caja)
  queda para después; el test de repetibilidad, primero en el plano J2–J3 con J1 en su cero.
- `20` (2026-10-31, tarde): **precisión antes que velocidad** (pedido del usuario). En `mv` todas las que se mueven
  llegan con la aproximación desde abajo (también las que suben); el sostener arranca del duty que sostiene el peso
  (medio del feedforward), no del duty con que venía; J3 con `tolPos` 0,15° (J2 vuelve a 0,3°: con 0,15° repetía
  peor); `khi` queda en 8. El perfil sigue quíntico (más suave que un trapecio).
- `17` (2026-10-26): joystick en lazo abierto (el joystick da el duty) y freno al soltar, nunca rueda libre; puente en Python porque Firefox no tiene Web Serial; cero donde está el brazo al abrir el puente (lo pidió el usuario).
- El firmware del robot vive en `~/Documentos/recolector_de_frutas`; `09-brazo-control` se movió allá (2026-09-27) y los arreglos de los drivers para el robot se hacen allá.
- `20` (2026-11-04): con la manivela de J3 de 95 mm, **borde de arriba de la franja con una tabla** (J2 → J3 máx,
  interpolada) en lugar de un ancho fijo; los puntos donde J3 arrastra a J2 sin margen y donde se traba con 2°;
  `MARGEN_FRANJA` 1°. `mv` en **dos tramos** por un punto intermedio cuando la recta sale de la franja (decisión del
  usuario: "hacelo con la tabla"). J2/J3 vuelven a los engranajes helicoidales (las correas se probaron y se sacaron).
- `20` (2026-11-04, noche): **homing sin límite de búsqueda** (pedido del usuario: bajar el brazo con `h` desde donde
  quedó); quedan el corte por trabada y el recorrido máximo. J1 (autobloqueo) da por llegada al **cruzar** el destino
  (frena sin invertir). "Sin cuentas" de J2/J3 a 60 %.


## 2026-11-05 — Juego de J2/J3: por software, sin cambios mecánicos

- J3 tiene ~25–30° de juego en el antebrazo (un diente entre el piñón de 15 y el engranaje de 75, multiplicado por el
  cuatro barras) y J2 algunos grados. El usuario no puede cambiar la mecánica: se compensa por software. El peso apoya
  el juego siempre del mismo lado en las poses quietas (repetibilidad 0,05–0,18°), así que la posición de la punta se
  calibra con mediciones (video o, mejor, las cámaras estéreo del robot) y el final del agarre se corrige con la visión.
  Se trabaja con q3 − q2 ≥ −25° (más abajo J3 no queda firme) y llegando siempre desde abajo.
- La escala de J2 (1,170° reales por grado del encoder: reductora ~120:1, no 139:1) **no se cambió en el firmware**:
  las ganancias, la franja y los límites están afinados en grados de encoder; la conversión va en la cinemática
  hasta decidir lo contrario.

## 2026-11-05 (noche) — Dos bordes de abajo de la franja; la punta en mm desde Python

- **Destinos con q3 − q2 ≥ −25°, camino y freno con −49°.** −49° es el límite mecánico (el hombro no sube más con el
  codo atrás); −25° es de firmeza (más abajo J3 no queda quieta). Por eso `Q2_MENOS_Q3_DESTINO` (25) vale solo donde
  J2/J3 quedan sostenidas (`mv`, `j`, joystick) y `Q2_MENOS_Q3_MAX` (49) sigue para el camino del `mv`, su intermedio,
  el homing y el freno de seguridad: pasar por ahí moviéndose no es problema y achicar todo daba cortes nuevos.
- **`mx x y z` en Python (`tools/punta.py`), no en el firmware.** El firmware no conoce la caja ni el modelo de la
  punta; el script revisa los choques en todo el camino (para cualquier J1 entre la de partida y la de llegada) y
  manda `mv`. Sin flashear, la repetibilidad medida sigue valiendo, y es lo que va a usar el puente de la Pi con las
  cámaras. Pasarlo al firmware solo si hace falta la punta en recta. Con `mv` a mano no hay protección contra la caja.
- **Franja cargada desde las anotaciones del joystick (2026-11-10 noche):** **A** (J2 se corre sola) sin margen, **T**
  (traba mecánica) con medido − 2°, **L** (llegó sin nada) con lo alcanzado, que es seguro aunque el borde esté más
  arriba. Las tablas tienen que crecer con q2 (el firmware las invierte para el joystick y `j`): si una medición nueva
  contradice una vieja, se descarta la vieja en vez de mezclarlas. El borde de abajo es tabla **más** las rectas
  (`q2 − 49` camino, `q2 − 25` destinos): manda la más alta.
- **Pose del homing en 3 / 6 / 3 (pedido del usuario, 10/11 noche):** J2 lo más recogida posible con J3 en 3°. J3
  retrocede cuando J2 pasa 5° subiendo, no cuando J2 queda firme (la espera de "firme" era la que tardaba).
- **Caja en el firmware como regla empírica, no con el modelo (2026-11-11):** con J1 ≥ `CAJA_J1_MIN`, J3 máximo según
  J2 (tabla). La tabla sale del modelo porque es una regla de altura y la altura la acierta; desde qué J1 rige sale
  de lo visto en el brazo (55,6 − 2°), porque en el costado el modelo se equivoca ~5 cm. Más conservadora que el
  modelo: no deja bajar la muñeca por delante del borde con J1 al frente. Con la cinemática recalibrada, se puede
  pasar a una regla con el modelo (sobre la tapa o delante).
- **Marco del robot en `cinematica.py` (2026-11-11):** x hacia la derecha del robot (visto desde arriba con el
  frente adelante), y hacia el frente (ultrasonidos), z arriba, origen en el eje de J1 a la altura de la tapa. J1 está
  a la izquierda: el 0 real de J1 apunta a −x y 90° al frente. Hasta el 11/11 el marco estaba espejado (J1 a la
  derecha); se corrigió para que las coordenadas coincidan con el robot y el croquis de la tapa.
- **Calibración de la punta con video de frente (2026-11-11):** con la cámara inclinada se rectifica la imagen con el
  punto de fuga de las verticales antes de medir; escala por el codo (350,22 mm) y hombro por el círculo de la
  manivela. El modelo empírico (ángulos en q2, q3) se rehace con cada cambio mecánico de J2/J3.
- **Agarre de frente (2026-11-11, pedido del usuario):** la pinza llega y sale siempre de frente y horizontal: primero
  J2/J3 a la pose del punto previo (10 cm antes, misma altura) con J1 donde está y la punta no más lejos que ese punto;
  después J1 sola; al final un mv hacia afuera con J1 quieta. Nunca girar J1 con el brazo estirado cerca del objeto.
- **Velocidad de los mv (2026-11-11):** la aproximación final de J2/J3 se queda en 2 °/s (a 4 °/s J3 se pasa y se
  traba al corregir bajando); lo que se acelera es el recorrido (`vel 0.75`) y el asentamiento (0,5 s).
- **Teleop por ROS 2 + micro-ROS, no serie directo (2026-11-11, usuario):** el brazo usa el firmware 20 en el env
  `ros` y la misma línea de comandos por `/brazo/comando` (sin un protocolo nuevo); la base, el firmware `ros` del
  robot. La página manda como mucho un pedido en vuelo por joystick (siempre el último valor), con HTTP/1.1
  keep-alive: con una conexión por pedido y sin esperar las respuestas, la cola llegaba a 20 s.
- **TF cámara → brazo geométrica; el radio del limón, en la misión (2026-11-12):** la visión da la cara del limón y
  la misión ya la pasa al centro (`centro_desde_superficie`, `radio_limon` 0,03 m). El ajuste corre los puntos de la
  cámara ese mismo radio antes de Kabsch, así la TF no absorbe el radio (que depende del limón) y no se suma dos
  veces. Si el limón de la demo es de otro tamaño, se cambia `radio_limon`, no la TF.
- **Un solo arbolito en el aula, encontrado con marcas ArUco; el GPS solo para la rúbrica (2026-11-13, usuario):** el
  profesor acepta un árbol en cualquier lugar del aula y marcas. El UP501 tiene ±20 m y la parada pide ±5 cm: el GPS
  queda para la zona de trabajo, el registro y `robot_localization`. Marcas DICT_4X4_50 de 15 cm (se ven de ~0,9 a
  ~4 m), una por cara de la maceta (ID = parada); lejos guía la marca, los últimos ~50 cm la odometría y el agarre los
  limones (en la parada la marca queda cortada y subirla taparía los limones bajos y la pinza).
- **Dos calibraciones de la cámara (2026-11-13):** la del brazo (12/11, `ajuste_camara.py`) para el agarre (< 70 cm;
  compensa con 14° el error en z del modelo de la punta) y una de navegación con la marca en el piso
  (`27/resultados/tf_navegacion.json`, ~3 cm a 1–2 m). Se unifican cuando el modelo de la punta sea bueno en z.
- **Giros con el giróscopo, distancia con las ruedas (2026-11-13, usuario):** medido en el piso: recto < 1 % con las
  ruedas; en los giros en el lugar las ruedas se pasan ~2° cada 90° (patinan) y el giróscopo acierta (~±1°). Frenado
  proporcional cerca del objetivo (a 0,5 rad/s sin él se pasaba 6°). `25-teleop-pi/tools/movimiento.py`.
- **Parada del agarre (2026-11-13):** tronco a 70 cm a la izquierda de J1 y 15 cm adelante, con la marca de frente;
  sale de la simulación de `26` (la más tolerante a ±5 cm: ≥ 86 % con 4 paradas) y se validó agarrando.
- **Seguridad de la base solo con el HC-SR04 del medio (2026-11-18, usuario):** los de las esquinas siguen publicando
  `/range/izq|der` sin frenar. Para la recolección actual (marca + odometría) no hacen falta; si se agrega esquivar al
  buscar, elegir la regla (más cercano de los tres, que corten el giro hacia su lado, o umbral más corto).
- **Soltar el limón en una canasta sobre la tapa (2026-11-18, usuario):** con el brazo plegado (J1 130, J2 46,7,
  J3 80), no en una boca en voladizo. J1 pasa de 115 solo plegado (estirado choca con el soporte de la visión; el
  usuario: a 130 plegado no topa).
- **Pinza con el servo RDS3218 (2026-11-18, usuario):** el MG996R vibraba mucho; abierta 500 µs, cerrada 1200.
- **Velocidad de los `mv` al máximo (2026-11-18, usuario):** `vel 1 4 0.5` por defecto; los puntos intermedios van
  "de paso" (`mvp`), solo el final de cada camino espera a quedar firme.
- **Cosechar de a un limón, midiendo de nuevo cada vez (2026-11-18):** el árbol se mueve al arrancar cada limón y la
  visión da una posición por vez; se mide desde la canasta (el brazo fuera de la vista), sin tiempo extra.
- **Desprender el limón: tirar 2 cm, girar la muñeca 90° y arrastrar con J1 5° (2026-11-18, usuario);** después, directo
  a la canasta sin pasar por el reposo.
- **Ajuste fino: por dirección, el modelo que mejor acierta con puntos que no usó (2026-11-18):** con 9 puntos solo el
  costado según el lado de la imagen; corregir todo empeoraba (sobreajuste).
- **Un solo banderín ArUco en vez de 4 marcas en la maceta (2026-11-19, usuario):** ambiente controlado; la pose de
  una marca (posición + hacia dónde mira) más el desplazamiento al árbol medido con cinta alcanza para la parada 1;
  las demás con la odometría. La posición guardada solo sirve para llegar: el agarre lo corrige la visión estéreo.
- **GPS (UP501 o del celular) solo para la rúbrica (2026-11-19):** metros de error y sin fix en el aula; navegar con
  encoders + giróscopo + banderín.
- **Desprender subiendo con la rama (2026-11-19, usuario):** después de cerrar, subir 5 cm y retroceder 5 cm hacia el
  robot antes de girar la muñeca (limones colgados con ramas falsas); si no hay plan, menos subida, hasta el tirón
  viejo (2 cm sin subir): el limón se cosecha igual.
- **Cosechar los limones que se pueda (2026-11-19, usuario):** la visión publica todos; se prueba el más cercano a J1
  con plan, se descartan los sin plan o que fallan 2 veces, en vez de parar con el de mayor confianza.

## 2026-11-21 — Recolección desde la app (Arturito) y lo que la rodea

- **La app y el puente de Mathias viven en `recolector_de_frutas/app/`** (software del robot, no una prueba de un
  componente). Las copias de los repos que traía se borraron (eran versiones viejas, sin cambios propios).
- **Cero de la recolección = pose de la base respecto del limón más cercano** (pedido del usuario), no la marca ArUco.
  Se marca "usado" al cosechar ese limón y se borra si una medición falla, para no reutilizar uno viejo.
- **Cosechar con el limón a 50–55 cm de J1** (a 57–58 la pinza quedó 3 cm corta; a < ~50 `punta.py` no entra de frente
  desde 10 cm): sin moverse si ya está; si no, acercarse en su dirección hasta 53,5 cm; **nunca retroceder** para
  acercarse (atrás no hay sensores). La vuelta al cero sí retrocede, desandando por la odometría a ≤ 6 cm/s.
- **Agarre 2 cm más arriba en el puente** (`GRASP_RAISE_MM`), sin tocar `punta.py` para que `recolectar.py` no cambie.
- **Planificadores de `punta.py` en un proceso aparte** (en un hilo acaparaban el intérprete del puente y la sesión de la
  base se cortaba por estado "vencido").
- **WROOM con el firmware micro-ROS (`ros`) actual del 20** para la app; el serie queda respaldado en `~/firmware/`.
- **Detector v4** (Optuna, 640 px) en lugar del v3: elimina el falso limón sobre el metal; cuesta ~2× de CPU.
- **Pi con la fuente oficial de 27 W**: con la powerbank se reiniciaba por bajo voltaje.

## 2026-12-05 — ACS712 de la pinza: on/off por diferencia, sin mover cables

- **El sensor es un on/off "¿agarró?", no un control de fuerza** (pedido del usuario: limón de utilería, agarre de
  siempre `pz c` = 27°). Con limón el servo queda trabado (~4,5 A); sin limón ~0 A. Se descartó frenar y aflojar.
- **Medir por diferencia** (I cerrada − I abierta justo antes de cerrar), umbrales > 2 A sí / < 1 A no: el ADC2 del
  GPIO 15 se corre ~480 mV (≈ 11 A) según la línea DTR del CH340, y así el cero no importa.
- **Queda en el GPIO 15** (el usuario no quiere recablear); el arreglo de fondo sería un pin ADC1 (GPIO 33, moviendo
  el final de J2 al 5). VCC del sensor a 5 V (VIN), no al riel de 6 V (es ratiométrico).
- **La integración va en `recolector_de_frutas`** (firmware del brazo y recolección): empezar por confirmar al cerrar
  y reintentar si no agarró; después, detectar que el limón se suelta tras el tirón (la corriente cae de ~4,5 a ~0).
