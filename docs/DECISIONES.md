# Decisiones del proyecto

Movido de `CLAUDE.md` §6 el 22/10. Las de hardware y conexionado también en `CONEXIONES.md` (Decisiones de esta propuesta).

- Limón aunque no figura en la guía R2: aprobado por el profesor.
- Base: frente = parte ancha (brazo), atrás = parte angosta (ruedas de tracción). 3 bumpers, sin trasero.
- Pi 5 arriba con las cámaras (no hay cable CSI largo): bajan USB a los ESP32 y el power bank va arriba, al lado de la Pi.
- Configuración RRR (opción 6 de la tabla R1); pinza con agarre + tracción + giro en vez de succión (aprobado por
  el profesor, 28/09).
- Medidas del brazo vigentes: las de la E4; motor de J1 = 36GP-555 160 rpm (el DC 895 de 2700 rpm fue un error de compra).
- Un ESP32 por subsistema y lazos cerrados en los ESP32: la Pi solo manda consignas y cada placa se detiene sola.
- Control en cascada posición → velocidad, porque la E5 identificó modelos de velocidad.
- Seguridad de la base decidida en la S3 (seta NC, vuelco, bumpers, distancia, watchdog), sin depender de la Pi.
- Armado por sesión en micro-ROS, para que un nodo que siga publicando no mueva el robot al reconectar.
- Cualquier nodo de ROS 2 en la misma LAN que la Pi ve y comanda los ESP32 reales (dominio 0): la simulación va
  aislada con `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`; con el robot real, no dejar agentes corriendo con el brazo
  armado si no se usa.
- EN común de tracción y GPS en la Pi (luz y buzzer, cuando vuelvan, también: GPIO 17 y 27): la S3 solo tiene libre el GPIO 40 (reservado para un 4.º bumper).
  GPS a la Pi (30/09) para dar un TRIG a cada HC-SR04: los 3 miran al frente y con TRIG común se pisaban los ecos.
- Videos (~500 MB) y artículos de terceros fuera de git.
- Cámaras (hallazgos de la simulación, valen para el robot real): el estéreo tiene una zona ciega a la izquierda de la
  imagen izquierda (42 % con la calibración vieja de la simulación; ~25 % con la del soporte rígido) y el brazo en reposo no puede quedar entre
  las cámaras y la fila. Con el brazo sobre el eje (29/09): mástil adelante a la derecha, cámara a 0,85 m mirando 94°
  a la izquierda y 28° abajo (del lado izquierdo quedaba tan cerca de la fila que ningún ángulo veía los 3 limones de
  un árbol), y reposo q = (75°, 94°, -50°) (provisorio, 18/10; antes 110°/-30°; con la cámara real la pinza en reposo se asoma hasta u ≈ 200 px, un poco fuera de la zona ciega: bitácora 17-18/10), girado a la izquierda: J1 no cruza el mástil (girado a la derecha lo
  atravesaba al ir al limón).
- Cámaras en el robot real (12/11): mástil adelante a la derecha, mirando a la izquierda (el limonero va a la
  izquierda), horizontales a ~58,7 cm del piso (no 0,85 m / 28° como en la simulación). La calibración estéreo se
  hace con el robot sobre una mesa (para cubrir el borde de abajo de la imagen parado) y los ensayos de distancia
  y cámara → brazo, en el piso.
- Simulación: brazo por velocidad (`JointController`, velocidad del perfil + corrección) y `/joint_states` a 50 Hz;
  con `JointPositionController` + `use_velocity_commands` el brazo temblaba (Gazebo va a la consigna en un paso).
- Simulación: no reentrenar YOLO con imágenes de Gazebo (arruinaría el modelo para los limones reales).
- Detector (28/10): una sola clase `limon` entrenada solo con limones verdes (el robot cosecha verdes); la madurez
  (B3) se decide por **tamaño** con el estéreo, no con clases de color: las NoIR corren el color y los datasets de
  Roboflow etiquetan colores distintos. Imágenes con limones de clases descartadas se sacan enteras.
- **Demo con un arbolito y marcas ArUco, GPS solo para la rúbrica (13/11, usuario; detalle en
  `pruebas-esp32/notas/DECISIONES.md`):** el profesor acepta un árbol en el aula y marcas; la parada pide ±5 cm y el
  UP501 da ±20 m. Giros con el giróscopo y distancia con las ruedas (las ruedas se pasan ~2° cada 90°).
- **Celular como sensor de navegación: no por ahora (17/11):** no mejora la parada (±5 cm), el magnetómetro sufre
  junto a los motores y H2/H3 lo dejan en zona gris. Se reconsidera solo si sobra tiempo y la cátedra lo acepta.
- **Plan hasta la demo del 27/11 (17/11, usuario):** prioridad a la demo con el arbolito (BUSCAR, RODEAR, soltar,
  seguridad) y a pasarla a ROS; afuera la hilera, el EKF, la app nueva y las métricas detalladas.

- **Seguridad de la base (18/11, usuario):** solo el HC-SR04 del medio frena (tope lineal 50 → 20 cm); los de las
  esquinas solo publican. Bumpers, seta y vuelco enclavan hasta `r`.
- **Soltar el limón en una canasta sobre la tapa (18/11, usuario)**, con la pose plegada del brazo (J1 hasta 130).
  Pinza con el servo RDS3218 (el MG996R vibraba): abierta 500 µs, cerrada 1200.
- **Banderín único (19/11; detalle en `pruebas-esp32/notas/DECISIONES.md`):** una sola marca alcanza para ubicar el
  árbol (la pose da posición y rumbo); los limones se agarran siempre con la visión. Meta: cosecha con navegación el 27/11.
- **Demo afuera con un banderín y una hilera de 2-3 arbolitos (19/11, usuario):** reemplaza "un arbolito en el aula
  con 4 marcas"; ida por un lado y vuelta por el otro (vuelta en U antihoraria), el árbol siempre a la izquierda.
  En Gazebo: `mundo:=arbolitos`; navegación dentro de `nodo_mision` (`navegacion:=true`) para compartir con la misión
  cuándo la base está quieta (con un nodo aparte había una carrera entre APROXIMAR y el arranque de la base).
- **Simulación de la demo (19/11):** limones solo hasta 52 cm (usuario; el brazo simulado no llega más arriba por
  `Q3_LIM`, provisorio); cámara de navegación real en el urdf como `camara:=nav` (la v1 queda para la hilera);
  reposo del brazo J1 = 0° en ese mundo (a 75° la pinza tapa la cámara; el real espera sobre la canasta).
- **Seta y vuelco sin enclavar, sin `r` (21/11, usuario):** reemplaza "enclavan hasta `r`". Duran lo que dura la
  causa (vuelco con 3° de histéresis: entra a 25°, sale bajo 22°). Para que el robot no arranque solo al soltar la
  seta: el firmware anula el comando en curso y la capa ROS desarma la base (hace falta un `armar` nuevo; el puente
  lo manda al abrir cada sesión). Las fallas de rueda, que borraba `r`, ahora las borra `s`. La seta sigue cortando
  los 12 V por hardware (bloque A).
- **Homing desde la app con 1 s de tolerancia (21/11):** el puente corta el homing si pasa más de 1 s sin aviso de
  la app (los demás mandos siguen con 0,22 s); el homing lo hace el firmware a 1,5–5 °/s.
- **Ajuste fino del agarre solo con los puntos del 21/11** (detector v4); los 9 del 18/11 (v3) en `resultados/ajuste_viejo/`.
- **Cero de la recolección aproximado (21/11):** solo orienta el acercamiento (3,8 s, ≥ 2 lecturas, ≤ 30 mm); la
  medición que decide el agarre es la de al llegar (8 s, estricta). Si al llegar el limón no está donde se esperaba,
  se cosecha según esa medición siempre que el planificador dé agarre (pedido del usuario).
- **Modo Recolector (21/11, usuario):** cosecha desde donde está, sin mover la base ni necesitar cero; la lista del
  escaneo de 3 s vale solo para esa pose. Sin verificación final con la visión (pedido del usuario).
- **Visión a pedido apagando el grupo entero (22/11):** congelar los procesos con SIGSTOP dejó a la cámara izquierda
  sin publicar (Fast DDS por memoria compartida); se apaga y se relanza `start_limon.sh` (~21 s) con 30 s de margen
  sin pedido. A elección del usuario entre eso y "siempre encendida".
- **Profundidad (22/11):** el tamaño conocido del limón no se adopta por ahora (no cambió ninguna elección en las
  grabaciones); el candidato es el rechazo por pocos píxeles válidos. Esperando autorización del usuario.
- **Tablet por Tailscale (23/11):** el mando y la misión aceptan `127.0.0.1` (túnel USB) o `100.64.0.0/10`
  (Tailscale: cifrado, solo dispositivos de la cuenta); cualquier otra red, como la del lab, sigue rechazada.
- **Reset automático de la S3 solo si está en bootloader (23/11, OK del usuario):** excepción a "apagar los 12 V
  antes de resetear": en bootloader la S3 no controla los IBT-2, así que reiniciarla no agrega riesgo; si corre su
  firmware, `arrancar_pi.sh` no la toca. La costumbre sigue siendo prender la Pi con los 12 V apagados.
- **Mando manual como `teleop.html` (23/11, pedido del usuario):** brazo hasta 1 rad/s (60 % por defecto) y giro de
  la base hasta 1 rad/s (antes 0,15 y 0,15).

## 2026-11-25
- **Rodear árbol es una tarea aparte** (no una opción del Recolector), pedido del usuario: el Recolector queda para una
  estación. Paradas antihorario (árbol del lado del brazo), 1–4 según el espacio, y siempre vuelve al primer escaneo
  (con < 4, por donde vino y mirando hacia adelante: atrás no hay sensores).
- **Un limón que no se ve al medir no se agarra** (antes se agarraba con la posición guardada): pedido del usuario.
- **Prioridad del puente sobre la visión** (nice 0 / 5 / 10) en vez de apagar la visión durante la cosecha: apagarla
  y prenderla cuesta ~21 s y carga la Pi.
- **La batería se corrige en el puente** (× 0,959) y no en el firmware antes de la demo, para no reflashear la S3.
- **J1 sale de la canasta con el joystick** en vez de subir el despegue o el tiempo "sin cuentas" del firmware 20 (sin
  reflashear antes de la demo); no se bajan los plazos de supervisión del mando por el teléfono lento.

## 2026-11-27
- **J1 pasa de la correa GT2 18 → 84 a engranajes doble helicoidales 15 → 80 (5,333:1)**, misma distancia entre
  centros (57 mm) y ancho (17,5 mm); doble helicoidal como J2/J3 para no tener empuje axial. Datos en `ENGRANAJES_J1.md`.
- **Revertido el mismo 27/11: J1 vuelve a la correa GT2 18 → 84** por problemas de montaje de los engranajes. El firmware
  no cambia. Lo demás del robot sigue como estaba planeado (J2/J3 con helicoidales 15 → 75).

## 2026-12-01
Desde el 1/12, **estabilizar para la demo, no desarrollar** (usuario): cambios mínimos, con constantes ajustables, y
mejor saltear un limón que un agarre dudoso o que la tarea se pare. Todo lo de abajo es **solo para Rodear árbol**;
el Recolector y Recolección siguen como estaban.
- **Zona segura = donde se hizo el ajuste fino** (11 puntos del 30/11) ± 2 cm y ± 5°, en lo que mide la **visión**
  (centro del limón en el marco de J1, sin las correcciones del agarre): distancia 49,9-63,2 cm, ángulo 8-51° (el
  mínimo es `MIN_BEARING_DEG`, no −1) y altura 32,6-56,2 cm. La altura se filtra en el escaneo (reubicarse no la
  cambia); distancia y ángulo, con la medición final antes del agarre. Si queda chica: ±3 cm de altura antes que lo demás.
- **Parada a 61 cm** (`AROUND_STOP_RADIUS_MM`, alcance 58,5-63,5) en vez de 55: con 55 el limón quedaba a ~49,5 cm en la
  visión, más cerca que cualquier punto del ajuste fino (la distancia corregida es ~5,5 cm mayor que la de la visión).
  Hay plan de agarre a 58,5-63,5 cm para limones de 35 a 56 cm del piso.
- **El lidar se corrige solo** a 32-34 cm (como el ajuste fino, 33) al arrancar y en cada parada, con un reintento; si
  no, escanea igual. Arranca con 25-40 cm (primero 30-35; el usuario lo amplió al leer 28). Revierte, solo para Rodear
  árbol, la decisión del 28/11 de no corregirse antes del escaneo.
- **La reubicación mira dónde queda de verdad el limón** (la navegación no hace rectos < 5 cm ni giros < 1,5°).
- **La regla del tronco ("la pinza no pasa del tronco", 25/11) va con el centro del limón según la visión**: el ajuste
  fino corrige el comando, pero la pinza termina en el limón real.
- **J3 se pliega a 63** (no 64; ni 62, que el puente con `FOLDED_Q3_MIN` 62,3 puede no tomar como plegado), en un tramo
  aparte a `vel 0.25`: plegando a 64 el cuatro barras empujaba a J2 y el firmware la cortaba. Se probó primero con
  `punta.py` (5 plegados) y recién después en la tarea.
- **Homing de J1 con cero a 8 °/s** (antes 3; iba a pulsos y vibraba la pinza). Sin cero sigue a 1,5 °/s: después de la demo.
- Se mantiene `PICK_TRIES` 2. No se tocan la visión, las cámaras, el mástil, la TF ni el firmware (salvo el homing de J1).
- **Tarde, el Recolector también** (pedido del usuario; revierte el 28/11): arranca con el lidar a 20-60 cm y se
  corrige solo a 32-34 (2 reintentos), y escanea 8 s como mínimo, igual que Rodear árbol.
- **Rodear árbol, alcance 59,5-62,5 y zona 52-58 cm** (en la visión): el ajuste fino fijo (+8 cm adelante) queda corto
  lejos de los 11 puntos. Se prefiere angostar a cambiar el modelo antes de la demo; la corrección que dependa de la
  distancia queda para después.
- **Entrada desde abajo** para el agarre (`punta.py`): 6 cm atrás y 8 abajo del limón, subiendo vertical. Si no hay
  plan desde abajo (limón a < ~55 cm de J1), **se saltea con un mensaje claro** (opción B), sin probar de frente.
- **Buzzer con los HC-SR04** (usuario): pita una vez cuando algo entra a < 20 cm de cualquiera de los 3. Si en Rodear
  árbol pita por la maceta en cada parada, bajar la distancia o dejar solo el del frente.
- **`manual.pdf` y `resumen_entregas.pdf` van a git** (usuario, noche del 1/12; antes solo por Drive): commitearlos
  solo cuando haya una versión para compartir (cada versión del manual suma ~18 MB al repo).

### 2026-12-02 — Agarre de frente, ajuste fino nuevo, Hilera y batería
- **Se vuelve al agarre de frente, horizontal** (usuario): sin entrada desde abajo (`ENTRADA_ABAJO_MM` 0, queda en el
  código apagada). Ajuste fino rehecho con la pinza centrada a mano con la app (7 puntos), sin flashear el firmware serie.
  La corrección por altura que daba el ArUco (`ADELANTE_POR_ALTURA`) no se usa: no coincidía con el ajuste a mano.
- **Recolector, Rodear árbol e Hilera paran a 55 cm** de J1 (no 61): con el ajuste nuevo la visión ve 2-3 cm más lejos
  que el punto de agarre. Zona segura 45-62 cm. La regla del tronco va con el **punto de agarre** (revierte el 1/12).
- **Hilera:** sigue la línea de la hilera (no la pose tras las reubicaciones), busca la maceta con el lidar si no la ve
  y escanea **dos veces por árbol** (20 cm corrido) porque desde un solo lugar YOLO no ve todos los limones.
- **Batería:** un pico corto debajo de 10,5 V no corta (LiPo 3S: daña quedarse debajo de ~3,0-3,2 V/celda); corta
  si dura 3 s o al instante debajo de 9,9 V (3,3 V/celda). El `BATERIA_BAJA` de la S3 queda solo como aviso. No se
  tocó el firmware.
- **"Brazo al reposo"** en la app para destrabar el brazo cuando un error deja el mando sin poder moverlo.

## 2026-12-03
- **Ajuste fino de 9 puntos** con el punto raro (45 cm de J1) adentro, a pedido del usuario: adelante −2,1, izquierda
  +2,0, arriba +4,1 cm. Sin él daba −2,8 adelante; la diferencia es chica y lo cubre mejor si de cerca hace falta más.
  Los 3 puntos de la mañana afuera: eran de la cámara corrida (soporte flojo, después fijado).
- **El ArUco de la pinza, para chequear que la cámara no se movió** (poses fijas contra una referencia grabada con
  los agarres andando), no para el ajuste fino: el ajuste a mano corrige lo que el ArUco no ve (dónde cierran los
  dedos, cómo ubica la visión un limón). Corrección automática de la cámara con el ArUco: después de la demo.
- **Red de la demo: hotspot del iPhone de Mathias** (no el Wi-Fi FIUNA: posible portal y Tailscale por relay).

- **3/12 tarde — batería vieja hasta 3,5 s en la compuerta** (antes 1,25): `/battery` sale a 1 Hz y cortaba el homing
  ante una muestra perdida o una reconexión de la S3; la tensión cambia lento y el filtro de batería baja ya espera 3 s.
- **3/12 tarde — `vigilar_agentes.sh` solo relanza agentes, no reinicia placas:** reiniciar un ESP32 va con los 12 V
  apagados (regla); con la placa muda y el agente vivo, solo lo anota.
