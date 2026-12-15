# Pendientes de pruebas-esp32 (al 2026-12-05)

<!-- Movido desde CLAUDE.md (2026-10-22). Los bloques "Pendiente GPS", "Pendiente" de 08 y "Falta" se movieron
     tal cual; el resto se copió de los "Pendiente:" que siguen dentro de cada entrada de BITACORA.md. -->

## Lo inmediato — `28-corriente-acs712`

1. ~~Montar el ACS712 y ensayos quieto / vacío / limón~~ (5/12, hecho; on/off con `g` probado). Queda confirmar la
   variante en el chip (05B / 20A / 30A → `SENS_MV_POR_A`): para el on/off no cambia nada (ΔI 4,5 A vs 0).
2. **Integrar el on/off en 20** (sesión en `recolector_de_frutas`, firmware del brazo): al final de `pz c`, ΔI = I(+300 ms, 200 ms) −
   I(abierta, justo antes) → > 2 A agarró, < 1 A no; informar por `/brazo/respuesta` para que la recolección
   reintente. Medir por diferencia (ADC2 / DTR) y ver con qué DTR abre el puerto el agente micro-ROS.
   Después: estrategias de confirmación en la recolección / app (reintento ante NO, limón suelto tras el tirón,
   caída durante el viaje a la canasta; opcional, la cámara).
3. ~~Restaurar la WROOM~~ (5/12, hecho: micro-ROS de 20, vigilante y agente del brazo andando).
4. Decidir si importa que con el limón el servo quede trabado a ~4,5 A mientras lo lleva a la canasta (se calienta).

## Recolección desde la app (lista del 21/11: revisar con el usuario qué sigue vigente)

1. **Limón bajo (~30 cm del piso) no se agarra** (21/11: 2 intentos fallidos; el alto, a ~46 cm, al primer intento con
   `GRASP_RAISE_MM` = +2 cm). Preguntar al usuario qué hizo la pinza (por debajo / arriba / corta / lo empujó) y, según
   eso, hacer la corrección de altura dependiente de la altura del limón (`punta.AGARRAR_ARRIBA_H/MM` hoy cubre 35–50 cm
   del piso) o entrar más hondo. Después repetir con 2–3 limones y 1–2 intentos.
2. **Varios limones sin perder de vista a los demás** (pedido del usuario): hoy se acerca al más cercano y mide el
   siguiente desde ahí; falta elegir la parada para que los otros sigan en la imagen (y recalcular al acercarse).
3. **Rumbo al volver al cero (~4°):** el último giro con la odometría en vez del giróscopo, o corregir con el yaw de
   `/odom`. Probar la vuelta tras un acercamiento con giros grandes (87°).
4. **¿Firmware del brazo?** La WROOM quedó en micro-ROS (`ros`, `62695d4a`): la app funciona, pero `recolectar.py` /
   `punta.py` sesión / `joystick.py` necesitan el serie (`brazo20_serie_20261119.bin`). Decidir con el usuario cuál
   queda para la demo (la app ya hace marca→… con el cero del limón; el banderín/RODEAR siguen en `recolectar.py`).
5. **Carga de la Pi** (load 7–9 con 4 núcleos: detector v4 ~100 %, disparidad ~90 %, puente ~50 %): bajar fps de las
   cámaras o pausar el video de Misión durante la recolección; medir la disparidad (~1,5 Hz).
6. Poner la app en `recolector_de_frutas/docs` (ESTADO/BITACORA de ese repo; tiene un `docs/ESTADO.md` modificado por
   el usuario sin commitear) y push de `recolector_de_frutas`, `vision_estereo` y `pruebas-esp32` cuando el usuario lo pida.
7. **Pose de transporte plegada y reposo más retraído (pedido del 19/11; extendido, el brazo vibra cuando la base se
   mueve):** probar de a una desde el reposo `j 2 46.7`, `j 3 80`, `j 1 130` (volver `j 1 3`, `j 3 4`, `j 2 17`);
   después homing sin cero en orden J3 → J2 → J1 y homing con cero desde J2 ~47 (`HOMING_Q2_MAX_ARRANQUE` 25);
   cambiar `REPOSO` / `mv 3 17 4` en `punta.py`, `recolectar.py`, `25/tools/teleop.py`, `17`, `tools/trayectoria.py`
   y en la misión del puente.
8. **Banderín único (19/11, programado, sin probar):** medir el eje del árbol respecto de la marca →
   `27-aruco-arbol/banderin.json`; `ir_a_parada.py --arbol D F`, `--buscar`, `cosechar` en la parada.
9. **Recolección completa con `recolectar.py`** (`--banderin` / `--buscar`, `--limones 3`, RODEAR `--paradas 4`;
   calibrar la odometría si la parada 2+ queda mal). Necesita el firmware serie (punto 4).
10. Cortes del USB de la S3 (cables). ~~La Pi se reiniciaba~~ (21/11: era bajo voltaje con la powerbank; con la fuente
    oficial `throttled=0x0`; afuera hace falta una powerbank que dé 5 V / 5 A).
11. Brazo: J3 propio 125° PROVISORIO; J3 dura cerca de 80° ("sin cuentas"); J2 a veces "no quedan firmes" en el reposo;
    correa de J1 (se salió el 19/11); llevar a `recolector_de_frutas/firmware/brazo` la pose plegada, `mvp`, la pinza
    RDS3218 y las velocidades.
12. Hotspot: IP fija de la Pi o teleop al encender; país del wifi para 2,4 GHz.
13. `recolector_de_frutas`: commitear `docs/resumen_pruebas_20261119.pdf` + `INDICE.md` (¿repo público?); resultados
    de 15/16 sin anotar.

Hecho el 20–21/11: app Arturito de Mathias en `recolector_de_frutas/app` (compila en la notebook, tablet por USB);
WROOM con el micro-ROS actual del 20; visión v4 (sin el falso limón del metal); vistas Izquierdo/Central/Derecho;
homing de un botón; cero relativo al limón; recolección de un limón y vuelta al cero desde la app; 1 de 2 con dos
limones; Pi con la fuente oficial.

Hecho el 19/11 (tarde): tirón hacia arriba con la rama; J2 a 5 °/s en el homing (~22 → 20,5 s); `cosechar` con
todos los limones a la vista (`/limon/todos`).

Hecho el 18/11: cosecha con la visión (agarrar → desprender → canasta, `cosechar N`, ajuste fino); cámara derecha
(cinta al revés); HC-SR04 derecho cambiado; seguridad de la base con motores (frente, bumpers, seta, vuelco, también a
0,20 m/s); recuperación de la IMU en placa (commit `cc96d1f`); **canasta sobre la tapa y `soltar`** (12,5–14 s, 28–30
s ida y vuelta); pinza con el servo RDS3218 (abierta 500, cerrada 1200); RODEAR programado.

## Recolección autónoma

1. **BUSCAR**: girar de a 30° ya está en `ir_a_parada.py --buscar` (19/11); falta en `recolectar.py` y, si no
   aparece en 360°, avanzar ~1 m esquivando con los HC-SR04 y volver a girar.
2. **RODEAR**: pegar las marcas ID 1–3 en las otras caras de la maceta (antihorario, centro a ~20–30 cm del piso,
   cartón plano, a 16–17 cm del tronco), y después de agarrar en una parada ir a la siguiente (arco de 90° alrededor
   del árbol con el árbol a la izquierda; corregir con la marca de esa cara). Varios limones por parada.
3. ~~Soltar el limón~~ (18/11: canasta sobre la tapa, `punta.soltar`, lo hace `recolectar.py` después de agarrar).
4. ~~Seguridad de la base andando~~ (18/11, OK; los cortes del USB pasaron a "Lo inmediato"). Si se esquiva al
   buscar: que los HC-SR04 de las esquinas también frenen o corten el giro (hoy solo publican).
5. **Al robot (ROS):** la misión de `recolector_de_frutas` con lo de hoy (marca → parada → agarrar → rodear), primero en
   Gazebo; que mande comandos de texto por `/brazo/comando` al firmware 20 (`brazo_ik` publica `/brazo/joint_cmd`,
   que el 20 no entiende); ~~WROOM al env `ros`~~ (21/11, el actual). Pasar `movimiento.py` / el giróscopo
   para los giros (o `robot_localization` con `/odom` + IMU, y el GPS para la rúbrica).
6. **Precisión del brazo:** recalibrar el modelo de la punta en z (el brazo sube/baja ~1,26–1,43 × lo calculado); así
   una sola calibración de la cámara serviría para agarre y navegación.
7. GPS para la rúbrica: script de arranque del driver (remapeo a `/gps/fix`), fix afuera, registro del recorrido.
8. Visión: el nodo de disparidad (segfault del 12/11 con dos copias de `start_limon.sh`); ~~detector v3 en cifras~~
   (21/11: v4 contra v3 en la bitácora).

Hecho el 13/11 (detalle en la bitácora): `agarrar`; simulación de la estación (`26`); GPS en la Pi; marcas ArUco y
calibración de navegación (`27`); base en ROS con IMU y odometría medida; `ir_a_parada.py`; **`recolectar.py`**.

## Teleop (25) y base (lo próximo)

1. ~~Encoder de la rueda izquierda~~ (11/11: tierra suelta; 13/11: los dos encoders cuentan igual).
2. ~~S3 con el `ros` completo~~ (13/11) y ~~pruebas de seguridad con los motores~~ (18/11).
3. **Probar el reinicio automático de la S3** en `lanzar.sh` (esptool + watchdog, `~/logs/reset_s3.log`; flashear con
   `--after watchdog-reset`): ¿ya no hace falta el RST a mano? Además, por qué la S3 no arrancaba y los cortes del enlace (USB) y el reinicio
   de la Pi (¿alimentación al encender los 12 V o arrancar los motores?).
4. En la página: botones de `tarea` / punta (cinemática) si hacen falta; la seta de verdad (GPIO 47).

## Base (S3)

- **`24-bumpers-s3`:** pasos A4–A5 (mover los cables sin apretar, apretar despacio) y A6 (paragolpes montado, empujar
  la base contra un obstáculo). Después, la seta (GPIO 47, NC) con el mismo programa, y llevarlo a
  `recolector_de_frutas/firmware/base`.
- **`02` con RViz** (lista de pruebas pasada al usuario): flashear `-e serial`, RST quieto, `tools/agente.sh`,
  `ros2 topic hz` (~50 Hz), bias del gyro (covarianza `1e-06`), signos, `tools/ver_imu.sh` (probar `imu.rviz`), deriva
  del yaw por minuto; anotar en Resultados de `02`.
- **`03-hcsr04`** (opcional; el derecho se cambió el 18/11 y los tres responden): B4–B9 (caja a 20 / 50 / 100 cm de cada sensor con cinta y `e 30`, distancia mínima, que el frente
  no pise a las esquinas, pared a 1–2 m con `e 50`); guardar la salida en `resultados/`.

## Pinza y muñeca (23 en la WROOM; 21, 22 sueltas)

- **`23-servos-wroom`: recalzar el brazo del servo de la pinza** (~45° corrido): `p 0` (1500 µs), apagar los 12 V,
  sacar el brazo del eje, dedo en su cero, volver a calzarlo; confirmar `p 0` = cero, `p p 1000` = 45°, `p a` = 90°
  (73 mm). Después `p c` con el limón (guardar con `p C`) y anotar los valores en el código.
- `23`: verificar la muñeca `m 0`, `m a`, `m b` y anotar el resultado; probar los dos a la vez (pico de corriente en
  el buck 3); después llevarlo a `recolector_de_frutas/firmware/brazo` (pines 4 / 14 ya están).
- **`22`:** anotar el **modelo** del servo (y renombrar la carpeta a `22-servo-<modelo>-muneca`); medir su velocidad
  máxima (`w 0`, `a` → `b` = 180°, con video) y, si hace falta, ponerle tope a `w`.
- **`21`:** probar cierre a 45–90 °/s; posiciones de cierre para otras frutas (tamaños) con `C`.
- Revisar por qué la ESP32 de prueba se desconectó del USB con el servo andando (cable o caída de tensión).

## Brazo (20, lo próximo)

- ~~Eje de J1~~ (10/11 noche: reemplazado, cero, recorrido y repetibilidad bien). ~~Borde de abajo de la franja~~ y
  ~~borde de arriba re-medido~~ (10/11 noche, tablas en `config.h`, probadas en placa).
- **En orden:**
  a-1. **Tiempo de la tarea:** correr `trayectoria.py h "vel 0.75 2 0.5" "mv 3 10 5" "mv 3 59.75 65.26" "mv 12.34
     59.75 65.26"` y ver por qué "ir frente a A" tarda 30 s (esperable ~16; sospecha: J3 o J1 sin quedar firmes).
     Después fijar en `config.h` lo que sirva (`MV_FACTOR_VEL` 0,75, asentamiento 0,5 s; la aproximación de J2/J3 a
     4 °/s hace que J3 se pase y se trabe en 4°). En una tarea repetida, no volver al reposo entre limones.
  a-2. **Agarre:** grabar la telemetría en cada `tarea` (CSV en `resultados/`); cerrar a 1250 y aflojar a ~1200 fuera
     del soporte (el servo forzando consume de los 12 V); con trípode, de costado, A y B a la vista.
  a. **Probar la caja desde J1 53,5** (flasheada, sin probar): joystick con la franja, J2 70 /
     J3 60, J1 a 40, J3 a ~72, girar J1 al frente → tiene que frenar en 53; J1 55, subir J3 → frena en ~65,2 (medir la
     muñeca). Si frena bien, repetibilidad con las poses nuevas (J3 68). Si la muñeca entra sobre la tapa antes de 53,
     bajar `CAJA_J1_MIN`. (Caminos de las listas contra la caja: hecho el 10/11, ≥ 11 cm.)
  a0. **Dónde dejar el limón:** la punta no llega sobre la tapa (a 10–20 cm de altura, mínimo 43 cm de J1; el frente
     a 31). Propuesta: boca en voladizo adelante a la derecha (~(100, 430, 120)), rampa hacia atrás a un depósito sobre
     la tapa, nada bajo el nivel de la tapa (HC-SR04 y bumpers). Falta del usuario: altura y salida de los bumpers,
     posición de los HC-SR04, espacio sobre la tapa. Después, obstáculo en `cinematica.py` y prueba con `punta.py`.
  a1. ~~Muñeca ~5 cm afuera~~ (11/11: era el modelo del 05/11; recalibrado con video).
  a2. **Escala de J1:** confirmada con cinta (11/11, 0°/45°/90°): 90° reales por 83,3 del encoder (en `cinematica.py`).
     Contar los dientes de la polea grande (~78 esperado) y decidir si se cambia la escala en el firmware (y entonces
     revisar límites de J1, franja de J1 y `CAJA_J1_MIN`, que hoy están en grados del encoder).
  a3. Medir con cinta el centro del mástil (hoy (300, 240) a ojo; el croquis da ~(330, 258)). Próximo video de
     calibración: trípode nivelado a la altura del hombro (el del 11/11 quedó ~8° inclinado, se corrigió).
  b. Repetibilidad de 30 ciclos (`repetibilidad.py --ciclos 30 --calentar 3`, poses nuevas con J3 68); la de 10 dio
     0,13 / 0,20 / 0,06° (con J3 70).
  c. **J2 es la peor (RP 0,20°):** ganancias, despegue y feedforward de J2 para los doble helicoidales (tarda ~0,4 s
     en despegar, se atrasa ~2°).
  d. ~~Recalibrar la cinemática de la punta con video~~ (11/11: 19 poses, 10 mm de media). Con el modelo nuevo se
     puede pasar la regla de la caja del firmware a una con el modelo (opcional).
  e. Opcional: el borde de arriba entre 0 y 21° es "hasta donde se llegó sin nada" (L), no el borde real; el de abajo
     en J2 = 50–55 es inconsistente (55: A en 22,5 una vez, 19,8 sin nada otra). Re-medir solo si hace falta lugar.
  f. Pasar franja (las dos tablas), caja, homing (3 / 6 / 3, J3 espera a J2 > 5°, J2 rápida con cero) y reposo nuevos a
     `recolector_de_frutas/firmware/brazo` y volver a flashearlo en la WROOM.
- **`20-brazo-coordinado`, lo anterior (revisar qué sigue valiendo con los engranajes nuevos):**
  0. ~~Verificar `tools/cinematica.py` con cinta~~ (05/11, hecho: ±1 cm salvo la pose estirada (600, 150), 2 cm
     afuera; hombro 175 mm, corregido a 165 el 10/11). `mx` hecho en Python: `tools/punta.py` (`p x y z`, esquiva la caja). Falta, si hace
     falta: la punta en recta (hoy va en recta en ángulos) y llevarlo al puente de la Pi.
  0a. **Cinemática de la punta, precisión.** Sin cambios mecánicos (decisión del usuario; J3 con ~25–30° de juego en el
     antebrazo). Camino recomendado: **calibrar directamente con las cámaras estéreo del robot** (marca amarilla en la
     pinza, muchas poses con q3 − q2 ≥ −25°, llegando siempre desde abajo) y **corregir el final del agarre con la
     visión**; alternativa: más poses con la cámara de perfil (2 videos cortos de ~12) para una tabla de ~5 mm. Con el
     modelo: comando `mx x y z` (punta en mm, en recta) sobre el `mv`. Lo medido: `notas/BITACORA.md` del 05/11
     (J2 × 1,170, brazo y manivela lineales en q2/q3, pinza a (179, 29) mm de la muñeca). Decidir si la escala de J2
     (≈ 105,6 cuentas/°) se cambia en el firmware o solo en la cinemática.
  0b. ~~Franja: borde de abajo a −25°~~ (05/11, hecho: `Q2_MENOS_Q3_DESTINO` para los destinos; el camino y el
     freno siguen en −49°). Las listas de repetibilidad y la fija siguen adentro.
  0c. **Agarre con el juego:** diseñar la aproximación y la tracción para no empujar el antebrazo hacia arriba
     (horizontal y tirar hacia atrás o abajo).
  1. ~~J3 en las poses bajas~~ (05/11, hecho: cruzaba a ~3 °/s y seguía 0,13°; `tAnticipo` J3 0,045 s, (30, 20)
     en 20,13 → 20,00 ± 0,03). Sin lubricante (en seco): si algún día se lubrica, repetir la repetibilidad y revisar
     `tAnticipo` (J1 0,03 s, J2 0,055 s, J3 0,045 s).
  2. ~~Repetibilidad de 30 ciclos~~ (05/11, hecho: `repetibilidad_20261105_201209`, RP 0,18 · 0,05 · 0,12°, ±0,2° el
     97 %). Opcional: el error fijo de J1 en 40/60° y de J2 en 20/30° (~0,14°, cortas).
  3. **J2 más allá de 80°** (límite 83°), solo si hace falta alcance: cerca de 90° se pasa ~0,7° y no puede volver.
     Opción: aceptar sobrepasos < 1° de J2 ahí. J3 cerca de la traba (en (100, 97) quedó 0,18° corta): dejar aire.
  4. **Borde de la franja entre 30 y 45° de J2:** sin punto medido (recta supuesta); medir uno en ~37° con
     `17 -e explorar` si se traba ahí.
  5. La franja vieja sigue en el modo normal de `17` (lazo abierto) y en `19`: pasarles la tabla si se usan.
  6. ~~Joystick con `joystick.py --placa 20`~~ (10/11, usado para medir la franja).
  7. ~~Lista fija con el firmware final~~ (10/11: `h "mv 20 20 6" "mv 40 30 14" "mv 3 20 5"`, sin cortes).
  8. **Fase 6, en la punta:** ver el punto 0 (la repetibilidad en mm sale del mismo modelo).
  9. Opcional, si J2/J3 vuelven a pasarse (una vez en cinco capturas, J2 0,5° y 13,8 s hasta firme): `VEL_APROX` de
     J2/J3 2 → 3 °/s o dither. Más velocidad (`MV_FACTOR_VEL`): solo al final, con video.
  10. **Zona prohibida (caja y mástil):** geometría medida a ojo (bitácora del 03/11: caja 40 × 40 × 23 cm, J1 a 9 cm
     del borde derecho y 8,5 del de atrás, J2 y J3 a 16,5 cm sobre la tapa (10/11; antes 17,5), brazo 34,5 cm, antebrazo 33 cm, mástil Ø 5 cm
     a ~38 cm de J1, a ~141° de J1). **Falta calibrar el cuatro barras** (la del 03/11 fue con la manivela de 80 mm) (ángulo del brazo y del antebrazo contra q2
     y q3): repetir `trayectoria.py h "mv 3 30 20" c "mv 3 50 45" c "mv 3 74 70" c "mv 3 74 55" c "mv 3 74 78" c
     "mv 3 80 75" c --espera 6` (J2 hasta 80° desde el 04/11; revisar las poses contra la franja nueva) grabando **desde el lado de los ultrasonidos** (como `vista_frontal.jpeg`, el brazo de
     perfil); antes, una foto de prueba. Después: modelo de la punta, dibujo de la zona para que el usuario lo
     confirme y recién ahí el firmware (`mv` rechaza destinos/caminos dentro, el joystick frena antes). Con el mismo
     modelo, la repetibilidad en mm. **Límite de J1:** 118° PROVISORIO, libre hasta 115°; falta ver si hay lugar más
     allá (el usuario espera 120–130°; el mástil está a ~141°).
- **Mecánico:** fijar los finales de carrera con un segundo punto de apoyo (el golpe los gira; el 31/10 corrió el
  cero ~9° en J3 y ~30° en J2). Mientras, llegar despacio (`h`); el joystick (`17`) pega fuerte.
- **Adaptador fuente → XT60:** contacto con resistencia (con él J1/J3 no se mueven). Rehacerlo (≥ 14 AWG, soldado)
  para volver a tener el fusible y la seta con la fuente; mientras, la fuente va directo a la bornera del bus.
- **`12`: repetir el paso 3** (`escalon_posicion.py -a j1 20 --ciclos 5`, desde unos 40–60°) con el cero en el final
  de carrera.
- **`19` (banco de pruebas, opcional):** probar `-e j3`; la franja con la espera de la fase 1 ya se vio en la fase 2.
- `17-brazo-joystick`: probar en placa la rampa de bajada de J1, la barra de J3 al revés y el límite de J1 en 118°. Mejora: sostener J2/J3 con un lazo al soltar (hoy frenadas bajan despacio). Límite de J1 con el brazo estirado (choca antes con el soporte): sin medir. Después, fusionar con la tracción por joystick en `recolector_de_frutas`.
- Al robot (`recolector_de_frutas`, en una sesión de ese repo): **lo de `20`** (controlador común, homing despacio en
  el flanco, 20 kHz en J2/J3 con su feedforward, compensación de fricción de J3, freno en banda, J1 con autobloqueo,
  sostener desde el duty del peso, llegada con aproximación desde abajo para todas);
  J1 polea de 84 (84/18; factor de las ganancias en rpm ×1,286 en vez de ×1,2); cero de las tres en los finales de carrera, + = alejarse de cada uno, J1 0–118°, J2 0–97°, J3 0–113°, franja `q2 − 25° ≤ q3 ≤ q2 + 7,5°` (comparar con `GAMMA4_*` y el marco de `brazo_ik`, `cinematica.py` y el URDF, que usan otro cero); pines `PIN_FC_J2 = 27`, `PIN_FC_J3 = 33` y sus docs.
- Fotos de `12-j1-base/CERO/` y `17-brazo-joystick/LIMITES/` y el video `20-brazo-coordinado/20_20_24.mp4` sin commitear: aparecen personas (repo público); recortarlos, sacar otros o llevarlos fuera del repo.
- J1 (`12`): `dg` (paso A). Opcional: `VMIN_POS` 3 → 5 °/s (o tolerancia 0,5°) para el stick-slip del final; subir `VMAX_POS` de a poco (45 / 90 °/s²) si hace falta más velocidad; video para la Entrega 6.
- `15`/`16`: anotar en sus README los resultados de J3 con el C3 (IBT-2 y L298N), si se hicieron.
- Hombro (`10`, 2026-10-13): medir con `bc` el duty según el ángulo y hacer compensación de gravedad en el hombro; la USB se desconectó una vez con un pulso fuerte (revisar masas).
- J3 con el 5840 (`10`): probar `--bj 6 40 3` (dither), lubricar los engranajes, prueba con el limón, duty máx a ~70 %, resorte o contrapeso, pasar J3 al IBT-2 en `recolector_de_frutas` (cambiar J3 a IBT-2 en `recolector_de_frutas/firmware/brazo` y sus docs).
- J2 con el 5840 (`10`): medir con una balanza de mano la fuerza para sostener el brazo y la geometría para dimensionar la compensación (resorte o contrapeso); duty máx en 80 % (temporal); la fuente tiene que volver a 2 A; probar bajar con duty fijo sin PI (`m -8 12`, `m -8 15`, `m -8 20`, volviendo con `m 0 60`); idea de Kp distinto para subir (0,35) y bajar (0,2); mecánico: resorte a gas o fricción en el eje del hombro, lubricar; después limón, duty máx a ~55 %, límites definitivos.
- Informe (`10`): escalones de velocidad de J2 y J3 con Kp 0,35 / Ki 5; modelo de J2; el CSV de `ep` debería guardar todo el feedforward y `bj` (hoy se pasan con `--ff`/`--bj` al rehacer); `firmware_colab.md` todavía usa q en vez de J. Los simuladores de `tools/` todavía usan una sola zona muerta.

## Motores en lazo abierto (06–08)

- 06: pull-down de 10 kΩ en R_EN/L_EN (sin ellos: apagar los 12 V antes de flashear o resetear); lazo cerrado (PID con feedforward de la zona muerta).
- 08: medir el umbral de arranque entre 20 y 40 % (perfil con `--niveles 25 30 35 40 60 80 100` o barrido) para el feedforward del lazo cerrado; pull-down de 10 kΩ en ENA; arreglo del salto falso de 32 000 cuentas en `EncoderPCNT` (biblioteca compartida con 06/07, sin aplicar); los mismos arreglos de la revisión en `graficar.py`/`main.cpp` de 06 (sin aplicar, a pedido); lazo cerrado (PID) para los dos motores.

## GPS

- Correcciones sugeridas por Codex (sin aplicar) en `05-gps-ros2/src/main.cpp`: (1) ventana **asimétrica** para aceptar la UTC del GPS como stamp (llegada − UTC entre −0,2 s y +1,5 s, en vez de ±2 s), para no publicar stamps futuros durante los ~10 min con segundos intercalares viejos; (2) mostrar fecha y `rollover` en `/gps/status` también cuando el stamp es `UTC GPS`.
- `05-gps-ros2 -e serial` (cable) compila pero no se probó con el GPS: se decidió usar solo WiFi.
- Soldar o fijar los cables del GPS: se desconecta al mover la placa.

## Otros

- **Falta:** opcional, un magnetómetro externo por I2C (por ejemplo QMC5883L en 0x0D) para corregir el yaw. Lidar por UART2 (pines reservados).
