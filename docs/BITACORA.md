# Bitácora

Detalle de lo hecho, en orden. El resumen vigente está en `CLAUDE.md`.

## 2026-09-27

### Entorno
- Node.js v24.21.0 instalado con nvm (sin sudo). Enlaces de `node`, `npm` y `npx` en `~/.local/bin` para que los
  hooks que corren con `/bin/sh` los encuentren (apuntan a la versión v24.21.0 de nvm).
- Codex CLI 0.156.1 con sesión de ChatGPT de la cuenta **pjotazu@fiuna.edu.py** (se intentó entrar con otra cuenta;
  el navegador reutilizaba esa sesión y se decidió seguir con ella).
- Barra de estado de Claude Code: `~/.claude/statusline-command.sh` (modelo, % de contexto, tokens).

### Documentación
- `docs/INDICE.md`: una línea por documento (.txt/.md). `docs/ARQUITECTURA.md`: objetivo mínimo (moverse + YOLO +
  estéreo + agarrar), reparto de hardware, nodos ROS 2, control en cascada, máquina de estados, plan en 5 etapas.
- `docs/Componentes_inventario.md`: planilla de compras convertida desde `Componentes para R1 y R2.xlsx`.
- `docs/CONEXIONES.md` y `docs/conexiones.html`: pines de las dos placas y de la Pi, alimentación, lista de
  verificación. Página publicada: https://claude.ai/artifact/8eJqFaVCGBz39B3EGmGByN (privada).
- Correcciones del usuario incorporadas: el limón fue aprobado por el profesor; las medidas del brazo cambiaron
  con las entregas (vigentes las de la E4); el diseño es RRR (opción 6 de la tabla R1); el motor DC 895 de 2700 rpm
  fue una compra errónea (se usa el 36GP-555 de 160 rpm en J1).

### Revisiones de Codex (solo lectura)
- Proyecto y arquitectura: acordó la división por subsistema; señaló el riesgo de color de las cámaras NoIR, el
  L298N, el control en cascada (la E5 identifica velocidad, no posición) y requisitos de R1 sin cubrir.
- Firmware del brazo: 10 hallazgos aplicados (concurrencia de marcas de tiempo, parada sin retroceso, límites de
  puesta en marcha, homing, watchdog de tareas, servos sin pulsos al arrancar).
- Firmware de la base: 9 aplicados (IMU sin datos, bumper, ultrasonido sin eco, tope por cercanía que no se acumula
  con la rampa, rampa a cero, watchdog que anula, `cal` solo detenido).
- Capa micro-ROS: 10 aplicados, 1 verificado (MTU 512 B × historial 4 = 2048 B por mensaje reliable).

### Grafos (graphify, `graphify-out/`, fuera de git)
- Primero solo de `docs/` (259 nodos). Después del repo completo: 1009 nodos, 1824 aristas, 54 comunidades,
  996 nodos conectados; ~269 mil tokens de extracción de documentos. Ignorados por `.graphifyignore` (raíz) y
  `docs/.graphifyignore`.
- El grafo marcó una arista inferida incorrecta: "NodoIK implementa B7"; no hay planificador sin colisiones.

### Firmware y ROS 2
- Brazo empezó como `~/pruebas-esp32/09-brazo-control` (commits `cd8b420`, `f408f4e`) y se movió a este repo
  (`2a5fc54` allá). Las pruebas en la PC detectaron que sin feedforward de zona muerta cerca del objetivo el motor
  se clavaba a ~1,4°; se corrigió.
- Commits en este repo:
  - `664fb94` repo: documentación y firmware del brazo
  - `69d81c6` nodo `brazo_ik` (cinemática inversa de la E4)
  - `b3d91bd` diagrama de conexiones
  - `35ef366` firmware de la base; `658f6cc` revisión de Codex
  - `04e6bdf` capa micro-ROS; `ec7c70a` revisión de Codex
  - `99231c5` tópicos al día en ARQUITECTURA y README de `brazo_ik`
- Al probar `brazo_ik` a mano, `kill` del `ros2 run` deja vivo el proceso Python del nodo (quedaron 3 nodos
  respondiendo duplicado): cerrarlo con `pkill -f lib/brazo_ik/nodo_ik`.
- Prueba del nodo `brazo_ik` en la notebook: ejemplo de la E4 → q = (0,00°, 45,00°, 0,00°), error 5e-13 mm; punto
  lejano, q1 = 108° y marco equivocado rechazados con su motivo.
- Compilación: brazo `esp32dev` y `ros`, base `esp32s3` y `ros`, sin warnings. micro-ROS: RAM 15,3 % / flash 29,6 %
  (brazo), RAM 22,7 % / flash 7,3 % (base); primera compilación ~8 min cada una.

### Comandos usados
```bash
PIO=~/.platformio/penv/bin/pio
$PIO test -e native            # en firmware/brazo y firmware/base
$PIO run -e esp32dev|esp32s3   # modo serial
$PIO run -e ros                # micro-ROS
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && colcon test
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0   # base (source ~/microros_ws/install/local_setup.bash)
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0   # brazo
codex exec --skip-git-repo-check -s read-only "<prompt con el código pegado>" < /dev/null > salida.txt
```

## 2026-09-28 / 29

### Hardware y documentación
- Tracción confirmada: 42GM-895H planetario 189:1, encoder Hall 11 PPR a 5 V (`cuentasPorVuelta` = 8316; A/B bajar a
  3,3 V). Pinza con 2 servos RDS3218 (agarre + tracción + giro aprobado por el profesor). IMU MPU-6500.
- Base real de la R2 E3: caja en T (adelante 40 × 23 cm con el brazo, atrás 34 × 17 cm con las ruedas), ruedas
  inflables de 150 mm, 3 bumpers. Batería 10S de 36 V (30-42 V): buck 36 → 12 V para motores, divisor 120 k / 8,2 k.
- `docs` reorganizado: `TPF R1/`, `TPF R2/`, `fotos/`; entregas nuevas (R2 E2, R2 E3, R1 E5) convertidas a `.md`.

### Software
- `mision` (FSM de la demo + TF cámara → brazo), revisada por Codex; llegada por posición (`joint_states` contra
  `joint_cmd`). `brazo_ik`: herramienta horizontal (brazo tipo uArm), `/brazo/objetivo` es el TCP.
- `EncoderPCNT`: sin interrupción, desenvuelve el contador por software (salto de 32 000 corregido), revisado por Codex.
- `firmware/base`: ruedas de 150 mm, trocha 0,40, 3 bumpers, batería 10S.
- `simulacion` (Gazebo Harmonic): hilera con medidas de R1, base real, brazo con `brazo_sim`, `limones_sim`, cámaras y
  cadena real (`vision:=yolo`, parcial: YOLO no reconoce limones sintéticos). Con `mision:=true`: 12 de 12 limones.

### Lecciones
- La simulación veía por la LAN los ESP32 reales de la Pi (el brazo real ARMADO): ahora va aislada con
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Cualquier nodo en la LAN puede comandar el robot real.
- En Gazebo: servidores y nodos quedan vivos si se corta solo el launch (limpiar siempre); la base se deslizaba por
  los impulsos del brazo movido por velocidad (masas del brazo al 5 %); el estéreo solo localiza con u >= 271 px y el
  brazo en reposo no debe tapar las cámaras.

### Comandos
```bash
cd ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch simulacion sim.launch.py mision:=true            # otra terminal: export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run teleop_twist_keyboard teleop_twist_keyboard          # frenar con el eje sobre las franjas blancas
```

## 2026-09-29 (noche): simulación, brazo atrás, etapa 5 y recorrido autónomo

### Cambios
- **Temblor del brazo en Gazebo**: `JointPositionController` con `use_velocity_commands` va a la consigna en un paso
  de física (±1 rad/s y frenar, 50 veces por segundo). Ahora `JointController` por velocidad: `brazo_sim` manda la del
  perfil + 5/s por el error. Además `/joint_states` salía a 1 kHz y ahogaba a los nodos de Python: ahora 50 Hz.
- **Brazo atrás a la izquierda, sobre el eje de tracción** (pedido del usuario), a 6 cm del costado (y = 0,11).
  Mástil de cámaras adelante a la derecha (0,255; -0,17), cámara a 0,85 m mirando 94° a la izquierda y 28° abajo:
  buscado para que los 3 limones de cada árbol se vean (u >= 271) y se alcancen (J1 ±75°) desde la misma parada. Del
  lado izquierdo quedaba muy cerca de la fila y ningún ángulo servía. Mástil y cámaras dibujados.
- **Reposo del brazo q = (75°, 110°, -30°)**, girado a la izquierda: el de la derecha (-75°) atravesaba el mástil al
  ir a cada limón (2 mm del eje). Buscado simulando los recorridos a los 12 limones (≥ 33 cm del mástil).
- **Etapa 5**: `base_sim` imita la S3 (`SeguridadBase.cpp` portada, arranca DESARMADA, watchdog 300 ms) y publica
  `/range/*`, `/bumpers`, `/battery`, `/base/estado`. HC-SR04 como `gpu_lidar` de 5 rayos horizontales (con rayos
  hacia abajo veía el piso a 1,07 m). Bumpers: planchas con resorte en prismáticas (el sensor de contacto de Gazebo
  no informaba nada en links fijos). Teleop: `armar` por `/base/comando` y `repeat_rate:=10.0`.
- **HC-SR04 los 3 en el frente** (central recto, esquinas ±15°): mirando a los costados, un obstáculo corrido a un
  lado del pasillo no lo veía nadie hasta chocarlo con la esquina. **Vale para el robot real** (ubicación MEDIR).
- **Recorrido autónomo** (`mision/recorrido.py`, `autonomo:=true`): avanza de a 10 cm, frena y deja mirar; si la
  misión ve un limón fuera de alcance, se arrima lo mínimo (`desplazamiento_para_alcanzar`); si un eco cae dentro
  del ancho del robot, esquiva por el lado con lugar (peor caso del cono de ±7,5°) al carril y = ±0,25 m, pasa y
  vuelve al centro. La misión solo junta muestras con la base quieta (`base_quieta`).
- Obstáculos del mundo corridos a un costado (y = 0,25 / -0,28 / 0,25): centrados no dejaban pasar por ningún lado
  entre las copas (a 0,48 m del centro, robot de 0,445 m).

### Lecciones
- El usuario manejando con teclado no clavaba las marcas (±2 cm): la parada la tiene que decidir la visión.
- Probar en paralelo sin tocar la simulación del usuario: `ROS_DOMAIN_ID=42 GZ_PARTITION=prueba_claude`.
- **Resultado del recorrido autónomo**: 12 de 12 limones sin teleop, sin tocar obstáculos (corridas: 5/12 por la
  odometría de ruedas desviada 13 cm → rumbo del giróscopo; 8/12 por pasar el árbol 3 al volver del balde →
  retroceso con tope hacia limones en la zona ciega; 11/12 por terminar el corrimiento torcido → exigir rumbo < 3°).
  `limones_sim` hace de YOLO (`/yolo/detecciones`, también en movimiento) y de estéreo (posición solo quieto). El cono
  se sacó del mundo a pedido del usuario.
- Error propio: dejé viva una simulación de prueba y la siguiente se mezcló en la misma partición (15 min perdidos):
  cerrar siempre las de `GZ_PARTITION=prueba_claude` al terminar.

## 2026-09-29/30 (noche): batería, buck, GPS en la Pi y TRIG separados

### Cambios
- **Batería 10S (36 V)**: opinión propia y de Codex. Sirve (158 Wh sobran para 45 min); lo difícil es bajar a 12 V
  con corriente. Codex encontró: servos fuera de la seta, INA219 no aguanta 42 V, corriente del BMS sin documentar.
- **Buck disponibles** (`docs/fotos/bucks/`): solo el buck 1 (10,5-60 V, 12 A) aguanta la batería; los 2, 3 (×2) y
  4 llegan a 32-40 V. Esquema: buck 1-A → motores (Schottky, 2200 µF, TVS, relé automotriz de la seta del lado de
  12 V, servos adentro); otro buck 1 (falta comprar) → lógica, buck 2 → Pi, buck 3 → servos. `CONEXIONES.md` v0.3 y
  `conexiones.html` al día (el HTML seguía con 12 V, 4 bumpers y 36GP-555 en la tracción).
- **¿Alcanza Pi 5 + 2 ESP32?** Sí (Claude y Codex). La reserva de GPIO está en la Pi. HAT de la Pi: borneras pasivas.
- **GPS a la Pi** (UART GPIO 14/15, `nmea_navsat_driver` → `/gps/fix`): libera 41/42 de la S3 para un TRIG por
  HC-SR04 (los 3 miran al frente y con TRIG común se pisaban). Disparo de a uno cada 40 ms (~8 Hz por sensor).
  Firmware compila sin warnings, 20 pruebas; revisado por Codex sin hallazgos. En la Pi: UART0 y driver instalados.
- `pins.h` de la base decía divisor 100 k / 27 k en un comentario (el valor del firmware ya era 120 k / 8,2 k).

### Lecciones
- El vigilante de Codex no puede buscar "tokens used" con `grep -q`: aparece en CLAUDE.md si Codex lo lee. Usar `grep -qx`.
- Los comandos para la Pi el usuario los corre en la propia Pi: no anteponer `ssh`.

## 2026-09-30 (tarde): cámaras en el soporte nuevo, cinta CSI dañada

### Cambios
- Cámaras pasadas a otro soporte: después, una sola se detectaba o transmitía. Pruebas, cada una con la Pi apagada y
  reiniciada: al intercambiar las cintas la falla pasó al otro puerto; con la cinta mala y una cámara sola, falló
  igual; con la buena, la misma cámara y el mismo puerto andan. **Una cinta está dañada**: cámaras y puertos, bien.
- Síntomas de la cinta mala: sin detección, `Failed to write reg 0x0100` + `stream on failed`, o arranca y a los
  segundos `Camera frontend has timed out`.
- Vista web de las dos cámaras en crudo (página en el 8081, `web_video_server` en el 8080) y `~/probar_camaras.sh`
  en la Pi (detección + 10 s de transmisión por cámara; la parte de transmitir sin probar).
- `estereo.launch.py` (disparidad 0-128) solo mide desde 0,84 m con la v1: para objetos cercanos, `limon.launch.py`.
- `docs/RESUMEN_PROYECTO.md`: resumen del proceso completo, en 35 puntos.

### Lecciones
- Las cámaras se detectan solo al arrancar: reconectar en caliente no sirve (y puede dañarlas).
- `pkill -f "[p]atrón"` por ssh igual se mata a sí mismo si el patrón aparece más adelante en la misma línea de
  comando (cortó la sesión dos veces): limpiar en un ssh aparte.
- `sudo reboot` de la Pi lo bloquea el modo automático: pedírselo al usuario.

## 2026-10-05: docs unificados, conexionado v0.4, compras y plan al 9/11
- `pruebas-esp32/docs` era una copia vieja de `docs/`: se pasó lo que faltaba (sin pisar nada), la copia quedó como
  `pruebas-esp32/docs_viejo` y `pruebas-esp32/docs` ahora es un enlace a `recolector_de_frutas/docs`.
- J2/J3 cambian a 36-555 de 98 rpm con IBT-2 y correa (J2 no levantaba el brazo con el 5840; J3 tambaleaba).
  Llegan entre el 19 y el 29/10.
- Conexionado v0.4 (`CONEXIONES.md`, `conexiones.html`): WROOM con 3 IBT-2 (J2 25/26, J3 16/17, EN común 23, FC J3
  en 27, libre 13); dos baterías (10S → motores; LiPo Zeee 3S 8000 mAh → lógica, sin segundo buck 1); cables de cada
  motor; autonomía estimada ~3,4 h de cosecha (10S) y ~4,7 h de lógica (LiPo). `COMPRAS.md` con casillas.
- `L298N.cpp`: el duty se escribe después de `ledcAttachPin()` (en el core 2.0.x lo pisaba). 17 pruebas OK.
- Cinta CSI reemplazada (falta verificar las dos cámaras). Avance estimado ~45 %; plan por semanas en CLAUDE.md §5.

## 2026-10-05 (noche): placas de las ESP32
- Placa de la S3: va sobre la expansión Freenove (Breakout Board for ESP32/ESP32-S3), que trae bornera y tira G-V-S
  por pin, LEDs por GPIO y entrada de 7-12 V. Los componentes van en dos perforadas chicas, una sobre cada fila de
  borneras: arriba los ECHO (1 k en serie, 2 k a GND), el bumper del frente y las salidas de los encoders (20 k a
  GND); abajo bumpers, seta, reserva 40, EN 38 (10 k a GND) y la batería (120 k / 8,2 k / 100 nF, zona de 36 V).
  El resto (IBT-2, IMU, TRIG, 5V, 3V3) va directo a las borneras.
- Placa de la WROOM: es una HW-394 de 30 pines (USB-C, CH340). No se compra expansión: perforada de 7 × 9 cm con
  zócalo de 2 × 15, 3 IBT-2 (conector de 8 en el orden del módulo), 3 encoders a 3V3, 3 finales de carrera (100 nF
  y 10 k a 3V3) y 2 servos con riel de 6 V del buck 3 en alambre grueso. Pines v0.4, todavía no en `pins.h`.
- `docs/placa_s3.html` y `docs/placa_wroom.html` (publicadas, privadas): vista de cableado (ESP32 al centro, un cable
  de color por pin, componentes sobre el cable, filtros por grupo), montaje físico, tabla y orden de armado y prueba.
- Pinouts de las dos placas en `docs/fotos/` (coinciden con los planos); el de la S3 venía en AVIF con extensión
  `.png` y se pasó a PNG. `COMPRAS.md` con los materiales de las placas (~12 × 10 k, ~10 × 100 nF).

### Lecciones
- El voltímetro LED de 2 hilos no reemplaza al salvalipo: no avisa, mide el total y no cada celda, y consume siempre.
- En la DevKitC-1 v1.1 el LED RGB está en el GPIO 38 (en la base es el EN de la tracción): verificar en la placa.
- Firefox de snap no lee `/tmp`: para capturas sin ventana, usar una carpeta temporal en el home y borrarla.

## 2026-10-05 (noche): pines v0.4 en el firmware del brazo
- `firmware/brazo/include/pins.h`: J1 21/22, J2 25/26, J3 16/17, EN común 23, encoders 34/35, 32/33 y 18/19
  (SCX-555 a 3V3), servos 4 y 14, finales de carrera 36, 39 y 27; libre el 13.
- `main.cpp`: J2 y J3 pasan del L298N al BTS7960 (sin L298N en `platformio.ini`). Con el EN compartido, la rueda
  libre es de las tres a la vez: si una se mueve, las que están libres reciben duty 0 (frenadas); así los tres
  drivers coinciden siempre en habilitado o no. FC de J3 en el 27 con pull-up interno (36/39 siguen con externo).
- `brazo_config.h`: J2/J3 con 5248 cuentas (16 × 4 × 82) y los parámetros de J1 llevados a 98 rpm (K × 98/160,
  Kp y Ki × 160/98), duty máx 40 %, jog 30 %; `relacion` 1 y signos sin medir (todo MEDIR).
- Prueba `test_manual_no_empuja_afuera_del_limite`: con 45 % y la relación provisoria de 1, J3 pasaba de largo el
  margen de 5° (el motor nuevo gira más rápido que el 5840); ahora usa `JOG_DUTY_MAX`. 17 pruebas OK; compila
  `esp32dev` y `ros` sin warnings. Sin probar en la placa.
- README del brazo, `CONEXIONES.md`, `conexiones.html`, `placa_wroom.html` y CLAUDE.md al día.

### Lecciones
- Un EN compartido entre varios BTS7960 obliga a decidir la rueda libre en conjunto: si un driver hace `coast()`
  mientras otro sigue activo, el segundo cree que sigue habilitado y no vuelve a subir el EN.

## 2026-10-05 (noche): informes de R2 corregidos
- E2 (`Entrega2.md` y `.ipynb`): MPU-6050 → MPU-6500, ROS 2 Humble → Jazzy, Ubuntu 22.04.5 → 24.04.5 y la
  referencia [3] a la documentación de Jazzy.
- E3 (`Entrega3.md` y `.ipynb`): "4 drivers" → 5 IBT-2 (2 de tracción y 3 del brazo, uno por articulación), según
  el conexionado v0.4. La tabla ya decía 3 drivers del brazo: el pendiente anotado (2) era de antes del cambio de
  J2/J3. Las fotos de la E3 siguen mostrando el montaje de ese momento.
- Pendiente quitado de CLAUDE.md y marcado en `INDICE.md`.

### Lecciones
- En los `.ipynb`, reemplazar las frases sobre el texto del archivo (probando también la forma con escapes
  `\uXXXX`) en vez de cargar y volver a guardar el JSON: así el diff es de una línea y no reformatea todo.

## 2026-10-06: revisión de conexiones de Codex (S3, WROOM y Pi) y arreglos sin costo
- Codex (solo lectura) revisó `CONEXIONES.md`, `placa_s3.html`, `placa_wroom.html` y los dos `pins.h`: sin pines de
  arranque, flash ni USB mal usados; divisores bien (42 V → 2,69 V; 5 V → 3,33 V). Hallazgos en seta, protecciones
  y supuestos sin medir.
- **Sin presupuesto para compras** (dicho por el usuario): se aplicó solo lo que no cuesta.
- `mision`: `al_estado_base()` en `fsm.py`; con `SETA` en `/base/estado` manda `desarmar` al brazo y pasa a FALLA
  (antes la WROOM seguía armada y al soltar la seta el brazo arrancaba con el error acumulado). `nodo_mision`
  suscribe `/base/estado` siempre (antes solo con `autonomo`). 3 pruebas nuevas: 30 OK.
- `CONEXIONES.md`: bus de lógica = LiPo directa (no "buck 1-B"); buck 2 desde la LiPo; 1N4007 en la bobina del relé,
  fusible ≥ 58 V DC e interruptor ≥ 60 V DC en el esquema; seta y brazo a mano (mandar `desarmar`); margen del TVS
  y del capacitor de 25 V; pull-ups de 34/35 (los da la SCX-555) contra 36/39 (obligatorios); en "Antes de
  conectar": salida real de los encoders de tracción, entrada de los IBT-2 a 3,3 V (74HC244), LED RGB en el 38,
  servo del GPIO 14, LEDs de la Freenove sobre GPIO 1/encoders/I²C y el divisor con la lógica apagada.
- Quedan sin resolver por costo: freno de J2/J3 (contrapeso o resorte con lo que haya), corte por subtensión de la
  LiPo (INA219 y alarma siguen "a comprar"), protección de corriente por motor.

### Lecciones
- Vigilante de Codex: buscar `tokens used` como línea exacta (`grep -qx`); CLAUDE.md contiene ese texto y Codex lo
  imprime al leerlo, así que el `grep -q` lo cortó a mitad de camino.

## 2026-10-06: J2/J3 pasan a 58 rpm; sin INA219 ni salvalipo
- J2/J3: 36-555 de 58 rpm (139:1) en vez del de 98 rpm (82:1). Tabla del vendedor (`fotos/motor_j2/`): 22 kgf·cm
  nominal y 75 trabado (contra 12 y 46). `brazo_config.h`: 8896 cuentas (16 × 4 × 139), parámetros de J1 llevados a
  58 rpm (K 0,57; PI 1,82 y 13,2; atasco 0,6 rpm), todo MEDIR. 17 pruebas OK; compilan `esp32dev` y `ros` sin warnings.
- Sin INA219 ni salvalipo: solo pruebas vigiladas de ≤ 30 min con el indicador de barras de la LiPo.
- Correa de J2 y J3: GT2 5:1 (`relacion` 5) con poleas 20 → 100 y correa cerrada de 240 mm: ~54 mm entre centros
  (18 → 90 pediría ~62 mm). Velocidad máxima de la articulación: 58 / 5 ≈ 11,6 rpm (70 °/s).

## 2026-10-12

### Brazo: shield de borneras y pines v0.5
- La HW-394 va en un shield de borneras de 30 pines (foto en `fotos/esp32 wroom 32D/`): sale la perforada de 7 × 9 con
  zócalo; queda una perforada chica de distribución (rieles 5 V, 3,3 V, EN, GND y 6 V), porque el shield trae un solo VIN y un solo 3V3.
- Pines v0.5: encoder de J2 de 32/33 a 36/39 (VP/VN) y finales de carrera de J1/J2 de 36/39 a 32/33. Los encoders SCX-555
  traen pull-up de 5,1 kΩ y los finales de carrera usan el interno: la única resistencia de la WROOM es el pull-down
  de 10 kΩ del EN (23). Sin 100 nF en los finales de carrera: el homing ya pide 3 lecturas seguidas (`HOME_FC_LECTURAS`).
- `pins.h`, `CONEXIONES.md`, `conexiones.html` y `placa_wroom.html` (plano nuevo del shield y la distribución). 17 pruebas
  OK; compilan `esp32dev` y `ros` sin warnings. Falta reflashear el brazo y probar en la placa.

## 2026-10-13

### Base: la S3 sin capacitores
- Como en la WROOM: salen los 100 nF de los 3 bumpers, la seta, la reserva (40) y la batería. Bumpers, seta y reserva
  van directo a su bornera con el pull-up interno; la perforada de abajo queda con el EN y la batería.
- No se pueden sacar: divisores 1 k / 2 k de los ECHO (5 V), 20 k de los encoders de tracción (salen a 5 V y la hoja
  pide Vcc 5-24 V: no se pueden alimentar a 3,3 V), 10 k del EN (38) y el divisor 100 k / 27 k. Quedan 14 resistencias.
- Si un bumper o la seta disparan sin tocarlos, o la lectura de batería salta: 100 nF de ese pin a GND.
- `placa_s3.html`, `seta.html` (4 cables en vez de 5), `potencia.html`, `conexiones.html`, `CONEXIONES.md`. Sin cambios de firmware.

## 2026-10-14

### Revisión de Codex de lo cambiado desde el 08/10 (potencia, seta, brazo v0.5, S3 sin capacitores)
- Pines v0.5 bien y coherentes entre `CONEXIONES.md`, los HTML y los dos `pins.h`; sin strapping ni ADC2/Wi-Fi nuevos.
  Bien: cortar el +, fusible antes de los mandos, bloque B separado de los 12 V, pull-down de los EN, sacar los 100 nF.
- Hallazgos (límites de componentes sin presupuesto, no errores de conexión): la seta `10(6)A 400V~` no tiene corte
  DC garantizado (riesgo real: soldarse tras muchos cortes con carga); 2 BC10 en paralelo no suman 20 A al abrir;
  el fusible de 20 A solo protege contra cortos (2 motores trabados = su nominal); al soltar la seta el brazo puede
  rearmarse antes de que llegue `desarmar`; no estañar cables bajo tornillo. El de la regeneración con la seta abierta
  se descartó: con el EN bajo, la fuerza contraelectromotriz no supera los 12 V.
- Decisión del usuario: está bien así, con pruebas acotadas y vigiladas. Reglas en "Antes de conectar" de
  `CONEXIONES.md`. HTML sin cambios.
- `docs/html/todo.html` (`armar_todo.py`): las 5 páginas en una, con cajas clickeables que llevan al detalle.

## 2026-10-17: Entrega 7 de R1 (diseño final y demo) y transmisión de J2/J3
- `docs/TPF R1/Entrega 7/`: `Entrega7.md` (con links de Drive) y `Entrega7.ipynb` (las imágenes locales van incrustadas
  en base64; se arma desde el `.md`). Diagramas draw.io en `Diagramas/`, fotos y pesos de las piezas en `Partes_del_brazo/`.
  Revisado con Codex y corregido (sus aclaraciones son las de esta entrada).
- **J2/J3 no usan correa: engranajes helicoidales 15 → 75 (5:1).** La correa GT2 5:1 es solo de J1. En el firmware la
  relación ya era 5: solo cambiaron comentarios (17 pruebas OK, compila sin warnings).
- Historia del 5840-31ZY (8 kgf·cm, descartado): con L298N no levantaba el brazo; con IBT-2 tampoco; con resorte subía
  pero oscilaba mucho, aunque las gráficas de la E6 parecían cumplir (no tomarlas como validación mecánica de J2/J3).
  El motor de J1 (36GP-555, 160 rpm) en J2 con los helicoidales **sí levantó el brazo** (prueba hecha). Por eso se
  compraron 2 × 36-555 de 58 rpm + 2 IBT-2 (llegan 19-29/10).
- Pinza pesada armada (dedos, mecanismo, soporte y los 2 servos): **246 g** (la E6 estimaba 322 g). Cotas estáticas con
  ese valor: J2 8,00 N·m, J3 3,45 N·m; disponible 22 kgf·cm × 5 = 10,8 N·m (nominal, sin pérdidas: cálculo, no ensayo).
- Los 2 servos RDS3218 probados por separado: funcionan. Impresora: Elegoo Neptune 4 (PLA-CF negro 1,75 mm); los demás
  parámetros de impresión no quedaron registrados. 17 piezas impresas = 1177 g.
- Homing: el final de carrera asigna un ángulo conocido (`HOME_Q`), no 0°; distinto de la marca de J1 a 90° (cero manual).
  Finales de carrera sin montar ni probar.

## 2026-10-17/18: grafo del repo, documentos al día y cuatro barras con el balancín de 60 mm
- **Grafo de graphify rehecho** (el anterior era del 27/09; `graphify-out/`, fuera de git) y usado para buscar
  inconsistencias. Corregidos: README del brazo (encoder J2 en 36/39, finales de carrera 32/33/27 sin 100 nF, 17
  pruebas), `conexiones.html` (encoder J2 en 32/33 y pull-ups externos que la v0.5 sacó; republicada con `todo.html`),
  "correa" para J2/J3 en `CONEXIONES.md`, `COMPRAS.md`, el manual y los HTML (son helicoidales 15 → 75), conteos de
  pruebas del README raíz y `ARQUITECTURA.md` a la v0.6 (J2/J3 no se autobloquean: el brazo cae al cortar; sin
  `supervisor_seguridad` en la Pi: la seguridad la deciden la S3 y `mision`). Las entregas no se tocan.
- Borrados: la librería `L298N` (sin uso desde la v0.4; queda en el historial y en `pruebas-esp32/08`) y `docs/llave.jpeg`.
- **Balancín rojo del cuatro barras: 60 mm** (medido por el usuario; la E4 tenía 40 y proponía 60 para que fuera
  Grashof). `L30 = 60` en `cinematica.py`. El cuatro barras cierra con γ₄ = q2 + q3 − 90° entre −111,95° y −29,64°
  (lo impone `MU_MIN` = 15°); con 40 mm era −129…0°. Las 2 pruebas del ejemplo de la E4 fijan 40 mm adentro.
- **Reposo provisorio q = (75°, 94°, −50°)**: el de antes (110°, −30°) daba γ₄ = −10° y no cierra con 60 mm. q3 = −50°
  es el borde de `Q3_LIM` (de la E4): revisar con los límites reales. Simulación autónoma sin ventana: **12 de 12**.
  Prueba nueva en `mision`: el reposo por defecto tiene que ser alcanzable.
- **J2 y J3 no son independientes**: los límites de cada una juntos dejan pasar γ₄ entre −165° y +95°, y con 60 mm solo
  cierra entre −112° y −30°. Achicar los límites individuales para cubrirlo dejaría al hombro con ~32° de recorrido.
  Firmware: `cuatroBarrasOk()` en `brazo_config.h`; `m` y `j` rechazan el objetivo (recortado como `irA()`) que lo
  saque del rango. Revisado por Codex y aplicado: se recorta solo el objetivo, no la posición de la otra; `j 2/3` se
  rechaza si la otra se mueve en `v`, `d` u homing; una falla en J2 o J3 detiene la otra; `home 2/3` bloqueados
  (`HOME_J23_VERIFICADO = false`) hasta medir `HOME_Q` (hoy γ₄ = −165°); `POSE_CERO` de J3 a −40° (provisoria,
  con `static_assert`); borde inferior −111,9° (−112° dejaba μ en 165,3°). Sin cubrir: el camino entre dos objetivos
  (perfiles distintos de J2 y J3) y `d`/`v`. `brazo_ik`: `test_limites_firmware.py` compara `Q*_LIM` y el rango de γ₄
  con `brazo_config.h`. Pruebas: firmware 18, `colcon` 53.
- **Reposo y cámaras** (cuenta con la geometría del urdf; mástil y cámara son MEDIR): en reposo solo la pinza entra en
  la imagen izquierda, a ~0,6 m de la lente y contra el borde izquierdo. Con la cámara real (f = 654 px) llega hasta
  u ≈ 200 px con el reposo nuevo (177 px con el viejo), un poco fuera de la zona ciega del estéreo (u < 163): puede
  tapar un limón en ese borde. Con la cámara simulada (f = 1076 px) queda en u < 122 px. Brazo al mástil en reposo:
  37 cm (33 cm el viejo). Los "17 cm de la vista" del 29/09 no se reproducen con este método.
- Prueba del LED RGB de la S3 armada en `pruebas-esp32/11-led-rgb-s3` (¿GPIO 48 o 38, el EN de la tracción?): el
  diagrama dice 38 en la DevKitC-1 v1.1 y la foto del clon no muestra la versión. Se prueba el 19/10.

## 2026-10-19
- LED RGB de la S3 (`pruebas-esp32/11-led-rgb-s3`): **está en el GPIO 48**. Solo el 48 en verde: parpadea; solo el 38:
  nada. En la primera prueba (48 y 38 alternados) también se veía rojo: el núcleo deja el canal RMT ruteado al 48, así
  que lo escrito "por el 38" también salía por el 48. Probar cada pin en un programa aparte. El EN de la tracción
  (38) queda sin conflicto; `pins.h` ya lo suponía en el 48.
- **Orden de la potencia cambiado (decisión del grupo):** LiPo → XT60 → fusible 20 A → **seta (bloque A) → selector WEG**
  → bornera +12 V (antes, selector → seta). Eléctricamente cortan igual; el divisor del GPIO 1 y el voltímetro siguen
  después de los dos (con la seta apretada o el selector en OFF marcan 0 V). Cable 1 de la seta: fusible → A1; cable 2:
  A2 → borne 3 del selector. Actualizados `seta`, `potencia`, `conexiones` y `todo` (republicados), `CONEXIONES.md`,
  `ARQUITECTURA.md`, el manual (cap. 2 y 4, figuras regeneradas) y `CLAUDE.md`. La Entrega 4 de R2 no se tocó.
- **Selector con un solo bloque (decisión del grupo):** de los 2 BC10 NA se usa uno (10 A térmicos; promedio ~3 A,
  picos ~15 A cortos); el otro queda libre. Si calienta con el uso, sumar el segundo en paralelo.
- `seta.html`: nuevo **Paso 2b**, el bloque B (GPIO 47, directo) y el divisor de batería (GPIO 1, perforada de abajo)
  borne por borne sobre la fila de borneras de la Freenove. Aclaración: el bloque B nunca va al GPIO 1.
- `todo.html` se veía con la pestaña Seta de 5316 px de ancho: `armar_todo.py` cambiaba por base64 también la ruta
  de la foto citada en el pie (texto). Ahora solo reemplaza rutas dentro de atributos. Republicado.
- **Sin capacitores en el bus de 12 V (decisión del usuario):** salen los electrolíticos ≥ 25 V que iban cerca de los
  IBT-2 (estaban desde la v0.6). Sacados de `potencia`, `conexiones`, `CONEXIONES.md`, `COMPRAS.md` y el manual.

## 2026-10-20: informe de visión y prueba de carga del power bank
- Informe resumido de visión (YOLO + estéreo) en `docs/TPF R2/Entrega 5/Informe_vision/` (LaTeX y PDF, 4 páginas).
- Las cámaras no estaban conectadas (por eso `probar_camaras.sh` daba "Ninguna"); conectadas sin el soporte rígido:
  las dos a 30 FPS. **Sin el soporte la calibración no vale** (distancias inválidas); la detección sí.
- **Prueba de carga del PB2020MI:** Pi 5 solo con el power bank, dos cámaras y `start_limon.sh` (SGBM ~3 Hz, YOLO
  ~5 Hz, CPU ~250 %) + `web_video_server`, 15 min (90 lecturas cada 10 s): EXT5V 5,03-5,13 V (medio 5,07),
  `throttled` = 0x0 en todas, temperatura máxima 65,9 °C, CPU a 2400 MHz (una lectura a 2000: ajuste normal, no
  recorte). **El power bank alcanza.** Sin probar: con los dos ESP32 por USB (~1 W más), con el power bank casi
  descargado y con calor dentro del robot o al sol. Registro en la Pi: `~/logs/carga_powerbank_20261020_1302.csv`
  (el voltaje quedó partido en dos líneas: el `grep` agarró también el "5V" de `EXT5V_V`).

## 2026-10-20: primera prueba de la tracción (ruedas en el aire)
- Continuidad sin energizar (`checklist_traccion.html`), valores con todo conectado: GPIO 38 ↔ GND ≈ 5 kΩ (el 10 k en
  paralelo con los EN de los IBT-2 y la S3 sin alimentar), GPIO 15-18 ↔ GND ≈ 10 kΩ (el 20 k en paralelo con el
  pull-up de 10 k del encoder), divisor de batería ≈ 23 kΩ que sube de a poco (los capacitores de los IBT-2 ponen el
  100 k en paralelo con el 30 k mientras se cargan). M+/M− pitan los dos contra el rojo del motor: es el bobinado.
  Checklist corregida.
- Divisor de batería: 0,6 V en el GPIO 1 con la S3 **apagada** (el diodo de protección del pin a 3V3); con la S3
  encendida, 2,8 V (= 12 V × 30/130). Arrancar primero la lógica (power bank) y después los 12 V.
- **Firmware de prueba `ros_motores`** (`-DPRUEBA_MOTORES`): ignora la IMU y la distancia al frente, que no estaban
  conectadas (con el firmware normal la base no se mueve sin IMU). Tope de `d` bajado de 40 a 25 %. **Solo con las
  ruedas en el aire**; está flasheado en la S3: volver al env `ros` cuando estén la IMU y el HC-SR04 del frente.
- La Pi perdió el USB dos veces (`xHCI host controller not responding, assume dead`; la segunda, con `usb2-port2:
  disabled by hub (EMI?)`): solo se recupera reiniciando la Pi. La segunda pasó con la Freenove alimentada por el jack.
  Después se midió **0 V en el VBUS** del cable USB suelto con la Freenove encendida (sin retorno) y no se repitió.
  Causa sin confirmar. Al reconectar la S3, a veces queda en modo descarga: `esptool read-mac` con `--before no_reset
  --after watchdog-reset` (un reset con los 12 V prendidos es seguro: el 10 k del EN deja los IBT-2 deshabilitados;
  flashear, con los 12 V apagados). Por ssh, `pkill -f micro_ros_agent` mata la propia sesión: usar
  `pkill -f "[m]icro_ros_agent serial"`.
- **La tira de 5 V de la Freenove (y la "V" de cada G-V-S) no tiene tensión con solo el USB:** sale del regulador de
  la expansión, alimentado por el jack de 7-12 V. Medido: 2,3 / 0,5 V (nodo flotante) con el 3V3 a 3,3 V. Los encoders
  no contaban y la lógica del IBT-2 derecho andaba a medias. **Solución (decisión del usuario):** plug de la bornera
  +12 V al jack de la Freenove. Consecuencias: con la seta o el selector en OFF se apagan los encoders y la lógica de
  los IBT-2 (los puentes quedan sin mando: no mueven); la LiPo llena (12,6 V) supera un 5 % los 12 V del rótulo.
  La alternativa era el 5 V de la Pi (pin 2) al header 5V, descartada por la distancia Pi-S3.
- **Resultados con `d` (lazo abierto), LiPo ~12 V, ruedas en el aire:** las dos ruedas arrancan recién con 20 %
  (a 10 y 15 no); la izquierda gira hacia adelante (antihorario vista desde la izquierda). Al 25 %, las dos juntas:
  izquierda +8,5 rpm, derecha +7,6 rpm, encoders positivos y sin saltos: **`MOTOR_INVERTIDO` y `ENC_INVERTIDO`
  correctos**. Corriente: izquierda 0,6-0,7 A, derecha 0,8-0,9 A, las dos juntas 1,4 A (la derecha tiene más
  fricción). Encoder izquierdo a mano: +0,139 vueltas al girarla hacia adelante.
- Modelo de la rueda en `base_config.h`: K 0,52 → **0,6 rpm/%**, zona muerta girando 8 → **11 %** (de 25 % → 8,5 rpm y
  los 53 rpm de la hoja al 100 %), PI recalculado con la misma regla (Kp 0,72, Ki 11,1). τ sigue sin medir.
  **Sin flashear todavía** (no cambia `d`; sí `w`, `v` y `/cmd_vel`).
- **La rueda derecha patina sobre el eje** (el motor gira y la rueda no siempre): ajustar el prisionero sobre la cara
  plana del eje antes de apoyar el robot. Explica que al principio "no giraba".
- Pendiente: `cuentasPorVuelta` con 10 vueltas marcadas, τ con `log`, prueba con IMU y HC-SR04 y el firmware normal.
- **τ de las ruedas:** env `serial_motores` (como `ros_motores`, pero por serial para tener `log`) y
  `firmware/base/scripts/escalon_tau.py` (escalón de 0 a 25 % en las dos ruedas, log a 100 Hz). Resultado
  (`firmware/base/datos/escalon_25_20261020.csv`): **τ = 80 ms en las dos**, ~10 ms de retardo, finales 8,5 y 7,9 rpm.
  En `base_config.h`: τ 0,065 → 0,08 y Kp 0,72 → 0,89 (Ki queda en 11,1). Antes, `w 8 8` con micro-ROS: las dos
  ruedas en 7,9 rpm (izquierda con 24,4 %, derecha con 25,5 %). Con micro-ROS un comando de movimiento hay que
  repetirlo a ≥ 10 Hz (watchdog de 300 ms). Abrir el puerto con el script reinicia la S3 (el log arranca en t ≈ 1,6 s).
- **`w 8 8` con el PI nuevo** (τ 0,08, Kp 0,89; micro-ROS, `ros_motores`, ruedas en el aire): tres lecturas
  mientras giraban, izquierda 8,0-8,1 rpm con 24,4-24,5 %, derecha 7,9-8,1 rpm con 25,3-25,8 %; sin oscilación. Vueltas
  al final: 1,655 y 1,650 (0,3 % de diferencia). Frenaron por el watchdog al cortar el comando; sin fallas ni saltos.
  **Tracción en el aire probada** (sentidos, encoders, lazo abierto y de velocidad). Falta: prisionero de la rueda
  derecha, `cuentasPorVuelta` con 10 vueltas, y en el piso con la IMU, el HC-SR04 y el firmware normal.
- **Bug: `desarmar` no funcionaba por micro-ROS** en ninguna de las dos placas: `capa_ros.cpp` leía la primera palabra
  en `char primera[8]` con `%7s` y "desarmar" (8 letras) quedaba "desarma". La S3 seguía ARMADA, y el brazo no se
  desarmaba cuando `mision` lo pedía (seta o FALLA, `fsm.py`). La simulación no lo veía (`brazo_sim.py` compara el
  texto entero). Corregido a `[16]`/`%15s` en las dos; compila sin warnings. Binarios copiados a la Pi
  (`base_motores`, `base`, `brazo`). Base (`ros_motores`) flasheada **con los 12 V prendidos, a pedido del usuario**:
  no se movió nada; `armar` → ARMADA y `desarmar` → DESARMADA (modo parado). **Brazo flasheado** (sin nada
  conectado; primera vez con los pines v0.5 y el chequeo del cuatro barras): abre sesión, `/brazo/estado` DESARMADO,
  J1-J3 SIN_CERO, y `armar`/`desarmar` andan.
- **`cuentasPorVuelta` (rueda izquierda, a mano, base en modo libre):** una vuelta marcada dio 0,994 vueltas
  (1,655 → 2,649): 8316 de la hoja confirmado (0,6 % = 2° de marca). Girarla a mano cuesta mucho (189:1): el ajuste
  fino va con la odometría contra cinta en el piso (corrige también radio y trocha). Derecha: después del prisionero.
- **Teleoperado desde Android (ruedas en el aire, fuente de laboratorio):** Termux en el celular → ssh a la Pi →
  `armar` + `teleop_twist_keyboard --ros-args -p repeat_rate:=10.0`. Por la IP del Wi-Fi FIUNA (172.16.240.92) daba
  time out: la red aísla los clientes; con Tailscale en el celular (100.116.96.71) anda. Funciona: adelante, atrás y
  giros. Con `u` a velocidad máxima pasa de 4 A (esperable: 2,6 A en vacío por motor a 12 V, con la rueda de afuera
  cerca de 50 rpm y ~85 % de PWM). El "fuse 3 A" de atrás de la fuente es el de 220 V, no el límite de salida. Para
  las pruebas, bajar la velocidad con `z`; la máxima, con la LiPo.
- **Teleop web** (`firmware/base/scripts/teleop_web.py`): página con joystick táctil servida desde la Pi (puerto 8000,
  solo biblioteca estándar + rclpy, sin rosbridge); manda `/cmd_vel` cada 100 ms mientras se toca (si se corta, la S3
  frena por su watchdog) y botones ARMAR / DESARMAR / r / PARAR, con `/base/estado` en pantalla. Probado en la Pi con
  la base desarmada: `/cmd?v=0.5&w=-0.2` publica 0,125 m/s y −0,2 rad/s; comandos fuera de la lista, 400. Desde el
  celular: `http://100.116.96.71:8000` con Tailscale. Base de la app de la E7 de R2.

## 2026-10-21: IMU, página de la Pi y primera prueba del GPS
- IMU: foto del módulo (GY-9250/6500, `docs/fotos/IMU/`) y sección de montaje en `placa_s3.html`: plana en el medio
  del eje de tracción, flecha X al frente, VCC a 3V3, SDA 8, SCL 9, AD0 y NCS sueltos (0x68, I²C).
- `docs/html/pi5.html` (pestaña "Pi 5 y GPS" de `todo.html`): diagrama sobre la foto de la Pi y del GPS. Pines del UP501
  según la hoja técnica (rev. 1.2): 1 RXD, 2 TXD, 3 GND, 4 VDD, 5 VDD_B, 6 PPS; pin 1 a la derecha mirando el blindaje.
  **VDD_B es obligatorio** (unido al VDD a 3V3).
- **GPS conectado a la Pi y probado bajo techo:** `/dev/ttyAMA0` a 9600 trae GGA, GSA, GSV y RMC una vez por segundo
  (checksums válidos; basura solo al abrir el puerto). `nmea_serial_driver` publica `/gps/fix` (`gps_link`) con
  `status: -1` y 0 satélites: normal adentro. Falta la prueba a cielo abierto hasta tener fix.
- Prueba afuera (16:07): la Pi se apagó por accidente y al volver el GPS siguió leyendo bien (`throttled` = 0x0).
  Arrancó en frío: VDD_B sale de los 3V3 de la Pi, así que con la Pi apagada pierde la hora y los satélites
  guardados (solo una pila en VDD_B lo evitaría). Driver lanzado con `nohup` (log en `~/logs/gps_*.log` de la Pi):
  a los ~2 min seguía en `status: -1`. **Sin fix todavía: repetir a cielo abierto dejándolo 5-10 min quieto.**
  Ojo: `pkill -f nmea_serial_driver` por ssh mata la propia sesión (el patrón está en su línea de comando): usar
  `pgrep -f "[n]mea_serial_driver"`.
- **Primer fix del GPS (16:40, afuera de verdad):** antes estaba bajo techo (0 satélites en 14 min). A cielo
  abierto: hora real en ~1 min, 8 satélites a la vista y 3 enganchados (SNR 29-32) en ~5 min, y fix con 3 satélites
  (HDOP 5,4). `/gps/fix`: `status: 0`, lat/lon con covarianza 451 m² (σ ≈ 21 m, fix pobre por usar solo 3 satélites).
  Falta comparar con el celular y ver cuánto mejora con más satélites. El contador de SNR del script de vigilancia
  estaba mal (marcaba 0): mirar las `$GPGSV` crudas.

## 2026-10-21: hilera definida por GPS (N1)

- La demo final es **afuera** (confirmado por el usuario): el GPS cuenta para N1 de la guía R2 ("la hilera estará
  definida por GPS y verificada mediante visión").
- `mision/hilera_gps.py` (sin ROS) + `nodo_mision`: con `hilera_inicio_lat/lon` (y opcional `hilera_fin_lat/lon`)
  lee `/gps/fix`, publica `/hilera/estado` (distancia al inicio, σ, avance, lateral) y el recorrido autónomo no arma
  la base hasta estar a menos de 10 m del inicio con σ ≤ 20 m; ya en la hilera el GPS no lo frena (manda la
  odometría). `ros2 run mision marcar_gps` promedia el fix para marcar los puntos. Sin parámetros, nada cambia.
- 35 pruebas de `mision` OK; probado en la notebook con un `/gps/fix` falso. Falta probarlo con el UP501 afuera.
- No hecho: el regreso al punto de inicio al terminar la hilera (N1 también lo pide); hoy el recorrido frena en FIN.

## 2026-10-22: tracción con el joystick del celular

- Pi con las dos placas por USB: agentes de la base y del brazo y `teleop_web.py`. Ruedas en el aire.
- Primero no se movían (`rueda_izq/der=atasco`: el firmware mandaba PWM y los encoders no contaban): los motores y los
  encoders estaban desconectados. Con 12 V apagados, `/battery` ≈ 0 da `BATERIA_BAJA`; con 12 V, 11,7 V.
- Al prender los 12 V una vez la S3 dejó de publicar y su USB quedó trabado (`Errno 71 Protocol error`, esptool no
  conectaba): se recuperó desenchufando y enchufando el USB (con 12 V apagados) y el reset por watchdog. La segunda vez,
  grabando el kernel y `/base/estado` cada 0,5 s, el encendido no la cortó. Causa sin confirmar (¿pico en los 5 V del
  jack de la Freenove o en el GND?): si se repite, mirar `journalctl -k` por un `USB disconnect` justo al encender.
- `armar` + joystick: **funciona** desde el celular. `teleop_web.py`: los botones destellan cuando la Pi recibe el
  comando (antes no había forma de saber si se habían tocado).
- Pendiente: lo mismo en el piso (antes, firmware `ros` con IMU y HC-SR04 en vez de `ros_motores`).

## 2026-10-22: CLAUDE.md corto y comandos de sesión

- `CLAUDE.md` pesaba 33 KB (~10 k tokens) y `AGENTS.md` es un symlink a él (Codex lo corta a 32 KiB): pasó a
  **6 112 bytes, 71 líneas** (proyecto, hardware clave, reglas y un mapa de qué leer). Nada se borró, solo se movió:
  §5 → `docs/ESTADO.md`, §6 → `docs/DECISIONES.md`, §7 → `docs/PENDIENTES.md`, §4 completo → `docs/FLUJO_DE_TRABAJO.md`,
  §2 → final de `docs/CONEXIONES.md`, §3 → `docs/INDICE.md` (verificado línea por línea). Regla nueva: **el estado va
  en `docs/ESTADO.md`, nunca en `CLAUDE.md`.**
- `firmware/CLAUDE.md` (PlatformIO, flasheo, micro-ROS) y `docs/TPF R1/CLAUDE.md` (entregas Colab/Drive), cada uno con
  su `AGENTS.md` symlink. Codex solo los lee si se lanza desde esa carpeta (lee los `AGENTS.md` de la raíz hasta el cwd).
- Comandos `/cerrar` y `/retomar` en `.claude/commands/`. Versionados también la skill `pi-sync`, el hook de pruebas y
  `.claude/settings.json` (los dos hooks y el bloqueo de PDF); `settings.local.json` queda fuera de git solo con los
  plugins. `.gitignore`: `.claude/*` con excepciones.
- Rama `claude-md-corto` mergeada a `main` (fast-forward) y borrada; push hecho. `/pi-sync repo`: la Pi estaba apagada
  (Tailscale offline 12 h); al prenderla entró por Tailscale y quedó en `d688339` (solo documentos: sin compilar ni flashear).
- Commits: `e061024`, `b69d52e`, `d688339`.

## 2026-10-22: revisión de los CLAUDE.md contra el viejo

- Revisados `CLAUDE.md`, `firmware/CLAUDE.md` y `docs/ESTADO.md` contra el CLAUDE.md de 33 KB (`f082c83`; `HEAD~3`
  ya era el corto). Sin reglas contradictorias. Recortes: la regla de la simulación aislada salió de
  `firmware/CLAUDE.md` (queda en la raíz y en `DECISIONES.md`); en ESTADO, la cadena de potencia (está en
  `CONEXIONES.md`) y la línea de historia del CLAUDE.md corto.
- Recuperado lo que solo había quedado en la bitácora: métricas del detector **optimistas** (test de las mismas
  fuentes que el entrenamiento) y la parada por watchdog (Codex: ~30 cm a 1 m/s) en ESTADO; calibrar el sesgo del
  giróscopo antes del recorrido real, en PENDIENTES.
- `FLUJO_DE_TRABAJO.md` corregido: ponytail se activa con un hook al arrancar cada sesión (modo `full`, rige el
  código) y `/pi-sync` ya se usó en modo `repo` (falta compilar y flashear con él).
- `/pi-sync` dos veces (Tailscale): solo documentos, sin compilar ni flashear; la Pi quedó en `a90bdc4`. ESTADO dice
  `84c5531` a propósito: `a90bdc4` solo cambia esa línea (actualizarla en cada sync sería un ciclo sin fin).
- Commits: `f257c08`, `84c5531`, `a90bdc4` (con push).

## 2026-10-22: comandos genéricos de usuario

- En `~/.claude/commands/` (fuera del repo, para cualquier proyecto): `adelgazar-claude.md` (rama nueva; estado,
  decisiones y pendientes a `docs/` sin borrar nada; `CLAUDE.md` < 8 KB con tabla "qué leer" sin `@`; `AGENTS.md`
  symlink, preguntando si ya hay uno distinto; tamaños antes/después; sin push) y versiones genéricas de `cerrar`,
  `retomar` y `verificar` (esta detecta los tests: npm, pytest, cargo, go, make, pio, colcon).
- `.claude/commands/verificar.md` del repo versionado. Ojo: este `/cerrar` corrió la versión **genérica** (de usuario),
  no la del repo: con el mismo nombre parece ganar la de usuario (pendiente confirmar).
- Commits: `0de1dc6` y el de este cierre.

## 2026-10-26: brazo con el joystick del celular

- `teleop_web.py` (`d50891f`) mueve también el brazo, desde la misma página que la tracción: joystick para J1 (←→)
  y J2 (↑↓), barra para J3, control de duty (escala sobre el tope de cada articulación), ARMAR / DESARMAR / Cero
  aquí (`z`) / `r` propios del brazo, PARAR TODO para las dos placas y el estado de las dos. Cada consigna es
  `d <n> <pct>` por `/brazo/comando` (lazo abierto, como `pruebas-esp32/17-brazo-joystick`); el WROOM la corta
  solo a los `JOG_MS` = 300 ms y cuida los límites desde el cero y el atasco. No se usó el puente serie de la
  prueba 17: el USB lo ocupa el agente micro-ROS. Teclado y gamepad de la 17, no portados. Probado primero con un
  rclpy falso en la notebook (`/brazo?d1=..` publica los tres `d`, `z` solo para el brazo, `/estado` en JSON).
- En el celular la página no se podía deslizar: `touch-action: none` estaba en todo el `body`; quedó solo en los
  joysticks y la barra (`16eb640`).
- No se movía: los dos agentes esperaban sin `create_session`. El WROOM tenía el firmware de la **prueba 17**
  (telemetría `Q …` por serie); la S3 sí tenía micro-ROS (mandaba tramas XRCE) y le faltaba un reset (esptool
  `read-mac --after watchdog-reset`). Brazo flasheado con `firmware/brazo` `ros`, 12 V apagados; agentes
  relanzados en segundo plano en la Pi (logs `/tmp/agente_base.log` y `/tmp/agente_brazo.log`). Con eso,
  **funciona**: base y brazo desde el celular.
- Topes del jog (`3d94f4c`, a pedido del usuario): J1 30 %, **J2 y J3 50 %**. Hubo que subir también `dutyMax` de
  J2/J3 (40 → 50): `duty()` recortaba el jog a 40. Ese tope vale también para el lazo de posición; el atasco
  sigue en 35 %. Brazo reflasheado (12 V apagados); la ayuda (`?`) confirma "J1 máx 30 %, J2/J3 50 %".
- `/verificar-robot` antes del sync: todo OK salvo el cambio sin commit y la Pi sin `.commit` (se creó). Ojo al
  leerlo por ssh: con `~` sin comillas se expande en la notebook.
- Commits: `d50891f`, `16eb640`, `3d94f4c`, `c448f4d` (cierre), `072c403`, `66a9815`, `e9f2b01`, `fb59898`, `fbce7a5`,
  `949359e` y el de este cierre; push a GitHub hecho (hasta `949359e`).
- Después del cierre: **J1 también a 50 %** (jog y `dutyMax` 40 → 50; `072c403`), reflasheado con 12 V apagados;
  ayuda: "J1 máx 50 %, J2/J3 50 %". Funciona desde el celular. El agente de la base se había caído
  (`fastcdr BadParamException`: byte corrupto por el USB; `cortes=6` en la sesión): relanzado, log en `~/logs/`.
  Dos veces el brazo seguía ARMADO tras "desarmar": se había tocado el DESARMAR de la base.
- Lag a veces con el joystick: el celular entraba por el **relay DERP de São Paulo** de Tailscale (el Wi-Fi de
  FIUNA aísla clientes) y cada consigna abría un TCP nuevo (HTTP/1.0). `teleop_web` pasa a HTTP/1.1 (`e9f2b01`) y
  muestra el tiempo de ida y vuelta (`fb59898`). Medido desde el celular, ya en conexión directa: **media 38 ms,
  máx 49 ms** (corte de las placas: 300 ms). Si vuelve el lag: respuesta alta = red; baja = enlace USB/micro-ROS.
- Segunda prueba con el robot (12 V prendidos, celular directo): ida y vuelta Pi ↔ placa con `e` por
  `/<parte>/comando` → `/<parte>/respuesta`, 10 veces: **base 6 ms (máx 14)**, **brazo 50 ms (máx 56)**; lo del brazo
  es casi todo la respuesta larga de `e` a 115200 (una consigna `d` llega en ~10 ms). Dedo → placa: ~20-30 ms más
  hasta 100 ms del período de envío de la página. La Pi se desconectó a mano al terminar (sin `shutdown`); la orden de
  desarmar quedó sin confirmar, pero las placas se apagan con la Pi.

## 2026-10-26 (noche): joystick otra vez, encoder de J2 y finales de carrera

- Pi prendida con las dos placas por USB. Agentes y `teleop_web.py` lanzados en segundo plano (logs en `~/logs/`).
  Ninguna placa abría sesión:
  - **S3 en modo descarga** (`boot:0x0 … waiting for download`). Resetearla por RTS (pyserial o el `hard_reset` de
    esptool) la vuelve a dejar así; lo que sirve es `esptool --chip esp32s3 -p <S3> --before no_reset --after
    watchdog_reset read_mac`. Pasó de nuevo al reconectar el USB: los agentes viejos quedaron con el puerto
    anterior y hubo que relanzarlos.
  - **El WROOM tenía la prueba 14** (`== 14 · J3 (codo) …`), no micro-ROS: alguien la grabó después del cierre.
    Reflasheado desde la Pi con `~/firmware/brazo` (md5 igual al `ros` de `072c403`); conectó enseguida.
- `BATERIA_BAJA` de la base no sirve para saber si hay 12 V (sin el divisor de la v0.6 la lectura no es confiable):
  preguntar siempre antes de flashear o resetear. Una vez se flasheó el brazo suponiéndolo por esa lectura.
- **J2 se cortaba por atasco:** el motor giraba, pero el encoder no contaba ni una cuenta (`d 2 40` durante 0,6 s:
  q2 clavado en 90,01°; a los 0,3 s, `falla=atasco`). Con `e`: J1 y J3 seguían a mano, J2 no. Script de la
  prueba: `r` + `d 2 40` cada 100 ms leyendo `/brazo/joint_states` y `/brazo/estado`. El usuario revisó el encoder
  y reconectó los USB; después el joystick completo **funcionó**. No se volvió a leer `e` para confirmar J2.
- Enlace de la base: `pings_fallidos` subió hasta 82 con `cortes=4` en ~1 h; el del brazo, 0. Sin investigar.
- Finales de carrera para el homing: el firmware ya los tiene (GPIO 32/33/27, NA a GND con pull-up interno;
  `home <n>`, `HOME_Q`, `HOME_RPM`). Falta montarlos y medir `HOME_Q`; J2/J3 cerca de la pose de cero (no en el
  extremo bajo de los dos: el cuatro barras pide q2 + q3 entre −21,9° y 60°), homing de J3 antes que J2.
- `/pi-sync`: solo `BITACORA.md` y `ESTADO.md`; la Pi queda en `b7b4432`. Sin compilar ni flashear.

## 2026-10-27/28: detector de limones v2 (solo verdes) entrenado en Colab

- 27/10: cuaderno `vision/entrenamiento_limon/` pasado al formato de la clase del profesor (`vision/CLASE_27_10_26/`,
  sin commitear) y entrenamiento a 480 con cache en disco (épocas de 3-5 min en la T4). Se probaron datasets de
  limones amarillos (`lemon-detection-ifcwr`, `new-lemon`); `limoneros/lemon-tree` descartado (árboles desde arriba).
  Commits `38c25f5`, `e5346fd`, `e31266e`, `aa9c893`.
- 28/10: **solo limones verdes, una clase `limon`**. Quedan `dip-dqsgr/lime-detection` (todo),
  `smart-harvesting-system/tree-fruit-detection` (solo `lime`; las otras frutas quedan como negativos) y
  `brinjalproject/lemons-segmentation` (`good lemon` verdes y `lemon yellow`; sin `disease lemon`; la clase
  `lemons segmentation` no tiene objetos). Fuera `lemon-detection-ifcwr` y `new-lemon` (amarillos sueltos).
  Las imágenes con un limón de una clase descartada (enfermo, podrido…) se sacan enteras (`DUDOSAS`): si no, el
  limón sin etiqueta le enseña que es fondo. Se discutió multiclase (verde/maduro/podrido) y se descartó: las NoIR
  corren el color y los datasets etiquetan cosas distintas. La madurez va por **tamaño** con el estéreo
  (diámetro = ancho_px · Z / f; umbral `D_min` a medir con limones reales). Roboflow da 403 a WebFetch: las clases
  de cada dataset las dijo el usuario.
- **Resultado v2** (Colab, T4, otro gmail del usuario), test: 335 imágenes (200 sin limón), 274 limones:
  **P 0,894, R 0,832, mAP50 0,919, mAP50-95 0,709** (cumple B4). Mismas fuentes que el entrenamiento: sin probar con
  las NoIR. Exportado a NCNN 480 (salida `(1, 5, 4725)`, una clase).
- La versión va en el nombre: `VERSION = "v2"` en la sección 9 → `limon_yolo26n_v2.pt` y
  `limon_yolo26n_v2_ncnn_model` (la v1 es la del 28/09). En la Pi, el nombre fijo `limon_yolo26n_ncnn_model` pasa a
  ser un enlace a la versión en uso (`mv` de la v1 y `ln -sfn`; ver sección 12 del cuaderno). **Todavía no copiado
  a la Pi**; el usuario pasa los zips del Drive secundario al principal (`arturito/limon_yolo_v1`, `_v2`).
- Commits `bbb7e50`, `ea6cf01` y el de este cierre.

## 2026-10-28 (noche): tracción a fondo, brazo y visión desde el celular; la fuente apagaba la Pi

- Agentes, `teleop_web.py` (8000) y visión lanzados a mano desde la notebook por ssh (`setsid nohup … &`, logs en
  `~/logs/`). Sin flashear: el firmware y ROS de la Pi (`b9d67ae`) son los mismos que `main`. Cada vez que la Pi se
  reinicia la S3 queda en modo descarga: `esptool --before no_reset --after watchdog-reset read-mac` y relanzar.
- **Tracción (env `ros_motores`, ruedas en el aire):** un `rueda_der=atasco` al principio, sin repetir. Grabación de
  `e` cada 0,2 s (`~/scripts/grabar_ruedas.py` → `~/logs/ruedas*.log`): suave, error < 0,5 rpm; **a fondo (Velocidad
  100 %)**, 30-34 rpm con duty 71-81 % y error < 1 rpm; la rueda de afuera en curva pide ~40 rpm y satura en 85 %
  (llega a 38-39 rpm). **0 atascos** (pide < 2 rpm con duty ≥ 50 % durante 1 s): el primero fue algo que frenó la
  rueda. Cortes de 0,2-0,4 s a `parado` = consignas de la web que tardan > 300 ms (watchdog). Brazo y base juntos
  desde el celular: "funciona todo perfectamente" (usuario).
- **Cámaras montadas cabeza abajo** (giradas 180°; la 0 sigue a la izquierda por la paralaje de la maceta): en
  `vision_estereo` `orientacion: 180` en `config/camaras.yaml` → parámetro `orientation` de `camera_ros` en
  `launch/camaras_comun.py` (commit `940548d` de ese repo, sin push; a la Pi por scp). Desnivel vertical de ~25 px
  entre las dos imágenes: **la calibración `calibracion_soporte_2` ya no vale**, recalibrar antes de usar Z.
- **Apagados de la Pi:** uno por el botón de encendido ("Power key pressed short"), uno porque el usuario desconectó el
  power bank y **tres por baja tensión**: power bank PB2020MI con 4,83-4,85 V en reposo (el 20/10, cargado, 5,03-5,13 V
  con la visión) y 22 avisos de `Undervoltage`; otro cargador de pared, 4,63-4,89 V con `0x50005` y **4,42 V** justo
  antes del corte. Con el **cargador oficial de la Pi**: 5,05-5,10 V y `throttled=0x0` con todo corriendo (dos
  agentes, teleop, visión, web_video_server). Registro: `~/logs/tension.log` (EXT5V, throttled y carga cada 2 s).
- Al relanzar la visión quedó vivo el `ros2 launch` anterior (carga 17, detector a 0,3 FPS): cortar el grupo de
  procesos de `start_limon.sh` (`kill -INT -<pgid>`; si no sale, `-TERM`/`-KILL` por PID). Sin duplicados: ~4-5 FPS.
- **YOLO v2 en la Pi** (`~/vision_estereo/modelos/limon_yolo26n_v2_ncnn_model` y `.pt`, desde
  `docs/TPF R1/Entrega 8/arturito_v2/`, fuera de git), lanzado con `MODELO=… CLASE=limon ./start_limon.sh`; la v1 sigue
  en su carpeta (no se hizo el enlace de la sección 12 del cuaderno). **v1 contra v2** sobre los mismos 20 cuadros
  rectificados (arbolito con 3 limones verdes a ~0,5-1 m, lab): las dos ven los 3 en los 20, sin falsos positivos;
  mediana 0,78 (v1) y 0,79 (v2); por limón 0,84/0,78/0,72 contra 0,79/0,80/0,64. Empate: decidir afuera.
- Google Drive desde Claude: "Insufficient scope" (el conector no tiene lectura).

## 2026-11-10: verificación, orden del repo y J2/J3 con engranajes doble helicoidales
- `/verificar-robot` (Pi desconectada): firmware base 20/20 y brazo 18/18, `pio run` y `-e ros` sin warnings; `ros2_ws`
  57 tests OK. Fallaban `git status` (6 carpetas sin versionar) y `ESTADO.md` con 80 líneas (ahora 79).
- `1e48f7f`: Entrega 8 de R1 (`.md`, cuadernos chicos, figuras), `armar_cuaderno.py`, `.py` de la Tarea VA de R2,
  `docs/fotos/CABLE_pi5` (sin el espacio final) y capturas de `vision/entrenamiento_limon/resultados/`. Al
  `.gitignore`: `arturito_v*/` (pesos), datasets y fotos de la Tarea VA, `entrenar_limon.ipynb` (12 MB con salidas),
  `.ipynb`/`.zip` de la Tarea VA y `vision/CLASE_*/`. Siguen en local: subirlos a Drive si no están.
  `Entrega 8/imagenes /` termina en espacio: sin renombrar (entrega; nada la cita).
- `d92655e` (abajo) y **push a GitHub** de 11 commits (`38c25f5..d92655e`). La Pi sigue en `b9d67ae`.
- El usuario cambió los helicoidales simples de J2/J3 por **doble helicoidales (espina de pescado), misma relación
  15 → 75 (5:1)**. El firmware no cambia (`transmision` 5,0 y 8896 cuentas por vuelta de la reductora). Lo que puede
  cambiar es la planta: juego (backlash), rozamiento (zona muerta) e inercia; el empuje axial de los simples desaparece.
  Como K, τ y zona muerta de J2/J3 nunca se midieron (son los de J1 escalados), se miden directo con estos engranajes.

## 2026-11-10 (tarde): alimentación de la Pi, buck 2 por USB-C contra el power bank
- Idea del usuario: LiPo → fusible 20 A → **buck 2 (XL4016 300 W) → Pi 5 por USB-C**, tomando los 12 V **antes de la
  seta y del selector** (la seta y el corte de 12 V para flashear no apagan la Pi). Probado en la mesa con fuente de
  laboratorio a 12 V, sin cámaras ni ESP32. Tope de corriente del buck al máximo (horario hasta el clic; con el tope
  en el mínimo el LED del buck queda rojo sin carga: es indicador de carga, no de falla).
- Con el cable USB-C cortado original: la Pi arrancaba y **a los ~5 s pasaba de verde a rojo**, con 5,07-5,10 V en la
  salida del buck y la fuente en 12 V / 0,44 A (no limitaba). Subir a 5,20 V no lo arregló. Con el cargador oficial
  arrancaba bien: Pi y SD sanas. Causa: caída en el cable USB-C.
- Con el cable acortado arranca (5,16 V en el multímetro, 0,3 A en la fuente), pero medido en la Pi
  (`vcgencmd pmic_read_adc EXT5V_V`): 4,96-5,00 V en reposo, **4,796 V con un solo núcleo al 100 %** y
  `throttled=0x50000`. Unos 0,3-0,5 Ω entre el buck y la Pi: **así no aguanta la visión**. Pendiente si se sigue con
  el buck: cable de carga rápida (3 A o más), 10-15 cm, empalme soldado. Límite de tensión: 5,25 V en la Pi. El
  usuario no quiere alimentar por el header GPIO.
- **Power bank PB2020MI con 4 LED, prueba simulada** (`~/logs/prueba_powerbank_sim_20261110_1914.csv` en la Pi;
  carga con `numpy` en 1, 2 y 4 núcleos, corte automático a 4,75 V que no actuó):

  | Etapa | EXT5V mín / media | Rieles del PMIC media / pico | `throttled` |
  |---|---|---|---|
  | Reposo, 20 s | 5,09 / 5,10 V | 2,3 / 2,9 W | `0x0` |
  | 1 núcleo, 30 s | 5,08 / 5,10 V | 5,4 / 6,3 W | `0x0` |
  | 2 núcleos, 30 s | 5,02 / 5,05 V | 8,0 / 8,9 W | `0x0` |
  | 4 núcleos, 10 min | 5,01 / 5,04 V | 8,2 / 9,3 W | `0x0` |

  Temperatura máxima 67,5 °C. Referencia: la visión real del 20/10 daba 6,7 W de media y 8,9 W de pico en los mismos
  rieles. **No incluye** las dos cámaras ni los ESP32 por USB (~2-3 W más; estimado ~4,97 V y ~2,4 A de 3 A, sin
  medir). Conclusión: cargado alcanza; lo del 28/10 (4,83 V en reposo) era el power bank descargado. Sin probar: cómo
  cae la tensión al descargarse (hacer 1 h seguida) y la corrida real con cámaras, ESP32 y `start_limon.sh`.
- Un primer intento con `start_limon.sh` no valió: sin cámaras conectadas, `camera_node` muere con
  `no cameras available`.
- Cables USB largos a los ESP32: no explican los apagones de la Pi (la caída queda en el cable, del lado del ESP32);
  pueden dar reinicios del ESP32 o cortes del agente. Revisar con `dmesg` cuando estén conectados.
- `PENDIENTES.md` 0b actualizado. Sin tocar: `CONEXIONES.md` sigue en v0.6 (power bank → Pi).
- Commits y **push** (`3264b17..d3644c8`): `ed6b224` (estos documentos) y `d3644c8`
  (`firmware/brazo/scripts/prueba_articulacion.py`: signo, zona muerta a cada lado y escalón de duty por serial, con
  pulsos alternados y corte a 30° del arranque; sin ejecutar todavía).
- `/verificar-robot` (dos veces): firmware base 20/20 y brazo 18/18, `pio run` y `-e ros` sin warnings, `ros2_ws` 57
  tests OK. Única falla al final: la Pi en `34eb95d`.
- `/pi-sync`: 281 archivos (379 MB, casi todo `docs/TPF R1` y `R2`), `brazo_ik` y `mision` recompilados en la Pi,
  binarios `ros` del brazo copiados a `~/firmware/brazo`, `.commit` = `d3644c8`. **Sin flashear**: no había ESP32
  conectados (`/dev/serial/by-id/` no existe) y cambió `brazo_config.h`. Con el power bank, 5,08 V y `0x0` al terminar.
  El rsync copia `vision/CLASE_27_10_26` (ignorada por git, no excluida en la skill).
- Para cortar procesos por ssh con `pkill -f`: poner el primer carácter entre corchetes (`"[s]tart_limon.sh"`); si
  no, el patrón coincide con el propio comando y corta la sesión (exit 255).

## 2026-11-11: /pi-sync de documentos y revisión del cuaderno de la Tarea VA de R2
- `/pi-sync`: solo cambiaban `BITACORA.md`, `ESTADO.md` y `PENDIENTES.md`; sin paquetes de ROS ni firmware.
  `.commit` de la Pi = `4a2d647`. El brazo sigue sin flashear (binario de `d3644c8` en `~/firmware/brazo`).
- Revisión de `docs/TPF R2/TAREA VA/..._Limones_Grupo2_colab_version.ipynb` (ejecutado en Colab el 07/11; mismo
  código que la versión local, solo le falta "**Autor:** FB"). Cifras de la ejecución: YOLO26n, base
  `brinjalproject/lemons-segmentation` v5 (915 imágenes, solo `Lemon yellow`) + propio `limones-amarillos` v3
  (50 fotos 30/10/10, train ×3); paró en la época 51 (mejor, 31). 20 fotos propias: P 0,929, R 0,922, mAP50 0,952;
  test propio (10): P 0,96, R 0,862; matriz 110/6/14; F1 máx. 0,92 a conf 0,459. CPU Colab: 640 → 84 ms, 480 → 55 ms
  (mAP50 0,962), 320 → 47 ms (R 0,853). NCNN a 480: 9,2 MB, 71 ms en CPU x86.
- Errores en el texto (sin corregir; el cuaderno lo edita el usuario en Colab): §6.1 dice "15 de 20 fotos exactas"
  y son **16**; falta "Autor: FB" (la consigna pide *agregar* "Modificado por"); §11 dice "8 fotos de otro día y
  otro lugar" pero es el mismo limonero y `IMG_20261107_160640` está dos veces; §5.2 "precisión 1,0 hasta R 0,85"
  es ≈ 0,99 desde R 0,6.
- ultralytics 8.4.153 en la Pi (venvs `yolo` y `keepon`), igual que el cuaderno. Modelos NCNN en
  `~/vision_estereo/modelos/`; `start_limon.sh` elige con `MODELO=... CLASE=limon`.
- Usar ese modelo como **v3** en la Pi: los pesos no están (`GUARDAR_EN_DRIVE = False`; ni en la notebook ni
  accesibles por el conector de Drive, sin permiso de lectura). Hay que bajarlos o reentrenar en Colab. Ojo: la v2 es
  de limones **verdes** y esta de **amarillos** con celular (nunca vio NoIR).

## 2026-11-12: detector v3 (amarillos) en la Pi y registrador de tensión para el power bank
- **v3 reentrenada en Colab** (mismo cuaderno de la Tarea VA, `GUARDAR_EN_DRIVE = True`): paró en la época 51, mejor
  la 31 (validación propia: P 1,0, R 0,925, mAP50 0,974). Bajada a `~/Descargas/R2_TPF2026S2_limones-20261112T174504Z-1-001/`
  (`best.pt`, `best_ncnn_model/` a 480, `recolector_limones_yolo26n/`), fuera de git; también en Drive
  `Mi unidad/R2_TPF2026S2_limones/`. Las cifras de la entrega son las de la corrida del 07/11.
- En la Pi: `~/vision_estereo/modelos/limon_yolo26n_v3_ncnn_model` y `limon_yolo26n_v3.pt`. Carga con ultralytics
  8.4.153, clase `limon`, **68 ms por imagen a 480** (imagen negra, sin cámaras corriendo). Con `start_limon.sh`
  (`MODELO=... CLASE=limon`) **detecta el limón con las NoIR** (visto a ojo por el usuario, sin cifras de confianza).
- Visor desde la notebook: `ros2 run web_video_server web_video_server --ros-args -p port:=8080` en la Pi →
  `http://100.116.96.71:8080/stream_viewer?topic=/yolo/left/image_annotated` (log `~/logs/web_video.log`).
  `start_limon.sh` sin `MODELO` usa el COCO genérico (`yolo26n_ncnn_model`): así estaba corriendo al principio.
- **Registrador de tensión** `pruebas-esp32/25-teleop-pi/tools/registrar_tension.sh [segundos]` (copiado a la Pi):
  CSV cada 2 s en `~/logs/prueba_powerbank_real_<fecha>.csv` con EXT5V, potencia de los rieles del PMIC, `throttled`,
  temperatura, carga y MHz; avisa si EXT5V < 4,85 V o `throttled` ≠ `0x0`. Necesita `LC_ALL=C` (con coma decimal awk
  leía 0.1 como 0). Probado 2 s: 5,08 V, `0x0`, 2,4-2,6 W en reposo. **La prueba real (teleop 25 + visión v3 + ESP32)
  no se hizo.**
- La S3 todavía necesita el RST físico (el reinicio por watchdog de `lanzar.sh` no alcanza; sin mirar `~/logs/reset_s3.log`).
- Al final se cortó todo en la Pi (visión, visor, teleop y agentes).

## 2026-11-12 (tarde): brazo sin flashear a propósito, montaje de las cámaras en el mástil y plan de recalibración
- **Brazo:** la WROOM tiene `pruebas-esp32/20-brazo-coordinado` env `ros` desde el 11/11 (lo usa el teleop 25);
  `firmware/brazo` quedó atrás. El binario `d3644c8` de `~/firmware/brazo` NO se flashea hasta pasarle lo de 20
  (`cba197d`, PENDIENTES 000b). Push `4badf7a..cba197d` y `/pi-sync` (solo documentos; `.commit` = `cba197d`).
- **Montaje de las cámaras** (fotos del usuario: `~/Imágenes/brazo/tapa.jpeg` y `camara.pdf`): par estéreo en
  el mástil adelante a la derecha, **mirando a la izquierda** (el limonero va a la izquierda), **inclinación 0°**,
  a **32,7 cm sobre la tapa**; tapa a 26 cm del piso → **~58,7 cm del piso**. Separación medida ~10 cm (la
  calibración vieja daba 89,5 mm: soporte nuevo), centradas sobre el caño. Mástil: Ø 5 cm, centro a 5 cm del borde
  derecho de la tapa y 6,5 cm detrás del frente → **≈ (330, 245) mm de J1** en el marco de `cinematica.py`
  (x derecha, y adelante); cámara de atrás (izquierda de la imagen) ≈ (330, 195, 327) mm, la de adelante ≈ (330, 295, 327).
- Geometría estimada (FOV vertical ~41°, sin medir): a 50 / 65 / 85 cm ve de 41-77 / 35-83 / 27-91 cm del piso. El
  borde izquierdo de la tapa queda a ~45 cm de las cámaras (fuera de la imagen hasta ~0,9 m) y el árbol a ~65-85 cm.
  J1 queda ~25 cm detrás del eje óptico: el brazo en reposo aparece al fondo de la imagen, no delante del árbol.
- Riesgos señalados: el caño puede girar o flexionarse (fijarlo con un tornillo pasante y marcarlo); Pi y power
  bank arriba del mástil (esperar 1-2 s quieto antes de localizar); con el par girado 180° la cámara 0 puede haber
  pasado a la derecha (verificar con paralaje); el foco se ajustó a 55 cm (revisarlo a ~0,7 m **antes** de calibrar).
- **Tablero:** `vision_estereo/docs/Imprimir.pdf` (del usuario, sin commitear): A4 apaisado, 9 × 6 esquinas,
  cuadrado 25,000 mm (medido rasterizando a 254 dpi con OpenCV), centrado. Controlar la hoja: 10 cuadrados =
  250 mm, 7 = 175 mm.
- **Plan:** calibración estéreo con el robot **sobre una mesa** (en el piso las celdas de abajo de la imagen quedan
  a 20-40 cm del suelo); el ensayo con cinta, el limón y cámara → brazo, **en el piso**, repitiendo antes
  `medir_profundidad_tablero.py`. Prompt completo para la sesión en `vision_estereo` pasado al usuario (orden
  izq/der, foco, `config/calibracion_mastil`, criterios RMS ≲ 0,4 px y epipolar ≲ 0,1 px, z_max ~1,1 m, zona ciega, FOV).
- Pendiente del usuario: alturas del limón más bajo y del más alto del árbol de la demo.

## 2026-11-12 (noche) — TF cámara → brazo, agarre con la visión, power bank
- TF `brazo_base -> stereo_camera_link` medida en `pruebas-esp32/20-brazo-coordinado` (9 puntos, ~2 cm): x 0,1961
  y −0,2694 z 0,3833 m, roll 0,0425 pitch 0,2415 yaw 1,5810 rad (cámaras ~14° hacia abajo), con `radio_limon` 0,025
  (limón de juguete de 5 cm). Con esa TF y `punta.py` (a mano) el brazo agarró todos los limones pedidos.
- `mision.launch.py`: argumento `radio_limon` (`bcc611d`); baseline 100,3 mm en `entrenar_limon` (`8ba48ca`).
  Pi sincronizada en `bcc611d` (solo `mision` compilado; firmware sin tocar: la WROOM sigue con 20 env `ros`).
- Power bank: prueba real de 1 h OK (14:50–15:50; EXT5V 4,96–5,13 V, `throttled` 0x0, 4 W media, 10,5 W pico, 61 °C).
- Caño del mástil fijado (usuario). Falta: la misión no mueve el brazo de 20 (`brazo_ik` publica `/brazo/joint_cmd`;
  el 20 escucha `/brazo/comando` en texto).

## 2026-11-13 — Navegación y recolección autónoma (en `pruebas-esp32`)
Resumen; el detalle y las cifras completas están en `pruebas-esp32/notas/BITACORA.md` (commits `e1beae0`, `7ee08ee`,
`9921b2f`, `ba907ec`, `9a58ac5` de ese repo).
- **Base en ROS:** S3 con el env `ros` de `firmware/base` (sin cambios desde el 11/11), flasheada desde la Pi con
  `--after watchdog-reset` (arranca sola). Con 12 V: batería 11,24 V, HC-SR04 ×3, bumpers ×3, seta e IMU OK (la IMU
  era un cable; calibra el giróscopo sola al arrancar). Con micro-ROS el watchdog es de 300 ms: `/cmd_vel` continuo.
- **Odometría en el piso:** `recto 1.0` → 102,2 / 102,8 cm contra ~102 cm de cinta (< 1 %). `giro 90`: las ruedas
  se pasan ~2° cada 90° (patinan); el giróscopo acierta (~±1°). Decisión del usuario: giros con el giróscopo,
  distancia con las ruedas; frenado proporcional en `25-teleop-pi/tools/movimiento.py`.
- **Demo (decisión del usuario):** un solo arbolito en el aula (el profesor lo acepta) con marcas ArUco; GPS solo para
  la rúbrica. Marcas DICT_4X4_50 de 15 cm (`27-aruco-arbol`), ID 0 en la maceta; se ven de ~0,9 a ~4 m.
  Calibración de navegación de la cámara: `27/resultados/tf_navegacion.json` (~3 cm a 1–2 m).
- **Parada** (`26-sim-alcance-arbolito`): tronco a 70 cm a la izquierda de J1 y 15 cm adelante; 4 paradas cada 90° =
  100 % del arbolito medido (60 cm, limones de 32 a 54 cm del piso). Validada agarrando desde ahí.
- **Primera recolección autónoma completa (`recolectar.py`, 95 s):** marca a 1,4 m → girar 85° (giróscopo 85,4°) →
  avanzar 88 cm (88,8) → girar 87° (87,5°) → limón medido (7 posiciones, 0,7 mm) → agarre en 54 s. Agarró el limón.
- GPS en la Pi a 9600 baud (`-r fix:=/gps/fix`); adentro sin fix. Un corte del enlace USB de la S3 durante un giro.
- Al cierre: WROOM con 20 env `brazo` (serie). `ros2_ws/src/mision` no tiene este enfoque (ver PENDIENTES).

## 2026-11-17 — Análisis de la guía R2: celular, navegación y N3 (sin cambios en el robot)
- **Celular como sensor (GPS, IMU, magnetómetro):** la guía R2 no lo menciona; el celular solo aparece como interfaz
  (S6, E7). H2 pide IMU y GPS en la base y H3 procesamiento a bordo; §8 permite componentes comerciales: zona gris,
  consultar a la cátedra. Conclusión: no vale la pena ahora (GPS del celular 3–5 m contra 21 m del UP501, pero
  ninguno sirve para la parada de ±5 cm; magnetómetro ruidoso junto a los motores; haría falta un segundo celular en
  el mástil). Si sobra tiempo: página en `teleop_web.py` que publique la geolocalización (requiere HTTPS: `tailscale serve`).
- **Tipo de navegación de `recorrido.py`:** por estima (odometría + giróscopo) con capa reactiva (esquive con HC-SR04,
  frenado por bumper y por YOLO), sin mapa; no sigue la hilera con sensores. N3 (seguimiento, evitación, detención
  ante personas) solo parcial y simulado; no hay nodo de seguridad separado (S2).
- Con la decisión del 13/11 (arbolito con marcas), N3 se cubriría con BUSCAR + esquive, RODEAR con las marcas 1–3 y
  la seguridad con los motores andando (PENDIENTES 00a a, b, d).
- Mensaje de la sesión `pruebas-esp32` con lo del 13/11 pasado a ESTADO, BITACORA y PENDIENTES (`ecaaace`).
- Sacado de ESTADO al reescribirlo (no estaba en la bitácora): PI de las ruedas 0,89/11,1 (K 0,6 rpm/%, zona muerta
  11 %, τ 80 ms); rango de J1 45°/225° en el marco de `brazo_ik`, reposo 75°/94°/−50°, q2 −25…135°, q3 ±50°; arbusto
  con v3 y el robot quieto: Z +7 a +11 mm, detección 100 %, posición ~70 %; en Gazebo sin probar limones a menos de
  45° adelante-izquierda con el rango nuevo de J1.
- **Fecha límite nueva: 27/11/2026 (demo).** Plan día por día hasta el 26/11 en `PENDIENTES.md` (000): robot =
  usuario, software = Claude en paralelo. Recortado: hilera, EKF, app nueva, métricas detalladas, madurez, celular.
  Plan B: demostrar con `recolectar.py` si la misión ROS no llega. `CLAUDE.md`: fecha y "la demo es en el aula con un
  arbolito y marcas ArUco" (antes "al aire libre"). Commits `ecaaace`, `612aafb`, `2f10b5c`, `77b02d0`.


## 2026-11-18 / 19 — Seguridad de la base, IMU, cosecha con la visión, canasta, banderín (en `pruebas-esp32`)
Resumen; detalle y cifras en `pruebas-esp32/notas/BITACORA.md` (18/11 y 19/11) y sus decisiones.
- **Base (`cc96d1f`, este repo):** recuperación de la IMU con el I2C colgado sin reiniciar (9 pulsos en SCL + STOP,
  reinicia Wire y el MPU conservando el bias, cada 1 s como mucho; `imu_rec` en `/base/estado`). Probada en placa: la
  seta corta los 5 V de la IMU y al soltarla vuelve sola (`imu_rec=1`). En la S3: `base_ros_20261117_imu`.
- **Seguridad con los motores (PENDIENTES 00a d, hecha):** frena solo el HC-SR04 del medio (tope lineal 50 → 20 cm);
  en el piso para a 20 cm justos a 0,10 y 0,20 m/s. Bumpers (frente para el avance, costados cortan el giro), seta y
  vuelco (25,8–26,6° de pitch) OK, enclavados; `r` por `/base/comando` rearma. Herramientas `prueba_frenado.py` y
  `ver_inclinacion.py` (`25-teleop-pi`). HC-SR04 derecho cambiado por el usuario.
- A vigilar: un `atasco` aislado del encoder izquierdo (falso contacto, GPIO 15/16); 3 cortes del USB de la S3 el 18/11.
  Los "reinicios" de la Pi eran apagados del usuario (powerbank OK). La cámara derecha no aparecía: cinta al revés.
- **Brazo (firmware 20, `brazo20_serie_20261118h.bin`):** pinza nueva **RDS3218** (el MG996R vibraba; abierta 500 µs,
  cerrada 1200); pose plegada y **`soltar` en una canasta sobre la tapa** (12,5–14 s; 28–30 s ida y vuelta con `mvp`);
  homing que acepta J2/J3 a ≤ 2° sin quedar firmes; velocidad 1 por defecto.
- **Cosecha con la visión (`punta.py cosechar N`):** altura corregida `z = 23,1 + 0,718·z_visión` (3 limones con
  cinta); entra 2,8 cm más allá del centro, desprende (tirar 2 cm, muñeca 90°, J1 +5°), va a la canasta, confirma con
  la visión y reintenta. **Primera cosecha de 3: 2 en la canasta, ~34 s cada uno.** Ajuste fino de 9 puntos (costado
  según el lado de la imagen, ±2,4 → ±1,6 cm), sin probar en una cosecha.
- **RODEAR** (`ir_a_parada.py --rodear`) y **banderín único + BUSCAR** (`--banderin --buscar`: una sola marca en un
  palo, girar de a 30° hasta verla) programados y simulados; sin probar en el robot. Marcas 1–3 pegadas.
  `banderin.json` sin medir. Espacio para la prueba: mínimo 4 × 4 m (mejor 5 × 5).
- **`docs/resumen_pruebas_20261119.pdf`** (16 págs., no técnico): las pruebas 00–27 en orden de fechas, línea de
  tiempo y lo que falta para la demo; hecho con reportlab en `pruebas-esp32` (script fuera del repo) y anotado en
  `INDICE.md`.

## 2026-11-19 (tarde) — Pi: FastAPI y red del laboratorio; manual v1.1
- **FastAPI en la Pi** con apt (`python3-fastapi` 0.101, `python3-uvicorn` 0.27, Pydantic 1.10): mismo Python 3.12 que
  `rclpy`, sin venv ni `--break-system-packages`. Prueba `~/web_estado.py` (fuera del repo): nodo `rclpy` en un hilo +
  FastAPI en el 8000, `GET /estado` con el último `/base/estado`. Anda por Tailscale; da `null` porque la S3 no abrió
  sesión: agente de la base lanzado a mano (log `/tmp/agente_base.log`), falta el reset de la S3 con 12 V apagados.
- **Red:** la Pi estaba en el hotspot del celular (Tailscale por el relay DERP de São Paulo, ~190 ms). Al cortarlo
  entró a FIUNA (todas las Wi-Fi con prioridad 0). `LabEquiposMedicos` pasó a **prioridad 10** (`sudo nmcli connection
  modify ... autoconnect-priority 10`; hace falta `sudo`): IP local 192.168.1.159, Tailscale directo en 6 ms.
- Huella SSH de la Pi (ED25519): `SHA256:hEUqR0zzdEsSXpU0WSYQh60J0wPiwVuhECggKj4wEgE` (para quien entre por primera vez;
  compartir la máquina desde el panel de Tailscale con **Share**). Ubuntu 24.04.5, kernel `6.8.0-1064-raspi`.
- **Manual v1.1** (`docs/manual/`, 79 págs.): capítulo nuevo `11b_demo.tex` (arbolito con marcas, parada, `recolectar.py`,
  resultados y lo que falta) y al día mecánica (J1 correa 18→84, rango −30°/90°, doble helicoidales, balancín 60 mm,
  RDS3218 500/1200 µs), visión (`calibracion_mastil`, v3, u ≥ 280 px), misión (TF del 12/11; no mueve el brazo real),
  firmware (aviso del firmware 20, `imu_rec`), puesta en marcha (scripts, reset de la S3, red de la Pi), diagnóstico,
  estado al 19/11 y referencia. Compila sin errores; el único desborde de margen nuevo no es nuevo (diagrama de la FSM).
  `manual.pdf` sigue fuera de git: subirlo a Drive.
- LiPo Zeee 3S: carga hasta 12,6 V (4,20 V por celda) en BALANCE a 4 A (0,5C), ~2–2,5 h desde 9,9 V.


## 2026-11-19 (noche) — Simulación de la demo afuera: banderín ArUco e hilera de arbolitos (`893ade7`)
- **Pedido** (prompt armado en la sesión de `pruebas-esp32`): simular en Gazebo la navegación de la demo **afuera** con
  un banderín ArUco (ID 0) y una hilera de 2-3 arbolitos, ida y vuelta, y medir cada parada contra la pose real.
  Respuestas del usuario: limones solo hasta 52 cm, `python3-opencv` como dependencia, cámara de navegación en el urdf
  (`camara:=nav`), navegación dentro de `nodo_mision`, corregir `CLAUDE.md` y la memoria ("aula" → afuera).
- **`mision/navegacion.py`** (sin ROS): BUSCAR (30° con el giróscopo, 1,5 s, hasta 360°) → UBICAR (mediana de 3 s →
  banderín y árboles en `odom`) → IR_A_PARADA (directo o por una entrada sobre la línea de paradas, 1 m antes del
  banderín) → COSECHAR (misión 6 s en ESPERAR) → AVANZAR → VUELTA_U (dos cuartos de vuelta antihorarios) → CIERRE
  (vuelve frente al banderín y mide el error acumulado). Rechaza caminos con J1 a < 45 cm del banderín o de un tronco.
  Rectas apuntando al fin del tramo (con 0,5° de error al apuntar quedaba 1,3 cm de costado) y en tramos iguales.
  Hilera: `mision/config/hilera_arboles.json` (derecha/frente mirando la marca, como `banderin.json`, con lista).
- **`mision/nodo_banderin`**: `/left/image_rect` → `cv2.aruco` → `solvePnP` IPPE_SQUARE → `/banderin/pose` en
  `base_link`. `nodo_mision navegacion:=true` publica `/navegacion/estado`.
- **`simulacion`**: modelos `arbolito` (maceta 33 cm, copa r 10 cm, 60 cm) y `banderin` (textura ID 0 en una malla OBJ:
  en una caja Gazebo la repite en 6 caras); `mundo_arbolitos.py` (el launch genera el mundo y la hilera con
  `arboles`/`separacion`); `registro_nav` → `resultados/nav_<fecha>.csv`; urdf `camara:=nav` (57,4 cm, 6,5°, f 672);
  `limones_sim`/`camara_info_sim` con f y u_min como parámetros; `/sim/cosechado`.
- **Hallazgos:** (1) con la cámara v1 (0,85 m, 28°) el banderín sale de la imagen a > 1,7 m; (2) **con el reposo
  J1 = 75° la pinza tapa el centro de la cámara de navegación** (BUSCAR daba la vuelta sin verlo): en este mundo
  reposo J1 = 0° (`brazo_sim reposo_j1`); (3) dos Gazebo vivos a la vez (un diagnóstico que no se cerró) dan una pose
  inicial falsa: verificar `ps` antes de lanzar; `ros2 topic hz` no muere con `timeout` (SIGTERM).
- **Resultados** (3 árboles, 2 lados, RTF ~0,43, ~20 min por corrida): (−2; 0,5; 17°) 6/6 paradas, 17 limones,
  cierre 2,5/2,0 cm; (−1; −1,5; 115°) 6/6, 15 limones, cierre 4,2/1,1 cm; (−2,5; 1,2; −143°) **3/6** (lado B
  +5,5-5,6 cm adelante), 17 limones, cierre 2,3/4,6 cm. Rumbo de las paradas < 0,5°. Causa de las 3: el detector mide
  el banderín ~2 % más lejos (2,23 m contra 2,20; desde 2,8 m, ~5 cm) y toda la hilera queda corrida a lo largo.
  Propuesto (sin hacer): volver a medir el banderín desde ~1,2 m antes de la parada 1.
- 81 pruebas `colcon test` (brazo_ik 9, mision 55, simulacion 17). Sin hacer: ruido de odometría (opcional).

## 2026-11-20 / 21 — App Arturito: recolección desde la tablet (detalle en `pruebas-esp32/notas/BITACORA.md`)
- La app y el puente de Mathias (hechos con Codex) pasaron a `app/` (app 0.8.0 → 0.11.1, puente 64 → 92 pruebas,
  `b707a8e`…`ac7c6ef`). WROOM al micro-ROS actual del 20 (`750ba4c`); visión v4; Pi con la fuente oficial de 27 W
  (con el power bank se reiniciaba por bajo voltaje).
- **Misión del puente** (`collection_mission.py`): limón a 50–55 cm de J1 (si ya está y tiene plan no se mueve; si no,
  se acerca en su dirección hasta 53,5 cm, nunca retrocede); en la parada solo vale el limón a < 12 cm de donde se
  esperaba (el estéreo daba un punto del follaje a 42 cm); agarre de `punta.py` (+2 cm, `GRASP_RAISE_MM`) y canasta;
  el siguiente limón se mide desde ahí; al final (o tras un fallo) brazo al reposo y base al cero por la odometría
  (girar, retroceder recto a ≤ 6 cm/s, girar). Usa `~/scripts/27-aruco-arbol/tools` y `~/scripts/20-brazo-coordinado/tools`
  de la Pi; los planificadores corren en otro proceso (en un hilo el estado de la base envejecía y se cortaba la sesión).
- Registros: `~/arturito-bridge-0.4.0/data/missions/` (eventos + rosbag); pedidos con tiempos en
  `~/arturito-bridge-0.9.0/bridge.log`. Reiniciar el puente borra el cero (se puede pasar con `ARTURITO_RESTORE_ORIGIN_JSON`).
- **Resultados:** 1 limón a la canasta y vuelta al cero (0,9 cm / 4°, ~2 min); con 2, 1 de 2 (el bajo, ~30 cm del
  piso, falló dos veces).
- **App 0.12.0** (21/11, `d57b174`, `d514d7d`): en Estado, dibujo del robot que ilumina cada sensor activo y 8 pitidos
  (SoundPool, `model/SensorAlerts.kt`): ultrasonidos a ≤ 20 cm (se repiten cada 1,5 s), bumpers por bit, IMU > 25° o
  `VUELCO`, seta; prioridad seta > IMU > bumpers > ultrasonidos; en cualquier pestaña mientras haya conexión; se
  puede silenciar. Instalada; sin probar con el robot.

## 2026-11-21 (madrugada, 2) — Seta y vuelco sin `r`, ajuste fino del agarre, homing tolerante
- **Docs:** `/verificar-robot` antes del push (firmware 20/20 y 18/18 sin warnings, `colcon test` 81, rutas OK;
  fallaban ESTADO > 80 líneas y la Pi atrasada); ESTADO achicado; push `ac7c6ef..5f34709`; `/pi-sync` (95 archivos,
  `mision` y `simulacion` compilados en la Pi, `.commit` `e630789`; la skill excluye ahora `.pytest_cache/`).
- **Prueba de la app 0.12.0 con el robot:** conectada, los 8 sensores con dato; la seta se encendió y quedó
  enclavada al soltarla (firmware de entonces), rearmada con `r` por `/base/comando`.
- **Seta y vuelco sin enclavar (`ff9172d`, pedido del usuario; ver DECISIONES):** `SeguridadBase` sin `rearmar()`;
  vuelco con 3° de histéresis; `main.cpp` anula el comando en emergencia o vuelco; `capa_ros.cpp` desarma la base
  (hace falta `armar`); `s` borra las fallas de rueda; sin comando `r`. Pruebas 20/20, `esp32s3` y `ros` sin warnings.
  **S3 flasheada** con `~/firmware/base_ros_20261121_sin_r` (respaldo: `~/firmware/base_ros_20261117_imu`); abre
  sesión. La prueba de la seta suelta sin `r` quedó sin hacer.
- **Ajuste fino del agarre (`punta.py ajustar`, firmware serie):** 5 puntos en
  `20/resultados/ajuste_20261121.csv` (los 9 del 18/11, con el v3, en `resultados/ajuste_viejo/`). `ajuste fin`:
  adelante constante **+2,7 cm** (±3,3 → ±2,3 cm), izquierda ~+2,4 cm con altura y lado (±2,9 → ±0,4), arriba sin
  corrección (±2,1; el punto 5 pedía +4,6, distinto al resto). El punto bajo (27 cm) quedó con J2 en su tope (80°);
  a 45–46 cm de J1 y 27 cm del piso no llega (franja). `GRASP_RAISE_MM` (+2 cm) se deja.
- **Error al flashear:** `brazo20_serie_20261119.bin` es una **imagen completa** (va en 0x0); grabada en 0x10000
  la WROOM quedó en bucle de `SW_RESET` (12 V apagados); arreglado regrabando en 0x0. El micro-ROS
  (`~/arturito-build/20261120/firmware.bin`) es solo la app (0x10000). WROOM de vuelta al micro-ROS al terminar.
  `punta.py` sin terminal: `~/ajuste/iniciar.sh` (lee comandos de `~/ajuste/in.txt`) y `~/ajuste/consola.sh`
  (`ssh -t r2d2@100.116.96.71 ajuste/consola.sh`).
- **Homing desde la app cortado** ("Homing interrumpido por falta de comunicación"): el puente exigía un aviso cada
  0,22 s y la Pi cargada a veces se atrasaba; el brazo terminó (c=111) pero quedó `arm-homing-pending`. **`HOME_LEASE`
  = 1 s** solo en el homing (`bdf6857`, 92 pruebas en la Pi). Puente reiniciado con `~/arturito-bridge-0.9.0/lanzar_puente.sh`
  (respaldo `physical_control.py.antes_home_lease_20261121`); carga el ajuste de 5 puntos. Un `pkill -f` sin anclar
  cortó la propia sesión ssh (el patrón estaba en el comando).
- **Al final la Pi quedó offline** (Tailscale "last seen 1m") y la tablet desconectada del USB: sin diagnosticar.

## 2026-11-21 (tarde) / 22 (madrugada) — Recolección, modo Recolector, visión a pedido y validación de profundidad
- **Puente (`app/robot-bridge`), en la Pi `~/arturito-bridge-0.9.0`:** el cero mide 3,8 s (la app corta «Calcular
  cero» a los 4,5 s; `97f99bd`) y acepta 2 lecturas / 30 mm (`c934bdd`): al llegar se mide estricto. Sin limón a la
  vista guarda solo la pose y la recolección gira 15° y 25° a cada lado (`86450db`, app 0.12.1). Si al llegar el
  limón no está donde se esperaba, cosecha según la medición de ahí (`2753558`). Estado del brazo válido 600 ms
  (`ec3d001`). Limones altos: con +2 cm el camino a la canasta salía de la franja de J2/J3; ahora prueba a la altura
  medida (`603e241`); el cero prefiere limones a 33–64 cm del piso y el error lo dice (`c5b1cd8`, `03168bd`). 360 s
  para el primer limón y 90 s propios para volver al cero (`8e7b523`). Rechazos del mando en `bridge.log` (sin commit
  hasta este cierre). Reiniciar el puente conservando el cero: `ARTURITO_RESTORE_ORIGIN_JSON` con el
  `navigation_origin` de `/api/v1/telemetry` (sin `displacement`).
- **Cosechas:** 1 limón con acercamiento (girar 71°, avanzar 23 cm) y **2 de 3 sin mover la base** (el 1.º al segundo
  intento). Limonero subido 19 cm: limones a ~63 cm del piso; con el agarre a la altura medida la pinza pasa ~3 cm
  abajo (a ~66 cm no hay camino seguro a la canasta; 3 cm más arriba hay agarre pero no canasta).
- **Modo Recolector** (`5f6224f`, app 0.13.0; pedido del usuario): base quieta, escaneo de 3 s, lista guardada,
  visión apagada, un agarre por vez, brazo al reposo; sin verificación final (pedido del usuario, `4290b2a`); saltea
  limones a < 8° adelante de J1 (`1bd1020`: uno a 6° pedía J1 < 3° y el firmware cortó).
- **App 0.14.0** (`47ad2a6`): en Control, Modo manual | Recolector | Recolección; sin la pestaña Misión.
- **Visión a pedido** (`4290b2a`): sin pedido de la app 30 s (y sin misión) el puente apaga el grupo de
  `start_limon.sh`; con un pedido la relanza (estéreo lista en ~21 s, probado). **El SIGSTOP (`95d0131`) dejó a la
  cámara izquierda sin publicar**: descartado. Ojo: `ros2 topic hz` desde otra terminal no ve los tópicos tras un
  rearranque (Fast DDS); verificar con lo que ve el puente o con el log del detector.
- **Hardware:** encoder de la rueda izquierda flojo (`LEFT_WHEEL_FAULT` "atasco": giraba a fondo); arreglado y
  probado con `w 15 0 0.5` (izq y der simétricas, 12 cm / 37°). IMU `SIN_DATOS` tras tocar cables, volvió sola.
  **WROOM se cayó del USB** al moverse la base (error -71; pulso EN por RTS con 12 V apagados); la S3 tuvo cortes
  (`pings_fallidos`, `cortes=4`). **La Pi se apagó de golpe ~6 veces** (sin apagado en el journal; a veces
  `throttled=0x50000`, 4,90 V): alimentación sin resolver. **Homing con "J3 CORTADA … no avanza"** desde el reposo:
  `homingDutyMax` 50 % y 1,5 s no despegan J3 quieta; moverla con el joystick y repetir el homing funciona.
- **Validación de profundidad (repo `vision_estereo`, `43edacc`, `0b6e3fb`):** grabaciones en
  `datos/validacion_profundidad_20261122/` (Pi y notebook, fuera de git; `grabar.sh`, `casos.csv`): d60, d75, d90,
  hoja_delante y tapado_mitad (estos dos son la **misma escena**); inclinado y punta omitidos. Fx 672,1 px.
  `herramientas/comparar_profundidad.py`: con el limón a la vista, actual = nuevo (desvío 0,6–1,4 mm, error −0,8 /
  −2,9 / −2,2 cm, igual en los dos); oclusión por ramas: el actual aceptó 24 coordenadas con error > 3 cm (midió la
  rama), el nuevo rechazó todas por **< 15 % de píxeles válidos** (había 1–9 %). La banda de tamaño no separó rama y
  limón. Los saltos 64 ↔ 88 cm de la tarde no aparecieron en las grabaciones.

## 2026-11-23 — App sin USB (Tailscale), arranque automático en la Pi y mando manual como el teleop
- **Conexión de la tablet sin USB:** la tablet entra por **Tailscale** con la misma cuenta que la Pi (al principio
  estaba en otra cuenta; también se puede compartir solo `r2d2-desktop` desde `login.tailscale.com/admin/machines` →
  Share). El puente escucha en la IP de Tailscale `100.116.96.71:18006` (`61eae8d`); el mando y la misión aceptan
  clientes de `100.64.0.0/10` además de `127.0.0.1` (puente `7533eea`, app 0.14.1 `4a74d19`); la red del lab sigue
  bloqueada. Servicio de usuario **`arturito.service`** (habilitado, linger sí): corre `arrancar_pi.sh` al prender.
  `conectar_tablet.sh` (`fab2a49`) queda para el túnel USB con reconexión. Latencia tablet–Pi por Tailscale: directa,
  3–10 ms. La app no deja escribir la dirección con el **teclado físico Xiaomi** enganchado (no sale el de pantalla):
  se cargó por `adb shell run-as py.edu.fiuna.arturito` en `shared_prefs/bridge.xml`.
- **Base sin mensajes tras reiniciar:** el procedimiento de siempre (12 V apagados, `esptool --after watchdog-reset
  chip-id`, relanzar su agente) la recuperó.
- **"Brazo ocupado o en estado inválido":** estados del firmware 20 (`main.cpp`): 0 suelta, 1 yendo, 2 llegó, 3 firme,
  4 frenada, 5 mov, 6 homing. Al soltar el joystick las articulaciones pasan por 1 y 2 hasta 0,6 s (grabado); el
  puente solo esperaba 0,3 s y no aceptaba 1 (`9b5b8e9`: 1 válido moviendo y 1 s después). En **combinado**, al
  manejar la base el brazo se sacude y pasa a 1 sin tocarlo (corrección del sostén): vale hasta 2 s (`d613974`).
- **"Hay otro mando ROS activo o falta un controlador":** coincidió con una reconexión de la S3 (17:28:35). En modo
  solo brazo ya no corta (`c28bd0b`). `bridge.log` ahora anota el estado del brazo en cada corte y se acumula entre
  arranques (`b501a47`; antes se pisaba y se perdió el corte de las 17:52).
- **Velocidades como `teleop.html` (25):** brazo hasta 1 rad/s con control 10–100 % (60 % por defecto; antes fijo
  0,15 rad/s), giro de la base hasta 1 rad/s (antes 0,15; también `MAX_ANGULAR_RAD_S` 0,5 → 1,0 = `wMax` del firmware)
  (`6f1f1c5`, `ad605ac`). Pinza: velocidad de apertura y de giro 15–180 °/s con la rampa del firmware (`pz w` / `mn w`;
  arranca en 45 °/s) (`449a7c9`). Alertas: los 8 `.ogg` normalizados a −1 dB de pico (+11 a +15 dB). **App 0.15.1**
  instalada.
- **Cortes de la S3 (6 hoy: 16:57, 17:05, 17:06, 17:23, 17:28 y uno antes):** sin desconexión USB en el kernel ni
  baja tensión (`throttled=0x0`). El firmware declara corte con 3 pings seguidos sin respuesta (cada 500 ms, espera
  100 ms). Medición de 15 min (`medir_enlace_base.py`, `~/logs/enlace_base_*.csv`): ~2,5 pings fallidos/min parejos
  con visión prendida o apagada, CPU 8 % u 78 %, brazo quieto o moviéndose; **ningún corte**. Reiniciar el puente
  tampoco corta. Causa sin encontrar; si molesta: espera del ping 250 ms o 5 pings (reflashear la S3).
- Antigravity (IDE de Google) como revisor: no antes de la demo; Codex ya revisa. Si se quiere un segundo revisor,
  Gemini CLI en solo lectura.
- **S3 "sin mensajes" al prender la Pi: era el bootloader.** La S3 se alimenta del USB de la Pi y arranca con ella;
  `esptool --before no-reset chip-id` conectó sin resetearla ("Staying in bootloader"): no corría el firmware. No
  es el agente: la revisión corre antes de abrir el puerto y ya estaba ahí. Descartado antes: que la S3 no transmita
  hasta recibir algo (`despertar_s3.py`: 0 bytes antes y después). `arrancar_pi.sh` la reinicia **solo si está en
  bootloader** (en bootloader no controla los IBT-2; OK del usuario sobre la regla de los 12 V) (`f256312`,
  `84ec6c6`); probado con un reinicio de la Pi: rescatada a las 18:35:01 y la base en línea sola.
- `ros2 topic echo` se colgó en la Pi y no respondía a `timeout` tras matar procesos de ROS: 100 archivos
  `fastrtps_*` trabados en `/dev/shm`; borrados y reiniciado `arturito.service`. Al reiniciar la Pi se limpian.

## 2026-11-23 (noche) — Agarre horizontal, Recolector que se reubica y cosecha todos, planificador 3× más rápido
- **Aproximación (`punta.py`, pruebas-esp32):** J1 ya giraba primero. La punta no se recoge a menos de ~43–44 cm de
  J1 a ninguna altura (franja): entrada horizontal máx. = distancia del limón − 44 cm (a 53 cm, 7 cm). Entrada de
  20/15/10/7/5 cm, la más larga (`c1de0f1`); tras cerrar **baja** 5 cm en vez de subir (`tiron <atrás> <abajo>`).
  Comparado en 30 posiciones: mismo alcance (28/30). Recolección: parada a **60 cm** de J1 (entra ~15 cm; `021cb92`);
  la cámara ve el limón a 75–91 cm (límite 95).
- **Puente trabado (19:35):** el hilo principal en un `futex` de la memoria compartida de Fast DDS que dejaron los
  procesos cortados con mis reinicios (116 `fastrtps_*` en `/dev/shm`). El puente ahora usa solo UDP
  (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, `546e021`).
- **Modo Recolector que se reubica** (`d11feb4`, `0116f7a`): deja el limón a 60 cm y 15–35° con la orientación final
  libre (la de menos movimiento; atrás ≤ 20 cm). Simulado con los planificadores reales: 48/48 posiciones (40–85 cm,
  −40° a 40°, 35–55 cm del piso) con agarre entrando 15 cm. Dos cortes por vencimiento del mando (0,22 s): la
  búsqueda no lo renovaba (`9f45c23`) y prender la visión en medio de la misión cargó la Pi (`d3f010c`: queda prendida).
  **Probado:** reubicado (girar 18°, avanzar 21 cm) y 1 limón a la canasta.
- **Cosechar todos los del escaneo** (`b950154`, app 0.15.2 sin cantidad): posiciones guardadas en el marco odom
  (centro de giro = `CENTRO_GIRO` de la navegación, verificado contra `planear`); antes de cada uno se reubica si hace
  falta, mide y corrige las guardadas; uno perdido de vista se agarra con la guardada. Probado: 3 de 3 (el operador
  cortó en la canasta del 3.º).
- **Velocidad de cálculo:** `planear_salida_max` probaba retrocesos imposibles desde 40 cm (9,9 de 11,5 s del plan);
  arranca en radio − 420 mm: planes idénticos en 24 casos, 133 → 42 s; en la Pi 2–3,5 s con la visión prendida
  (`a68328b`). El Recolector ya no verifica después de la canasta (−8 s, `cb89fc1`). Misión de 1 limón: ~1:50 → ~1:15
  (estimado).
- **Punto de agarre** (pedidos del usuario en el robot): `GRASP_RAISE_MM` 20 → 7,5 → −2,5 → 12,5 → **32,5**;
  `AGARRAR_ADELANTE` 28 → 13 → −7 → **−27**; `AGARRAR_IZQUIERDA` 12,5 → **−7,5** (2 cm a la derecha con el limón a
  ~86 cm de la cámara). Varía ~2 cm entre mediciones: ajustar con 2–3 agarres seguidos.
- **Pinza en manual sin responder:** tras un corte de 0,22 s el puente esperaba una entrada neutra y la pinza no
  contaba como neutra mientras la app la reenviaba: se esperaban mutuamente (`8e90d0a`). Después **el servo no se
  movía** aunque el firmware le mandaba 545 → 1115 → 500 µs: hardware (servo, cable o buck 3), sin revisar.
- **Homing "fuera de rango":** J2 25,08° y J3 24,7°; el firmware pide J2 ≤ 25 y `j 2 10` sale de la franja: la
  recuperación va al reposo coordinado `mv 3 17 4` (`387b48a`) y acepta el estado 5 mientras tanto (`7832adb`).
- **S3 muda a las 20:34** (sesión nueva y sin publicar, no en bootloader): reset. Distinta del bootloader al prender.
- Error de proceso: un encadenado cargó y commiteó con un test fallando (el exit era del `grep`); desde ahí se carga
  solo si la suite dice OK.

## 2026-11-25 — Recolector más rápido y robusto, Rodear árbol, CPU, batería, homing plegado, app en el teléfono
- **Tiempos** (registros de misiones): medir+planear 12–13 → 4–8 s (la medición corta con 3 lecturas firmes del
  limón buscado, hasta 8 s si se hamaca); reubicarse desde la canasta sin pasar por el reposo (16 s). En DESPLEGAR el
  brazo tapaba la cámara izquierda al medir: se reubica con el brazo en la canasta (`f341379`).
- **Robustez del Recolector:** limón que no se ve al medir se saltea; cada medición a un solo limón guardado;
  "sin cuentas" se repite hasta 3 veces; agarre fallido -> pinza vacía al reposo / con algo a la canasta y ese limón
  se reintenta una vez (`6cafc72`, `202a5a4`, `259717f`).
- **J1 trabada en la canasta** ("sin cuentas" a los 150 ms de `CFG_J1`, aun con `ff 1 17 17 45 17` no despegó; con
  el joystick sí): para salir de la canasta J1 va con `jv -0.90 0 0` hasta su destino y el mv termina (`39609a4`).
  **Sin probar en el robot.** Arreglo de fondo: `sinCuentasMs` de J1 en el firmware 20 (reflashear).
- **Homing:** fuera de la franja sube J2 hasta 24° (`43f8afd`); desde el brazo plegado pasa por (J2 46,7°, J3 50°)
  antes del reposo coordinado, hasta 2 recuperaciones (`f175401`, **sin probar**).
- **CPU:** con limones a la vista la visión usa ~2,4 núcleos; el puente se atrasaba > 300 ms y la S3 cortaba por
  "sin comandos" (`BASE_SAFETY_NOT_OK`). Visión con nice 10 (`pruebas-esp32` `f629723`), planificador nice 5
  (`4a04097`). Volvió a cortar una vez (18:15, `/cmd_vel` sin huecos hasta que el puente se trabó ~1 s): quedó
  `faulthandler` en `run_pi.py` que escribe en `bridge.log` la traza de los hilos si el lazo se atrasa > 0,3 s
  (`1e7f701`; buscar `Timeout (0:00:00`). Sospecha: `exclusive()` (count_publishers) en cada `tick`.
- **Batería:** la S3 lee ~4 % alto (12,31 V con 11,8 en el tester): `BATTERY_SCALE` en `ros_source.py` (`857a376`);
  el `BATERIA_BAJA` de la S3 salta a ~10,06 V reales (pasar al firmware: `BATERIA_DIVISOR`). BASE_CRITICAL_FLAG = SETA,
  VUELCO o BATERIA_BAJA.
- **Rodear árbol** (tarea aparte en Control, app 0.15.5): tronco del primer escaneo, 1–4 paradas antihorario cada 90°
  en saltos de 45°, en cada una como el Recolector, vuelve siempre al primer escaneo (con < 4 por donde vino, sin
  marcha atrás). Objetos: espera 5 s, después círculo 50/80 cm más afuera. Simulado (scratchpad, `drive_step` real):
  vuelve a 0–3 mm, tronco >= 73 cm. Espacio: 3 × 3 m (4 × 4 con objetos). **Sin probar en el robot.**
- **App:** 0.15.4 escala el panel en un teléfono acostado; Poco X6 Pro con 0.15.5 y la clave cargada por `run-as`.
  El teléfono tenía ~1 s de demora (ahorro de energía del Wi-Fi, otra subred): el puente corta el mando (0,22 s).
- **Manual v1.2** (`a744dcd`): demo desde la app, tiempos, estado, diagnóstico, CPU.
- La Pi se reinició sola una vez (~14:47, `throttled=0x50000`).


### 2026-11-25 — TFmini-S: documentación del cableado previsto
- A pedido del usuario, agregado a `docs/html/placa_wroom.html` (cableado interactivo, plano y tabla) y
  `conexiones.html`; regenerado `todo.html` con enlace desde el sensor al detalle de la WROOM.
- Fotos identifican TFmini-S UART de 5 V, sensor de un punto. Verde TX → GPIO 13 (RX previsto), negro → GND,
  rojo → bornera de 5 V disponible (confirmada por el usuario), blanco RX aislado. Nunca al buck de servos de 6 V.
- Montaje previsto al costado de la caja, arriba del bumper izquierdo, mirando a la maceta. Posición y orientación
  MEDIR; fuente disponible no implica tensión medida. Cableado físico, lectura e integración a Rodear árbol pendientes.
- Sin cambios de firmware, flasheos ni copias a la Pi. Las páginas publicadas en Claude quedan pendientes de
  republicar en sus mismos enlaces; esta sesión no dispone de una herramienta para editar esos artifacts.

### 2026-11-25 (~21:31) — Traspaso a Claude: TFmini-S en brazo coordinado y app
- Usuario confirmó sensor alimentado y conectado: verde GPIO 13 WROOM, rojo bornera 5 V, negro GND. Usará
  Poco X6 Pro. No informó medida de tensión; posición/orientación exactas siguen MEDIR.
- En `../pruebas-esp32/20-brazo-coordinado`: driver puro `lib/TFminiS/TFminiS.h`, integración `src/lidar.cpp`,
  `include/lidar.h`, pin en `pins.h`; `main.cpp` inicia y atiende UART1 RX. Parser de tramas binarias de fábrica,
  checksum, intensidad >=100 sin saturación, 0,1–12 m, caducidad 300 ms; descarta buffer atrasado/lleno.
  `capa_ros.cpp/.h` publica `/range/lidar_izq`, `sensor_msgs/Range`, 10 Hz, metros, `lidar_izq_link`, NaN si
  inválido/vencido, hora sincronizada con el agente. No se inventó TF ni se modificó el control de motores.
- `pio test -e native`: 5/5 OK. `pio run -e brazo -e ros`: ambos OK sin warnings (log conservado en
  `docs/diagnosticos/20261125_lidar/compilacion_firmware.txt`). Fuentes del brazo previos al cambio coinciden
  con `750ba4c` en src/include/lib/platformio.ini. No se flasheó; NO usar `firmware/brazo`.
- Puente: suscripción en `ros_source.py`, fuente `range_lidar_left` en `telemetry.py`; pruebas de expiración
  y de la suscripción (`test_telemetry.py`, nuevo `test_ros_source.py`); contrato en `API_V1.md`.
- Android: `RobotDashboard.kt` agrega «LiDAR izquierdo» a Sensores de distancia; versión 0.15.6 (41).
  Gradle assembleDebug/testDebugUnitTest/lintDebug: BUILD SUCCESSFUL, 34 pruebas sin fallos/errores; lint 7
  warnings (GradleDependency x2, NewerVersionAvailable x1, UseKtx x4), cero errores.
- Puente: `.venv` del repo es de Windows; se creó `/tmp/arturito-lidar-venv` con requirements.txt. La suite se
  trabó dentro del sandbox en TestClient; afuera ejecutó 124 pruebas: 6 fallos + 4 errores (falta NumPy),
  8 omitidas (NumPy/OpenCV). Se instalaron NumPy 2.5.5 y opencv-python-headless 5.1.0.95 y se iba a repetir,
  pero el usuario interrumpió para pasar a Claude ANTES de que arrancara el comando. No existe log final.
  Resultado fallido conservado en `docs/diagnosticos/20261125_lidar/pruebas_puente_sin_numpy.txt`.
- ADB primero informó no permissions. `sudo -n setfacl` falló por pedir contraseña; no cambió permisos.
  La ACL ya daba acceso al usuario: reiniciar ADB resolvió. Poco serial `MRZ58HIN8TPNLFDY`, modelo 2311DRK48G.
  Consulta al cerrar confirma **app instalada 0.15.5 / code 40**: la instalación de 0.15.6 NO llegó a ejecutarse.
- Pi consultada solo en lectura: servicio arturito activo; WROOM ttyUSB0 y S3 ttyACM1 a las 21:21.
  Existe `~/arturito-build/20261120/firmware.bin` (419824 bytes); dos rutas históricas de respaldo de flash no
  existían, verificar respaldo antes de flashear. No se copiaron archivos, reiniciaron servicios ni mandaron movimientos.
- Al comienzo se encontró `Timeout (0:00:00.300000)` tras 19:07:44 en bridge.log: hilo ROS en create_subscription
  → ros_source._update_subscriptions. No se completó la traza del hilo principal ni se probó causalidad.
  Buscar con `grep -a`: el log contiene bytes binarios. `watch_stalls` sigue instalado, sin cambios.
- HTML y docs actualizados, `todo.html` regenerado; artifacts publicados siguen pendientes de republicar.
  **Sin commits ni push en ninguno de los dos repos**, por suite pendiente. Prompt completo: `docs/CONTINUAR_CLAUDE.md`.

### 2026-11-25 ~21:56 — TFmini-S cargado en el robot (Claude)
- Suite del puente con NumPy/OpenCV: 124 OK (una prueba de collection_mission falló una vez por tiempo con la suite entera; sola y en HEAD anterior pasa siempre). Parser TFmini 5/5.
- App 0.15.6 (versionCode 41) instalada en el Poco (hizo falta `adb kill-server`).
- Pi: `ros_source.py` y `telemetry.py` nuevos en `~/arturito-bridge-0.9.0` (copias `*.antes_lidar`); solo se cortó y relanzó el puente y el agente del brazo (S3 y visión siguieron).
- WROOM, 12 V apagados: respaldo completo `~/arturito-build/20261125_lidar/respaldo_wroom_20261125.bin` (4 MB; a 460800 el CH340 corrompe, se leyó a 115200, ~7 min) y `write-flash 0x10000 firmware.bin` (20-brazo-coordinado env ros, `67f5d7f`, sha256 0ae6269b…), hash verificado.
- `/range/lidar_izq` llega con frame `lidar_izq_link`: 0,28–0,29 m con el robot quieto. Falta comparar con cinta y ver la fila en la app.

### 2026-11-25 ~22:30–22:50 — Primera prueba de Rodear árbol con lidar (Claude)
- 1.ª corrida: se cortaba al ~1 s ("Se interrumpió el control de la recolección"): `lidar_trim` esperaba con sleep sin
  mandar consignas. Arreglado con `settle` (`4107e26`).
- 2.ª corrida (2 paradas): parada 1 maceta a 29 cm → se corrió 13 cm afuera; parada 2 llegó a 54 cm → 12 cm hacia el
  árbol. Un limón agarrado en cada parada. Tronco estimado por los limones: 63 cm de J1 y 34 adelante.
- Al final, reposo del brazo: J2 había quedado en 53,9° tras soltar (fuera de la zona plegada 42–51°); al sacar J1 de
  la canasta con el joystick el brazo quedó 17° fuera de la franja y el firmware rechazaba todo mv (y el joystick de la
  app). Recuperado a mano desde la Pi: `j 3 58` → `mv 98.24 46.70 50.00` (cortó J2 "al revés" a 45,4°) → `mv 3 17 4`.
- Arreglo: `move` baja J3 a 55° con `j` si queda así; `arm_to_rest` ya no manda el mv (100, J2, J3) plegado.
- **Verificación con reintento** (pedido del usuario): después de cada agarre "hecho" se mide de nuevo ese limón con
  el brazo en la canasta (fuera de la vista). Si no hay un limón a menos de `VERIFICAR_MM` (60 mm, punta.py) de donde
  estaba: "hecho (verificado)". Si sigue: otro intento (`PICK_TRIES` = 2 en total, compartido con el reintento por un
  corte del brazo); a la 2.ª sin arrancarlo: "falló: sigue en el árbol" y no cuenta. Cuesta hasta ~8 s por limón.
- **Rodear árbol 4 paradas (~22:53):** P1 maceta 31 cm → 11 cm afuera, 2 limones; P2 y P3 en franja, escaneo sin
  limones estables; P4 29 cm → 13 cm afuera, 3 limones; reubicándose para el 1.º (obstáculo adelante a 29–35 cm,
  esperó y siguió) y al medir cortó: "La visión estéreo no entrega pares nuevos". El detector siguió a ~2 FPS con 1
  detección: el localizador no publica `/limon/todos` si ningún limón tiene profundidad válida (0,40–0,95 m, zona con
  disparidad). Arreglo: `scan_frames` devuelve None con profundidad y sin limones durante `NO_LEMON_S` (4 s): el
  limón se saltea ("no se vio") o la parada queda sin limones; sin profundidad sigue siendo error de cámaras.
- **~23:15–23:25, Rodear árbol 4 paradas, franja 40–44 cm, con arco:** los 3 arcos anduvieron (P2 llegó a 54 cm → el
  lidar corrigió 12 cm; P3 38; P4 en franja). Tronco estimado por los limones: 69 cm de J1 y **40 adelante** (lo normal
  15). Verificación: en los 5 limones el 1.er intento "sigue en el árbol" y el 2.º verificado; el usuario: **"falla
  todas, por unos centímetros"**. Cortó en la P4 con `BATTERY_TOO_OLD`: la S3 dejó de publicar (agente vivo, USB
  presente). Recuperada con 12 V apagados: `esptool --before no-reset` no conectó (no estaba en descarga) →
  `esptool --before usb-reset --after watchdog-reset chip-id` → agente a mano (`arrancar_pi.sh` no lo relanza si ya
  corre el del brazo: `agente_base.sh` ve "algún agente") → sesión, 12,3 V.
- **Cámara:** con la TF del 12/11 mira 13,8° hacia abajo (rumbo 90,6°, giro 2,4°; 38,3 cm arriba de J1). Ajuste fino
  vigente: 5 puntos del 21/11; desde entonces cambiaron a mano AGARRAR_ADELANTE (40 → −27 mm) y GRASP_RAISE
  (20 → 32,5 mm). Error esperado de la TF ~22 mm. Plan: ajuste fino de 9 puntos con `punta.py ajustar` (firmware por
  serie), sin tocar constantes de a una.
- **Demo: viernes 4/12** (el usuario, 25/11; antes 27/11). Corregido en CLAUDE.md, ESTADO, PENDIENTES y la memoria.
- **Rodear árbol en arco** (pedido del usuario: girar en círculo y parar igual en las 4 paradas): ver ESTADO. El lidar
  no sirve durante el arco (19,6 cm delante del eje de las ruedas: el haz pasa delante de la maceta de 15 cm de radio).
  Simulación con la cinemática de la base: tronco al llegar a 4 mm (salida nominal) y 8–13 mm (saliendo corrido).
- **~23:46, Rodear árbol 20–30 cm:** P1 maceta a 45 cm → 20 cm hacia el árbol; limón 1 verificado al primer intento;
  limón 2 sin agarrar (sin detalle: cortó antes del informe). Yendo a la P2, en el arco: `RANGE_FRONT_NOT_FRESH` solo
  (odometría, IMU y estado al día; la S3 se reconectó recién a las 23:48:33): una lectura sin eco del HC-SR04 del frente
  cortaba la misión. Arreglo: `ULTRASONIC_HOLD_S` (0,5 s) en `ros_source`: lecturas inválidas sueltas no borran la
  última buena (su edad sigue contando para la compuerta de 500 ms). El enlace de la S3 marca `pings_fallidos=60 cortes=2`.
- **~23:52, sin control del brazo ni homing:** quedó plegado en la canasta con J1 130,03° (límite de destino 130,0°).
  La recuperación del homing mandaba `mv 130.03 46.70 50.00` (fuera de rango y, con J1 > 118°, no plegado). Arreglo
  (`eb6d2d8`, en la Pi 23:55; copia `physical_control.py.antes_canasta`): con J1 > 118° primero `mv 100 J2 J3`
  plegado esperando a J1, después el intermedio y el reposo (`HOME_RECOVERIES` 3).

## 2026-11-26 (madrugada) — Visión trabada, reinicio de la Pi, homing cortado por el frente
- **Homing desde la canasta (nuevo):** J1 salió a 100° y J2/J3 al intermedio; yendo al reposo lo cortaron
  `RANGE_FRONT_NOT_FRESH` (23:57:28) y `RANGE_FRONT_TOO_OLD` (23:57:44, brazo en 89,8 / 35,9 / 34,7): la S3 dejó de
  mandar el frente más de 0,5 s (enlace USB). El homing (solo brazo) igual exige el frente (`control_gate.REQUIRED`).
- **La app sin YOLO ni estéreo:** un `localizador_node` huérfano (padre 1, 83 % de CPU) de una visión anterior; la
  pausa de la visión (`VISION_STOP` = `pkill -TERM -f start_limon.sh`) deja vivos detector y localizador. Reiniciada
  la visión dos veces: la cámara derecha quedaba en "process started" (sin iniciar libcamera; las dos en I2C 10-001a y
  11-001a). **Reinicio de la Pi** (usuario, ~00:06): las dos cámaras, ~2 FPS, 2 detecciones; agentes con sesión.
  La WROOM perdió el cero (`c=000`): falta homing.
- Error de Claude: `pkill -f start_limon.sh` sin anclar cortó su propia sesión ssh (trampa ya anotada en
  `firmware/CLAUDE.md`). `ros2 topic echo` se cuelga seguido: usar `timeout -k`.
- Commits del 25/11 noche (Claude): `f8e57e3` lidar en la app → `a8301df`/`99cb555`/`6b004f2` corrección por lidar
  (38–42 → 40–44 → 20–30 cm) → `4107e26` settle → `76110e2` salida de la canasta → `899d5e4` verificación con reintento
  → `2b7e061` "no se ve" → `cc7b4c1` arco → `f578857` HC-SR04 → `eb6d2d8` homing desde la canasta. Todo en la Pi.
  pruebas-esp32: `67f5d7f` (TFmini-S en 20-brazo-coordinado, flasheado). Sin push.

## 2026-11-26 — Ajuste fino de 10 puntos, Recolector con lidar y vuelta al origen, correa de J1
- **Ajuste fino de la pinza (10 puntos):** WROOM al env `brazo` por serie (12 V apagados; respaldo
  `~/arturito-build/20261126_ajuste/respaldo_wroom_20261126.bin`, leído a 115200: a 460800 el CH340 corrompe), el
  usuario centró la pinza en 10 limones (52–57 cm de J1) con `punta.py ajustar`, `ajuste fin` → `ajuste_agarre.json`
  (n=10, constantes: adelante +31,9 mm, izquierda +38,6, arriba +11,9; viejos en `resultados/ajuste_viejo/`). Volvió
  al env `ros` (`~/arturito-build/20261125_lidar/firmware.bin`). `GRASP_RAISE_MM` 32,5 → 0 (se sumaba al ajuste).
  Trampas del ajuste: franja +0,51° (`j 3 42`); J1 "sin cuentas" con pasos < 10 mm (`i+ 20` con espacio); limón bajo y
  cerca no llega horizontal (alejar el robot a ~58 cm); una medición a 23 cm era otro objeto.
- **Rodear árbol:** saltea limones a más de 63 cm de J1 (`AROUND_MAX_MM`; uno a 95 cm de la cámara se iba a agarrar);
  franja del lidar 20–30 → **30–36 cm** (`ebc574c`).
- **Recolector:** se ubica con el lidar respecto a la maceta antes de escanear, sin paradas (`0feecdb`); agarra con el
  limón a **55 cm** de J1 (zona 53–58, antes 60) y al terminar **vuelve al origen** con `home_steps` (`0d954dd`).
- **Visión inestable:** con `espiar_vision.py` (scratchpad) YOLO vio 5/5 limones en el 100 % de las imágenes, pero la
  profundidad: 2 al 100 % (74, 82 cm), 1 al 32 %, 1 al 8 %, 1 nunca → el escaneo pide profundidad en el 60 % de las
  imágenes (`SCAN_STABLE_FRACTION`, antes 30 %; `7fb8368`).
- **Misión `recolector-e72c8f11`:** 2 de 4 limones, los dos al 2.º intento; 2 no se vieron al medir; lidar 39 cm →
  corrió 6 cm. Agarres a 60–63 cm fallaban al 1.º con la misma medición (< 5 mm): fuera del rango ajustado → 55 cm.
- **Correa de J1 saltada (16:14 y de nuevo ~16:40):** la pinza enganchada en una rama al ir a la canasta. El homing de
  la app no paraba: con J2 > 25° la recuperación mandaba `mv 3 17 4` y **los mv no miran el final de carrera** → J1
  empujaba contra el tope con el encoder en ~52°. Los tres finales de carrera leen bien (probados a mano, `fc=`).
  Recuperado por ROS: `mv 98.65 17 4` (J1 quieta) y `h` directo → "J1: flanco **+50,914°** del cero anterior".
  Arreglos: la recuperación deja J1 donde está (`39ee285`); el puente corta el brazo si J1 aprieta su final de carrera
  con el encoder > 6° (`J1_SWITCH_MAX_Q`, salvo homing del firmware y joystick del brazo; `ffb407f`); `punta.py`
  pliega el brazo sin girar J1 (punta de ~45 a ~25 cm de J1) antes de girar a la canasta (pruebas-esp32 `af172b0`,
  sin probar en el robot).
- El homing del firmware con cero conocido: si toca el final de carrera en el tramo rápido, se aleja ~2° y lo toma
  despacio (se ve como "no para"); apretarlo a mano en ese momento lo hace alejarse mientras siga apretado.
- Commits: `ebc574c` `0feecdb` `7fb8368` `0d954dd` `39ee285` `ffb407f`; pruebas-esp32 `af172b0`. Suite del puente
  138 OK en la Pi. Todo cargado en la Pi (copias `.antes_*26`). Sin push.

## 2026-11-26 (tarde) — Brazo roto; visión: cámaras sincronizadas, rango 1,15 m y apagado sin huérfanos
- **El brazo se rompió** (usuario): se reimprime. Se trabajó solo la visión, con el robot quieto en el lab.
- **Sincronización de cámaras:** el libcamera de `~/camera_ws` (fork de Raspberry Pi, 08/2026) trae `SyncMode`
  (`rpi.sync`) y `camera_ros` lo expone como parámetro → `launch/camaras_comun.py`: izquierda servidor (1), derecha
  cliente (2). Desfase izq.-der. (stamps de `camera_info`, 10 FPS): **41,1 ms fijo → 0,03 ms** ("Sync achieved").
- **Rango 0,95 → 1,15 m** (`start_limon.sh`): la ventana del SGBM sigue en 112 px (58-169, f·b = 67,43), sin costo.
  3 limones a 85-100 cm: con 0,95 el del medio salía a 42 cm (39 %) y 94 solo el 6 %; con 1,15 y sincronía, los tres
  en todos los pares (el del medio 85 % bien). Contra cinta a ~1 m: derecha 97 vs 96, izquierda 92 vs 93-94, medio 93
  vs 101 (algo a ~61 cm dentro de su caja: hoja delante).
- **Selección del grupo de profundidad:** "el más grande" arreglaba la hoja delante (61 cm) pero en el arbolito movido
  elegía el fondo (88 en vez de 76 cm; el limón liso solo da disparidad en el borde, ~120 px como lo de atrás); "el más
  centrado" también. Se volvió al **más cercano** (`671ac3b`). Arreglo de fondo pensado: elegir el grupo por color
  (amarillo), a probar al sol. Con el arbolito movido, contra cinta: 76,2/76,4/72,5 vs 77/79/74 (−0,8 a −2,6 cm).
- **Chequeo por tamaño** (`diametro`, banda 0,70-1,30) programado y **apagado**: con 5,26 cm descartaba limones bien
  medidos; el diámetro que sale de las cajas varía 5,5-8,5 cm.
- **SGBM:** ventana 15/9/7 y `disp12_max_diff` 0/1 cambiados en vivo con `ros2 param set`: diferencias < 0,5 cm y
  1,6-1,8 pares/s (sin confirmar que el nodo aplique los cambios en vivo). Quedan los valores por defecto.
- **Huérfanos de la visión:** la pausa de la app (`pkill -TERM -f start_limon.sh`) y reinicios cruzados dejaron
  detector y localizador duplicados y un localizador colgado sin publicar → reinicio de la Pi. Arreglo:
  `scripts/parar_vision.sh` (TERM a cada grupo de procesos con nodos de la visión, KILL a los 5 s; probado con 9
  huérfanos simulados: 7,4 s) y el puente lo lanza sin esperar (`f0a81de`). Probado 3 veces desde la app.
  `start_limon.sh` arranca el localizador 3 s antes que el detector. Al matar con KILL aparece `apport` (se va solo).
- Herramientas en el scratchpad de la sesión (copiar a `/tmp` de la Pi): `desfase.py` (stamps izq./der.),
  `espiar_vision.py` + `resumen.py` (cobertura por limón), `grupos_caja.py` (grupos de profundidad de una caja).
- Commits: recolector `f0a81de`; vision_estereo `6a477b6` `253a77c` `741ffc6` `671ac3b` (push hecho); la Pi
  alineada con GitHub en `671ac3b`. Pruebas del puente 138 OK.
- **~20:00, pendientes sin medir:** solo brazo y homing ya no exigen el HC-SR04 del frente (`control_gate.evaluate`
  `require_front`, falso salvo en base y combinado; prueba nueva que falla con el código viejo; 139 OK) y
  `agente_base.sh` (pruebas-esp32 `25-teleop-pi/tools`, copia en `~/scripts`) mira solo el agente de la S3: probado
  cortando ese agente con el del brazo vivo → relanzado, sesión y `/base/estado` (`ff64a41`, pruebas-esp32 `133ea03`).
- **Guía del día de la demo:** `docs/html/checklist_demo.html`, publicada (https://claude.ai/artifact/HQYiXmmj5r1JX3eQuAwKRk):
  día anterior, encendido, homing, misión, apagado y tabla de recuperaciones (correa de J1, sin cero, base sin datos,
  visión, hoja delante, batería) (`d46db59`). Falta confirmar con el usuario cómo se apaga la Pi y el video de respaldo.
- Push de los tres repos; `/pi-sync` (repo en `d46db59`) y `/verificar-robot` todo OK.

## 2026-11-27 — Engranajes doble helicoidales para J1 (diseño, sin montar)
- El usuario pasó el diseño de un par doble helicoidal **15 → 80 (5,333:1)** para reemplazar la correa GT2 de J1:
  57 mm entre centros (los de la correa) con ranura de ±0,3 mm, mn 1,0876 / mt 1,2, 20°, hélice ±25°, 17,5 mm de
  ancho, backlash 0,15 mm adelgazando los dientes. Revisados los números: cierran. Datos en `docs/ENGRANAJES_J1.md`.
- Consecuencias anotadas (sin aplicar): 41,48 → 47,41 cuentas/°, **el sentido de J1 se invierte** (signos en
  `pruebas-esp32/20`, que es lo que corre la WROOM, y en `firmware/brazo`), cubo del engranaje grande sin modelar,
  medir de nuevo zona muerta y feedforward. Pedido del usuario: nada hasta que avise que están montados; ahí, los
  pasos en orden desde el primero.
- Commits: `dd3a810`, `9bcbdbe`.
- **J1 vuelve a la correa GT2 18 → 84** (usuario, 27/11): los engranajes 15 → 80 se descartan por problemas de montaje.
  Firmware sin cambios. Planilla `Componentes para R1 y R2.xlsx` corregida.
- **Planilla `Componentes para R1 y R2.xlsx`** (misma en `TPF R1/` y `TPF R2/`, para subir al Drive): reescrita con
  los 49 componentes del proyecto, columnas Uso (R1 brazo / R2 base / Compartido) y Estado (En uso, Descartado,
  Guardado, No se usa); cantidades numéricas y Resumen con SUMIF. Por confirmar: ruedas locas (2), perforadas (3) y
  resistencias de 10 kΩ. Corregido `CONEXIONES.md`: la correa de J1 es 18 → 84 (decía 18 → 90). Commits `d4c46fe`, `c62bb56`.
- **Pruebas del brazo reimpreso antes de volver a la app** (orden pasado al usuario): sin 12 V solo mirar (correa,
  tornillos, finales de carrera con el dedo, cables, soporte de la cámara); con 12 V cada articulación con el joystick
  en pasos cortos (sentido, signo del encoder, ruido, paralelogramo, parar antes de los topes), servos, 3 homing,
  agarre suelto a 55 cm (si erra > 2 cm, ajuste fino de 10 puntos), canasta con `punta.py` `af172b0`, visión quieta y
  recién después Recolector y Rodear árbol. **J1-J3 no se mueven a mano**: reductoras duras, rompe lo impreso (usuario).
- **H8 de la guía R2** (la de R1 no lo pide): ON/OFF y seta hay; faltan señal luminosa, aviso acústico y habilitación
  física del brazo con estado visible. Buzzer: el **MH-FMD pasivo del Keepon** (PNP, activo en bajo; `Keepon pro /pruebas_buzzer/README.md`):
  VCC a 3,3 V (no 5 V), I/O al GPIO 27 de la Pi (pin 13), `gpio=27=op,dh` en `/boot/firmware/config.txt` para que
  arranque callado; probar antes con I/O a GND (solo "clic"). Compartido con el Keepon. Sin montar ni nodo todavía.
- **Nodo del buzzer** (`ros2_ws/src/mision/mision/nodo_buzzer.py`, `e76d103`): escucha `/base/estado`, `/bumpers`,
  `/brazo/estado` y `/buzzer/aviso`; suena solo en los cambios (nunca con el primer mensaje: encender con la seta
  apretada no pita): listo, armada, homing (`c=111`), emergencia (SETA, VUELCO, bumper), bateria, enlace (3 s sin
  estado), mision/fin a pedido. Sin `lgpio` corre igual y deja el aviso en el log. 4 pruebas nuevas (85 en total).
- En la Pi: el usuario instaló `python3-lgpio` y agregó `gpio=27=op,dh` en `[all]` de `/boot/firmware/config.txt` (desde
  una terminal suya: el `!` de Claude Code no da TTY para la contraseña de sudo). El RP1 es **gpiochip4** (kernel
  6.8.0-1064-raspi). `tx_pwm(..., 0, 0)` da `bad PWM micros`; cortar el PWM y escribir el pin, o reclamarlo en alto,
  lo deja en **bajo** (bobina con corriente); esperar `tx_busy` no termina nunca. Arreglo: callado = PWM al 100 %
  (194 658 lecturas en 0,5 s, ninguna en bajo; con tono, 50 %) (`d30846e`). Nodo probado en la Pi: arranca y cierra limpio.
- `/verificar-robot` corregido: `ssh $PI 'cat ~/.../.commit'` con comillas (`fcce68b`). `/pi-sync` hecho sin
  `Entrega 7` (sin commitear); Pi en `d30846e`.

## 2026-11-28 — graphify al día, revisión de Codex del puente y arreglos del Recolector (Claude, sin la Pi)
- **graphify** rehecho con `--update` (el grafo era del 18/10): 3048 nodos, 5861 aristas, 172 comunidades (antes 1376 /
  2164 / 90); ~423 k tokens (121 archivos de código por AST, 30 docs con 4 subagentes). `.graphifyignore` ahora deja
  afuera `docs/TPF R1/`, `docs/fotos/`, `vision/entrenamiento_limon/`, `docs/html/`, `app/android-app/evidencias/`,
  `*.ogg`, `requirements*.txt` y `docs/diagnosticos/` (`48e58fd`). Quedan nodos viejos de lo excluido (sin podar);
  `BridgeConnection.kt` y `PhysicalControlScreen.kt` con errores de sintaxis para tree-sitter (extracción parcial).
- **Revisión de Codex** (`codex exec -s read-only -c model_reasoning_effort=high`, ~176 k tokens; por defecto salía con
  `reasoning effort: none`) enfocada en lo que puede fallar en la demo: Recolector (`collection_mission.py`,
  `punta.py`), seguridad, misión ROS y arranque. 11 puntos para antes del 4/12 y 2 para después; los pendientes en
  `PENDIENTES.md`. Lo más grande (#7): la FSM de `ros2_ws/src/mision` (banderín, hilera) no está integrada con el
  puente ni con la WROOM montada; hoy anda la cosecha desde la app junto a la maceta.
- **Arreglos en `collection_mission.py`** (código de Mathias; avisarle), cada uno con una prueba que falla con el
  código anterior:
  - #11: `retried.pop` → `tries.pop` (un `Blocked` al reubicarse daba `NameError` y cortaba la misión) y #5: si
    `arm_to_rest()` no llega al reposo, la base no vuelve al origen ni se reubica (`4df2279`).
  - #2: «Detener» cancela también la `RECUPERACION` en curso (antes la esperaba); no corta el cierre (grabación y
    registro), bandera `cleanup` (`262c106`).
  - **Arranque a 33 cm** (usuario): el Recolector no arranca si el lidar no lee la maceta a 32-34 cm
    (`START_LIDAR_M`, mediana de 5 lecturas) y pide reubicar el Móvil, en vez de corregir con dos giros de 90° antes
    del escaneo; también en la 1.ª parada de Rodear árbol (`90d2d0e`).
- Decisiones charladas con el usuario: primero la cosecha completa en el primer árbol (sin segundo árbol todavía); sin
  ArUco por ahora (un solo marcador ya da la pose; dos no hacen falta); para rodear el árbol, el arco actual mejor que
  un rectángulo (radio constante, menos giros en el lugar, esquinas fuera del alcance).
- **Pruebas del puente en la notebook:** el `app/robot-bridge/.venv` es de Windows (sin `bin/`); venv temporal con
  `requirements.txt` + `numpy` (falta en `requirements.txt`): **143 OK, 3 salteadas**.
- Pendiente del usuario para el lunes 30/11: límites del brazo reimpreso, J1 gira más a la derecha y golpeó el mástil
  (`88613e4`).
- Commits: `48e58fd`, `4df2279`, `262c106`, `90d2d0e`, `88613e4`. Sin `/pi-sync` (la Pi no estaba): la Pi sigue en `d30846e`.
- **Después del cierre:** `/verificar-robot` (firmware de las dos placas: pruebas y `pio run` sin warnings; `colcon test`
  85 OK; FALLA solo la Pi, no accesible) y push a GitHub. `ESTADO.md` recortado a 79 líneas (`e25a099`).
  **Entrega 7 de R2 commiteada** (`docs/TPF R2/Entrega 7/`: md, ipynb, 11 figuras, 4 drawio, 8 sonidos y una captura
  suelta del 27/11; 2,3 MB) (`50d1e05`). GitHub en `50d1e05`.

## 2026-11-30 — Brazo con la biela nueva: límites, franja, modelo recalibrado, canasta y Rodear árbol
- **App 0.15.7 → 0.15.8:** imagen de Visión a todo el ancho en 4:3 (como en el Recolector) y la app siempre horizontal
  (`sensorLandscape` + `configChanges`: en vertical la pausa soltaba el mando de la misión). Instalada en el Poco (adb:
  con "Transferencia de archivos" hubo que reiniciar el servidor de adb).
- **Entrega 7 R2:** capturas nuevas del usuario con el robot conectado, commiteadas y en GitHub (`10f46d7`).
- **J1 abierto toca el mástil en ~110°:** `J1_MAX_NORMAL` 118 → 111 (joystick y `mv` hasta 108), `Q1_LIM` 108, puente
  igual (`BASKET_Q1`, `J1_MAX_NORMAL` de la misión). Plegado sigue a 130. Cero del homing de J1 bien (88 leído ≈ 90 real).
- **Puente:** moviendo solo el brazo no exige bumpers (cortes del enlace de la S3 daban `BUMPERS_TOO_OLD`).
- **S3 muda dos veces** (15:34 USB desconectado; 17:19 sesión micro-ROS caída con el USB presente): con 12 V apagados,
  `esptool --before default-reset --after hard-reset chip-id` y `agente_base.sh` → sesión a los 2 s.
- **La pieza nueva es la biela marrón del cuatro barras (350 mm entre agujeros; foto `IMG_20261130_193240`):**
  - Franja medida de nuevo con `17/tools/joystick.py --placa 20 --sin-franja --host 100.116.96.71`
    (`resultados/limites_20261130_183011.csv`): abajo 56,1 → 18,0 A · 61,5 → 21,1 L · 70,5 → 28,35 A · 75,6 → 34,5 A
    (17-20° más abajo; en 80 el valor viejo, el usuario no quiso forzar); arriba 55 → 71,7 · 62 → 79,4 · 70,3 → 89,5 ·
    79,6 → 88,4 L. J3 firme con q3 − q2 = −34,9 y −34,2 → `Q2_MENOS_Q3_DESTINO` 25 → 34 (cinematica −34).
  - J1 con pasos chicos hacia abajo cortaba "sin cuentas": `arranquePct` 25 → 45, `sinCuentasMs` 150 → 300,
    `atascoDuty` 35 → 50. `FRANJA_HOLGURA` 0,5 → 1,5 (pedido del usuario: el brazo quedaba trabado 0,5° afuera).
    `punta.py ajustar` acepta `j <n> <°>` para volver a la franja sin cancelar.
  - **Modelo de la punta recalibrado** (`tools/calibrar_biela.py`: 12 poses con J1 en 3°, cinta desde la cara angosta
    de la caja a 90 mm de J1 y altura desde el piso, tapa a 255 mm). El modelo viejo erraba ~10 cm (65-154 mm). Solo
    el antebrazo no cerraba (59 mm, pedía 273 mm de antebrazo); con el brazo girado **+11,7°** y el antebrazo
    reajustado, 17 mm de media dejando cada pose afuera (37 máx). `resultados/modelo_biela.json`, que `cinematica.py`
    usa si existe (borrarlo = modelo del 11/11). Largos sin cambio: brazo 35, antebrazo 32,8 cm (`IMG-20261130-WA0029`).
  - **Ajuste fino nuevo** (11 puntos; los del 26/11 y los 7 de hoy con el modelo viejo en `ajuste_viejo/`): +8,0 cm
    adelante, ~+5,5 izquierda, +3,6 arriba (queda ±2,3 / ±2,3 / ±1,1 cm). Trampas: el limón tiene que estar en el centro
    de la imagen (con el árbol al borde, "0 posiciones"); J2 tope 80 → acercar el robot.
  - **Pose plegada J3 80 → 64** (con J2 46,7, J3 llega a 66 y se traba yendo a 68): `SOLTAR_Q3_MIN` 62,
    `SOLTAR_Q3_MAX` 67, `CANASTA` (130, 46,7, 64), puente `FOLDED_Q3_MIN` 62,3 y `FOLDED_Q3` 60. Probado: J1 a 130
    plegado sin tocar el mástil. Plegar en pasos: un `mv 100 46.7 64` desde el reposo traba J3 en 59,7.
  - "Ir frente al limón" y "a la canasta" a media velocidad (`CON_CARGA`; el usuario: iba muy de golpe).
  - Primer agarre con canasta con `punta.py` (49 s). WROOM de vuelta al env `ros`:
    `~/arturito-build/20261130_j1_111/firmware_ros_plegado64.bin` (serie: `brazo20_serie_plegado64.bin`).
- **Rodear árbol desde la app (22:12):** 4 paradas, 2 limones en la canasta, vuelta al origen. Salteó dos bajos
  (32-34 cm del piso): con el ajuste fino quedaban a > 63 cm de J1 → `AROUND_MAX_MM` 630 → 850 (se reubica como el
  Recolector; `3dec2bd`). Al final el brazo quedó en la canasta: el joystick no sacó a J1 y el `mv` desplegado lo rechazó
  el firmware → si el joystick no la saca, un `mv` plegado con J1 sola (`855bed0`).
- **Brazo sin fuerza ~22:18-22:48:** J1, J2 y J3 no se movían ("no sigue la trayectoria"; "sin cuentas" con ≥ 45 %;
  homing de J3 sin avanzar con el duty al tope); la pinza y la base sí. Sin cables flojos (usuario). Coincidió con el
  **power bank descargado** (la Pi se apagó): la WROOM y la lógica 5 V de los tres IBT-2 salen del USB de la Pi.
  Volvió solo, con la Pi en el cargador. Hipótesis sin medir: 5 V bajos en los VCC de los IBT-2. Para salir de la
  canasta sin homing: `zq 130 46.8 64` por `/brazo/comando` y el homing de la app (lo sacó cuando los motores volvieron).
- **Rodear árbol (22:58), cortado en la parada 4 "durante cosecha. comando":** el firmware se desvió solo ("El camino
  recto sale de la franja"), el puente lo tomó como rechazo, el `vel` del `finally` cortó el desvío ("comando") y ese
  aviso llegó como respuesta del `mv` de la recuperación. Arreglo (`5c6564b`): antes de cada `mv`/`j`/`h` la misión espera
  a que el brazo esté quieto (`e=` sin 5/6; si no, `s`), y frena el desvío del firmware como `punta.py`. `bridge.log`
  anota cada comando al brazo (`brazo << ...`) y cada corte (`brazo >> ...`). 146 pruebas OK.
- **Pi:** la copia del puente tiene `collection_mission.py` con los cambios de hoy aplicados de a parche (le siguen
  faltando `4df2279`, `262c106`, `90d2d0e` del 28/11); `physical_control.py` y `control_gate.py` iguales al repo.
- Commits: recolector `10f46d7`, `badb4c3`, `b0eb6e8`, `2740dcd`, `855bed0`, `3dec2bd`, `5c6564b`, `14fb680`;
  pruebas-esp32 `50717f1`, `718a7c7`, `4b106df`, `98ac994`, `725178b`. Sin push (salvo `10f46d7`).

## 2026-12-01

Desde hoy, estabilizar para la demo del 4/12: cambios mínimos y con respaldo.
- **Pi sincronizada:** el puente de `~/arturito-bridge-0.9.0` tenía `collection_mission.py` sin lo del 28/11
  (`START_LIDAR_M`, corte sin camino seguro del brazo, `NameError` de `retried`) y `API_V1.md` viejo; nada propio de la
  Pi (salvo `lanzar_puente.sh`, traído al repo en `e07a3aa`; `origen_guardado.json` queda afuera). Respaldo
  `*.antes_20261201`, `/verificar-robot`, `/pi-sync`, copia al puente y reinicio: arrancó bien, archivos con el mismo sha256.
- **App 0.15.9** (`37ca57a`): pantalla siempre encendida con la app abierta (`FLAG_KEEP_SCREEN_ON`). En el Poco
  (HyperOS) la suspensión llega hasta 10 min y por adb vuelve a 10; al apagarse, la pausa suelta el mando y corta la tarea.
- **Homing de J1 a pulsos (vibraba la pinza):** los hace el firmware (el puente manda una sola `h`). Las trayectorias
  del 10-11/11 a 1,5 °/s: J1 se pega hasta ~30 % de duty, se dispara a ~6 °/s, se vuelve a pegar con ~18 %, cada
  0,3-0,5 s (fricción estática > de marcha con el PI; no es el empujón de arranque, que en J1 es 0, ni el PWM, 20 kHz).
  `/brazo/estado` a 10 Hz (`~/logs/homing_j1_20261201_1033.txt`): sin cero (1,5 °/s) quieta el 29 %; con cero (3 °/s)
  1,4-4,9 °/s, y el usuario vio vibrar la pinza en los dos.
  Cambio (pedido del usuario, solo la opción 1): `CFG_J1.homingVelRapida` 3 → 8 °/s. Flasheada la app con 12 V
  apagados (`~/arturito-build/20261201_homing_j1_8/`; respaldo de la flash completa `respaldo_wroom_20261201_antes.bin`,
  su app igual a `firmware_ros_plegado64.bin`; copia en `pruebas-esp32/.../resultados/`). Resultado
  (`homing_j1_8_20261201_1044.txt`): dos homing con cero desde 34,7 y 42,8° a 8,0 °/s parejos (p10-p90 7,4-8,7),
  nunca quieta; sin cortes. El usuario: "funciona mucho mejor, lo dejamos así". De los 5 homing previstos se
  midieron 2 en la grabación.
  Queda: el 1.er homing después de prender sigue a 1,5 °/s (a pulsos): `homingAcelerar()` para J1 sin cero, después de la demo.
- **Rodear árbol, estabilizado (solo ese modo; constantes al principio de `collection_mission.py`):**
  - Zona segura del ajuste fino (tabla de los 11 puntos en la visión: 51,9-61,2 cm, 4,0-46,1°, 34,6-54,2 cm; ±2 cm,
    ±5°, ángulo desde 8°). Parada a 61 cm (`AROUND_STOP_RADIUS_MM`, `AROUND_REACH_MM` 585-635): plan de agarre en 54 de
    54 casos (58,5/61/63,5 cm × 10/25/45° × 35-56 cm del piso).
  - Arranque con el lidar: no arrancaba leyendo 32 o 34 cm (`float32`: 0,31999999 < 0,32) → ±1 mm. Después, a pedido
    del usuario, Rodear árbol se corrige solo a 32-34 (arranca con 25-40; un reintento; si no, escanea igual).
  - 1.ª prueba (11:40, 2 de 3): P1 dos al 1.º y 2.º intento; P2 se cortó al plegar ("J2 se mueve al revés" con J3
    50 → 64) y el firmware rechazó la canasta ("J1 pasada 108°"); P3 salteado "muy cerca" porque la reubicación eligió
    "59 cm sin moverse" (no hace rectos < 5 cm); P4 "del otro lado del tronco" (la regla usaba el punto de agarre, ~5 cm
    más lejos que el limón). Arreglos: la reubicación simula los pasos reales (`lemon_after`) y descarta lo que no
    queda en alcance; la regla del tronco, con el centro según la visión (`vision_xy`).
  - Plegado a 63 en un tramo aparte "plegar" a `vel 0.25` (`punta.py` `PLEGADO_Q3`, `VEL_TRAMO`; el puente lo respeta
    en `run_task`). 5 `soltar` seguidos con `punta_plegado63.py` y el firmware serie: OK. Después, en la tarea.
  - **2.ª prueba (12:26): 3 de 3 en 4 paradas, sin ningún corte del brazo** (cinco plegados). Dos al 2.º intento: uno
    "agarrado" que se cayó (la verificación lo vio en el árbol) y uno que pasó cerca; el usuario: a veces las ramas
    frenan la pinza. Lidar corregido en las 4 paradas (38 → 32, 27 → 34, 29 → 34).
  - Suite del puente: 155 OK (con el `punta.py` real, viejo y nuevo; una prueba vieja no conocía `j 3 55.0`).
- **Agente de la base caído (11:25):** `BadParamException ... deserialize(bool)` (byte corrupto por el USB de la S3) →
  "Datos vencidos" en la app. Relanzado con `~/scripts/agente_base.sh`, sin resetear la placa (log en
  `~/logs/agente_base_caido_20261201.log`).
- Respaldos en la Pi: `collection_mission.py.antes_20261201`, `.antes_{zona,lidar,tronco,plegado63}_20261201` y
  `punta.py.antes_plegado63_20261201`.
- **Tarde (Recolector y Rodear árbol, a pedido del usuario):**
  - **Lidar en los dos modos:** arranca con 20-60 cm (antes 25-40 en Rodear árbol; el Recolector solo con 32-34 y sin
    moverse, decisión del 28/11 que se revierte) y se corre solo a 32-34 con 2 reintentos (cada corrección extiende
    `run_until` 60 s). `START_LIDAR_M` eliminado.
  - **Escaneo de 8 s** como mínimo en los dos modos (`AROUND_SCAN_SECONDS`, en `start_scan`; la app manda 3).
  - **Alcance y zona más angostos en Rodear árbol:** en la 2.ª parada quiso agarrar un limón lejos y fallaban los que
    no quedaban a ~67 cm (lo que muestra la app es la distancia a la cámara). Con los 11 puntos del ajuste fino, lo que
    hace falta adelante crece ≈ +0,55 cm por cm de distancia (R² 0,60; error típico 1,4 cm contra 2,2 con el +8 fijo;
    LOO 1,8): a 58-59 cm en la visión la pinza quedaba ~2 cm corta. `AROUND_REACH_MM` 585-635 → 595-625 y
    `ZONA_SEGURA_DIST_MM` 499-632 → 520-580. La recta no se aplicó (plan B, después de la demo).
  - **Homing:** a las 13:29 el cero de J1 se había corrido −0,82° en 1 h: la correa no es la causa principal.
  - **Entrada desde abajo** (`punta.py`, firmware serie): con la pinza horizontal entra 8 cm abajo y sube vertical
    (`ENTRADA_ABAJO_MM` 80, `PASO_SUBIDA` 30); en los videos (VID_20261201_142423/143309) pasaba de largo y el limón
    quedaba sobre la muñeca → meta 6 cm atrás (`ABAJO_ATRAS_MM` 60): 3 de 3 (VID_20261201_144015). Comando
    `abajo <mm> [<atrás>]`. A < ~55 cm de J1 no hay salida ("no puede retroceder ni 1 cm"): opción B del usuario,
    mensaje "no se puede agarrar desde abajo: muy cerca de J1" y no se intenta.
  - **Recolector completo con todo lo nuevo: anduvo** (usuario).
  - Suite del puente: 157 OK (pruebas nuevas: reubicación 610/550 y sin movimiento, tronco por la visión, pinza corta,
    lidar en float32 y con 2 reintentos, arranque 20-60 en los dos modos, escaneo de 8 s, `VEL_TRAMO`).
  - **Puente trabado en `rclpy.create_node`** (~15:56): 19 puertos de Fast DDS abandonados en `/dev/shm` (probable:
    `ros2 topic echo` colgados de `arrancar_pi.sh`, cuyo `timeout` va sin `-k`, y procesos cerrados con `kill -9`).
    Diagnóstico con `PYTHONFAULTHANDLER` y `timeout -s ABRT`; arreglo: `parar_vision.sh`, `fastdds shm clean`,
    `arrancar_pi.sh`. Volvió a pasar y lo arregló reiniciar la Pi. Con la Pi recién prendida (carga 5,5) el homing se
    cortó: esperar 1-2 min. Propuesto (sin hacer): `timeout -k 2 3` en los `ros2 topic echo` de `arrancar_pi.sh`.
  - **Buzzer (H8) conectado y probado:** VCC al pin 17 (3V3, para no poner dos cables en el tornillo del pin 1 del
    GPS), GND pin 9, I/O pin 13 (GPIO 27); `gpio=27=op,dh` ya estaba. Suenan `listo`, `mision`, bumpers y seta. Nuevo
    aviso `obstaculo` (3 pips) con cualquier HC-SR04 a < 0,20 m (donde frena la base), despejado a 0,25 m. Subido a la
    Pi (`nodo_buzzer.py.antes_20261201`, `colcon build --packages-select mision`); se lanza a mano.
  - `pi5.html`: buzzer cableado (dibujo del módulo y del header) y el LiDAR va a la WROOM, no a la Pi; `todo.html`
    republicado. Página "Puesta a punto Arturito" (lista por día hasta el viernes y recetas si algo falla):
    https://claude.ai/artifact/DUvrsVFUvDwZ3sF2YppoPC (privada).
  - Respaldos en la Pi: `collection_mission.py.antes_*` de cada paso y `punta.py.antes_*`.
- **Noche (Claude, sin tocar el robot salvo el arranque):**
  - `arrancar_pi.sh` lanza el buzzer si no corre (`4999b1a`; el `pgrep` con `[n]odo_buzzer` se encontraba a sí mismo
    en el comando de ssh: patrón anclado `^/usr/bin/python3 .*/lib/mision/nodo_buzzer`) y `timeout -k 2` en los
    `ros2 topic echo` del resumen (`fdc7ea0`). Probados en la Pi corriendo solo esos bloques; respaldos
    `arrancar_pi.sh.antes_{buzzer,k2}_20261201`. Falta verlo en un arranque real (que suene "listo" al prender).
  - **Manual v1.3** (`b32c133`): capítulo de la demo reescrito (lidar, Recolector, Rodear árbol, agarre desde abajo,
    buzzer, recetas del día), estado y plan hasta el 4/12, diagnóstico con 8 fallas nuevas, visión, firmware y placas.
    **Fotos** (`ebe37f9`, `fc6dd2a`): ~100 de `docs/fotos`, `~/Imágenes/{brazo,Lidar}`, `~/Documentos/arturito.jpeg` y
    las entregas de R1 y R2, achicadas a 1400 px por `docs/manual/armar_galeria.py` (lista con los pies); sin las
    capturas de tiendas, los `.avif` ni `camara.pdf`. Corregido: la foto del IBT-2 y el gráfico de lazo abierto
    estaban cruzados, y las respuestas de J1/J3 eran de la simulación. **Capítulo 17 "Cálculos y ensayos de las
    entregas"** (`2f1b6bd`): lo de las entregas que faltaba (E5 lazo abierto, E6 torques/ganancias/validación, E7/E9
    diseño final y pinza, R2 E4 tracción, R2 E7 protecciones y geocerca, cumplimiento de objetivos). 105 páginas.
  - **Resumen de las entregas** (`c4583bf`, `fc6dd2a`): `docs/resumen_entregas/resumen_entregas.pdf`, una hoja por
    entrega (R1 1-9, R2 1-8) con la consigna, lo hecho, lo que cambió y fotos de lo que nombra. Fechas reales de R1 E7
    (18/10) y E8 (01/11) según la tabla de la E9 (los `.md` las tienen cruzadas).
  - R1 **Entrega 9** (27/11) bajada de Drive y commiteada (`87e4982`). PDFs del manual y del resumen en git
    (`c3f861c`, pedido del usuario). Todo con push.


## 2026-12-02 — De vuelta al agarre de frente con un ajuste fino nuevo, Hilera en el robot, "Brazo al reposo" y batería con filtro
- **Hilera** (tarea nueva del puente y de la app, pedido del usuario): 1-3 limoneros a 80 cm, el primero a la
  izquierda; en cada uno lidar → escaneo → cosecha como Rodear árbol; avanza siempre hacia adelante y vuelve al inicio
  por la derecha. App **0.16.0** con "Modo Recolector estático" e Hilera 1/2/3. Homing: si J2 está muy abajo (< 6,5°)
  sube con el joystick antes del `h` (corte "saldría de la franja").
- **Agarre, mañana y tarde (`punta.py`):** entrada en pasos de 2,5 cm (`PASO_ENTRADA`), espera a las tres articulaciones
  firmes (`e` 3/4, hasta 3 s) antes de cerrar (paso `firme` en `run_task`); no desplegar J3 a 55 en medio de una entrada
  desde abajo dentro de la franja (`above_band`); el Recolector se reubica otra vez (hasta 2) si al medir el limón quedó
  fuera de su zona. Análisis de agarres fallidos: entraba de frente a 45-46 cm y empujaba el limón (ajuste fino +8 cm).
- **Sesión del ArUco** (ID 11, 4x4, 33,6 mm, en el costado de la pinza: 89 mm a la derecha y 19 arriba de la muñeca):
  24 poses, la cámara derecha lo ve en todas; el estéreo da el lado 4 % largo (35,0). La punta del modelo queda
  horizontal (±2°) y la altura bien (4 mm); "adelante" depende de la altura (−31,8 mm cada 10 cm). Se aplicó como
  corrección (`ADELANTE_POR_ALTURA` −0,318) y a la noche se sacó (0): no coincidía con el ajuste fino a mano.
  Resultados: `pruebas-esp32/20-brazo-coordinado/resultados/aruco_pinza_20261202/` (`resultado.txt`).
- **Muestras con la pinza centrada a mano** (`calib_pinza.py`): el ajuste fino del 30/11 mandaba la pinza 8-12 cm de
  más adelante y 1-5 a la izquierda. El usuario pidió **volver a agarrar de frente, horizontal** (sin entrada desde
  abajo: `ENTRADA_ABAJO_MM` 0, `FRENTE_MIN_MM` 0) y rehacer el ajuste fino.
- **Ajuste fino nuevo sin flashear el firmware serie** (`tools/ajuste_app.py`): el usuario centra la pinza con el
  joystick de la app, se guardan los ángulos (`pinza`) y la medición del limón (`limon`), en cualquier orden. 7 puntos
  (45-57 cm de J1, 38-50 cm del piso; 4 del ArUco + 3): `ajuste fin` → adelante 0, izquierda +1,5, arriba +4,0 cm
  (±2,5 / ±2,5 / ±1,4). Después, a pedido del usuario: 1 cm a la derecha (+0,5) y 1,75 cm menos adentro (−1,75).
  El de 30/11 en `resultados/ajuste_viejo/` de la Pi. **Recolector: 1 de 1, verificado** con el ajuste nuevo.
- **Para sacar la pinza del limón:** `tools/brazo_al_reposo.py --salir --mover` (retrocede recto con J1 quieta y va al
  reposo con el plan de `punta.py`, a media velocidad).
- **App 0.16.1:** J1 giró sola 51 s hasta el tope de 108° (el firmware la frenó): el botón quedaba "apretado" si se
  deshabilitaba durante una recuperación del enlace. `HeldControl` con `pointerInput` (soltar, cancelar o deshabilitar =
  soltado). **App 0.16.2:** botón **"Brazo al reposo"** en el control del brazo (puente `POST /api/v1/mission/arm_rest`:
  `start_return(arm_only=True)`, camino de `punta.py`, sin mover el Móvil). El homing quedaba trabado con J1 en 2,92°
  ("Fuera de rango: J1 entre +3,0°"): la recuperación y `arm_to_rest` usan J1 ≥ 3.
- **Hilera en el robot (noche), lo que falló y se arregló:**
  - Salteaba todo "muy lejos (63-64 cm)": con el ajuste nuevo (0 adelante) la parada a 61 cm caía fuera de la zona
    segura (52-58 en la visión) → Rodear y Hilera paran a **55 cm** (53-58) y la zona de distancia pasa a **45-62**
    (los 7 puntos ±2; la visión ve 2-3 cm más lejos que el punto de agarre).
  - Llegaba pegado al árbol 2: avanzaba paralelo desde donde lo dejaron las reubicaciones → `row_goto`: al punto de la
    línea de la hilera (pose del árbol 1 después del lidar) en diagonal hacia adelante.
  - El lidar no veía la maceta 2 → `pot_search`: para 20 cm antes, avanza de a 5 cm hasta verla y su radio hasta el
    medio. Si la pierde al correrse de costado: retrocede 15 cm y la busca otra vez.
  - Vio 1 de 2 limones (YOLO, en la grabación de la misión: uno solo en todos los cuadros) → **dos escaneos por árbol**
    (el segundo 20 cm más adelante; el mismo limón a < 6 cm cuenta una vez). Después: **2 de 2 en el árbol 1**.
  - "Del otro lado del tronco" con un limón delante del tronco → la regla del tronco usa el punto de agarre, no la
    visión cruda.
- **Base:** el agente de la S3 se cayó dos veces ("Unexpected byte value in Cdr::deserialize(bool)") y una vez la S3
  quedó muda con el agente vivo (12 V apagados, `esptool chip-id` y `agente_base.sh`). **Batería:** un pico del brazo la
  bajaba de 10,5 V y cortaba → corta si sigue debajo de 10,5 V **3 s** o al instante debajo de **9,9 V**; el aviso
  `BATERIA_BAJA` de la S3 ya no es crítico (`control_gate.battery_low`).
- **Visión caída sin aviso:** el puente creía que estaba prendida y no la relanzaba (`vision_paused` False sin
  procesos); se lanzó a mano con `~/scripts/vision.sh`. Sin arreglar.
- Suite del puente: **174 OK** (2 salteadas). Sin commit hasta el cierre; la Pi quedó apagada con todo cargado
  (respaldos `*.antes_*_20261202` en `~/arturito-bridge-0.9.0` y en `tools/`).

## 2026-12-03 — `/pi-sync`, ajuste fino nuevo con 9 puntos, caídas de la Pi y hotspot para la demo

- **Pi por Tailscale.** La copia `~/recolector_de_frutas` estaba en `eb62ad1`: el puente, los docs y 3 fotos del 2/12
  eran versiones viejas (ninguno editado en la Pi). Se sincronizó a **`16f7dd4`** (`.commit` actualizado).
- El puente que corre es `~/arturito-bridge-0.9.0` (`arrancar_pi.sh`, `run_pi.py` con el venv de 0.4.1), no la copia
  del repo: sus `bridge.py`, `collection_mission.py`, `control_gate.py` y `physical_control.py` ya eran iguales a
  `16f7dd4` (`cmp`). Sin cambios en `ros2_ws/src` ni en `firmware/`: no se compiló ni se flasheó nada.
- **Ajuste fino nuevo** (el soporte de las cámaras se movió al sacar el power bank). `~/fotos_aruco/ajuste_app.py`
  ampliado (viejo en `.antes_20261203`; no está en ningún repo): CSV por sesión `resultados/ajuste_app_<fecha>.csv`
  (no empieza con `ajuste_2`: `ajuste fin` de `punta.py` no lo mezcla), `limon` dice dónde está (cm de J1, piso,
  ángulo, distancia al ojo izquierdo), cada punto se compara con el promedio de los anteriores (RARO > 2,5 cm),
  `borrar N` (a `.descartados`) y `fin` con el error de cada punto y la comparación con el vigente. Respaldo del de
  ayer: `ajuste_viejo/ajuste_agarre_20261202_2130.json`. Correrlo con `FASTDDS_BUILTIN_TRANSPORTS=UDPv4
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (como el puente).
  - Puntos 1-3 (mañana): adelante +6,7 / +0,8 / +6,8 (+8,4 / +2,5 / +8,6 respecto del ajuste de ayer); del 4 en
    adelante −1,8 a +1,5. **El soporte se corrió y volvió cerca de donde estaba ayer alrededor del primer reinicio**:
    los 3 primeros, descartados (`.descartados`; todo en `.con_1a7`). El usuario fijó el soporte; el limón del punto 7
    medido otra vez: 3-4 mm de diferencia.
  - La comparación con el metro (distancia ojo izquierdo → cara del limón: +0,9 / +6,5 / +1,7 / +5,4 cm) no sirvió:
    medidas aproximadas en un árbol. La altura sí coincide (±1-2,6 cm, peor lejos).
  - **9 puntos** (38-50 cm del piso, 45-62 cm de J1, 15-37°): **adelante −2,1 (±2,4), izquierda +2,0 (±0,7), arriba
    +4,1 (±0,9) cm**, todo constante. Respecto del de ayer: −0,4 / +1,5 / +0,1. El punto a 45 cm de J1 da −5,3 (el
    único raro); uno a 50,7 cm no confirmó una tendencia con la distancia; se dejó (sin él, adelante −2,8 ±1,8).
    **Aplicado a las 14:26** (copia en `ajuste_viejo/ajuste_agarre_20261203_9puntos.json`). El puente lo lee al
    empezar cada misión (`load_planners` → `punta.cargar_ajuste()`). Verificación del usuario: "funcionó" (Hilera y
    Recolector, sin contar intentos).
- **Caídas de la Pi** (3 reinicios del usuario):
  - **Puente colgado** dos veces (~12:50 y 12:59:53) en `publisher.publish` de `/brazo/comando` (traza de la
    vigilancia del lazo, `physical_control.send`); ~14:00 el proceso murió (causa sin saber: puede haber sido el
    `parar_vision.sh` que corrí a las 14:01). Relanzado a mano con el comando de `arrancar_pi.sh`.
  - **Visión trabada:** el puente la apaga al entrar al control manual y la prende cuando la app pide video
    (`VISION_ON_DEMAND`); al relanzarla quedaba sin publicar. `fastdds shm clean` encontró 14 segmentos y 10-12
    puertos zombis. Lanzarla a mano confunde al puente (cree que se está apagando: "video en espera"): apagarla con
    `parar_vision.sh` y que la prenda el puente (entrar y salir del control manual).
  - **S3 muda** a las 13:48 (`ODOM_TOO_OLD`, que también frena el brazo): 12 V apagados, agente parado,
    `esptool --chip esp32s3 ... --after watchdog-reset chip-id`, `agente_base.sh` → volvió.
  - **WROOM sin sesión** desde ~13:30 (`/brazo/estado` sin publicador, agente vivo): relanzar el agente del brazo
    (lo corrió el usuario con `!`; el clasificador de permisos me bloqueó los `pkill` + relanzar) → sin homing.
  - `ros2 topic echo/hz --no-daemon` necesita el tipo (`... /brazo/estado std_msgs/msg/String`) o dice "Could not
    determine the type". `pgrep -f` sin `^` coincide con el propio comando de ssh.
- **Red para la demo:** hotspot del iPhone de Mathias (la Pi lo tiene con prioridad 20; FIUNA 0, LabEquiposMedicos 10).
  Hotspot prendido antes que la Pi (si no, el puente queda en 127.0.0.1), "Maximizar compatibilidad", datos móviles.
- **ArUco:** se decidió usarlo como chequeo de que la cámara no se movió (3-4 poses fijas contra una referencia), no
  en el ajuste. **El script del chequeo no se escribió todavía** y la referencia no se grabó.


## 2026-12-03 (tarde) — Pi en el hotspot, cortes de la S3 moviendo el brazo, batería a 3,5 s y vigilante de agentes; presentación final el 17/12

- **Fecha nueva:** la presentación final es el **jueves 17/12** (no el 4/12). Plan propuesto: semana 1 estabilidad
  (cortes de la S3, puente/visión, buck de los IBT-2 del brazo), semana 2 agarre (ajuste según distancia, reubicarse a
  61 cm) e Hilera de punta a punta, 16/12 ensayo general (`PENDIENTES.md`, bloque 0000v).
- **Red:** la Pi ya estaba en "iPhone de Mathias" (`wlan0` 172.20.10.2, 67 %), puente en `100.116.96.71:18006`.
  El Poco no estaba en el hotspot: salía por Internet (misma IP pública que la notebook) → Tailscale directo pero
  **184 ms** y "Se perdió el enlace de mando" (16:16, 16:31: 3 s sin mandos, `SESSION_LEASE`). Poner la tablet/celular
  en el mismo hotspot.
- **Cortes de la S3** (`~/logs/agente_base.log`, `destroy_session` → `establish_session` en ~0,1 s, clave nueva):
  16:15, 16:23, 16:24, 16:25, **16:34:06, 16:34:29, 16:34:51** (justo en el homing arrancado a 16:32:44) y 16:36;
  después ninguno (homing de 16:58 limpio). Sin desconexión USB en el kernel, `throttled=0x0`; `/base/estado` dice
  `pings_fallidos=127 cortes=5`. Hipótesis (sin medir): ruido de los motores del brazo sobre el USB o la masa de la S3.
- **`BATTERY_TOO_OLD` cortó los dos homings:** `/battery` sale a **1 Hz** (`BATERIA_CADA` 50 × 20 ms) y el límite
  era 1250 ms: una muestra perdida o una reconexión alcanza. Odometría (25 Hz) e IMU (50 Hz) se recuperan solas.
  → `control_gate.py`: `battery` **3500 ms** (3 muestras; el filtro de batería baja ya espera 3 s).
- **`vigilar_agentes.sh`** (nuevo, lo lanza `arrancar_pi.sh`): cada 5 s, agente muerto con la placa en el USB → lo
  relanza; agente vivo sin sesión > 10 s → solo lo anota en `~/logs/vigilar_agentes.log` (reiniciar la placa va con
  los 12 V apagados). Probada la lectura del log real (`establish`/`destroy`); el relanzado, sin probar.
- **Pruebas:** el `.venv` de `app/robot-bridge` es de Windows; se corrieron en la Pi sobre una copia en `/tmp`
  (`~/arturito-bridge-0.4.1/.venv/bin/python -m unittest discover -s tests`): **174 OK**.
- **En la Pi:** copiados `control_gate.py`, `arrancar_pi.sh`, `vigilar_agentes.sh` (iguales a `3ad30d2` antes), puente
  relanzado 16:53:57 (traza de "vigilancia del lazo" al arrancar: inofensiva). Homing del usuario a las 16:58: anduvo
  (sin cortes de la S3 en ese momento: el cambio de la batería quedó sin probar con un corte real).
- `ssh ... arrancar_pi.sh` no vuelve (los procesos de fondo heredan la sesión): lanzarlo con `(nohup ... &)`.
- Commit `72e256d`.


## 2026-12-04 — R1 Entrega 9 (vista 3D del espacio de trabajo en Colab) y sensor de corriente ACS712 en la pinza

- **R1 Entrega 9** (commits `1799a7e` … `7279ff0`): cambios de Colab del 4/12 (Fig. 3 de 90 mm por lh3, pinza en
  color). Espacio de trabajo real: se probó plotly dentro de los controles (en Colab salía en blanco) y `FigureWidget`
  (no mostró nada); quedó **matplotlib con giro e inclinación por deslizadores** (`3e48ac6`). `armar_cuaderno.py`
  oculta en Colab las celdas con `# @title` (cellView form): 6 celdas ocultas en la E9.
- **Clasificación por tamaño:** la consigna de R1 (`[2026S2] TPF_DescripcionGeneral.txt`) pide "al menos dos cajones,
  según su tamaño". Sigue fuera del mínimo (`ARQUITECTURA.md` §10) y la E9 la declara no implementada. Hacerla sería
  diámetro = ancho_px · Z / f con un umbral y una segunda posición de soltar; falta un 2.º cajón al alcance.
- **Sensor de corriente:** el usuario consiguió un módulo **ACS712** (fotos en `docs/fotos/sensor_de_corriente/`;
  variante 05B/20A/30A sin leer: MEDIR). Uso: corriente del **servo de apertura** para confirmar el agarre y no
  apretar de más. Conexión decidida: IP+ ← riel de 6 V, IP− → rojo del servo de apertura, VCC 5 V, GND común,
  **OUT → 10 k en serie → GPIO 15, 20 k de GPIO 15 a GND** (2,5 V → 1,67 V; sin divisor puede pasar los 3,3 V).
  Pines libres de la WROOM revisados: el 13 ya es del TFmini-S (el `pins.h` viejo decía "reserva"); el 12 no sirve
  (en alto al arrancar la flash pasa a 1,8 V); 15 es ADC2 (sin WiFi; el brazo va por USB) y en alto solo silencia el log.
  Quedan libres el 2 (LED, arranque) y el 5 (sin ADC).
- Documentado en `placa_wroom.html` (sección `h-acs`, bloque en el cableado con el divisor, plano con D15 y puntos en
  los rieles), `conexiones.html`, `potencia.html`, `checklist_brazo.html`, `CONEXIONES.md`, manual `05_placas.tex`;
  regla nueva en `armar_todo.py` y `todo.html` regenerado. Republicadas potencia, conexiones, placa_wroom y todo en
  sus links. Capturas revisadas con Brave headless por DevTools (Firefox snap no arranca). Commit `60db9be`.
- Prueba propuesta: `pruebas-esp32/28-corriente-acs712` desde `23-servos-wroom` (respaldar la flash de la WROOM antes);
  después integrarlo en `20-brazo-coordinado`. Prompt entregado al usuario.
