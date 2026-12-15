# Bitácora de pruebas-esp32

Una entrada por sesión, con la fecha (la crea y completa `/cerrar`). Las entradas hasta el 2026-10-20 son el antiguo "Estado actual"
de `CLAUDE.md`, movido tal cual el 2026-10-22 (algunas cubren varios días).

## Antes del 2026-09-25 (sin fecha registrada) — IMU y toolchain (00–02)

- **Funciona (probado en placa):** toolchain y flasheo (`00-hola-mundo`). IMU en ROS 2 (`02-imu-ros2`): `/imu/data_raw` a 50,0 Hz por micro-ROS serial y por **WiFi UDP** (también sin USB, con otra fuente), con hora sincronizada con el agente y calibración del bias del gyro OK. Probado con `imu_filter_madgwick` y RViz2 (orientación OK) en la notebook y en la PC de escritorio. `01-imu-mpu9250`: el IMU es un **MPU-6500** (WHO_AM_I `0x70`, **sin magnetómetro**), así que el yaw deriva y no hay `/imu/mag`.

## 2026-09-25 — GPS (04, 05)

- **GPS:** Fastrax UP501 por UART1 a 9600 8N1. **NMEA OK en la S3 (2026-09-25, interiores, sin fix)** con `04 -e uart` por el conector CH343. Si se invierten TX/RX, el GPS queda mudo hasta cortarle la alimentación. `04-gps-up501` (resumen o NMEA crudo por serial) y `05-gps-ros2` (`/gps/fix` NavSatFix + `/gps/status` String a 1 Hz). Driver `lib/UP501` sobre TinyGPSPlus, compartido por `symlink://`. Prueba previa con Arduino en un ESP32 clásico: NMEA OK, sin fix en interiores.
- **GPS en ROS 2 por WiFi OK (2026-09-25):** `/gps/fix` con fix al aire libre, primer fix en frío ~2 min, 4–5 satélites, HDOP ~1,4, posición verificada en el mapa. La protoboard daba falsos contactos: el GPS va conectado directo a la S3. Firmware con un `/gps/fix` por epoch (stamp = hora UTC del GPS) y diagnósticos en `/gps/status`; con `WiFi.setSleep(false)`, 0 pérdidas y 0 reconexiones en 2 min (interiores). **`02-imu-ros2` no desactiva el ahorro de energía del WiFi.** El UP501 tiene el **rollover de semana GPS** (fecha 1024 semanas atrás, corregido en `05`) y, tras cada arranque en frío, **UTC ~3 s adelantada** durante ~11 min (segundos intercalares de fábrica): mientras tanto el stamp es la hora de llegada.

## 2026-09-25 — Motores en lazo abierto (06, 07, 08)

- **Motor en lazo abierto OK en placa (2026-09-25):** `06-motor-36gp555`. Motor 36GP-555 de 12 V, 160 rpm, eje de 8 mm, reductora 50:1 (confirmada por el máximo medido), encoder Hall 16 PPR (x4 por PCNT = 3200 cuentas por vuelta de la salida), placa del encoder **SCX-555** (colores: rojo = Signal B, negro = Signal A, verde = Encoder+, azul = Encoder−, amarillo = Motor−, blanco = Motor+). Driver IBT-2 (BTS7960) con VCC a 3V3, PWM 20 kHz, fuente 12 V / 3 A. Barrido: lineal, **1,61 rpm/%, zona muerta ~11 %, máx 142 rpm**, simétrico. Escalón 50 %: **τ ≈ 74 ms**, 62,6 rpm. Desde parado no arranca con 20 % (sí con 30 %). Script `tools/graficar.py` (barrido y escalón → CSV + PNG en `resultados/`). Protecciones: rampa 50 %/s, corte por atasco, no invierte sin el motor quieto. Revisado por Codex (10 hallazgos, aplicados). **Pendiente:** pull-down de 10 kΩ en R_EN/L_EN (sin ellos: apagar los 12 V antes de flashear o resetear); lazo cerrado (PID con feedforward de la zona muerta). (Ya resuelto: el firmware avisa cuando descarta la línea que corta `n`/barrido/escalón/perfil.)
- **Perfil (`06 -e`, comando `p`, `graficar.py perfil`) OK en placa (2026-09-25, fuente de laboratorio APS3005SI):** 4 perfiles repetibles: **K ≈ 1,58 rpm/%, zona muerta ~8 %, τ ≈ 60–70 ms, máx ~145 rpm**. La APS3005SI con límite de corriente bajo entra en CC y el barrido "cae" desde el 40 % (salta el atasco): límite en 3 A.
- **`07-motor-rampa-vueltas` OK en placa (2026-09-25):** rampa 0 → 100 % por tiempo que termina a N vueltas de salida; por defecto **3 vueltas en 3 s** (segundos = vueltas: sin carga llega a ~99 % en la última vuelta). Firmware propio (comando `r [s] [vueltas]`) con los drivers de 06 por symlink; `tools/rampa.py` (4 gráficos, arranque, duty por vuelta, K y zona muerta compensando τ, `--comparar`). Sin carga: arranca con ~16 %, K ≈ 1,6 rpm/%. Con carga: arranca con 25 %, misma pendiente pero zona muerta ~23 %, −21 rpm a 50 % y máx ~120 rpm, velocidad ondulada. Arriba de ~90 % de PWM la curva salta y se aplana (probable límite de conmutación del BTS7960 a 20 kHz): rango lineal ~20–85 %.
- **`08-motor-5840-l298n` en placa (2026-09-25):** segundo motor, **ESP32-WROOM-32D** (DevKit con CH340, `/dev/ttyUSB0`, `board = esp32dev`). Motor 5840-31ZY (sin fin autobloqueante, 12 V, 160 rpm, 100 kg·cm), driver **L298N** (ENA=GPIO25, IN1=26, IN2=27; jumper de ENA **afuera**; 2 A máx; **9,6 V en el motor a 100 %** con 12 V), encoder externo **38S6G5-B-G24N** en la salida (1000 PPR → 4000 cuentas por vuelta, NPN colector abierto: rojo a 5V/VIN, negro GND, blanco A=GPIO32, verde B=GPIO33, pull-ups internos: no hay de 4,7 kΩ; **cuenta al revés con este acople → `ENCODER_INVERTIDO = true`**). Abrir el puerto no reinicia el ESP32.
  - `lib/L298N` con dos modos de PWM. **`RuedaLibre`** (PWM en ENA): curva **saturada** (40 % → 86 rpm, 100 % → 141 rpm), modelo lineal inválido. **`Freno`** (por defecto: ENA fijo, PWM en IN1/IN2): **casi lineal entre 40 y 100 %** (40 → ~58, 60 → ~87, 80 → ~115, 100 → ~140 rpm), **K ≈ 1,33 rpm/%**, simétrico, **τ ≈ 40–70 ms** (mediana ~50 ms), velocidad estable (1–3 %). Con 20 % no arranca: el umbral real está **entre 20 y 40 %** (el ajuste lineal da una zona muerta negativa porque extrapola la recta de 40–100 %). 2 perfiles buenos (`perfil_20260925_215823`, `_220412`) y uno cortado por atasco con 0 rpm en 20–60 % (`_215340_cortado`, causa no registrada: probablemente sin 12 V).
  - Aplicados los arreglos de la revisión de Codex en 08: Ctrl+C siempre frena, datos guardados si la prueba se corta (`*_cortado.csv`), τ solo con giro estable, mensaje de atasco con el duty real, README con la pérdida real del L298N.

## 2026-09-27 — 09-brazo-control movido a recolector_de_frutas

- **`09-brazo-control` → movido (2026-09-27)** a `~/Documentos/recolector_de_frutas/firmware/brazo`, con copias de `BTS7960`, `L298N` y `EncoderPCNT` en `firmware/lib`. Su estado y pendientes están en el `CLAUDE.md` de ese repo. Los arreglos de los drivers para el robot se hacen allá.

## 2026-10-01 — Flasheo desde la Pi 5 y notebook ordenada

- **Flasheo desde la Pi 5 OK (2026-10-01):** las dos placas están conectadas a la Pi (`r2d2@192.168.2.219`, Tailscale `r2d2-desktop`), que no tiene PlatformIO. Se compila en la notebook, se copian los `.bin` por `scp` a `~/firmware/<proyecto>` y se flashea con `~/venvs/esptool/bin/esptool` (S3: `0x0` bootloader, `0x8000` partitions, `0xe000` boot_app0, `0x10000` firmware). `00-hola-mundo` OK en la S3. Tras el flasheo la S3 queda **en modo descarga** (`boot:0x0 ... waiting for download`), y abrir el puerto con pyserial también la manda ahí: arrancarla con `esptool --port <S3> --after watchdog-reset read-mac` o con RST. Al re-enumerar pasa de `ttyACM0` a `ttyACM1`: usar `/dev/serial/by-id/`. Regla udev de ModemManager creada en la Pi (2026-10-01, con `sudo bash ~/scripts/instalar_regla_modemmanager.sh`; la S3 tiene `ID_MM_DEVICE_IGNORE=1`). `00-hola-mundo -e wroom` OK en la WROOM de la Pi (`ttyUSB0`, `ESP32-D0WD-V3`; mensaje con `ESP.getChipModel()`). Esa WROOM tiene el firmware micro-ROS del brazo: antes de flashear otra cosa, apagar los 12 V y respaldar la flash (`esptool --baud 230400 read-flash 0 0x400000 ...`, ~3 min; a 460800 el CH340 pierde datos) y después restaurarla con `write-flash 0x0`. Respaldo: `~/firmware/brazo/respaldo_20261001_183959.bin` (restaurado y verificado). La Pi se ordenó: `~/firmware`, `~/scripts`, `~/logs`, `~/venvs/{esptool,yolo,keepon}` y los workspaces en `~/ros/`. `~/camera_ws`, `~/microros_ws`, `~/yolo_ws`, `~/yolo_env` y `~/keepon_env` quedan como symlinks, porque keepon, vision_estereo, los `install/` y los shebangs de los venvs usan esas rutas.
- **Notebook ordenada como la Pi (2026-10-01):** repos en `~/Documentos` (`pruebas-esp32`, `recolector_de_frutas`, `vision_estereo`, `Keepon pro `), workspaces en `~/ros/` (`microros_ws`, `yolo_ws`) y venv en `~/venvs/yolo`. `~/microros_ws`, `~/yolo_ws`, `~/yolo_env` y `~/vision_estereo` quedan como symlinks (los usan scripts y READMEs de `vision_estereo`, `recolector_de_frutas`, `02-imu-ros2` y Keepon). Verificado: agente micro-ROS, nodos de `yolo_ros` e imports del venv.

## 2026-10-01 a 2026-10-04 — 10-control-lazo-cerrado: J1, J3 (5840) y J2 (5840), simulaciones e informe

- **`10-control-lazo-cerrado` (empezado 2026-10-01):** lazo cerrado de **J1** (36GP-555 + IBT-2) y **J2** (5840-31ZY + L298N) del brazo, **montados en el brazo**, todo en la **WROOM** con los pines del robot (`recolector_de_frutas/docs/conexiones.html`: J1 21/22/23 y encoder 34/35 con pull-up externo; J2 25/26/27 y 32/33; finales de carrera en 36/39). Cascada posición (P, 50 Hz) → velocidad (PI + zona muerta, 100 Hz), como en `ARQUITECTURA.md` §5. Hechos el README (plan de 7 pasos y casillas de estado), `include/pins.h`, `conexiones.html` + `CONEXIONES.md` (cableado, revisado por Codex 2026-10-02: fuente 3 A con J1, **2 A con J2** o fusible de 2 A en el L298N si van juntos; la SCX-555 parece traer pull-ups de 5,1 kΩ (R1/R2 "512"), los 10 kΩ externos en 34/35 quedan como recomendados) y `plan.html` (hoja de ruta con tareas por paso). **Por ahora solo J1** (J2 sin conectar): `plan_j1.html` (pasos A, 0–5, con especificaciones, diseño teórico + simulación vs. real, video y CSV, tomado de la Entrega 6 de 2025 en `docs/entrega6_v2.py`). **Firmware del paso 0 de J1** (`src/main.cpp`, `include/config.h`: comandos `e`, `z`, `p <%> [ms]`, `ie`, `is`, `x`; corte por límite de ±400 cuentas, sin cuentas en 150 ms, reposo previo, `z` obligatorio; revisado dos veces por Codex) **Prueba 0 de J1 OK en placa (2026-10-02):** encoder normal, **sentido INVERTIDO** (`J1_SENTIDO_INVERTIDO = true`, flasheado y verificado: `p 30 300` antihorario, `p -30 300` horario); con 25 % / 100 ms apenas se mueve (13 cuentas), con 30 % bien. **Paso 1 de J1 OK (2026-10-02):** correa GT2 18 → 90 dientes (5:1), **44,44 cuentas por grado de la base**, confirmado a ojo con `m <grados>` (duty fijo, frena al llegar) contra un doblez de 45° (no hay transportador). A 30 % la base va a ~25 °/s (zona muerta en marcha ≈ 17 %); se pasa ~1° al frenar. Cero de J1 = brazo hacia el **costado** del robot. **Decisión del usuario (2026-10-02): rango de J1 −45° (horario) / +135° (antihorario) desde el cero al costado** (no los ±75° de la E4, que eran con otro cero); `ie`/`is` deshabilitados porque invertirían los límites asimétricos. **Paso 2 (PI de velocidad), sin probar en placa:** especificación ts = 0,25 s, sobrepico 0, error 0; diseño por cancelación de polo (Ti = τ) en `tools/diseno_velocidad.py` → **Kp = 0,549 %/(°/s), Ki = 8,44 %/°**, zona muerta 17 % como feedforward, velocidad medida en 4 muestras de 10 ms (con 8 la simulación da 22 % de sobrepico). Firmware: `ev <°/s> [ms]` (+v, −v y 0, CSV con `# fin ok` / `# cortado <causa>`), `kp`, `ki`, `g`; cortes por límite (siempre), sin cuentas 150 ms, sentido contrario 100 ms, atasco. `tools/escalon_velocidad.py` corre el escalón y lo grafica contra la simulación. **Paso 2 de J1 OK (2026-10-02):** el juego de la correa (no está en el modelo) daba 18 % de sobrepico con el diseño; `ev <v> [ms] [ciclos]` con pausa en 0 entre +v y −v: **Kp 0,549, Ki 4 → ts 0,33–0,38 s, sobrepico 4–7 %**; Kalman probado offline y descartado. **Paso de posición de J1 OK (2026-10-02)** (paso 4 del README, 3 de `plan_j1.html`): cascada P de posición 50 Hz → PI de velocidad 100 Hz, **Kpp = 2** (teoría: sin sobrepico con Kpp ≤ 2,78), v_max 30 °/s, a_max 60 °/s², velocidad mínima 3 °/s, llega a ±0,3° y se despierta a ±0,6° (histéresis contra el zumbido), corte "sin cuentas" solo con duty ≥ 25 % (fricción de arranque). 20 escalones de ±20°: **llegada 1,71–1,77 s, sobrepico 0, error 0,27–0,31°, sin zumbido**, coincide con la simulación. Comandos `a <°>`, `ep <A> [ms] [ciclos]`, `kpp`; `ev` vuelve al inicio solo si terminó bien. **Perturbación y carga de J1 OK (2026-10-02):** la base no se mueve a mano (250:1; forzarla puede saltar un diente de la correa); frenada a mano en movimiento: el PI sube el duty 22 → 26 % y recupera en ~0,8 s; con un limón en la pinza, los escalones dan igual que sin carga. Pendiente: video para la Entrega 6; opcional tolerancia 0,1° / 0,3°; pasar ganancias a `recolector_de_frutas/firmware/brazo/include/brazo_config.h`; después J2. Cada flasheo borra el cero: con la base en la marca, `z`. El usuario no conoce mucho de control: explicar cada paso. `docs/` (copia de los documentos del robot) está en `.gitignore`: es solo para leer. **J3 (codo) pasa al IBT-2 (2026-10-03):** 5840-31ZY + encoder 38S6G5, RPWM 16, LPWM 17, EN 13 (+10 kΩ a GND), encoder 18/19 (pull-up interno), PWM 20 kHz; con la fuente directo al motor (12 V, probado en los dos sentidos invirtiendo los cables), mover el brazo pide **1,1 A** como máximo → límite de la fuente en **2 A**; `conexiones_j3.html`, `-e j3` sin L298N (compila, **sin probar en placa**). Duty de `cfg_j3` = los del L298N × 0,8 (provisorios); repetir el paso 0 (sentido, arranque subiendo/bajando, si hace falta el empujón). **Paso 0 con el IBT-2 (2026-10-03), en curso:** desde quieta no arranca con 30-70 % (0 cuentas) y sí con **75-80 %** (fricción estática; con el L298N hacía falta el empujón de 75 %); en `dg` etapa 4 (15 %) se midieron 0,6 V en M+/M− en lugar de ~1,8 V. Duty máx 80 % (temporal). **Límites +70° / −15°** a pedido del usuario (flasheado 2026-10-03; +70° pasa el punto muerto calculado de arriba: verificar midiendo la verde); `cuatro_barras.py --q2 60 --theta 112` (roja a 112° en la marca: el inclinómetro marca 68° medido del otro lado) da los puntos muertos a ~−22° y ~+60° y recomienda −15°/+45°. Con empujón de 80 % (`KICK_PCT`, flasheado): **sentido OK** (positivo = sube, sin `is`); subiendo, 30 y 40 % se clavan tras el empujón y 50 % sigue a ~2 °/s; bajando, −20 % no arranca, −30 % ~18 °/s, −40 % ~32 °/s. Asimetría fuerte por el peso: umbral ~50 % subiendo y ~25 % bajando. **PWM de J3 a 1 kHz (flasheado): rinde ~2-3 veces más que a 20 kHz** (a 20 kHz el IBT-2 entregaba menos: 0,6 V en vez de 1,8 V a 15 %). A 1 kHz: subiendo 30 % OK apenas (empujón), 40 % se clavó, 50 % ~7 °/s; bajando −20 % ~22 °/s, −30 % ~37 °/s; `m 0 80` subió a ~84 °/s. Segunda tanda a 1 kHz: bajando −10 y −15 % no arrancan; subiendo 40 % se clava (dos veces), 45 % ~2 °/s, 60 % ~19 °/s, 70 % ~26 °/s → **umbral subiendo ~44 %, bajando ~18 %**, ~1,1 (°/s)/% subiendo y ~1,5 bajando. Flasheado: feedforward **asimétrico** (`ZONA_MUERTA_PCT` 44 subiendo, `ZONA_MUERTA_NEG_PCT` 18 bajando; J1/J2 simétricos), K 1,3 → Kp 0,73, Ki 12,3 provisorios, `m` por defecto 60 %, atasco a 70 %. Los simuladores de `tools/` todavía usan una sola zona muerta. **Paso 1 de J3 con el IBT-2 OK (2026-10-03):** `m 10 55` de −2,49° a +10,10° (12,6° por el encoder) contra **13°** con el inclinómetro sobre la roja: 34,57 cuentas por grado (piñón 18, engranaje 56) confirmado dentro de ~0,5°. `m` sube con 55 % a ~32-35 °/s y se pasa ~0,1°; para subir hace falta ≥ 44 % (con 20-25 % se clava tras el empujón). **Paso 0 con el IBT-2 (2026-10-03), en curso:** desde quieta no arranca con 30-70 % (0 cuentas) y sí con **75-80 %** (fricción estática; con el L298N hacía falta el empujón de 75 %); en `dg` etapa 4 (15 %) se midieron 0,6 V en M+/M− en lugar de ~1,8 V. **Paso 2 de J3, primer `ev 10 1000 3` (2026-10-03, `# fin ok`, CSV no guardado):** con feedforward fijo 44/18 %, al arrancar se dispara a ~50 °/s subiendo y ~30 °/s bajando (sobrepico 200-400 %) y después oscila trabándose y soltándose (fricción estática > dinámica); en régimen el promedio sí sigue 10 °/s, con duty ~40-46 % subiendo y ~−9 % bajando. Hecho: feedforward de **despegue** (quieta, |w| < 1 °/s: 48 / 18 %) y de **marcha** (33 / 3 %), flasheado; en J1/J2 despegue = marcha. Resultado (`resultados/escalon_vel_20261003_184307`): **bajando mucho mejor** (promedio −10 °/s, sin el pico de −30, oscila ±3 °/s); **subiendo todavía se dispara a 30-46 °/s en los primeros 50 ms** aunque el duty baja enseguida (al despegar, la fricción del sin fin cae: efecto Stribeck), después promedio ~8,3 °/s con duty ~40 %. Flasheado: comando `ff <desp+> <marcha+> <desp-> <marcha->` para cambiar el feedforward en vivo y `--ff` en `escalon_velocidad.py`. Despegue subiendo 42 y 38 % (`_185352`, `_185455`): pico ~23-25 °/s (igual entre los dos), pero oscila todo el escalón (~8 Hz) con Kp 0,73 / Ki 12,3. Con `ff 40 33 18 3`: Kp 0,5 / Ki 5 (`_190957`) oscila menos y llega a ~10 °/s; Ki 3 (`_191028`) queda lento subiendo (5-6 °/s). **Elegido Kp 0,5, Ki 5, despegue subiendo 40 %** (en `config.h`, compila, sin flashear; en la placa se pasan con `--kp/--ki/--ff`). Subiendo la carga cambia con la posición y es repetible (duty para 10 °/s de ~25 % a +3° a ~37 % a +8°). `escalon_posicion.py` ahora acepta `--kp --ki --ff --cero`. **Paso 3 (posición) de J3 OK en placa (2026-10-03, `resultados/escalon_pos_20261003_191345`):** Kpp 2, v_max 15 °/s, a_max 60 °/s², 12 escalones de ±10°: **llegada 1,3-1,7 s** (sim 1,35), **sobrepico 0** (peor 0,14°), **error final ≤ 0,28°**, sin zumbido; al subir desde −10° hay un pico de velocidad de ~50 °/s al despegar que no afecta la posición. Para que sea más suave (flasheado): el despegue ya no es un salto: el feedforward sube en **rampa** (300 %/s) desde el de marcha hasta el de despegue y, una vez que se movió, queda el de marcha hasta el fin del tramo (vuelve a la rampa si se traba 100 ms); en J1/J2 no cambia nada. Flasheado también con Kp 0,5, Ki 5, ff 40/33/18/3 de `config.h`. Con la rampa (`resultados/escalon_pos_20261003_192009`): saltos de duty > 10 % de 142 a **21**, sobrepico 0, error ≤ 0,26°, sin zumbido; llegada algo más lenta (1,4-1,7 s, y **2,1 s bajando a −10°**, que se arrastra al final). Queda el pico de ~53 °/s al subir desde −10°: el duty cae a 2-8 % y la barra igual avanza 3° en 80 ms → es el **juego (backlash) del piñón y el engranaje** (bajando el motor empuja hacia abajo, al invertir cruza el juego sin carga), no fricción. Con `--ff 40 33 18 6` (`_192304`): casi igual (llegada a −10° en 2,05 s en vez de 2,14; error ≤ 0,29°, sobrepico 0); marcha bajando 6 % queda en `config.h` (sin flashear). La bajada se arrastra de −7° a −10° porque ahí la carga cambia: para ~2 °/s hace falta −16 a −20 % (de 0 a −5° alcanzaba con −10 %): el cuatro barras se endurece al acercarse al punto muerto de abajo (~−22°). Video del usuario (`docs/WhatsApp Video 2026-10-03 at 19.25.31.mp4`, prueba `_192528`): **tambaleo al bajar de +10° a 0°**. En el CSV es stick-slip: va a −10/−22 °/s, el P baja el duty a −4/−7 %, se traba 100-150 ms, la rampa de despegue sube a −17 % y se suelta de golpe (−8 a −22 °/s); se repite 3 veces por bajada. Trabas de > 50 ms seguidas de un salto > 8 °/s, por bajada de +10° a 0°: 2-3 con `ff 40 33 18 6` / Kp 0,5 (`_192009`, `_192304`, `_192528`); **1 con `ff 40 33 14 9` / Kp 0,35** (`_193657`, mejor; sobrepico 0, error ≤ 0,32°). Subiendo (0 → +10°) también tambalea: hasta +5° va a 17-20 °/s (pedido 10-14) con ~25 % y a +6,5° se clava ~150 ms y sigue a saltitos hasta +10° con 33-36 %. **Causa de fondo: la carga cambia mucho con el ángulo** (peso a través del cuatro barras), y un feedforward fijo no sirve en todo el rango. Propuesto: medir el duty necesario en función del ángulo con barridos lentos y usar un **feedforward por tabla según el ángulo** (compensación de gravedad). **Rango de trabajo de J3 elegido: −12° a +45°** (límites −15° / +48°, con 3° de margen). Flasheado: comando `bc <desde> <hasta> [°/s]` (barrido a velocidad constante con el PI, CSV como `ev`) y `tools/barrido_carga.py` (corre −12 → +45 → −12 a 4 °/s, guarda `resultados/barrido_*.csv/png` e imprime la mediana del duty por tramos de 3°, subiendo y bajando); `config.h` de J3 con Kp 0,35 y ff 40/33/14/9. **Primer barrido (`resultados/barrido_20261003_194419_cortado`):** subiendo, el duty necesario crece casi **lineal con el ángulo: ~13 % a −4,5°, ~22 % a +1,5°, ~37 % a +10,5°, ~53 % a +19,5°, ~64 % a +28,5°, ~70 % a +31,5°** (≈ 19,5 + 1,45·θ), con dientes de sierra de ~5-8 %; **cortó por atasco a +33,7° con ~80 % y la fuente marcando 3,3 A** (el usuario tenía el límite por encima de 2 A). Al arrancar desde −11,8° saltó a ~50 °/s hasta −7° con el duty cayendo a ~7 % (juego + poca carga abajo). No llegó a medir bajando. **Segundo barrido −12 → +25 → −12 (`resultados/barrido_20261003_195629`, fuente 2 A, llega a 2 A arriba):** subiendo ~23 % a −4,5°, ~33 % a +1,5°, ~47 % a +10,5°, ~62 % a +22,5° (~1,4 %/°, ~10 % más que el primer barrido en todo el rango); **bajando casi constante, −5 a −7 %**, pero con traba–suelta continuo (27 trabas en 37°, velocidad de 0 a −15 °/s): carga que arrastra al sin fin (gravedad a favor) + engranajes impresos secos. Subiendo, dientes de sierra cada ~3,3°. Flasheado: **feedforward con compensación de gravedad** subiendo: marcha 24 % + 1,4 %/°·θ, despegue 31 % + 1,4 %/°·θ (piso 8 %), bajando igual que antes (14/9); `ff` acepta un 5.º número (%/°) y los scripts `--ff` con 4 o 5. **Límite de arriba bajado a +28°** (rango útil −12° / +25°). **Con la compensación de gravedad (`resultados/escalon_pos_20261003_200605`):** el disparo al subir desde −10° bajó de **54 a ~18 °/s**, 0 → +10° llega en **1,48 s** (antes 1,71) siguiendo a la simulación, sin trabas subiendo; sobrepico 0, error ≤ 0,28°, sin zumbido. Bajando sigue el traba–suelta (+10 → 0°: 2-3 trabas por bajada): es mecánico (carga que arrastra al sin fin). Bajando, fila por fila (`_200605`, +10 → 0°): después de soltarse va a −15/−20 °/s (pedido −9/−11), el P baja el duty a ~−6 %, la barra frena y **se clava con −8 a −12 % aplicados**; recién con −14/−20 % (rampa de despegue tras 100 ms) se suelta de golpe y el ciclo se repite (~130-150 ms parada cada vez). A velocidad baja el sin fin con carga a favor necesita más duty para seguir que para ir rápido (efecto Stribeck), así que no hay un duty que dé una bajada lenta y pareja. Flasheado: comando `bj <vmin bajando> <trabada ms> <dither %>` (defaults 3 °/s, 100 ms, 0) y `--bj` en `escalon_posicion.py`, para probar en vivo: llegada más rápida bajando, re-despegue antes y vibración (dither ±% a 25 Hz). Con `--bj 6 40 0` (`resultados/escalon_pos_20261003_202249`): **paradas de ~110-130 ms a ~50-60 ms**; paradas bajando +10 → 0°: de 2-3 a **1**, 0 → −10°: de 6 a **0-2**; llegadas 1,14 s (+10 → 0) y 1,58 s (0 → −10, antes 1,93); subiendo desde −10° más paradas cortas (6-7 de ~54 ms); apareció un sobrepico de 0,49° en una bajada a 0° (vmin 6 bajando). El usuario midió como máximo 4,4 V en el motor con el multímetro: es el promedio del PWM que elige el control (duty máx usado ~45 % → ~5 V), no un tope; el tope es DUTY_MAX 80 % (~9,6 V) y el límite de 2 A de la fuente. Flasheado en J3: **VMAX_POS 25 °/s** (pedido del usuario), vmin bajando 6 °/s y trabada 40 ms como valores por defecto. **Con VMAX 25 °/s y bj 6/40/0 por defecto (`resultados/escalon_pos_20261003_211535` y `_212157`):** 12 escalones de ±10° cada una, **sobrepico 0, error ≤ 0,29°, sin zumbido**; llegadas 0 → +10° en 1,30-1,37 s, +10 → 0° en 1,13-1,15 s, 0 → −10° en 1,86-1,92 s, −10 → 0° en 0,96-1,04 s. Foto del codo en `10-control-lazo-cerrado/imagenes/j3_codo/j3_foto_codo_montado.jpeg`. Pendiente: probar `--bj 6 40 3` (dither), lubricar los engranajes, prueba con el limón, duty máx a ~70 %, resorte o contrapeso, pasar J3 al IBT-2 en `recolector_de_frutas`. **J2 en el IBT-2 de J3 (2026-10-03):** el usuario desconectó J3 y puso el motor y el encoder de J2 en el mismo IBT-2 y los mismos pines (RPWM 16, LPWM 17, EN 13, encoder 18/19). Nuevo entorno **`-e j2ibt`** (`-DARTICULACION_J2 -DJ2_IBT2`, macro `IBT2_EN_PINES_J3` en `main.cpp`): usa `cfg_j2` con el IBT-2 a 1 kHz y apaga los pines del L298N y de J1; flasheado. **Paso 0 de J2 con el IBT-2 (2026-10-03):** bajando se mueve (`p -30 100`: −0,5°, OK, sentido correcto sin `is`); **subiendo no se mueve ni con 70 %: se traba con 3,2 A** (pita). Con la mano aliviando el peso, sube con `p 50 200` → **al motor no le alcanza el par para levantar el brazo completo**; el mecanismo funciona. Hace falta **compensación mecánica en el hombro (resorte o contrapeso)**; pendiente medir con una balanza de mano la fuerza para sostener el brazo y la geometría para dimensionarla. Duty máx de J2 en 80 % (temporal); la fuente tiene que volver a 2 A. `RELACION_ENGRANAJE` de J2 sigue sin medir. Después: `p -50 100` desde la marca bajó 15° (de la salida del sin fin) en 81 ms, cortó por el límite y **siguió cayendo hasta −32,9° después de frenar**; en reposo (driver en rueda libre) **siguió bajando solo** (−32,94 → −33,39°): con el peso del brazo **el sin fin de J2 no se autobloquea del todo**. `p 60 100` desde −33° sí subió 2°. **Postura: el cero de J2 (barra verde en la marca) está a 30° de la horizontal** → `cuatro_barras.py --q2 30 --theta 112`: con J3 quieto J2 puede ir de −19,9° a +42,3° (grados del brazo, con 10° de margen); con J2 quieto la roja de −42,3° a +19,9° (borde ~+30°: explica que J3 se trabara a +34°). Los cálculos anteriores de J3 usaban q2 = 60° por error. **J2: piñón 18, engranaje 56** (igual que J3, 34,57 cuentas por grado del brazo). En `cfg_j2` (flasheado): `RELACION_ENGRANAJE` 56/18, límites **+40° / −18°** (del cálculo de arriba, con J3 en su marca) y `FRENO_EN_REPOSO = true` (al terminar un movimiento queda frenado en vez de rueda libre, para que el brazo no se vaya cayendo; J1 y J3 siguen en rueda libre). **El usuario le bajó peso al brazo y le puso un resorte** que tira del eslabón para alivianar a J2 (2026-10-03): paso 0 de J2 con el resorte (flasheado, grados del brazo): **subiendo no arranca con 30-60 % y sí con 70 %** (1,65° en 100 ms); **bajando no arranca con −15/−20 % y sí con −30 %** (3,1° en 100 ms y **3,5° más después de frenar**); en reposo, frenado, no se cae (`c` igual). `barrido_carga.py` acepta `--ff`. Confirmado por el usuario: **sube con 60-70 % y baja con −30/−40 %**. En `cfg_j2` (compila, sin flashear): despegue 65/32, marcha 50/10 (provisoria), `ARRANQUE_PCT` 30. **Barrido de carga de J2 (`resultados/barrido_20261003_225314`, −10 → +20 → −10°):** subiendo ~59 % a −10°, ~55 % en 0°, ~48 % a +20° (**baja ~0,35 %/°**: más arriba el brazo está más vertical y el resorte ayuda); bajando ~−9/−10 % en todo el rango, con traba–suelta de 0 a −20 °/s (como J3). En `cfg_j2` (flasheado): marcha 52 % − 0,35 %/°·θ subiendo y 9 % bajando, despegue 62/30, Kp 0,35, Ki 5, vmin bajando 6 °/s, trabada 40 ms; `ff` acepta pendiente negativa. **Posición de J2 (`resultados/escalon_pos_20261003_225858`):** 12 escalones de ±10°: llegada 1,1-1,65 s, sobrepico ≤ 0,38°, error ≤ 0,29°, sin zumbido; **bajando tiembla**: 3-6 paradas cortas (~45 ms) por bajada y picos de 28-34 °/s (pedido ≤ 15); subiendo 1-4 paradas y picos ~21-24 °/s. Hasta el 2026-10-04 la simulación de los scripts era siempre la planta de J1 (con la zona muerta del CSV). **Modelo de J3 identificado (2026-10-04, `tools/identificar_j3.py`, sin la placa):** τ 53 ms, K 1,62 (°/s)/%, zona muerta subiendo 23,6 + 1,42·θ %, bajando 3,2 %, despegue +5,9 / −6,1 % (en `PLANTAS` de `diseno_velocidad.py`); los scripts de diseño y de escalones toman `-a j1/j2/j3` (J2 sin modelo: sin simulación) y todos los gráficos de J3 y J2 se rehicieron. Placa contra simulación de J3: subiendo coincide (1,30 contra 1,29 s); de 0 a −10° no (1,92 contra 1,06 s, endurecimiento cerca del punto muerto de abajo). Simulaciones de J1 y J3 (imágenes con nombre por paso) e informe sencillo en `10-control-lazo-cerrado/simulaciones/` (`informe_simulaciones.tex` + zip para Overleaf, explicación en una página; PDF de vista previa con `tools/informe_simulaciones.py`, pandoc + Firefox porque no hay LaTeX). **Secciones del informe para Colab (2026-10-04)** en `10-control-lazo-cerrado/simulaciones/*_colab.md` (caracterización, modelo de la planta, simulación, firmware, validación): Markdown para pegar en las celdas de texto, con imágenes enlazadas desde GitHub (raw), centradas con `<p align="center">` y pie `<b>Fig. N.</b>` (7a–7c, 10–18). El usuario las copia desde el archivo (copiar desde la terminal pierde el formato). **No renombrar imágenes enlazadas** (rompe los enlaces de Colab). Usa J1/J2/J3 en lugar de q1/q2/q3; `firmware_colab.md` todavía tiene q. Imágenes de escalones para el informe en `10-control-lazo-cerrado/imagenes/informe/` (con su README). Pendiente: escalones de velocidad de J2 y J3 con Kp 0,35 / Ki 5; modelo de J2; el CSV de `ep` debería guardar todo el feedforward y `bj` (hoy se pasan con `--ff`/`--bj` al rehacer). Comparación (promedio por escalón; bajando = +10 → 0 y 0 → −10): base `_225858`: paradas 4,3, pico 30 °/s, error de velocidad rms 8,2 °/s; `--ff 62 52 20 13 -0.35` (`_230155`): 3,8 / 24 / 7,2 pero sobrepico de hasta 0,70° bajando; **dither ±3 % (`--bj 6 40 3`, `_230354`): 3,5 / 23 / 6,5, y subiendo paradas 4,7 → 2,5, llegada 1,08-1,33 s, sobrepico ≤ 0,23°, error ≤ 0,26° (la mejor)**. Dither 3 % queda en `cfg_j2` (flasheado). Lo que queda del temblor es mecánico (fricción del sin fin con carga a favor, posible rebote del resorte): lubricar. Con el dither flasheado (`resultados/escalon_pos_20261003_230802`): llegada 1,09-1,44 s, sobrepico ≤ 0,35°, error ≤ 0,35°, sin zumbido (igual que `_230354`). **El temblor al bajar es peor con el resorte**: el brazo colgado del resorte rebota con cada suelta del sin fin. Más pruebas en vivo (promedio por escalón, bajando / subiendo): dither ±5 % (`_231754`): peor (paradas bajando 4,8, pico 27 °/s, sobrepico 0,65°, 5 zumbidos); **Kp 0,2 (`_231844`): bajando mejor (paradas 3,3, pico 23, error de velocidad rms 5,9 °/s, sobrepico 0) pero subiendo peor (rms 8,7, pico 28 °/s, llegadas 0,7-0,9 s muy variables)** → idea: Kp distinto para subir (0,35) y bajar (0,2). Pendiente probar bajar con duty fijo sin PI (`m -8 12`, `m -8 15`, `m -8 20`, volviendo con `m 0 60`): si alguno baja parejo, bajar con duty fijo y corregir solo al final. Mecánico: resorte a gas (amortiguado) en lugar del resorte común, o fricción en el eje del hombro; lubricar. Después: limón, duty máx a ~55 %, límites definitivos. Pendiente: cambiar J3 a IBT-2 en `recolector_de_frutas/firmware/brazo` y sus docs.

## 2026-10-10 — 10 con los pines del robot (conexionado v0.4)

- **`10` con los pines del robot (2026-10-10):** J1, J2 y J3 con el conexionado v0.4 de `recolector_de_frutas`: un IBT-2 cada una, **EN común en el GPIO 23** (una sola 10 kΩ a GND), J2 RPWM 25 / LPWM 26 / encoder 32-33, J3 RPWM 16 / LPWM 17 / encoder 18-19, FC J3 en 27, GPIO 13 libre. Salen el L298N, `-e j2ibt` y el encoder 38S6G5: **los tres motores son 36-555 con encoder SCX-555 a 3V3** (J2/J3 de 58 rpm, 139:1, correa 20 → 100, 240 mm, 54 mm entre centros). `cfg_j2` nuevo para el 36-555 de 58 rpm (123,6 cuentas por grado); **`-e j2_160` = prueba aislada del motor de J1 (36GP-555 160 rpm, 50:1) en el hombro, cableado como J2, solo para ver si levanta el brazo** (`REDUCTORA` 50 → 44,4 cuentas por grado; en los dos: signos sin medir; límites ±15° para el paso 0; duty máx 70 %; PWM 20 kHz; ganancias y zona muerta de J1; `FRENO_EN_REPOSO`; **no se autobloquea: el brazo cae sin corriente**). `cfg_j3`: cuentas del 36-555 de 58 rpm (123,6 por grado), el resto sigue siendo del 5840 (rehacer pasos). `pins.h`, `main.cpp` (pines por articulación, `dg` para las tres, `MOTOR`/`REDUCTORA` en config), `CONEXIONES.md`, `README.md`, `conexiones.html` actualizados; `conexiones_j3.html` queda como registro. Compila (j1, j2, j3), **sin flashear ni probar en placa**.

## 2026-10-13 — Hombro con el motor de J1, en los pines de J1

- **Hombro con el motor de J1, en los pines de J1 (2026-10-13):** entornos **`-e j2_160_en_j1`** (36GP-555 160 rpm de J1 en el hombro como J2, cableado en el IBT-2 y el encoder de J1: RPWM 21, LPWM 22, EN 23, encoder 34/35; macro `J2_EN_PINES_J1`) y `-e j2_en_j1` (el 36-555 de J2 en esos pines, compila, sin probar). Flasheado y **probado en placa**: el motor levanta el brazo; el 36GP-555 **no se autobloquea** (sin corriente el brazo cae). Hecho en el firmware (todas las articulaciones, `SOSTENER_AUTO` solo `true` en `cfg_j2`): comando **`s [°]`** (sostener con informe del duty cada 1 s) y **sostener automático (`sa`)**: el lazo corre en `loop()` entre comando y comando; al llegar pasa a un PI de posición (`khp` 6 %/°, `khi` 15 %/(°·s)) cuyo integrador aprende el duty que sostiene el peso; **no suelta nunca por sí solo** (si se traba, no llega, cae o sale del límite, sostiene donde está; solo `sa`/`x` lo sueltan); `z` mientras sostiene fija el cero y sigue sosteniendo; con el sostener, `a` no frena 300 ms al terminar; fuera del límite `a` deja volver hacia adentro. En `cfg_j2`: límites **±25°** (con ±60° se trababa entre −34° y −41°; punto muerto calculado −19,9° / +42,3°), feedforward bajando **8 %** (con 17 % se pasaba bajando, con 0 % no frenaba subiendo), `ARRANQUE_PCT` 50 (con 25 % saltaba "sin cuentas" a ~1° del objetivo). **Resultado: se mantiene bien en el ángulo pedido.** Al flashear se pierden el cero y el sostener: sostener el brazo, `z`, `a 0`. Pendiente: medir con `bc` el duty según el ángulo y hacer compensación de gravedad en el hombro; la USB se desconectó una vez con un pulso fuerte (revisar masas).

## 2026-10-20 — Pruebas definitivas 12–14 preparadas (conexionado v0.5)

- **Pruebas definitivas de J1, J2 y J3 (2026-10-20, preparadas, sin probar en placa):** `12-j1-base`, `13-j2-hombro`, `14-j3-codo`, con el **conexionado v0.5** de `recolector_de_frutas` (las tres conectadas a la vez, EN común 23; J1 21/22 + encoder 34/35, J2 25/26 + **36/39**, J3 16/17 + 18/19; finales de carrera 32/33/27, no usados). Firmware copiado de `10` con una sola articulación por carpeta (`RELACION_CORREA` → `RELACION_TRANSMISION`, `khp`/`khi` iniciales en `config.h`); `tools/` es un enlace a `10/tools` y los scripts guardan en `resultados/` de la carpeta desde donde se llaman (`Path(__file__).absolute()`). J1: valores de 10, pero `FRENO_EN_REPOSO = true` (con el EN común, rueda libre suelta J2/J3, que no se autobloquean). J2 y J3: **36-555 58 rpm + engranajes helicoidales 15 → 75 (123,6 cuentas por grado)**, 20 kHz, signos sin medir, límites ±15°, duty máx 60 %, ganancias de J1, ff 17/8 %, sostener automático, khp 3 / khi 8: todo PROVISORIO. En `10/tools` el modelo del codo viejo pasó de `j3` a **`j3_5840`** (`-a j3` = J3 nuevo, sin simulación). Compilan las tres. Plan por pasos en cada README (A, 0 signos, 1 cuentas y cuatro barras, 2 barrido de carga, 3 PI, 4 posición, 5 carga, 6 al robot). **VCC de los IBT-2 del brazo a 5 V** (riel de 5 V = VIN del shield, como `recolector_de_frutas/docs/html/placa_wroom.html`; en `10` iba a 3V3), R_IS/L_IS sin conectar; verificado contra esa página (2026-10-20): todos los GPIO coinciden. Con VCC a 5 V el alto de 3,3 V queda justo para un 74HC244 (pide ~3,5 V), pero los IBT-2 de tracción de la S3 andan así (prueba del 20/10): **decisión del usuario, se queda en 5 V**; si un IBT-2 del brazo falla en `dg` o en el paso 0, probar ese con VCC a 3V3.

## 2026-10-22 a 2026-10-23 — Driver de J3 en una ESP32-C3 (15, 16)

- **`15-ibt2-j3-c3` y `16-l298n-j3-c3` (2026-10-22/23, sin commitear hasta el 26/10):** el motor de J3 montado, movido desde una **ESP32-C3-MINI-1** suelta (CH340, entorno `c3_uart`) con pulsos cortos de duty fijo limitados a ±15° por encoder, para descartar el driver: `15` con el IBT-2 de J3 (driver 3, 2 × BTS7960B + 74HC244D), `16` con un **L298N** (mismos pines y comandos; GPIO 4/5 IN1/IN2, 6 ENA, encoder 7/10). Plan y `conexiones.html` en cada carpeta; las tablas de Resultados quedaron vacías (no se anotó lo medido).

## 2026-10-26 — J1: PWM, signos y escala (12); J2/J3 a 1 kHz (13, 14); joystick del brazo (17)

- **Frecuencia del PWM de J1 (`12-j1-base`, 2026-10-26, probado en placa):** pulsos `p <duty> 200` desde el cero, con los 12 V y el brazo armado, cambiando solo `PWM_FREQ_HZ`. **1 kHz:** 5 % no se mueve; 7 % apenas en + (+0,18°, 8 cuentas), en − no; **10 % se mueve en los dos sentidos (+1,22° / −0,79°)**. **20 kHz:** 10 % y 15 % no se mueven (15 %: 2 cuentas); **20 % se mueve en los dos sentidos (+1,19° / −0,95°)**. **A 1 kHz hace falta la mitad del duty para arrancar** (picos de corriente: el período de 1 ms es parecido a L/R del motor; a 20 kHz además el IBT-2 pierde parte de los pulsos cortos en la conmutación). Ese día a 20 kHz arrancó con 20 %, no con los 25–30 % del 22/10 (cuando `DUTY_MAX_PCT` pasó de 40 a 70 %). **Decisión: queda en 20 kHz** (no chilla, zona muerta, arranque y ganancias están medidos a 20 kHz); 1 kHz (o 5 kHz como término medio, sin probar) queda como solución si J1 vuelve a trabarse. Ojo: `pio device monitor` hay que correrlo desde la carpeta de la prueba; desde `~` no lee `platformio.ini` (9600 baudios, sin eco) y parece que no acepta comandos.
- **J1 paso 0 (signos, `12`):** `p 30 200` → +3,44° (153 cuentas), **antihorario**; `p -30 200` → −3,04°, **horario**. Signos de `config.h` correctos. Después de frenar sigue ~0,7–0,9° (inercia + juego de la correa).
- **J1 paso 1 (escala, en duda):** `m 90` (desde −1,28°) llegó en 2,84 s y frenó en +91,33° (se pasa ~1,3° con duty fijo); `m 85` frenó en +83,99° (3733 cuentas) y **al ojo eso son 90° reales** → 41,5 cuentas por grado en vez de 44,44 (−7 %). Coincide con una polea de **84 dientes** en la base en vez de 90. Sin cambiar: falta contar los dientes o la prueba de 180° (`m -42` → `m 126`: si queda una recta, la escala es 41,5; si faltan ~12°, la de 44,44 está bien y el error es del cero o del ojímetro).
- **J2 y J3 a 1 kHz (`13`, `14`, sin commitear de otra sesión del 26/10):** según el comentario de `13/include/config.h`, en el paso 0 a 20 kHz J2 arrancaba recién con 40 % subiendo y bajando (35 % no movía) → `PWM_FREQ_HZ = 1000` en `13` y en `14`. Sin resultados anotados a 1 kHz.
- **`17-brazo-joystick` (nueva, compila, sin probar en placa):** J1, J2 y J3 a la vez desde un joystick en el navegador, en la WROOM con los pines v0.5. **Lazo abierto:** cada eje (−1…1) da el duty entre `dutyMin` y `dutyMax` (J1 18–40 % a 20 kHz, J2/J3 15–50 % a 1 kHz), rampa de subida 200 %/s. Protocolo serie: `J e1 e2 e3` (repetir cada < 300 ms), `Z` cero, `S` frenar; sale `Q q1 q2 q3 d1 d2 d3 est1 est2 est3` a 20 Hz. Soltar el joystick, hombre muerto (300 ms) o `S` = freno (EN alto, duty 0), nunca rueda libre. Límites desde el cero (J1 −45/+135°, J2/J3 ±15°) con el sentido "hacia afuera" aprendido al moverse (funciona con los signos mal; estado `SIGNO`); atasco ≥ 30 % y < 5 cuentas en 500 ms → `TRABA` hasta soltar. Firefox no tiene Web Serial: **`tools/joystick.py`** (pyserial + `http.server`) sirve `tools/joystick.html` en `http://localhost:8000`, abre el puerto sin DTR/RTS y manda `Z` al arrancar (**cero = donde está el brazo al abrir el puente**). Página: joystick redondo J1 (←→) / J2 (↑↓), barra J3, teclado A/D W/S I/K, gamepad, espacio = frenar, escala de 20–100 %. Puente probado con un pty simulado (llegan `S`, `Z`, `J …` y vuelve la telemetría). Idea: fusionarlo en `recolector_de_frutas` con la tracción por joystick.


## 2026-10-30 — J1 terminada en el brazo montado (12): cero al frente, polea de 84, pasos 0–5

- **Cero nuevo (pedido del usuario):** brazo **hacia el frente del robot** (fotos en `12-j1-base/CERO/`). Positivo = alejándose del mástil de la visión, negativo = hacia el mástil. Límites primero +90° / −45°; en el paso 4 `a -40` **chocó con el soporte de la visión a −38,2°** (cortó la protección "sin cuentas") → **−30° / +90°** (`a`/`m` llegan a −27° / +87° por el margen de 3°). Mismos límites y signos en `17-brazo-joystick`.
- **Paso 0 (signos):** con `SENTIDO_INVERTIDO = true`, `p 30 300` iba **hacia el mástil** → `false` (invierte motor y encoder juntos). Después: `p 30 300` → +3,17° alejándose del mástil, motor y encoder de acuerdo. Ojo: `is` en `12` no cambia nada (signos fijos en `config.h`), solo imprime los actuales. Los mensajes del monitor hablan del mástil en vez de horario/antihorario. (El "antihorario" del 26/10 era con otra referencia; la que vale es el mástil.)
- **Paso 1 (escala resuelta): polea de 84 dientes en la base**, no 90. Con la escala vieja (90/18), `m 84 30` frenó en +84,69° (3764 cuentas) y a ojo la base quedó a 90° (frente → costado) = 41,8 cuentas/°. `RELACION_TRANSMISION = 84.0f / 18.0f` → **41,48 cuentas/°** (en `12` y `17`). Verificación: `m 87 30` → +88,45° (3669 cuentas), a ojo 90°.
- **Paso 2 (PI de velocidad, Kp 0,549 Ki 4, ff 17 %), `escalon_vel_20261030_123837`:** ±20 °/s ×10. ts 0,645 / 0,612 s (ida / vuelta, peor 0,78), sobrepico 14,5 %, error final −0,57 °/s; en `10` daba 0,33–0,38 s y 4–7 %. La velocidad sube a ~15 °/s, baja entre 0,1 y 0,2 s (la correa se estira con la inercia del brazo completo) y el integral la pasa a ~22,9 °/s. Las dos primeras corridas (`_123528_cortado`, `_123749_cortado`) se cortaron a los 150 ms: el duty subió de 28 a 39 % sin una cuenta (roce de arranque con el brazo quieto); al reintentar arrancó.
- **Paso 3 (posición, Kpp 2, v_max 30 °/s, a_max 60 °/s²), `escalon_pos_20261030_124228`:** ±20° ×5 desde −1,64°. Llegada 1,81–1,89 s, **sobrepico 0** en los 20 escalones, error ≤ 0,31°, zumbido 0 (como en `10`). Mucho más suave que `m` (duty fijo y frenazo, que rebota y se pasa 0,7–1,45°). Al final, **saltitos de stick-slip** a la velocidad mínima (`VMIN_POS` 3 °/s) antes de entrar en ±0,3°: inofensivos. Mejora posible: `VMIN_POS` 5 °/s o tolerancia 0,5°.
- **Paso 4 (rango):** `a 45` (+44,74°), `a 0`, `a 85` (+84,86°, 4,3 s), `a -27` (−26,88°) con error ≤ 0,26°; `a -35` rechazado.
- **Paso 5 (limón en la pinza), `escalon_pos_20261030_135849`:** llegada 1,77–1,85 s, sobrepico ≤ 0,06°, error ≤ 0,27°, zumbido 0: igual que sin carga, con el mismo stick-slip al final. (`escalon_pos_20261030_134230`: corrida anterior antes de desconectar la placa, sin analizar.)
- **Velocidad:** queda en 30 °/s (decisión del usuario). Con 70 % de duty la base llegaría a ~120 °/s; si se sube, de a poco (45 / 90 °/s²) repitiendo el paso 3.
- **Sin pasar al robot:** `recolector_de_frutas/firmware/brazo/include/brazo_config.h` sigue con relación 5 (44,44 cuentas/°), el factor ×1,2 de las ganancias en rpm (con 84/18 es ×1,286), límites 45° / 225° en el marco de `brazo_ik` y los signos viejos. Antes hay que confirmar que el "frente" de hoy es el +X de `brazo_ik` y dónde queda el mástil (el comentario dice "adelante-derecha"); lo mismo en `cinematica.py` y el URDF.

## 2026-10-30 (tarde y noche) — Joystick por celular, finales de carrera, límites del cuatro barras, J1 con cero en el final de carrera, 19 nueva

- **J2 sin cuentas (13):** `p 40 500` y `p -60 500` daban 5–20 cuentas y el motor no giraba según el encoder. Era **un canal del encoder de J2 desconectado** (con un solo canal el contador va y viene). Reconectado: `p 40 500` → +837 cuentas (+6,77°), motor y encoder de acuerdo.
- **`17` (joystick):** `--host 0.0.0.0` para abrirlo desde el celular (`http://192.168.1.114:8000`; cualquiera en la red mueve el brazo); **tres barras independientes** (J1 horizontal, J2/J3 verticales; la de J3 al revés: arriba = el codo sube); finales de carrera en la telemetría, **cero automático al tocar cada uno**, bloqueo hacia el final de carrera apretado (estado `FC`); límites en vivo ("máx ±10", comando `L`); "Invertir" (comando `I`); **"Anotar" / "Borrar la última"** → `resultados/limites_<fecha>_<hora>.csv`; **rampa de bajada de J1** al soltar (120 %/s; corta de golpe con FRENAR, hombre muerto, límites, FC y atasco); franja del cuatro barras (estado `4B`). Puente probado con un pty simulado.
- **`18-finales-de-carrera` (nueva):** lee los tres (pull-up interno, 3 lecturas a 1 ms, cuenta rebotes) sin mover motores. Los tres responden. Así se vio que **J2 y J3 estaban cruzados: J2 en el GPIO 27 y J3 en el 33** (v0.5 decía al revés) → cambiado en `12`–`14`, `17`, `18` (falta `recolector_de_frutas`). Motores y encoders sí como v0.5.
- **Cero nuevo del brazo:** la pose con los **tres finales de carrera apretados** (fotos en `17-brazo-joystick/LIMITES/ceros_bumpers`, sin commitear: aparecen personas). + = alejarse de cada uno: J1 hacia el frente y el mástil (el final de carrera queda del lado contrario al mástil, cerca del +90° de la mañana), J2 antihorario visto desde atrás, J3 el codo baja. En `17` J3 iba al revés → signos `true/true`.
- **Límites medidos con el joystick:** J1 llegó a 121,8° cerca del soporte de la visión con el brazo recogido (`limites_20261030_221357.csv`) → **118°**. **J2/J3 (`limites_20261030_210733.csv`):** borde "el codo no baja más" (q2; q3) = (−0,6; 11,9) (9,9; 21,2) (20,0; 29,6) (30,0; 40,1) (53,4; 66,5) (79,2; 91,8) (97,3; 112,9) → q3 − q2 entre +9,7 y +15,6; borde "el hombro arrastra a J3" = (30,0; 0,1) (53,4; 20,0) (79,2; 45,1) (97,3; 70,0) → q2 − q3 entre 27,3 y 34,2. **Franja: `q2 − 25° ≤ q3 ≤ q2 + 7,5°`** (peores casos con 2° de margen), J2 ≤ 97°, J3 ≤ 113° (el usuario cortó ahí). Probada en placa: con J3 en 10,1° J2 frena (4B) en 35,8°; con J2 en 35,8° J3 frena en 44,6° (se pasa 0,7–1,3° al frenar). `limites_20261030_205619.csv`: una fila de prueba (q2 56,8°, q3 46,1°).
- **`12` con el cero nuevo (compila, sin probar):** `SENTIDO_INVERTIDO = true` (+ hacia el mástil), límites 0° / 118°, `z` avisa si el final de carrera de J1 (GPIO 32) no está apretado. Las ganancias no cambian. (Un `pinMode` del final de carrera había quedado dentro de `reposo()`; corregido a `setup()` antes de flashear.)
- **`19-j2-j3-conjunto` (nueva, compila `-e j2` y `-e j3`, sin probar en placa):** firmware de `12`–`14` con una articulación **activa** (todos los comandos y scripts de siempre) y la **otra sostenida sola** en una tarea del núcleo 0 (`src/otra.cpp`: referencia a 5 °/s hacia `o <grados>`, duty = uHold + khp·e, no empuja contra su final de carrera, corta por atasco). Límites de la activa = propios ∩ franja alrededor del ángulo pedido de la otra. `z` pone el cero de las dos. `liberar()`: freno en vez de rueda libre mientras la otra sostiene (EN común); `dg` solo con la otra suelta; `x` suelta las dos. Falta: movimientos coordinados (paso 6). Reemplaza a `13`/`14`.

## 2026-10-31 — 19: fase 1, seguridad de la franja

- Plan de seis fases para `19-j2-j3-conjunto` (antes del test de repetibilidad estilo ISO 9283): 1 seguridad de la
  franja, 2 sostener sin oscilación y criterio de llegada común, 3 mapa de gravedad, 4 homing, 5 control conjunto
  (propuesta: carpeta nueva `20`), 6 preparar el test.
- **Fase 1 (compila `-e j2` y `-e j3`, sin probar en placa):** los límites de la activa usaban el destino de la otra,
  que viaja a 5 °/s: con `-e j2`, J2 en 50°, J3 en 30° y `o 55`, J2 quedaba habilitada hasta 80° con J3 cerca de
  30° (q2 − q3 ≈ 50°; el ejemplo del enunciado, J2 en 30° y `o 60`, ya lo rechazaba `o`). Ahora: peor caso entre el medido, la referencia y el destino de la otra (`intervaloOtra()`; con
  la otra sin sostener, el medido, después de `z`); los comandos que mueven la activa esperan a la otra sosteniendo
  la activa (`esperarOtra()`, Enter cancela, 30 s rechaza); `o` valida con el medido y la referencia de la activa;
  `oc` muestra referencia, destino y `EN CAMINO`. `otra::sostener()` ya no llama a `coast()` (bajaba el EN común un
  instante): la tarea pone el PWM en 0 y sube el EN (arregla `enabled_` desfasado después de `x` sin tocar la
  biblioteca); solo la tarea toca el motor de la otra (`parar()` espera a que aplique 0).
- Revisión de Codex (solo lectura) de la fase 1, tres arreglos: `o` valida también con la referencia del sostener de
  la activa de antes del comando (`ejecutar()` lo apaga mientras corre); `parar()` espera a que la tarea termine un
  periodo entero con `activo = false` (si no, la tarea podía volver a subir el EN después de `x`); `x` escrito
  durante la espera se ejecuta (antes solo cancelaba y las dos seguían sosteniendo).
- **Prueba en placa de la fase 1 (`-e j2`):** `z` (los dos apretados) → `o 7`, `a 28` (28,02° en 2,26 s), `o 30`,
  `a 50` (50,21° en 1,92 s); `a 75` rechazado (J3 en 30° → J2 ≤ 52°); `o 52`, `a 48` (48,21°); `a 26` rechazado
  porque J3 todavía estaba en ~31,5° (el límite usó el medido, atrasado 1,5° de la referencia); `o 7` rechazado con J2
  en 48° (J3 ≥ 23°); `x` → `o 23`: J3 vuelve a sostener. Sosteniendo, J2 quedó 0,9–1,4° abajo de lo pedido (49,12°
  con 50°; 46,6° con 48°) y el duty de J3 quieta en ~30° fue de −19,9 a −0,2 % (el integrador va y viene). No se vio
  la espera (los `a` se escribieron con J3 ya llegada). Después de `x`, J2 se quedó en 48° sin caer (la fricción de la
  reductora la sostiene, al menos ahí). El sostener pita (PWM de 1 kHz).
- **J1 y J3 no se movían con la fuente y sí con la batería:** la fuente entraba por el XT60 con un adaptador; con la
  fuente marcando 12 V, J2 (bajando, poca corriente) se movía y J1/J3 no. Con la fuente directo a la bornera del bus,
  se mueven las tres → el adaptador fuente→XT60 tiene un contacto con resistencia. El ATASCO de J3 en la prueba
  anterior (no subía de 7,5° a 0°) era eso. Con la fuente en la bornera, la seta y el fusible quedan afuera: la
  protección es el límite de 3 A y la parada, apagar la fuente.
- **Fase 2 (compila `-e j2` y `-e j3`, sin probar en placa):** banda del integrador `BANDA_INT_HOLD` 0,1° (`bi`) en
  los dos sostener; la otra con el mismo "llegó" que la activa (referencia en el destino, < `TOL_POS`, quieta
  `LLEGADA_MS`, histéresis `TOL_SALIDA`) y `esperarOtra()` espera la llegada real; freno dentro de la banda opcional
  (`fb`, `FRENO_EN_BANDA` = false): al llegar, duty 0 hasta salir de `TOL_SALIDA`; informe `Asentado` a los
  `ASENTAMIENTO_MS` (2 s) sin bloquear; `o` destraba un ATASCO (antes hacía falta `x`); mensajes de rechazo con el
  rango y la franja, con un decimal (antes `Uso:` redondeado: decía +18 y rechazaba 18). Todo PROVISORIO.
- Revisión de Codex de la fase 2, cinco arreglos: la llegada de la otra queda atada al pedido vigente (contador
  `pedido`: un `o` nuevo la anula enseguida, aunque el destino cambie menos de un paso de la referencia); la activa
  usa una llegada **firme** (< `TOL_POS` y quieta `LLEGADA_MS`, histéresis `TOL_SALIDA`) para `fb` y `Asentado`;
  los movimientos con `sa` apagado también piden el informe; si a los 15 s no se asentó, informa `SIN ASENTAR` con
  los mismos datos; `barrido_carga.py`, `escalon_posicion.py` y `escalon_velocidad.py` (en `10/tools`) reconocen los
  rechazos `Fuera de rango` y `>> RECHAZADO`.
- **Prueba en placa de la fase 2 (`-e j2`)**, con `z` hecho con J2 `SUELTO` (~4° arriba de su final de carrera: los
  ángulos de J2 de esta prueba marcan ~4° menos que los reales; hay que rehacer el cero antes de la fase 3). Andan
  `Asentado`, la espera (`a 25` → `Esperando a J3` sin mover J2), los estados `EN CAMINO` / `LLEGANDO` / `LLEGÓ`, `fb`
  (las dos frenadas, sin pitido; congela el error al frenar: J3 con 0,39°) y los mensajes de rechazo. **Banda del
  integrador: con 0,1° J3 oscila ±1° (stick-slip, no termina de llegar); con 0,2° queda a 0,04° con duty fijo →
  `BANDA_INT_HOLD` = 0,2° (PROVISORIO).** J2 en 25° subió sola a 27,1° con el `uHold` aprendido en otra pose (lo
  ataca la fase 3). J2 no puede apretar su final de carrera con `a` (3° de margen sobre el límite de 0°; la otra sí,
  con `o 0`, porque no tiene margen y no empuja con el final de carrera apretado): lo resuelve la fase 4 (homing).
- **Fase 3a (compila `-e j2` y `-e j3`, sin probar en placa):** comando `an [nota]`: con las dos sosteniéndose,
  espera el asentamiento, promedia el duty 1 s (una muestra por periodo, sin dejar de sostener) e imprime
  `MAPA,t_ms,q2,q3,duty2,std2,duty3,std3,uhold2,uhold3,err2,err3,lado2,lado3,estable,nota` (J2 y J3 en ese orden con
  cualquier activa; `MAPA_ERROR,...` si no se asienta en 20 s o con `fb`). El firmware guarda desde qué lado llegó
  cada una. Script nuevo `10-control-lazo-cerrado/tools/mapa_gravedad.py`: `capturar` (14 poses × desde abajo y
  desde arriba con 2° de aproximación; mueve de a una sin salir de la franja, con el margen de 3° de `a` y 0,7° de
  holgura), `ajustar` (por pose, promedio de los dos lados = gravedad, mitad de la diferencia = fricción; modelos
  constante / q propio / plano / `c + a·cos(q2+φ) + b·cos(q3+ψ)` con RMS y validación cruzada; PNG; imprime
  `MAPA_J2`/`MAPA_J3`) y `plan`. Probado sin placa: plan con `-a j2` sin ningún movimiento fuera de las reglas;
  el ajuste recupera un modelo sintético (fricción 3 % y 2 %, RMS 0,2–0,3 %).
- Revisión de Codex de la 3a, cuatro arreglos en `mapa_gravedad.py`: después de cada `o` espera que la otra diga
  `LLEGÓ` (con `oc`; si no, `o 15 → o 13` podía dar la vuelta antes de llegar a 15 y llegar del lado contrario) y el
  firmware calcula el lado de la otra contra su ángulo medido; `ATASCO` y `saca el cuatro barras` cortan la captura
  (antes un aviso `>> J3: ATASCO` pasaba como confirmación del `o`); el ajuste deja afuera las mediciones que se
  movieron durante el promedio y las poses con un solo lado (tienen la fricción adentro), salvo
  `--incluir-inestables` / `--incluir-un-lado`.
- **Abrir el puerto serie reinicia la WROOM (probable):** después de cerrar y volver a abrir `tools/monitor.sh`, `c`
  dio J2 en 0 cuentas, J3 `SIN SOSTENER` y `fb` (que estaba prendido) se prendió de nuevo: arrancó de cero (el brazo
  quedó suelto; en esa pose baja la fricción lo aguantó). `mapa_gravedad.py capturar --cero`: abre sin tocar DTR/RTS,
  espera que termine de arrancar, hace `z` (corta si un final de carrera está suelto) y apaga `fb`; puerto por id
  (la placa estaba en `ttyUSB1` y el script buscaba `ttyUSB0`).
- **Comando `pwm <Hz>`** (500–25000; compila `-e j2` y `-e j3`): cambia en vivo la frecuencia del PWM de las dos
  (`ledcChangeFrequency`; la otra la cambia su tarea), sin tocar `PWM_FREQ_HZ` (1 kHz). Para probar de nuevo 20 kHz
  contra el pitido de 1 kHz: el 26/10 J2 pedía 40 % para arrancar a 20 kHz, pero con la fuente por el adaptador XT60
  con contacto malo. La captura del mapa queda en pausa hasta decidir la frecuencia (el mapa está en % de duty).
- Revisión de Codex de `pwm`, dos arreglos: `ejecutar()` reconoce los movimientos por el comando entero
  (`mueveActiva()` + `dg`), no por la primera letra (`pwm` cambiaba el ángulo del sostener por el actual); `pwm` no
  toca el puente si está deshabilitado (después de `x`, `setDuty(0)` subía el EN común y frenaba las tres).
- **Prueba de PWM (`-e j2`, fuente a la bornera):** a 1 kHz (al arrancar), pulsos de 200 ms con J2 en 20° y J3 en 10°:
  subiendo, 15 % y 20 % no la mueven, **25 % sí** (+0,62°); bajando, 5 % y 10 % no, **15 % sí** (−1,00°). A 1 kHz
  `o 14` y `a 4` terminaron `SIN ASENTAR` (J2 con −0,65° y duty de −11 a +18 %). Con `pwm 20000`: `a 12` → 11,80°
  (error 0,20°), `a 4` → 3,88° (0,12°), `a 20` → 20,02° (0,02°), duty de sostener estable 16-17 %. **Decisión del
  usuario: J2 y J3 a 20 kHz** (`PWM_FREQ_HZ`, `DECISIONES.md`); zona muerta y arranque quedan PROVISORIOS (de 1 kHz)
  hasta medirlos a 20 kHz. J3 a 20 kHz y el arranque a 20 kHz (pulsos), sin medir.
- **Primera captura del mapa (20 kHz), cortada en la 2.ª medición:** (10°, 3°) desde abajo → J2 +27,4 %, J3 −34,0 %
  (a 1 kHz, en poses parecidas, ~17 % y ~−23 %: a 20 kHz el IBT-2 rinde menos por % de duty). Después `a 12` se cortó
  por "sin cuentas": la cascada arrancaba desde 0 con el feedforward de 1 kHz (17 %), por debajo del 27 % que ya
  pedía sostener J2, y a los 150 ms con más de `ARRANQUE_PCT` (35 %) sin moverse cortó. CSV
  `resultados/mapa_gravedad_20261031_131027_cortado.csv` (1 medición).
- **Arreglos (compila `-e j2` y `-e j3`, sin probar en placa):** arranque sin salto (si el comando empieza con la
  activa sosteniéndose, la primera cascada arranca desde el duty que la sostenía: integral = uHold − feedforward de
  marcha del sentido; `p` y `ev` consumen la marca); `p` negativo con el final de carrera de la activa suelto puede
  pasar de 0° hasta apretarlo (`HASTA_FC_MAX_GRADOS` = 10° más abajo como mucho, la franja vale igual) y avisa
  `FINAL DE CARRERA APRETADO` → `z`. Falta: medir el arranque a 20 kHz y subir zona muerta, `ARRANQUE_PCT`, atasco y
  duty máximo antes de capturar el mapa.
- Revisión de Codex del arranque sin salto y de `p` hasta el final de carrera, cinco arreglos: el límite de abajo
  extendido se recalcula en cada vuelta (la otra puede moverse) y también corta arriba; con el final de carrera ya
  apretado `p` negativo no empuja (avisa); la precarga descuenta también el proporcional del primer periodo
  (`kp·a_max·Ts_pos`); el sostener debajo de 0° no corre la referencia hacia donde cae y suelta (freno) si pasa el
  límite extendido; el corte en el límite extendido informa ese límite (no 0°).
- **Prueba a 20 kHz (`-e j2`):** pulsos de 200 ms con J2 en 20° y J3 en 10°: subiendo, 20 % y 25 % no, **35 % sí**
  (+1,05°); bajando, **−15 % no** (0 cuentas). `a 20` desde 21° y `a 12` llegan (arranque sin salto). **J3 a 20 kHz va
  y viene**: pidiendo 10° queda entre 9,4° y 11,8° y no termina de llegar (`Esperando a J3` hasta cancelar,
  `SIN ASENTAR`); el duty con que sostiene va de +13 % (en 10°) a −33 % (en 14°): la franja de duty en que la
  fricción no la deja moverse es mucho más ancha que a 1 kHz y el integrador la cruza de a saltos. **Decisión del
  usuario: seguir con 20 kHz y ajustar; si no anda, 5 kHz con `fb` (ruido al moverse, silencio quieta).**
- **Compensación de fricción al sostener (compila `-e j2` y `-e j3`):** las dos suman
  `FR·clamp(error / 0,3°, −1, 1)` al duty (`FR_SOSTENER` = 0, apagada; en vivo `fr` y `ofr`). Umbrales para 20 kHz
  (PROVISORIOS): `ARRANQUE_PCT` 35 → 45 %, `ATASCO_DUTY_PCT` 50 → 60 %, `DUTY_MAX_PCT` 60 → 70 %, la otra: duty
  máximo 50 → 60 % y atasco 45 → 55 %.
- **Ajuste a 20 kHz en placa (`-e j2`, J2 en 20°):** J3 de 14° a 10°: con `ofr 0` se pasa hasta 8,53° y queda en
  −0,20°; `ofr 10` +0,22°; **`ofr 15` no se pasa (10,16 → 9,91°), +0,09°, `LLEGÓ` enseguida**; `ofr 20` en 14°,
  −0,24°. J2 no necesita compensación (`a 25` / `a 20`: +0,19° / −0,05°, duty ~0 %: la fricción la sostiene). Con
  `fb`: las dos `frenada` (duty 0) y **sin ruido**. Quedan `FR_SOSTENER` J3 15 %, J2 0 % (por articulación,
  PROVISORIO). **20 kHz se queda** (no hace falta 5 kHz).
- **J3 no "llegaba" a 0°:** su final de carrera se aprieta en ~0,6° y la otra no empuja hacia él apretado → error
  0,6° > `TOL_POS`, `LLEGANDO` para siempre y la activa esperando 30 s. Arreglo: con el final de carrera apretado y
  el destino más allá, el error de llegada cuenta 0.
- **Captura del mapa de gravedad a 20 kHz (`-e j2`, `ofr 15`): 27 de 28** (falta (90°, 93°) desde arriba; ninguna
  inestable), `resultados/mapa_gravedad_20261031_135400.csv/.png`. J2: +20 a +25 % con q2 bajo, ~0 % en q2 ≈ 50°,
  −15 a −25 % en q2 = 70–90° (el peso pasa del otro lado del eje del hombro, cambia de signo cerca de 54°). J3: ~−17 %
  sin tendencia clara. **La fricción pesa como la gravedad:** desde abajo y desde arriba el duty cambia hasta ±7 % y
  en varias poses J2 sostiene con el mismo duty (+2,02 %: integrador quieto dentro de la banda; a 20 kHz y con la
  reductora ~695:1 la fricción sola sostiene el brazo). Validación cruzada: J2 solo q2 8,6 % (mejor), plano 8,9 %,
  cos q2 + cos q3 10,1 % (sobreajusta; extrapola a −50 % en las esquinas); J3 plano 6,2 %, constante 7,2 %. Modelos
  simples: J2 `u ≈ 31,4 − 0,58·q2`, J3 ≈ −17 % (constante). `mapa_gravedad_20261031_123942_cortado.csv`: 4
  mediciones a 1 kHz (captura cortada).
- **J3 iba y venía en su final de carrera** al terminar la captura (vuelta a (5°, 0°)): con el final de carrera
  apretado la otra cortaba todo el empuje, también el que sostiene el peso; el codo caía, se soltaba, volvía a subir.
  Arreglo: apretado y con la referencia más allá, sostiene con `uHold` sin P ni I hacia él y nunca empuja más que eso.
  Además `o` puede ir hasta 10° debajo de 0° con el final de carrera suelto (`o -5` lo busca y se queda ahí).
- Los finales de carrera se aprietan ~2° antes del cero anterior (J2 en 1,9°, J3 en 0,6–1,7°): el cero hecho con el
  brazo apoyado a fondo no es repetible; la fase 4 (homing) pone el cero en el flanco.
- Revisión de Codex del arreglo, dos más: apoyada en el final de carrera empuja hacia él como mucho
  `OTRA_FC_SOSTEN_MAX` = 30 % (el `uHold` pudo crecer viajando hasta −60 %; PROVISORIO) y el freno dentro de la banda
  no actúa ahí (con `fb` volvía el ir y venir).
- **Fase 3b mínima (compila `-e j2` y `-e j3`, sin probar en placa):** el sostener de las dos suma un modelo según la
  pose, `u0 = SOST_C + SOST_K2·q2 + SOST_K3·q3` (J2 `31,4 − 0,58·q2`, J3 −16,8 % constante; del mapa del 31/10,
  PROVISORIO) y `uHold` aprende solo la diferencia (antes se arrastraba el duty de la pose anterior). Solo al
  sostener: la cascada no lo usa (el modelo con cosenos sobreajustaba). `gm` lo prende/apaga sin salto.
- Revisión de Codex de la 3b, cuatro arreglos: `gm` no pasa por el corte del sostener (antes, un instante de freno);
  con la otra parada, `gm` no deja una compensación fantasma; al empezar a sostener, el modelo de la otra entra en
  rampa de 1 s (antes de golpe: J3 −16,8 %, J2 +31,4 %); `z` sosteniendo ajusta el residuo al cambio del modelo (en
  J2 desde 50° eran 29 puntos de más), también en la otra.
- **Prueba F3b (`-e j2`, `gm` prendido): el modelo empeora el sostener de J2.** J2 20° (J3 0°): el modelo dice
  +19,8 %, se asienta con −11,6 %; 31°: +13,4 % → −17,5 %; 50° (J3 30°): `SIN ASENTAR`, J2 cae 1,2° (48,78°) con
  −13,1 %. El modelo empuja hacia arriba, el integrador lo compensa y ese residuo se arrastra a la pose siguiente. A
  20 kHz la fricción sostiene J2 en todo un rango de duty (~−15 a +25 %): el "duty que sostiene" no es la gravedad.
  Propuesta: `MODELO_SOSTEN` = false y `FRENO_EN_BANDA` = true por defecto (sin decidir todavía).
- **Ceros corridos (2026-10-31, tarde):** el usuario movió el final de carrera de J3 (se aprieta ~9° debajo del cero
  viejo, ±1°: `o -9`) y, bajando J2 con pulsos hasta su final de carrera haciendo `z` entre pulso y pulso, J2 bajó
  26,1° desde ~4,0° → **su final de carrera se aprieta ~30° debajo del cero viejo** (no recuerda haberlo movido).
  Con el cero nuevo, la franja de `config.h` (medida desde el cero viejo y solo con J2 ≥ 0°) ya no vale: pasada al
  cero nuevo sería ~`q2 − 46° ≤ q3 ≤ q2 − 13,6°` y la pose del cero nuevo queda fuera de lo medido. Hay que revisar el
  final de carrera de J2 y volver a medir la franja antes de mover el brazo a poses altas.
- **Causa de los ceros corridos (usuario):** los finales de carrera tienen un solo punto de apoyo y el golpe al
  llegar rápido (pulsos de 25 %, joystick) los hace girar. La pose del cero nuevo es la misma de la foto del 30/10:
  el brazo y los encoders estaban bien, se movían los finales de carrera. Con este cero, la franja de `config.h`
  vuelve a valer. Pendiente mecánico: fijarlos con un segundo punto de apoyo.
- **Fase 4, homing `h` (compila `-e j2` y `-e j3`, sin probar en placa):** primero J3 (codo) y después J2 (hombro);
  cada una, si está apretada, se aleja hasta soltarlo y 2° más, después baja a 1 °/s hasta el flanco (la activa con el
  lazo de velocidad y el duty limitado a 50 %, mirando el final de carrera cada ~0,2 ms; la otra, su tarea mueve la
  referencia y guarda el contador al apretarse), cero en el flanco, retrocede 3° y queda sosteniendo. Informa cuánto
  se corrió cada flanco respecto del cero anterior (`HOMING,t,dq2,dq3,con_cero`). Con cero: si J2 está más arriba de
  20° no arranca. La otra busca su final de carrera con `o` negativo a
  2 °/s. Por defecto: `FRENO_EN_BANDA` = true, `MODELO_SOSTEN` = false. No limité `p` hacia el final de carrera a 15 %
  (a 20 kHz J2 no baja con 15 %): para el cero, usar `h`.
- Revisión de Codex de la fase 4, siete arreglos: sin acercamiento rápido (si el flanco se corrió, a velocidad
  normal podía golpearlo; busca a 1 °/s desde donde esté); `irAControlado()` devuelve el corte y el homing lo
  respeta; al empezar, las dos se sostienen donde están (con `-e j3` J2 quedaba suelta); cancelar lo hace la tarea
  (carrera con el estado del homing); con Enter la otra se queda donde está; con el cero conocido, corta si
  activa − otra sale de la franja; `ceroFijado` recién cuando terminan las dos.
- **Prueba F4 (homing, `-e j2`, 20 kHz):** sin cero, `h` desde el arranque: J3 encontró su flanco 8,6° más arriba
  de donde había caído al reiniciar y J2 0,45° (estaba apoyada más allá del flanco). Después, 5 veces `h` seguidas
  (flanco respecto del anterior): **J3 −0,03 / −0,06 / −0,02 / 0,00° (σ ≈ 0,02°)**; **J2 +0,32 / −0,16 / +0,11 /
  +0,15° (σ ≈ 0,20°)**; la 4.ª se cortó en el retroceso de J2 ("sin cuentas": subir a 20 kHz pide 35 % y la cascada
  arrancaba con el feedforward de 1 kHz, 17 %). J3 a 1 °/s ya no mueve su final de carrera.
- **J2 a 20 kHz:** feedforward despegue subiendo 35 % (medido), bajando 22 %, marcha 25 % / 8 % (PROVISORIOS) y
  homing de J2 a 0,5 °/s (`HOMING_VEL_BUSCAR` por articulación; J3 sigue en 1 °/s). J1: va con la fase 5 (`20`); el
  test de repetibilidad, primero en el plano de J2 y J3 con J1 frenada en su cero.
- **Homing con J2 a 0,5 °/s y feedforward de 20 kHz (`-e j2`):** flanco respecto del anterior, 4 veces (la última
  después de mover J2 a 20°, 10°, 18°, 20°): **J2 0,00 / −0,01 / +0,15 / −0,09° (σ ≈ 0,10°, antes 0,20°)**; J3 −0,08 /
  +0,02 / +0,05 / −0,05° (σ ≈ 0,06°). Repetibilidad de cada flanco ≈ σ/√2: ~0,07° J2, ~0,04° J3. Sin cortes en el
  retroceso. `a 20` / `a 10` / `a 18` / `a 20` llegan sin cortarse (error ≤ 0,3°) y quedan frenadas (`fb`).

## 2026-10-31 (noche) — 20-brazo-coordinado: fase 5a

- Plan de la fase 5 aprobado: carpeta nueva `20-brazo-coordinado` con J1 (y su homing); llegada siempre con el ángulo
  creciendo (+) en las tres; J1 0–90° PROVISORIO (estirado choca antes con el soporte de la visión, sin medir); la
  zona prohibida (que el brazo no choque con la caja) queda para después.
- **5a (compila, sin probar en placa):** `lib/Articulacion` (sin `Serial` ni pines fijos): el mismo controlador para
  las tres (cascada, PI de velocidad con feedforward y rampa de despegue, sostener con banda del integrador,
  compensación de fricción y freno en banda, homing en el flanco, protecciones), portado de `12`/`19`. `src/main.cpp`:
  tarea de control a 100 Hz que ejecuta los comandos (cola desde `loop()`) y deja los mensajes en otra cola; homing
  J3 → J2 → J1; `j <n> <°>` dentro de los límites y la franja (3° de margen); la franja se vigila en cada periodo.
  J3 en cascada con feedforward PROVISORIO (en 19 se sostenía con su lazo simple; `ff 3 ...` en vivo).
- Revisión de Codex de la 5a, seis arreglos: el primer periodo de `sostener()` ya corre el P de posición (si no,
  `pasoPI(0)` borraba la integral precargada: se perdía el arranque sin salto); límites propios mientras va al
  destino; la franja se vigila también sosteniendo (una vez por episodio); `j` frena a las otras si iban a otro lado;
  `h` deja todo quieto antes de empezar; `x` baja el EN desde `loop()` sin depender de la cola (que pasó a 16).
- **Primera prueba de la 5a:** J3 homing bien (flanco +0,016° y −0,049° respecto del anterior). J2 encontró su
  flanco pero no terminó de subir a 3° en 15 s: el arranque sin salto partía del duty que tenía (0 %, frenada en el
  flanco) y anulaba el feedforward (35 %); el integrador tardaba. Arreglo: la integral precargada nunca va contra el
  sentido del movimiento (arranca al menos con el feedforward, como 19). En el 3.er `h`, J2 bajó ~5° debajo de su
  flanco anterior sin apretar el final de carrera (−4,92°, q3 − q2 = 8° fuera de la franja; los `h` siguientes se
  cortan enseguida, bien): probablemente el final de carrera de J2 se movió otra vez (apoyada varios segundos).
- Homing de J2 apoyada en su final de carrera: no se pudo alejar (subió 1,5° y "no avanza con el duty al tope"): el
  homing tenía el duty limitado a 50 % y levantar J2 desde abajo a 20 kHz pide más (~25 % para sostenerla + el
  despegue). `homingDutyMax` de J2 → 65 % (PROVISORIO).
- Retroceso de J2 después del flanco (0 → 3°) se pasó a 5,03° y no quedaba firme: el despegue de 35 % a 20 kHz la
  lanza en un tramo corto y la cascada (que mira la llegada cada 20 ms con ±0,3°) podía cruzar el destino sin verlo
  y volver. Arreglo: cruzar el destino (el error cambia de signo) cuenta como llegada; el sostener corrige el pasado.
  `j 2 5` con la cascada (70 %) subió J2 sin problema.
- Retroceso de J2 todavía sin quedar firme: quedaba en 5–6° (pedido 3°), duty 3–9 %, quieta: el sostener no la
  empujaba hacia abajo porque **el final de carrera de J2 seguía apretado** varios grados arriba del flanco (se
  arrastra / se traba; mecánico). Arreglo: "apoyada en el final de carrera" solo cerca del cero (< 1° sobre el límite
  de abajo). Homing en dos velocidades: con cero previo, rápido (J2 y J3 2 °/s, J1 3 °/s) hasta 1,5° del cero
  anterior y después a la velocidad lenta (el flanco siempre se toma despacio).
- **Corrección:** no era el final de carrera (el usuario lo revisó: no se traba). Con la protección ya limitada al
  cero, J2 seguía en 6,1° (pedido 3°) empujando −13,6 % sin moverse: la cascada la daba por "llegada" al pasar por
  3° todavía rápido (y la regla de "cruzar" lo empeoraba), seguía de largo y el sostener —hecho para décimas— no la
  bajaba 3° contra la fricción de 20 kHz. Arreglo (como 19): "llegó" exige < 0,3° **y** < 2 °/s; si después de
  llegar se aleja más de 1,5°, vuelve a la cascada. Se saca la regla de "cruzar".
- **Homing de las tres anda (20, 5a):** flanco respecto del anterior, 6 vueltas: **J3 σ ≈ 0,013°, J2 σ ≈ 0,014°**
  (antes 0,10°; ahora con la llegada arreglada y la búsqueda en dos velocidades), **J1 σ ≈ 0,03°** (3 vueltas): del
  orden de 1–2 cuentas del encoder. En 3 vueltas J1 no quedó firme después del retroceso (iba y venía alrededor de
  3°: el PI de posición del sostener empuja contra el juego de la correa; J1 no carga peso y se autobloquea).
  Arreglo: `autobloqueo` en la configuración (J1): al llegar, freno (duty 0), como 12; firme con `tolSalida`.
- Revisión completa de Codex de la `20` (HEAD `00fde16`), cinco arreglos: con autobloqueo vuelve a la cascada desde
  `tolSalida` (entre 0,6° y 1,5° quedaba frenada para siempre); si el final de carrera se aprieta en la etapa rápida
  del homing (se corrió), el flanco no se acepta: se aleja y lo busca de nuevo despacio; el corte por la franja frena
  (duty 0) en vez de seguir con el duty del movimiento; mientras siga fuera de la franja frena cualquier movimiento de
  J2/J3 y `h` no arranca; `x` descarta los comandos que estaban en la cola (podían volver a subir el EN).
- **5a probada en placa (`a89d415`):** homing de las tres, 4 vueltas con cero previo, flanco respecto del anterior:
  **J1 0,000° (4/4; 1 cuenta = 0,024°), J2 ±0,008°, J3 ±0,010° (1 cuenta = 0,008°)**: repite al nivel de una cuenta
  del encoder (a la mañana J2 daba ±0,20°). `j` de a una: J2 15° (14,88), J3 10° (10,23; se pasó ~1° y volvió, con
  el feedforward PROVISORIO), J1 30° (29,77) y 3° (3,13), J3 3° (3,09), J2 3° (2,75): firmes y frenadas, errores
  ≤ 0,25°. Se ve el acople: J2 cambia su duty para sostenerse mientras J3 se mueve.
- **5b (compila, sin probar en placa):** `mv q1 q2 q3`: las tres siguen el mismo perfil quíntico normalizado
  (terminan juntas; J2 y J3 al mismo ritmo → recta en (q2, q3) dentro de la franja); duración según vMax/aMax de cada
  una × `MV_FACTOR_VEL` (0,5, PROVISORIO), mínimo 1 s; llegada siempre con el ángulo creciendo (las que bajan terminan
  2° por debajo y suben a 2 °/s); después sostienen el objetivo hasta quedar firmes y a los 2 s: `LLEGO,t,q1,q2,q3,
  e1,e2,e3`. Corta con error de seguimiento > 5°, franja o cualquier comando. No esquiva la caja (pendiente).
- Revisión de Codex de la 5b, tres arreglos: al cortar un `mv` todas se quedan donde están (las que ya sostenían el
  objetivo seguían yendo a él); antes de subir el último tramo, las que bajan tienen que estar de verdad por debajo
  del objetivo (espera hasta 3 s en el punto previo; si no, podía terminar llegando desde arriba); el error de
  seguimiento (> 5°) se controla en las tres, también las quietas.
- **Cierre del 31/10:** 32 commits (`b21854b` … `b5a0763`), todos con revisión de Codex (solo lectura) salvo los de
  constantes, notas y arreglos de una línea. Revisión de Codex sin trabarse: `codex exec --sandbox read-only -o
  <salida.md> "..." < /dev/null` (sin el `< /dev/null` se queda esperando la entrada). Útiles: `h` (homing de las
  tres en `20`), `c`, `j <n> <°>`, `mv <q1> <q2> <q3>`; para volver J2 a su final de carrera en `19`, `p -25 200`
  repetido; en `19`, `o -5` busca el de la otra. Abrir el puerto serie reinicia la WROOM: después de abrir el monitor,
  `h` (en `20`) o `z` con el brazo en los finales de carrera (en `19`).

## 2026-10-31 (tarde, segunda sesión) — 20: 5b probada en placa, telemetría (5c), llegadas sin caída

- **5b probada en placa (`79bb390`):** los `mv` arrancan y terminan juntos; las que bajan se pasan ~2° y vuelven
  subiendo despacio. Serie `mv 20 15 10` → `3 3 3` → `40 30 20` → `20 20 24` → `3 3 3`: errores ≤ 0,46° (J3), el resto
  ≤ 0,32°. Cualquier comando corta el `mv`: esperar siempre el `LLEGO` antes de mandar el siguiente.
- **Repetir `mv 20 20 24` desde poses distintas** (adelanto de la fase 6). Con `tolPos` 0,3° en las tres: rango J1
  0,09°, J2 0,06°, **J3 0,30°** (cae en cualquier lugar de la tolerancia: al quedar firme frena y no corrige más).
  Ajustes, de a uno:
  - J2 y J3 `tolPos` 0,15° / `bandaInt` 0,1°: J3 0,03° (mejor), J2 0,29° (peor) y una vez `no quedan firmes`.
  - J2 vuelve a 0,3° / 0,2°, J3 queda en 0,15° / 0,1°: 4 llegadas, J1 0,00°, J2 0,22°, **J3 0,008° (una cuenta)**.
  - `khi` 4 en J2/J3 (en vez de 8) para que despeguen más suave: peor (3 de 7 `mv` con `no quedan firmes`, J2 con
    0,30° de error) → vuelve a 8.
  - Al final de cada `mv` se veía un tambaleo de la punta (video del usuario, no versionado: aparece una persona).
- **5c, telemetría (`3c08116`):** `t [1|0]` imprime a 50 Hz `T,ms,etapa,` y por articulación `q,ref,duty,w,estado`,
  por su propia cola (no tapa los `LLEGO`; `TELE_FIN,<perdidas>`), y no corta el `mv` ni el homing.
  `tools/trayectoria.py h "mv ..." ...` reemplaza al monitor: manda los comandos esperando cada `LLEGO`, guarda
  `resultados/trayectoria_*.csv` y `.png` (referencia contra medido, error con `tolPos`/`bandaInt`, duty, camino
  (q2, q3) sobre la franja) e imprime por `mv` el tiempo hasta quedar firmes y las correcciones del final. Primera
  captura (`trayectoria_20261031_175424`, 6990 muestras, ninguna perdida):
  1. **El tambaleo era J2 cayéndose 1,7° al llegar:** subiendo directo llegaba adelantada y frenando con −20 %; el
     sostener arrancaba de ese duty y la gravedad la bajaba hasta que el integrador juntaba +22 %.
  2. En la subida final a 2 °/s, stick-slip: J2 hasta 1,4° y J3 0,9° atrás de la referencia hasta despegar.
  3. `mv 3 3 3`: J3 trabada justo en el borde de `tolPos` 0,15°, 18,5 s hasta quedar firme (el corte es a los 20 s).
  Feedforward medido en el recorrido (ajuste duty = a + b·w): J2 +24,4 / −10 %, J3 +11,9 / −33 %, como `config.h`
  (25 / 8, 10 / 30): no era eso.
- **El sostener arranca del duty que sostiene el peso (`75b1b29`):** `uHold = (ffMarchaPos − ffMarchaNeg) / 2`
  (J2 +8,5 %, J3 −10 %, J1 0) en vez del duty con que venía. J2 ya no cae (error máx al final del primer `mv` 1,68 →
  0,40°); de la llegada a firmes 0,3–0,4 s en los cuatro (antes hasta 18,5 s); 4 `mv` en 28 s (antes 48); a la vista,
  menos tambaleo. Subiendo directo J2 seguía terminando 0,25–0,27° arriba (adelantada al frenar, dentro de `tolPos`).
- **Todas las que se mueven llegan con la aproximación** (commit del cierre; captura
  `trayectoria_20261031_180843`): J2 en el primer `mv 20 20 24` 20,00 (antes 20,27); dos llegadas a `20 20 24`: J1
  0,00°, J2 0,008°, J3 0,04° de diferencia; firmes en 0,2–0,5 s; 4 `mv` en 30 s. Queda J3 pasándose en la subida a
  2 °/s (error máx 0,46° y 0,55°; `mv 3 3 3` termina 0,18° arriba): siguiente, `VEL_APROX` 2 → 3 °/s.
- Se habló de un perfil trapezoidal: el quíntico de `mv` ya es más suave (aceleración sin saltos); el tambaleo no
  venía del perfil sino del paso al sostener y del stick-slip. Si hace falta, `MV_FACTOR_VEL` 0,5 → 0,3.
- Commits: `79bb390`, `3c08116`, `75b1b29` (sin revisión de Codex en esta sesión). Útil: abrir el puerto reinicia
  la WROOM, por eso la lista de `trayectoria.py` empieza con `h`; `--archivo` vuelve a graficar sin la placa.

## 2026-11-02 — 20: revisión de Codex de la sesión del 31/10 (sin placa)

- Codex (`--sandbox read-only`) sobre `20-brazo-coordinado`, mirando `79bb390..36708bf`. Tres problemas, verificados:
  1. **Alta:** `ff` aceptaba `nan` (`x < 0 || x > 70` da falso con NaN). Con `uHold = (ffMarchaPos − ffMarchaNeg) / 2`,
     el sostener de J2 quedaba en NaN al llegar. **Arreglado:** `!(x >= 0 && x <= 70)`.
  2. **Media:** `mv.aprox` se decide con 0,05°, menos que `tolPos`: una que ya está firme en su objetivo (p. ej. J1 en
     19,94° con objetivo 20°) igual baja 2° y vuelve. **Se deja así (decisión del usuario):** llegan siempre igual.
  3. **Media:** la telemetría juntaba el duty del período con la referencia del siguiente (`mvPaso()` la actualiza
     después de `paso()`): `ref − q` con 10 ms de adelanto falso (~0,1° a 10 °/s, comparable a `tolPos` 0,15° de J3).
     **Arreglado:** se guarda la referencia antes de `paso()`. Los gráficos de antes (`trayectoria_20261031_*`)
     exageran el atraso en el recorrido; el error al quedar firme no cambia.
- Compila; **sin flashear ni probar** (no estaba la placa): pendiente en `PENDIENTES.md`.

## 2026-11-03 — 20: sin el resorte de la pinza; resumen de capturas; paso 0

- **Mecánico:** el usuario sacó el resorte de la pinza (compensaba un juego para que no quedara inclinada hacia
  abajo; ahora la gravedad carga ese juego). Problema a resolver: con el brazo estirado y el limón, la punta oscila al
  llegar (video del 02/11, no versionado). Plan de la sesión (pasos 0–5): base sin resorte, diagnóstico de la
  oscilación (J1 recogido / estirado, J2-J3 solas), feedforward suave (signo desde la velocidad de la trayectoria),
  J1 más suave, `VEL_APROX` 3 °/s, deriva.
- **`tools/trayectoria.py`** (`4fd8b78`): resumen por `mv` y articulación (inversiones del duty con cambio de signo y
  salto > 15 % en el recorrido y en la aproximación, |error| máx de seguimiento, error del `LLEGO`, correcciones,
  movimiento ya firme, tiempo de la llegada a firmes), totales, cola; `--comparar` y `--solo-resumen`. Sobre 180843
  da J1 20 + 61 = 81, J2 7 + 8 = 15, J3 28 + 12 = 40: **las inversiones de J1 son sobre todo de la aproximación** a
  2 °/s.
- **Paso 0** (firmware 37d8827 flasheado, con los arreglos de Codex; lista fija, `--cola 5`):
  `trayectoria_20261103_092501`. Inversiones J1 81 → 38, J2 15 → 13, J3 40 → 34; |e| máx en el recorrido 0,90 /
  2,48 / 1,28° (J2 +0,57°: más carga sin el resorte); |e LLEGO| máx 0,105 / 0,084 / 0,062°; de la llegada a firmes
  0,2–0,5 s; encoders quietos en la cola. **J2 y J3 no caen ni tardan:** no se cambia el feedforward (duty medido en
  el recorrido J2 +34 / −24 %, J3 +19 / −41 %).
- **Homing:** 16,6 s (J3 3,5 s, J2 6,3 s a 0,5 °/s, J1 2,3 s buscando, más ~4,5 s de retrocesos). Lento porque al
  abrir el puerto la WROOM se reinicia y pierde el cero: busca todo a velocidad lenta. Propuesto (sin hacer): buscar
  más rápido (J2 1 °/s, J3 y J1 1,5 °/s), J1 junto con J3, y que `trayectoria.py` termine siempre en `mv 3 3 3`.
- **Homing más rápido** (`c0c44ca`: buscar a J2 1 °/s, J3 y J1 1,5 °/s) y `trayectoria.py` vuelve a `mv 3 3 3` al
  final de cada serie (`b2e428b`). `trayectoria_20261103_094631`: homing desde ~3° **16,6 → 12,1 s** (J2 buscando
  3,4 s; J1 no llega a 1,5 °/s, mediana 0,6). Los `mv` igual que en 092501. `ff 2 35 nan 22 8` → "Cada valor entre
  0 y 70 %" (arreglo de Codex verificado en placa). El usuario pide J2 todavía más rápido.
- **J2 a 1,5 °/s** (`b5f1648`) y **J1 junto con J3** si el brazo está abajo (`bb9dfae`; J2 sin cero o ≤ 5°; si no,
  J1 al final). `trayectoria_20261103_095335`: homing **7,7 s** (J3 y J1 2,1 s juntas, J2 2,3 s). Buscando hay
  stick-slip: J1 toca el flanco a 4–5 °/s (ya pasaba a 1 °/s), J2 a 3 °/s (antes 0,8). Falta ver si el flanco repite
  (un segundo `h` con cero da el corrimiento) y si el golpe mueve los finales de carrera. `mv` sin cambios.
  Intermedia: `trayectoria_20261103_094915`, J2 a 1,5 °/s con J1 todavía al final: 10,9 s.
- **Joystick en `20`** (para medir la caja sin cambiar de firmware): `jv a1 a2 a3` (`14768d4`), velocidad de cada una en
  lazo cerrado (a fondo J1 12 °/s, J2 y J3 8 °/s), al soltar se sostiene donde quedó, frena antes de los límites y la
  franja (3° de margen), hombre muerto 300 ms; `jv 0 0 0` no corta el homing ni un `mv`. Puente:
  `17-brazo-joystick/tools/joystick.py --placa 20` (`798f4b0`): botón Homing (`h`), estado por la telemetría y `c`,
  "Anotar" en `20/resultados/limites_*.csv`. Probado con una placa simulada (pty); **sin probar en placa**.
- **Joystick usado en placa** para el paso 1 (`20/resultados/limites_20261103_100457.csv`): con el brazo estirado
  (J2 74,3°, J3 69,2–70,2°) J1 en 20°, 40° y 60° **libre** de la caja. Poses del paso 1b: `mv 20 74 70` / `mv 60 74 70`.
  J3 pasó de 69,84° a 69,22° mientras solo se movía J1 (¿se tocó la barra de J3?). La zona prohibida (anotar el
  borde, lo que no se alcanza) queda para después.
- **Homing que trabó el brazo:** el joystick dejó el brazo estirado (60 / 74 / 69); al abrir el puerto la WROOM se
  reinició sin cero y el homing (que lo supone recogido) subió J3 28° con J2 en 74°: fuera de la franja, trabado,
  cortado a los 22 s por "no avanza" (`trayectoria_20261103_102001_cortado`). Los motores sostienen el brazo sin
  corriente (no se puede mover a mano: se rompe). Rescate: `zq q1 q2 q3` (`92b2ec5`, cero estimado de la anotación
  menos lo que movió el homing: 27,3 / 74,3 / 41,3) y `joystick.py --placa 20 --zq` (`5248171`); el joystick solo
  deja volver hacia adentro de la franja. Bajado y con homing: OK. Protección: sin cero el homing corta a los 15°
  (`f24114c`, sin probar en placa).
- **Paso 1a** (`trayectoria_20261103_103503`, J1 20 ↔ 60° con el brazo recogido): J2 y J3 no se mueven (0,01°). J1
  en la aproximación a 2 °/s tiene stick-slip: trabada con 16–18 % de duty, salta 1,7° a ~6 °/s y se vuelve a
  trabar; al llegar y frenar retrocede 0,1° (elasticidad de la correa) y queda 0,38° corta en 60° (firme por
  `tolSalida` 0,6°). El encoder de J1 está en el motor: una oscilación de la base por la correa no se ve en él.
  **Hipótesis:** con el brazo estirado, esos saltos de J1 en la aproximación sacuden la punta.
- **Homing de las tres juntas** (`42e5575`): 3,5 s (`trayectoria_20261103_104057`).
- **Paso 1b** (`trayectoria_20261103_104300`, J1 20 ↔ 60° con el brazo estirado y el limón): J3 no se mueve (0,02°);
  J1 llega bien, con saltos chicos (0,4°) en la aproximación. **J2 se mueve aunque solo se pida J1**: tras el primer
  `mv` quedó a 0,137° (> 0,05°) y hace la aproximación (2° abajo y vuelta). En la aproximación se traba 1 s (1,5° de
  atraso, duty 11 → 27 %), despega a 6,7 °/s, se pasa 0,72° y baja despacio 0,43° en 1,4 s: probablemente la
  "corrección de la punta" del video. La vuelta a `mv 3 3 3` tardó 29 s: J2 quedó 0,313° abajo (> `tolPos`),
  trabada; el integrador del sostener (khi 8) subió de 10 a 38 % en 11 s para moverla 0,016°.
- **La que ya está en `tolPos` no hace la aproximación** (`a4d4a99`). 1b de nuevo (`trayectoria_20261103_104918`):
  J2 quieta (inversiones 92 → 14, correcciones 16 → 0), de la llegada a firmes ≤ 0,3 s. En el video ahora corrige
  **J1**: en la aproximación a 2 °/s se traba, salta a 5–7 °/s, se pasa 0,3–0,6° y el feedforward cambia de signo
  (+17 → −19 %) porque sale de la velocidad pedida con la corrección: vuelve a −3,6 °/s. Es lo que ataca el paso 2.
- **Transmisión de J3** (dato del usuario): engranajes 75:15 + manivela 80 mm / pivote a 40 mm del eje del antebrazo:
  q3 es el ángulo del engranaje; el antebrazo gira ~2 veces eso (anotado en el README de 20 y en PENDIENTES, fase 6).
- **Paso 2, feedforward suave** (`c61c108`; `trayectoria_20261103_105648`): inversiones de las tres a 0. J1 sigue
  a saltos a 2 °/s (fricción de la correa y la caja) y queda 0,38° corta (frena a 0,3°, la correa la retrocede 0,1°).
- **J1 (opción A):** último tramo propio de 0,5° a 5 °/s, cada una con su duración en la aproximación (`6ae1805`) y
  `tolPos` 0,15° (`be11c83`). Sin probar en placa. Después: medir la frecuencia de la oscilación de la punta (video o
  IMU en la pinza) para un input shaping (ZV) de J1; si no alcanza, menos aceleración de J1 (paso 3).
- **J1 `tolPos` 0,15° no sirve** (`trayectoria_20261103_110204_cortado`): en el retroceso del homing J1 quedó en un
  ciclo límite ±0,3° alrededor de 3° (la cascada pide ≥ 3 °/s y J1 avanza a saltos de 0,3–0,6°; nunca queda quieta
  dentro de 0,15°) y el homing cortó a los 15 s. Revertido (vuelve a 0,3°). La aproximación propia de J1
  (`6ae1805`) queda, sin probar todavía.
- **J1 con aproximación propia** (`trayectoria_20261103_110513`): llega en un solo empujón (se traba, despega y salta
  ~0,7° a 6 °/s), se pasa 0,1–0,2° (antes quedaba 0,38° corta), inversiones 0, cada `mv` 7,7 s (antes 9). Con el
  encoder en el motor y la fricción de la correa, ±0,2° en la base parece el límite sin cambiar la mecánica.
- **Video fijo de la 1b** (`VID_20261103_113530.mp4`, 1080×1920 a 30 fps, fuera del repo; captura
  `trayectoria_20261103_113641`, el video va ~1,2 s detrás de la captura). Limón seguido por color con OpenCV
  (~1,1 mm por píxel, el limón mide ~52 px). **Llegando a 60° (J1 sigue en el mismo sentido): sin oscilación**, se
  acomoda en ~1,2 s. **Llegando a 20° (J1 baja a 19,5° y SUBE el último tramo: invierte el sentido): oscila
  ±12 px (~±1,4 cm) a ~1,5 Hz** (período ~0,67 s) y se apaga en ~1,5 s, **con los tres encoders quietos** (J1
  frenada en 19,89°, J2 y J3 frenadas): es la correa y la estructura, el encoder de J1 (en el motor) no lo ve. La
  primera subida (3 → 20 / 74 / 70) oscila igual a ~1,5 Hz (±45 px, amortiguamiento ~0,15–0,2). La vuelta a
  `mv 3 3 3` cortó con "no bajó por debajo del objetivo" (quedó en 2,9 / 0,9 / 1,3, abajo).
- **J1 llega en el sentido en que viene** (`a71f355`; `trayectoria_20261103_120620` con video
  `VID_20261103_120507.mp4`, 1920×1080 a 60 fps, de costado, fuera del repo; antes `trayectoria_20261103_120141`, la
  misma lista sin video). Llegadas de J1 sola (20 → 60 → 20 → 60): **la punta ya no se hamaca**, desvío 1,4–1,8 px
  (ruido del video, igual a 60° que a 20°), errores del LLEGO −0,22 a +0,06°. **Queda una oscilación en el primer
  `mv`** (desde abajo a 20 / 74 / 70): J1 tiene que durar lo mismo que J2/J3 (12,9 s para 17°), el final de su
  perfil es lentísimo y se traba 1,6 s en 18,68° (15–17 %, w = 0); al empezar la aproximación sube a 28 %, se despega
  a 16 °/s, se pasa a 21,0° y vuelve con −18 % a 19,86°. En el video: ±35 px a ~1,6 Hz (incluye el ida y vuelta de
  J1), se apaga en ~1,5 s. Arreglo: J1 con su propia duración en el recorrido (`MV_DURACION_PROPIA`).
- **J1 con su duración en el recorrido** (`cbbf8fb`; `trayectoria_20261103_134042` con video `VID_20261103_133916.mp4`,
  de costado, fuera del repo; antes `trayectoria_20261103_133643`, la misma lista sin video). **La punta ya no se
  hamaca en ninguna llegada**: desvío 0,8–1,5 px en el video (en la primera llegada a 20°, 1,5 px; antes 3,2 px con la
  oscilación de ±35 px). J1 hace los 17° del primer `mv` en ~2 s, pero **se pasa**: con el perfil corto frena a
  ~22 °/s² (los `mv` de 40° frenan a ~10 °/s² y no se pasan), va 0,6° adelante de la referencia, llega a 20,15° (más
  allá del objetivo), el sostener la vuelve a 19,21° (−17 %: una inversión) y la aproximación la lleva a 20,11°. Igual
  en las dos capturas. Con el brazo abajo no se ve en la punta; con el brazo estirado sí se vería. **J2**, una vez en
  tres capturas (134042): llegó al final del recorrido 0,7° adelantada, se pasó a 74,53°, bajó despacio a 74,30° y
  quedó firme con −0,30° al borde de su `tolPos` (llegada→firmes 13,8 s).
- **J1 con la aceleración del recorrido a 10 °/s²** (`a2df224`; `trayectoria_20261103_134817`): en el primer `mv` J1
  frena en 19,38° (antes se pasaba a 20,15° y volvía), espera quieta y la aproximación la lleva a 20,11° de un
  empujón. Errores del LLEGO ≤ 0,19°, J2 bien esta vez (−0,07°), llegada→firmes 0,2–0,5 s. **La vuelta a `mv 3 3 3`
  tarda ~19 s y parece que se corrige**: J2 y J3 bajan hasta 1° (el punto previo, 2° debajo de 3°, a 1° de su final de
  carrera y dentro del margen de 3°) y suben de nuevo; J2 tan abajo necesita 40 % y llega atrasada 1,2°, se pasa a
  3,15° y vuelve a 2,98°. J1 baja a 2,87° y vuelve a 3,04°.
- **Aproximación dentro del margen** (`1c8a0ea`; `trayectoria_20261103_135232`): la vuelta a `mv 3 3 3` baja directo
  (J2 y J3 sin bajar a 1°) y tarda 15,8 s (antes 19,0), llega con ≤ 0,11°. Inversiones del duty 0 en las tres,
  llegada→firmes ≤ 0,4 s. J1 quedó una vez 0,41° corta (59,59°): la aproximación la frenó apenas dentro de su
  `tolPos` (0,3°) y la correa la retrocedió 0,1°; como el freno no se suelta hasta `tolSalida` (0,6°), quedó así. El
  resto de las llegadas de J1, ≤ 0,18°.
- **Paso 5, deriva** (`h "mv 40 74 70" --cola 30`): con el limón `trayectoria_20261103_135824`, sin el limón
  `trayectoria_20261103_140115`. Llega con ≤ 0,03° (con) y ≤ 0,09° (sin), firmes en 0,2 s. **En los 30 s, las tres
  frenadas (estado 4, duty 0) y el encoder no se mueve ni una cuenta** (0,000° pico a pico en las tres, con y sin
  limón): ni el peso del brazo ni el del limón las hacen ceder. Los encoders están en los motores: el juego de los
  engranajes y la correa no se ven (para eso, el video o la repetibilidad medida en la punta).
- **Fase 6, primera repetibilidad articular** (`918cfde` `tools/repetibilidad.py --ciclos 10`;
  `repetibilidad_20261103_141454`): 5 poses (20/20/24, 40/30/20, 40/74/70, 60/74/70, 20/74/70), 1 ciclo de
  calentamiento + 10 medidos, sin chocar. **Peor RP (l̄ + 3·S_l, en el encoder): J1 0,33°, J2 0,32°, J3 0,17°.**
  - J1 repite en **dos valores**, separados por un salto de stick-slip: a 20° queda en 19,94 o en 20,23, a 40° en 39,83
    o en 39,99 (el último empujón entra o no). Rango 0,36–0,39°.
  - J2 tiene un sesgo fijo por pose (a 30°, siempre +0,21 a +0,29° arriba; a 20°, 0,15–0,20° abajo), con poco desvío
    (RP 0,07° a 30°); la peor RP es a 20° (0,32°) por una llegada a +0,16°. J3 ≤ 0,17°.
  - La articulación que no se mueve entre dos poses repite el mismo valor (J1 en P2/P3 y P5/P1, J2 y J3 en P3/P4/P5):
    las llegadas independientes son J1 en P2, P4 y P5 y J2/J3 en P1, P2 y P3.
- **Revisión de Codex** (`codex exec --sandbox read-only`, sobre lo cambiado desde `4fd8b78^`): 4 hallazgos.
  Arreglado (`b070e97`): `trayectoria.py` y `repetibilidad.py` mandan `s` si un comando no termina a tiempo (antes el
  script se cortaba y el brazo seguía solo). **Pendientes, los tres del joystick** (`src/main.cpp`): (1) después de
  un corte, el siguiente `jv` lo reactiva y borra el error (con la palanca sostenida empuja una y otra vez contra el
  obstáculo; ~591); (2) con la medición ya fuera de la franja, la articulación que mueve el joystick no se frena si
  su referencia sigue adentro (~832); (3) activar el joystick no frena un `j` en curso de otra articulación (~595).
- **README de 20:** tabla de resultados con todas las capturas del día (`67298ca`). Falta correr la lista fija
  (`h "mv 20 20 24" "mv 40 30 20" "mv 20 20 24" "mv 3 3 3"`) con el firmware final para compararla con 092501 y 180843.
- Sin versionar a propósito: los videos (`~/Vídeos/brazo/`, `20/20_20_24.mp4`) y las capturas sueltas
  `trayectoria_20261103_111523` y `_112915`. Comandos útiles: `python3 tools/trayectoria.py ... --comparar <csv>`,
  `--archivo <csv> --solo-resumen`; `python3 tools/repetibilidad.py --ciclos N [--calentar N] [--poses ...]`.
- **Arreglos del joystick** (después del cierre, misma sesión; compilan, sin probar en placa): al activarse frena
  donde están las que iban a otro lado (`b0ab0ec`); después de un corte no se reactiva hasta `jv 0 0 0` (palanca
  soltada; `3901d8c`); con la medición de J2/J3 fuera de la franja solo deja ir hacia adentro y lleva la referencia a
  la medición si quedaba del lado de afuera (`ee245d5`).
- **Arreglo 1 del joystick probado en placa** (`trayectoria_20261103_145122`, `trayectoria.py h "j 1 60" "jv 0 0 0.3" c
  --espera 1`): el `jv` a 1 s frenó a J1 en 24,66° (antes seguía sola hasta 60°); J3 subió 0,8° con el joystick y
  todo quedó firme. A mano desde el monitor no se llega a tiempo (el `j` termina en ~2–3 s).
- **Límite de J1 90 → 118°** (`8d26f99`, PROVISORIO) y medición con el joystick (`20/resultados/limites_20261103_145324.csv`):
  J1 **libre hasta 115°** (el tope con el margen) recogido (3/3) y medio estirado (J2 69,5 / J3 54,7); sin probar en
  115° con 74/70. Dos anotaciones "limite" **por la caja** con J2 85,2° / J3 86–87° (J1 66,6° y 91,6°) y dos en el tope
  de J2 (94,2°, el del firmware). `joystick.py` tenía el límite de J1 de 20 fijo en 90° (solo para mostrar y
  anotar): pasado a 118° (`2d784f0`). Falta saber si pasados los 115° hay lugar (el usuario esperaba 120–130°).
- **Geometría del brazo y de la caja (a ojo, del usuario; fotos y dibujos en `~/Imágenes/brazo/`, fuera del repo):**
  caja 40 × 40 cm y 23 cm de alto; eje de J1 en la tapa a 9 cm del borde derecho y 8,5 cm del de atrás (visto desde
  adelante, el frente es el de los ultrasonidos); eje de J2 a 17,5 cm sobre la tapa; brazo J2 → J3 34,5 cm; antebrazo
  J3 → punta de la pinza 33 cm; mástil (tubo de la visión, Ø 4,5–5 cm) sobre el borde izquierdo, a 30 cm a la
  izquierda y 24 cm hacia adelante del eje de J1 (~38 cm). En el cero: J1 apunta a la derecha (vista desde adelante),
  el brazo a 80° de la horizontal inclinado hacia atrás y el antebrazo 15° bajo la horizontal hacia afuera. J1 +
  gira hacia el mástil: por el frente (las anotaciones "limite" por la caja a J1 66° y 91° lo confirman) → a 90°
  apunta adelante, sobre la caja; el mástil queda a ~141°. Falta cómo cambian los ángulos del brazo y del antebrazo
  con q2 y q3 (el cuatro barras): calibrarlo con fotos de frente en varias poses con J1 en 3°.
- **Calibración del cuatro barras con video, primer intento** (`trayectoria_20261103_162021` y `_162438`, la segunda
  con `VID_20261103_162239.mp4`, fuera del repo): `h` y 6 poses con J1 en 3° (30/20, 50/45, 74/70, 74/55, 74/78,
  90/85), 6 s quietas en cada una (`c --espera 6`). Las dos corridas llegan con ≤ 0,30° y repiten entre sí en ≤ 0,1°.
  **El video no sirve para los ángulos:** la cámara quedó del lado de la rueda y con J1 en 3° el brazo apunta casi
  hacia ella (se ve de punta). Sí se ve que en 74/70 la pinza baja más o menos hasta la altura de la tapa (por eso
  choca con J1 sobre la caja). Repetir con la cámara donde se sacó `vista_frontal.jpeg` (lado de los ultrasonidos),
  que ve el brazo de perfil con J1 en 0.

## 2026-11-04 — Manivela de J3 de 95 mm: franja nueva (tabla) en 20; correas de J2/J3 probadas y sacadas

- **Mecánico:** el usuario probó correas GT2 en J2 y J3 (piñón 20, polea 100, correa de 240 mm, 54 mm entre
  centros: 5:1, la misma relación que los engranajes 15 → 75). Con la correa el brazo recogido ya no llegaba a los
  finales de carrera de J2/J3; se volvió a los **engranajes helicoidales 15 → 75 en J2 y J3**. Lo único que quedó
  cambiado: la **manivela de J3, de 80 a 95 mm** (pivote a 40 mm del eje del antebrazo, como antes). Signos, relación
  y finales de carrera, los de siempre. Nota: la correa no invierte el giro y los engranajes sí (si se vuelve a la
  correa, invertir los dos signos de esa articulación).
- **`17 -e explorar`** (entorno nuevo): sin la franja y J2/J3 con ±150° desde el cero, para medir. Puntos en
  `17-brazo-joystick/resultados/limites_20261104_213919.csv`, con la causa del tope (A = J3 arrastra a J2, T = se
  traba). J3 máx según J2: 0 → 3,2 (A) · 15 → 10,8 (A) · 30 → 27,9 (A) · 45 → 56,2 (T) · 60 → 74,2 (T) · 75 → 84,7
  (T) · 90 → 93,9 (T) · 105 → 103,6 (T). Hombro arriba: q2 − q3 hasta 51,0° (54° en 70 y 113°). Los primeros puntos de
  la sesión (antes de anotar la causa) dieron J3 más bajo en 30° y 90° porque J2, frenada en lazo abierto, se dejaba
  arrastrar.
- **`20`:** la franja de ancho fijo no sirve (el borde de arriba va de −4° a +14° de q2). **Tabla interpolada** para
  el borde de arriba (A sin margen, T − 2°; con margen en las A el reposo (3, 3) quedaba afuera) y `q3 ≥ q2 − 49`;
  `MARGEN_FRANJA` 1° (con 3° `mv 3 3 3` no entraba); J2 0–105°, J3 0–101,5°. Con J2 bajo la franja es un cuello
  (J2 3° → J3 ≤ 4,7°): `mv` revisa el camino entero y, si la recta sale, va por un punto intermedio (grilla de 5°,
  ≤ 2500 evaluaciones, < 1 ms). `jv` y `j` con la tabla. `trayectoria.py` dibuja la tabla; `repetibilidad.py` y la
  lista fija usan `20 20 14` (`20 20 24` quedó afuera); `joystick.py` con los límites nuevos.
- **En placa:** `trayectoria_20261104_222836`: `h`, `mv 3 30 20`, `mv 3 74 70`, `mv 3 3 3` (por (10, 5)), sin cortes,
  `LLEGO` ≤ 0,25°. Brazo estirado: `_223055_cortado`, J2 cortada por **"al revés de lo pedido"** al arrancar (había
  quedado 0,15° adelante de la referencia; wPedida empezaba negativa y despegó a +5,7 °/s hacia el lado correcto) →
  en `Seguir` el sentido se compara con la trayectoria. `_223620_cortado`: llega a **(100,22; 96,82)**, pero J3 queda
  trabada 0,18° corta (duty 0 → +27 % en 20 s sin moverse, a ~3,5° de la traba): `no quedan firmes`.
- **Límite de J2 105 → 93 → 83° (destinos hasta 80°).** `mv 3 95 90` (`_224409_cortado`) y `mv 3 90 85`
  (`_225335_cortado`): J2 se pega en la aproximación, despega con +27 % y se pasa ~0,7° (95,65 y 90,75); para volver
  hacia abajo no despega ni con −46 % → corte "sin cuentas". Primero se pensó que a ~95° el hombro pasaba la vertical,
  pero en 90° pasó lo mismo con el peso todavía en contra (+14 % para subir): cerca de 90° el peso casi no la carga y
  no frena el salto. En 74–80° sí (se pasa ≤ 0,15°). Opción B (sin hacer): aceptar sobrepasos < 1° de J2 cerca de la
  vertical o subirle el umbral de "sin cuentas", para volver a 90°.
- **Reposo `mv 3 10 5`** en lugar de `3 3 3` (`VOLVER` de `trayectoria.py`, también en `repetibilidad.py`): en (3, 3)
  el último tramo va sin aproximación (el punto previo queda a 1° del final de carrera) y J3 oscilaba ±0,3° con ±20 %
  hasta "no quedan firmes" (`_230336_cortado`, la 2.ª vuelta; las dos llegadas a (80, 75) bien: 80,04 · 75,02 y
  80,13 · 74,91). En (10, 5) J2 y J3 llegan desde abajo y el homing va de a una (J2 > 5°).
- **`trayectoria_20261104_230652`:** `h`, `mv 3 80 75`, `mv 3 10 5`, `mv 3 80 75`, `mv 3 10 5`: **cuatro `LLEGO`, sin
  cortes**. (80, 75): 79,89 · 74,99 y 80,10 · 74,89; (10, 5): 10,16 · 5,02 las dos veces. ≥ 0,96° del borde de la franja.
- **Repetibilidad con la manivela de 95 mm** (`repetibilidad_20261104_232131`, 1 + 10 ciclos, poses `20 20 14`,
  `40 30 20`, `40 74 70`, `60 74 70`, `20 74 70`; 50 llegadas, sin cortes). Peor RP: **J1 0,48°** (03/11: 0,33),
  **J2 0,09°** (0,32), **J3 0,22°** (0,17). J2 en la pose 2: las 10 llegadas en 30,189° (sesgo fijo por pose, −0,19 /
  +0,17°). J1 en dos valores ~0,5–0,6° separados (39,61 / 40,21; 59,69 / 60,17): el stick-slip conocido, más marcado
  (no depende de la manivela). Llegadas dentro de ±0,2° del objetivo: **J2 + J3 100 %** (80 mm: 72 %), J1 42 % (72 %);
  dentro de ±0,3°: J2 + J3 100 % (100 %), las tres 78 % (100 %). Error máx J2 0,19° (0,29), J3 0,13° (0,15), J1 0,39°
  (0,26). Para el plano J2–J3 la manivela de 95 mm es mejor (y con más alcance); el total lo limita J1. Ojo: 10 ciclos,
  días distintos y la pose 1 cambió (J3 14° en vez de 24°).
- **Precisión de J1** (`trayectoria_20261104_232850`, 5 × 20 ↔ 40 con J2/J3 en 30/20): J1 se pega en 39,56–39,58 al
  final del recorrido, no despega en la aproximación y en la llegada despega con ~19 % a 7 °/s y se pasa 0,16–0,31°.
  Si el control invertía para volver, quedaba en 39,75–39,87; si no, en 40,11–40,16 (los dos valores de la
  repetibilidad). **Arreglo** (`Articulacion.cpp`, solo con autobloqueo = J1): "llegó" también si **cruzó** el destino
  (el error cambió de signo, `signoIda_`) a menos de `tolSalida`, aunque vaya rápido: frena ahí sin invertir.
  `_233146`: subidas 39,994 ×4 y 40,114 (rango 0,12°, antes 0,41°), sin inversión (duty mín −1,7 %), y la correa la
  devuelve casi al objetivo.
- **Corte "sin cuentas" de J2** en la repetibilidad (`repetibilidad_20261104_233423_cortado`, primer ciclo, subiendo
  a (74, 70)). `trayectoria_20261104_234152` (4 × (30, 20) ↔ (74, 70), sin cortes): pegada, J2 despega con **44–48 %**
  y J3 con hasta 37 %, justo en el umbral de 45 %. **`arranquePct` de J2 y J3 45 → 60 %** (como el atasco; duty máx
  70 %).
- **Homing sin límite de búsqueda** (pedido del usuario, después de `trayectoria_20261104_233642_cortado`: tras el
  corte de la repetibilidad el brazo quedó arriba y el `h` sin cero cortó J3 a los 15°): `HOMING_RECORRIDO_SIN_CERO` 15 → 0 (= el recorrido máximo
  de cada una, 120–130°). Sin cero, las tres bajan juntas a 1,5 °/s desde donde estén; siguen el corte por trabada y
  el recorrido máximo. Probado: desde ~(29, 62, 55) en 42 s (`_234152`). Arrancar con el codo no más estirado que el
  hombro (J3 ≤ J2).
- **Repetibilidad con los arreglos** (`repetibilidad_20261104_235252`, 10 ciclos, sin cortes): peor RP **J1 0,16°**
  (tarde: 0,48), **J2 0,21°** (0,09; solo la pose 1, rango 0,28°; las demás ≤ 0,04°), **J3 0,10°** (0,22). J1 en 60°
  y en 20° el mismo valor las 10 veces, pero **bajando a 20° queda siempre en 20,322° (−0,32°, sesgo fijo)**: las
  tres dentro de ±0,2° 60 % (tarde 42 %, 03/11 44 %), dentro de ±0,3° 60 % (78 %, 100 %) por ese sesgo.
- **Pendiente:** el sesgo de J1 bajando a 20° (opción A: `tolPos` de J1 0,15° ahora que frena al cruzar; opción B:
  compensarlo); el usuario va a pasar un video. J3 cerca del borde de la traba (poses tan estiradas: usar `mv 3 95 90` o menos); medir el borde
  entre 30 y 45° de J2 (sin punto: recta supuesta); repetir la repetibilidad con la franja nueva; la franja vieja
  sigue en el modo normal de `17` (lazo abierto) y en `19`; la calibración del cuatro barras del 03/11 (80 mm) ya no
  vale.
- **Commits del día:** `d6597a0` (franja con tabla, `mv` en dos tramos, "al revés" contra la trayectoria, `17 -e
  explorar`), `c6f45a5` (J2 hasta 80°, reposo `mv 3 10 5`), `dfe5dca` (repetibilidad con 95 mm), `a320e39` (J1 frena
  al cruzar, "sin cuentas" 60 %, homing sin límite) y el del cierre.
- **Comandos útiles:** `python3 tools/trayectoria.py h "mv 3 80 75" "mv 3 10 5"` (ida y vuelta sin cortes);
  `python3 tools/repetibilidad.py --ciclos 10`; `pio run -e explorar -t upload` en `17` + `joystick.py` para medir la
  franja sin límites (anotar con la causa: A arrastra, T traba).


## 2026-11-05 — 20: el sesgo de J1 bajando a 20° (videos de la punta), `tolLlegada` y freno anticipado de J1

- **Video frontal** (`VID_20261105_100819.mp4`, 1920×1080 a 60 fps, fuera del repo; captura
  `trayectoria_20261105_101033`, la lista `h "mv 20 74 70" c "mv 60 74 70" c ...` ×3 con `--espera 5`; la
  `_100802` es la misma lista sin video). Cinta verde en la pinza seguida con OpenCV (HSV 55–78, S ≥ 140; no la
  confunden la bolsa ni el limón), video 3,4 s antes que la captura (correlación con q1 0,985). **La punta sigue al
  encoder y no se hamaca en ninguna llegada.** A 60° la punta se pasa ~0,3–0,4° (~3–4 mm) en el último salto de
  stick-slip y se acomoda en ~0,5 s. De frente, a 20° el brazo apunta a la cámara (0,7 px/°): no sirve para décimas.
- **Causa del sesgo (telemetría):** bajando, J1 se traba en 20,42 al final del recorrido, la aproximación la empuja a
  saltos y la llegada era el primer instante dentro de `tolPos` 0,3°: 20,298 las tres veces (en `_100802`, 20,129).
- **`tolLlegada`** (campo nuevo de `ConfigArticulacion`, "llegó" con `|e| < tolLlegada` y casi quieta, o cruzó):
  J1 0,15; J2 0,3 y J3 0,15 (= su `tolPos`). `tolPos` sigue decidiendo la aproximación y "firme". Video **lateral**
  (`VID_20261105_102842.mp4`, ~14,7 px/° en 20°, ruido 0,015°; a 60° la cinta no se ve) con
  `trayectoria_20261105_103049`: sin ciclo límite, pero J1 bajando ahora cruza a ~5 °/s, frena al cruzar y **desliza
  0,15–0,25°** (19,744 / 19,816).
- **Juego de la correa de J1: no hay** (≤ 0,05°). Primero pareció de ~0,3° (en `_103049`, punta − encoder +0,26 a
  +0,37° bajando contra una sola llegada desde abajo), pero esa referencia fue antes de tres viajes a 60° y la cinta se
  fue corriendo (920 → 915 px) y cambió de tamaño: se movió otra cosa (J2/J3, torsión o el robot sobre la mesa). Con
  `trayectoria_20261105_104436` (`VID_20261105_104224.mp4`; J1 10 ↔ 20 ↔ 30 con J2/J3 en 74/70, llegadas a 20 desde
  arriba y desde abajo): ajustando las 9 llegadas, juego **0,04°**, punta − encoder ±0,06°; las 6 llegadas a 20° en la
  punta entre 19,75 y 19,87°.
- **Repetibilidad con `tolLlegada` sola** (`repetibilidad_20261105_110318`): J1 en 20° en 19,696 / 19,72 / 19,816 /
  20,154 (cruzar y deslizar, o frenar antes): **RP J1 0,449°** (04/11: 0,157), error medio +0,10 a +0,15°.
- **Freno anticipado de J1** (`Articulacion.cpp`, solo autobloqueo, cada periodo a 100 Hz): si va hacia el destino a
  más de 2 °/s y lo que falta es menos que velocidad × `T_ANTICIPO_FRENO` (0,03 s, medido: a 5,4 °/s desliza
  0,15–0,17°), frena antes de cruzar. `trayectoria_20261105_110816` (la lista de 10/20/30): llegadas a 20 en 20,105 /
  20,009 (bajando) y 19,985 ×2 (subiendo), a 30 en 29,989 ×2, a 10 en 10,125 / 10,101; el primer `mv` desde abajo
  19,792. Sin idas y vueltas.
- **Repetibilidad con el freno anticipado** (`repetibilidad_20261105_111907`, 10 ciclos, sin cortes): **RP J1 0,131°**
  (la mejor; en 20° entre 20,009 y 20,154, en 40° RP 0,045, en 60° 0,000), **J2 0,429°**, **J3 0,082°**. Las tres
  dentro de ±0,3° el **100 %** (04/11: 60 %), dentro de ±0,2° 56 % (por J2). **J2 en 74°: dos sobrepasos (74,27 y
  74,29) y una corta (73,76)** en 10 llegadas (el punto 9 de los pendientes); en 20° y 30°, error fijo +0,21 / −0,22°
  con RP 0,06 / 0,04°.
- Videos fuera del repo (`~/Vídeos/brazo/`). Análisis en scripts sueltos (no versionados): seguir la cinta por HSV,
  sincronizar por correlación con q1 y medir la punta en la ventana de 3 s antes del siguiente `mv`.
- **Sin lubricante** (el usuario no tiene; se trabaja en seco). Comparación de todas las repetibilidades (mismas 5
  poses, 10 ciclos), peor RP J1 · J2 · J3: 03/11 80 mm 0,33 · 0,32 · 0,17; 04/11 95 mm 0,48 · 0,09 · 0,22; 04/11 noche
  0,16 · 0,21 · 0,10; hoy 0,13 · 0,43 · 0,08. J2 empeoró de corrida en corrida sin cambios de configuración.
- **J2 en 74°** (`trayectoria_20261105_113041`, 5 × (40, 30, 20) ↔ (40, 74, 70), base): 73,72 · 74,22 · 74,22 · 74,20 ·
  74,22. En la aproximación se traba (72,0 y 73,4), el duty sube a ~27 %, despega a 3,5–5 °/s, se adelanta 0,3–0,4° a
  la referencia y, con el feedforward en el sentido de la trayectoria (11–14 %), sigue hasta 74,2; la 73,72 quedó
  trabada y la aceptó `tolLlegada` 0,3.
- **Freno anticipado para J2:** `tAnticipo` pasa a ser un campo de `ConfigArticulacion` (J1 0,03 s, J2, J3 0 = no);
  `Articulacion::anticipar(objetivo, lado)` en la aproximación del `mv` (etapa 2, las que no se autobloquean): si llega
  o cruza antes que la referencia, deja la trayectoria y sostiene el objetivo como llegada. J2 `tolLlegada` 0,3 → 0,15.
  - Con 0,03 s y el sostener desde el duty del peso (`_113650`): 74,19 · 74,10 ×4 (frenaba en ~73,9 y con +8 % seguía).
  - Sostener desde **duty 0** al anticipar (`_114200`): 74,21 · 74,10 · 74,10 · 73,99 · 74,15. Frenada, J2 sigue
    subiendo **velocidad × 0,052–0,058 s** (5,1 °/s: 73,92 → 74,21; 3,2: 73,93 → 74,10; 3,8: 73,95 → 74,15).
  - **`tAnticipo` J2 0,055 s** (`_114619`): 73,93 · 73,97 · 73,93 · 73,93 · 73,92 (rango 0,05°, antes 0,50); en 30°,
    29,86 · 29,92 ×4. |e LLEGO| máx de J2 0,276 → 0,143°, llegada→firmes ≤ 0,5 s.
- **Repetibilidad con J1 y J2 arregladas** (`repetibilidad_20261105_115640`, 10 ciclos, sin cortes): peor RP **J1
  0,168° · J2 0,052° · J3 0,177°**; las tres dentro de ±0,15° el 54 %, **±0,2° el 98 %** (mañana 56 %, 03/11 44 %),
  ±0,3° el 100 %. J2 en 74° entre 73,91 y 73,96 las 10 veces. J1 en 20° en 19,96 o 20,13. **J3 sin tocar** empeoró en
  las poses bajas: (20, 14) en ~14,10 y (30, 20) en ~20,14 con una llegada distinta en cada una (13,94 / 19,94); todas
  dentro de ±0,15°. ¿Variación o efecto del cuatro barras con J2 frenando en otro lugar? Sin mirar todavía.
- **Pendiente:** J3 en las poses bajas (corrida corta con telemetría); repetibilidad de 30 ciclos; calibrar el cuatro
  barras con la manivela de 95 mm (punto 10) para pasar la repetibilidad a mm en la punta.
- **Geometría para el modelo de la punta (usuario, a mano, 05/11; manivela de 95 mm):** en el cero (los tres finales
  de carrera apretados) el antebrazo está ~60° bajo la horizontal y forma ~30° con el brazo (transportador, al ojo;
  el dibujo `~/Imágenes/brazo/CERO_vista_frontal.jpg` marca el brazo a 80°). Codo (J3) → muñeca 34 cm; codo → centro
  del limón agarrado ~46 cm, corrido hacia arriba de la línea del antebrazo entre 0 y 30°. Eje de J2 a ~18 cm sobre la
  tapa (~41 cm del piso del robot). Visto desde arriba el eje de J2 cruza el eje de J1 y el brazo sube justo sobre el
  centro de J1 (sin desplazamientos). Brazo J2 → J3 34,5 cm (03/11). El cuatro barras interno (biela, manivela 95 mm,
  pivote a 40 mm) no se mide: se ajusta con el video de perfil de 8 poses (cinta verde en el codo y sobre el limón).
- **Cuatro barras con video, 05/11 tarde** (`trayectoria_20261105_130006_cortado` + `VID_20261105_125756.mp4` gran
  angular; `trayectoria_20261105_133335` + `VID_20261105_133039.mp4` 1×, 60 fps, marcas amarillas en codo, muñeca,
  perno de la manivela y pinza; videos fuera del repo). El mecanismo es el de la E4
  (`recolector_de_frutas/ros2_ws/src/brazo_ik/brazo_ik/cinematica.py`: brazo 350,22, antebrazo 329,51, acoplador 338,
  salida 40 mm) con el balancín de 95 mm (medido 93,9); la manivela gira en el eje de J2; la pinza queda siempre
  horizontal (offset fijo desde la muñeca, ~18 cm afuera y ~3 cm arriba). **Hallazgo:** con el centro del hombro
  sacado del círculo de la manivela (rms 0,4 px), el brazo gira **1,160° por grado del encoder de J2** (rango 10–74°,
  residuos ±1,7°): coincide con una reductora de ~120:1 en vez de 139:1 (139/120 = 1,158; un 36-555 de 58 rpm a 12 V
  da ~120:1). Las 123,6 cuentas/° de J2/J3 nunca se verificaron (paso 1 de `13`/`14` sin hacer). **J3, sin resolver:**
  con J2 fija en 74°, la manivela gira 0,69°/° entre q3 55 y 70 y 0,51°/° entre 70 y 78 (no lineal: no es solo la
  relación). Vuelta al reposo desde (74, 78) cortada por la franja (J2 trabada al bajar, 0,52° afuera en (30,0, 28,5));
  el planificador elige como intermedio el mismo destino (10, 5): arreglar. Pendiente: verificar con el inclinómetro
  del celular el ángulo del brazo en q2 = 10 y 74 (64° si 1:1, 74° si 120:1) y el barrido de J3.
- **J2 confirmado con inclinómetro** (otra app, celular de canto sobre la barra del brazo, ángulo respecto de la vertical
  visto de frente; `trayectoria_20261105_135910` y `_140212`): en (10, 5) **16° hacia atrás** y en (74, 70) **58,7°
  hacia la pinza** → el brazo giró **74,7°** con el encoder marcando **64,0°** (1,167; el video daba 1,16). J2 tiene
  ~105,9 cuentas por grado real, no 123,6: reductora de ~120:1, no 139:1. Las mediciones anteriores con la app de
  cámara (−60,7° y 30,7°) estaban mal: el celular en la mano, fuera del plano del brazo. Todo lo de J2 en grados
  (límites, franja, velocidades) está en "grados del encoder" = grados reales / 1,167. J3 (mismo motor) sin verificar.
- **Barrido de J3 con J2 fija en 74°** (`trayectoria_20261105_150143` + `VID_20261105_145955.mp4`, cámara movida, otra
  luz; la pose (74, 30) del primer intento, `_145213_cortado`, cortó "no quedan firmes": con q3 − q2 = −44° el cuatro
  barras está cerca del punto muerto, J3 no despega ni con −48 % y el peso la desliza; correr el borde de abajo de la
  franja de −49° a ~−40°). Cámara quieta (fondo < 0,4 px). (1) **La manivela no sigue al encoder de J3:** gira 0,84°
  por grado del encoder entre q3 48 y 62, 0,60 entre 62 y 70 y 0,45 entre 70 y 78 (no lineal: se pierde movimiento
  entre el motor y la manivela, más con más carga). El cuatro barras sí: el antebrazo gira ~2,4° por grado de la
  manivela (como la E4). (2) **J2 con juego:** con el encoder quieto en 73,88° el codo se corrió ~3,3° en la pose con
  el antebrazo más estirado. (3) El homing siguiente (`trayectoria_20261105_151610`, con `zq` desde la última posición)
  dio el cero real a +0,75° (J2) y −1,10° (J3) del de la sesión anterior: algo se corrió durante la sesión. **Revisar
  la mecánica** (rayas de marcador entre manivela/engranaje de 75/eje en J2 y J3, juego con la corriente apagada,
  prisioneros) antes de seguir con la cinemática. Sin corriente, los helicoidales sostienen el brazo donde quedó.
- **`zq` como primer comando de `trayectoria.py`** (además de `h`): con el último q del CSV, `zq`, `mv 3 10 5` y `h`
  bajan el brazo en ~25 s en lugar de ~50 s del homing sin cero.
- **Planificador del `mv` con margen en todo el camino** (`MARGEN_CAMINO` 1°): antes solo el destino tenía margen y el
  camino podía pasar a 0,1° del borde; la vuelta de (74, 78) a (10, 5) eligió como intermedio el mismo destino, J2 se
  atrasó ~0,6° al bajar y cortó por la franja dos veces (0,52° afuera). Simulado en Python con la tabla: los `mv` de
  las listas habituales siguen directos; (10, 5) ↔ (74, 70) y (74, 78) → (10, 5) pasan por (15, 5). Compila, sin probar.
- **Calibración con video, 12 poses** (`trayectoria_20261105_164644` + `VID_20261105_164409.mp4`, cámara 1× fija, marcas
  en codo, muñeca, manivela y pinza; poses con q3 − q2 ≥ −25°; antes, `_162907` (22 poses, sin video, J3 firme en
  14,5 s en (65, 60) → `tolPos` de J3 0,15 → 0,20, llegada sigue en 0,15) y `_163442` (12 poses, todas firmes en ≤ 1,1 s)).
  Hombro por el círculo de la manivela (rms 1 px), codo a radio constante (±0,3 %). **J2: 1,170° reales por grado**
  (tercera medición). **Brazo = 113,0 − 1,087·q2 − 0,094·q3** (residuos ≤ 1,7°): con J2 quieta, el brazo cambia hasta
  ~5° según J3 (el juego de J2 cambia de lado con la carga). **Manivela = 171,3 − 0,851·q3 − 0,133·q2** (lineal,
  residuos ≤ 0,44°: lo "no lineal" del barrido anterior era el hombro mal estimado). Antebrazo (codo → muñeca) 334,8 mm;
  la pinza a (178,8 afuera, 29,4 arriba) mm de la muñeca, siempre horizontal. Modelo de la punta: empírico (ángulos
  cuadráticos en q2, q3) **error medio 8,6 mm, máx 30 mm** dejando cada pose afuera; con el cuatro barras de la E4
  12,8 / 24 mm. Con 12 poses no alcanza para < 5 mm en los bordes. Propuesta: más poses (tabla) o calibrar
  directamente en el marco de las cámaras estéreo del robot y corregir el final con la visión.
- **Juego de J3 medido con video** (motores sin corriente, levantando la pinza a mano; `VID_20261105_153008_JUEGO_J3`
  en la mano y `VID_20261105_154302_juego_j3_2` en trípode, fuera del repo): el antebrazo se mueve **~23–30°**
  libremente entre el tope de abajo (el peso; −39,4° / −44,5°, repite ±0,3°) y el de arriba; **la manivela gira ~6–8°
  y el motor no** (el usuario: el engranaje de 75 se mueve un paso de diente = 4,8°, el encoder nada; levantando se
  llega a tocar el final de carrera de J3). El juego está entre el piñón de 15 y la manivela (engrane impreso con un
  diente de huelgo) y el cuatro barras lo multiplica ×2,5–3. El codo (J2) se corre ~0,8°. **Decisión del usuario: no
  hay cambios mecánicos posibles** → todo por software: el peso apoya el juego siempre del mismo lado en las poses
  quietas (por eso la repetibilidad da bien); calibración por mediciones + la visión para el final del agarre.
- **Planificador probado en placa** (`trayectoria_20261105_155450`, `h "mv 3 74 78" "mv 3 10 5" "mv 3 74 70" "mv 3 10
  5"`): las cuatro sin cortes, por (15, 5).
- **`APROX_ABAJO_MIN` 0,3°** (`config.h`): antes del último tramo J2/J3 tienen que estar al menos 0,3° bajo el objetivo
  (antes la mitad del tramo, 1°). `_155923_cortado`: J3 de 20 a 30 (J2 en 35) se pasó del punto previo a 29,10 y no
  podía bajar → cortaba; igual que J2 de 74 a 80 el 05/11 (79,38). Con 0,3 la lista de 22 poses pasa (`_160607`).
- **Poses cerca del punto muerto:** q3 − q2 ≈ −35° no queda firme (`_161228_cortado` en (65, 30); en `_160607` (65,
  30) y (74, 40) tardaron 11 s y J3 se movió 0,7° quieta); con ≥ −30° tardan 10–16 s (`_162158`); **con ≥ −25° firmes
  en ≤ 1,1 s** (`_162907`, `_163442`). Llevar el borde de abajo de la franja a ~−25°.
- **Rescate automático en `trayectoria.py`** (pedido del usuario): si un `mv` se corta, manda `mv 3 10 5` y `h` solo
  (`--sin-rescate` para dejarlo; con Ctrl+C no rescata).
- **Comandos útiles:** lista de calibración corta (12 poses, ~2 min): `h "mv 3 20 5" c "mv 3 20 14" c "mv 3 35 10" c
  "mv 3 35 30" c "mv 3 50 25" c "mv 3 50 55" c "mv 3 65 40" c "mv 3 65 70" c "mv 3 74 50" c "mv 3 74 78" c "mv 3 78
  55" c "mv 3 78 81" c --espera 3`; bajar el brazo sin cero: `"zq <q del último CSV>" "mv 3 10 5" h --sin-volver`.
  Videos de calibración: trípode, 1×, 1080p 30 fps, marcas amarillas en codo, muñeca, perno de la manivela y pinza.
- **Commits del día:** `d450c54` (J1 `tolLlegada` y freno anticipado), `f003952` (J2 freno anticipado), `b450ec1`
  (cinemática, `MARGEN_CAMINO`, `zq`) y el del cierre (`APROX_ABAJO_MIN`, `tolPos` J3 0,20, rescate, calibración).
- **Cinemática directa e inversa de la punta** (`tools/cinematica.py`, después del cierre; datos en
  `resultados/calibracion_punta_20261105_164644.csv`, las 12 poses del video en mm). Marco del robot: origen en el eje
  de J1 a la altura de la tapa, x a la derecha, y adelante, z arriba (visto de frente); q1 = 0 → +x, + hacia el frente.
  Directa: brazo lineal y antebrazo cuadrático en (q2, q3) ajustados al CSV, pinza horizontal a (178,8, 29,4) mm de la
  muñeca, hombro 180 mm sobre la tapa (el dibujo dice 175: confirmar). Inversa numérica (grilla de 2° + Newton) que
  devuelve el `mv`. Revisa límites, franja, q3 − q2 ≥ −25° y choques del brazo entero (hombro-codo-muñeca-pinza) con
  la caja, el mástil y el piso (geometría de `~/Imágenes/brazo/medidas.jpeg`, 30 mm de aire); avisa fuera de la zona
  medida. `prueba`: dejando cada pose afuera, **8,4 mm de media, 20 mm de máximo**; ida y vuelta exacta. Choques
  coherentes: (92, 78, 81) choca con la caja (anotación del 03/11), J1 140° con el mástil. Sin probar en placa.
  Verificación propuesta con cinta métrica (J1 en 3°): r 500 / z 300 → `mv 3.00 32.68 29.20`; r 600 / z 150 →
  `mv 3.00 60.66 54.16`; r 520 / z 30 → `mv 3.00 73.40 76.95`.
- **Verificación de la cinemática en placa (después del cierre, a ojo con cinta).** Con J1 en 90° (brazo hacia el
  frente; la pose 3 vieja, z 30, chocaba con la caja con J1 en 90°: cambiada por z 80). Pedido → medido (r / z, mm):
  `mv 90 32.68 29.20` 500 / 300 → ~500 / ~300; `mv 90 60.66 54.16` 600 / 150 → 615 / 150; `mv 90 65.84 68.77`
  520 / 80 → ~520 / ~80. **Hombro medido: 175 mm** sobre la tapa (`H_HOMBRO` 180 → 175).
- **`tools/punta.py`** (nuevo, probado en placa): sesión serie como el monitor con `p x y z` (punta en mm del marco del
  robot), `ver x y z` (solo el plan) y `donde`; lo demás pasa a la placa. Antes de mandar: inversa y revisión del
  destino (`cinematica.py`), el camino de J2/J3 como el firmware (recta al punto previo de la aproximación + último
  tramo) en la franja con 1,2° y **choques en todo el camino para cualquier J1 entre la de partida y la de llegada**;
  si no sirve, intermedio con J1 quieta (grilla de 5°) y dos `mv`. Corta con `s` si el firmware elige otro camino,
  si pasa `--timeout` o con Ctrl+C. `--simular --desde q1 q2 q3 x y z`: solo el plan. Arreglo en placa: el intermedio
  tomaba J1 2,84° (después del homing) y el `mv` exige ≥ 3°. Con el hombro en 175: `p 0 500 300` bien,
  **`p 0 600 150` → r 620** (z 150 bien; la pose más estirada, otra vez ~2 cm afuera), `p 0 520 80` 520 / ~80,
  `p 500 30 300` bien. No se corrige el modelo con 3 puntos a ojo: queda para la calibración con las cámaras.
- **0b, borde de abajo de los destinos a −25°** (probado en placa). En vez de mover `Q2_MENOS_Q3_MAX` (49, el límite
  mecánico), nueva `Q2_MENOS_Q3_DESTINO = 25` en `config.h` solo para los destinos (`mv`, `j`, joystick: donde J2/J3
  quedan sostenidas) con `MARGEN_FRANJA` (q3 − q2 ≥ −24°). El camino del `mv` (y su intermedio), el homing y el freno
  de seguridad siguen con −49°: pasar por ahí moviéndose no es problema y no aparecen cortes nuevos. `c` y el saludo
  muestran el borde nuevo; `cinematica.py` y `punta.py` con el mismo margen. Prueba: `mv 3 40 14` (−26) rechazado,
  `mv 3 40 16` (−24) acepta y queda firme, `j 2 45` con J3 en 16 rechazado (hasta 40). La lista de calibración del
  05/11 tiene (35, 10), (50, 25), (65, 40) a −25°: ya no pasa.
- **Paso 1, J3 en las poses bajas: freno anticipado para J3** (probado en placa). Ciclo de la repetibilidad × 3 con
  telemetría (`trayectoria_20261105_193535`): J3 en (30, 20) **20,129 · 20,129 · 20,129 · 20,137** (cruzaba el
  objetivo a 3,0–3,2 °/s y seguía 0,137° = velocidad × 0,042–0,058 s, el mismo efecto que J2); en (20, 14) 14,131 (la
  primera, subiendo desde el homing) y después 13,98 / 13,92 / 13,92 (frenaba antes, sin cruzar); en (74, 70) −0,09 a
  −0,15°. **`tAnticipo` J3 0 → 0,045 s** (`_194139`, misma lista): (30, 20) **20,023 · 19,975 · 20,015 · 20,015**;
  (20, 14) 14,058 · 14,018 · 13,978 · 14,018; (74, 70) −0,05 · −0,10 · −0,05. |e LLEGO| máx J3 0,145 → **0,096°**, J1
  0,199 → 0,175, J2 0,155 → 0,183 (sin cambios en J2); llegada → firmes igual (9,1 s en 17 `mv`, peor 1,1 s).
- **Paso 2, repetibilidad de 30 ciclos con el firmware final** (`repetibilidad_20261105_201209`, 3 de calentamiento +
  30, 150 llegadas, sin cortes, ~25 min): peor RP **J1 0,183° · J2 0,048° · J3 0,120°** (mediodía, 10 ciclos: 0,168 ·
  0,052 · 0,177); las tres dentro de ±0,15° el 49 %, **±0,2° el 97 %**, ±0,3° el 100 %; |e| máx 0,214 · 0,192 ·
  0,136°. J3 en (30, 20) media **20,001** (antes 20,13). No se degrada en 25 min. Queda error fijo (exactitud, no
  repetibilidad): J1 −0,13/−0,14° (corta) en 40 y 60°, J2 −0,14/−0,16° en 20 y 30° (< 1 mm en la punta).
- **Commits de la noche:** `7b6639f` (cinemática), `1d0961a` (`punta.py`, hombro 175), `295ec87` (destinos −25°),
  `073b4bd` (freno de J3) `836e9ba` (cierre: repetibilidad de 30 ciclos, notas) y `4eeb804` (trayectorias del 03/11
  `111523` y `112915`, que habían quedado sin versionar; el video `20_20_24.mp4` queda fuera del repo). Comandos útiles: `python3 tools/punta.py`
  (`p 0 500 300`, `ver x y z`, `donde`); `python3 tools/punta.py --simular --desde 3 10 5 0 520 80`.

## 2026-11-06 — Servos de la pinza (21) y de la muñeca (22) en una ESP32 nueva

- **Placa nueva:** ESP32 DevKit "ESP32S" (rotulada XXSR69), **ESP32-D0WD-V3** rev 3.1, 4 MB, USB-serie **CP2102**
  (`10c4:ea60`), MAC `78:42:1c:69:1f:18`, `board = esp32dev`. El número de `/dev/ttyUSBx` cambió varias veces al
  reconectarse (0 → 1 → 0): usar `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`.
  Una vez desapareció del USB con el servo andando (¿cable o caída de tensión?): servo siempre con fuente externa.
- **`21-servo-mg996r-pinza`** (nueva): MG996R del dedo, señal en **GPIO 18** (canal LEDC 0), fuente externa de 5–6 V,
  masa común. Driver **`lib/ServoPWM`** (LEDC 50 Hz / 16 bits, franja de pulsos, rampa en µs/s, `soltar()`; sin
  `Serial` ni pines). Comandos: `p <us>`, `0`, `+`/`-` (20 µs), `a`/`c`, `C`, **`w <°/s>`** (velocidad angular de la
  rampa, `0` = salto directo), `l <min> <max>`, `s`, `e`, `?`. Arranca suelto (sin pulsos).
  - Medido: cero **1500 µs**; `p 1000` = **45° horario** (11,1 µs/°, igual a la conversión nominal 500–2500 µs = 180°);
    **abierto 500 µs = 73 mm** (~90° horario, fijo en el código: `US_ABIERTO`, sin comando `A`); **cerrado 1250 µs
    aprieta bien un limón de 51 mm** (`usCerrado`, cambiable con `C`). Franja al arrancar 500–2000 µs.
  - Flasheada la versión con abierto fijo; falta confirmar `a`/`c` en placa.
- **`22-servo-muneca`** (nueva): servo de la muñeca (modelo sin anotar), mismo programa con posiciones `a`/`b` y
  `A`/`B`, señal en **GPIO 19** (canal LEDC 1, para convivir con la pinza), `ServoPWM` por `symlink://` desde 21.
  - Medido: cero **1500 µs**, **90° horario 860 µs** (7,11 µs/°), **90° antihorario 2150 µs** (7,22 µs/°): ~7,2 µs/°,
    probablemente un servo de 270°. Firmware con conversión por lado, `a`/`b` = ±90° y franja 860–2150 al arrancar
    (compila; falta flashearlo y verificarlo).
- Velocidad máxima: el firmware no limita `w`; la pone el servo (MG996R ~350 °/s a 4,8 V, ~430–460 °/s a 6 V).
  Sugerido no pasar de 120–180 °/s (golpe y pico de corriente); para cerrar la pinza 45–90 °/s.
- Commit: el de este cierre (21, 22 y notas).

## 2026-11-06 (tarde) — Pinza y muñeca en la WROOM-32D del brazo (23)

- **Conexiones verificadas:** `recolector_de_frutas/docs/html/todo.html` (lo arma `armar_todo.py`, es del 21/10 22:51,
  posterior a todos sus HTML fuente) coincide con `placa_wroom.html` y con `firmware/brazo/include/pins.h`:
  **apertura de la pinza en GPIO 4, giro J4 (muñeca) en GPIO 14** (pulsa al arrancar); 6 V del buck 3, GND común.
  WROOM en `/dev/ttyUSB0` (CH340 `1a86:7523`).
- **`23-servos-wroom`** (nueva): primero un firmware de identificación (`m <gpio>`: meneo ±150 µs de un servo, el otro
  suelto; EN 23 y los seis PWM de los IBT-2 en LOW). `m 14` movió la muñeca; `m 4` al principio no movió nada
  (tampoco con `p 4 1250` / `p 4 800`); tras revisar el cableado, se movieron los dos.
- Después, **21 y 22 juntos** en 23: `p <cmd>` pinza / `m <cmd>` muñeca, con los comandos y valores de cada prueba
  (struct `Junta` con cero, franja, µs/° por lado y dos posiciones con nombre). Un `p a` dio "comando desconocido"
  (byte invisible al principio de la línea, probablemente): ahora se descartan los bytes no imprimibles y el error
  imprime los bytes en hex.
- **Pinza: brazo del servo ~45° corrido** respecto de 21: el dedo se ve en su cero con **1000 µs**; `p a` (500 µs)
  abre 45° y no 90°. Se probó el cero en 1000 µs (abierto 500 = −45°, cerrado provisorio 750) y, a pedido, se volvió a
  los valores de 21 (cero 1500, abierto 500, cerrado 1250). Para los 90° hay que recalzar el brazo en el estriado
  (~3 dientes): no se puede bajar de 500 µs (tope interno del MG996R). Quedó compilado; flasheo y recalce sin confirmar.
- Commit: el de este cierre (23 y notas).

## 2026-11-06 (noche) — Bumpers de la base en la S3 (24)

- **S3 conectada:** al principio enumeraba (`303a:1001`, `/dev/ttyACM0`) pero esptool y una escritura simple con
  pyserial daban `Write timeout`, también en modo bootloader (BOOT + RST). Se arregló **desenchufando y volviendo a
  enchufar el USB-C**. `esptool flash_id`: ESP32-S3 (QFN56) rev. v0.2, 16 MB de flash, PSRAM 8 MB, MAC
  `94:a9:90:30:24:24`.
- Antes de flashear, el monitor mostraba tramas `~` (0x7E) repetidas: era el firmware micro-ROS viejo buscando al
  agente, no ruido. **La S3 ya no tiene el firmware micro-ROS** (hay que volver a flashear `02`/`05` para usarlo).
- **`24-bumpers-s3`** (nueva): los tres bumpers de la base con los pines de `docs/html/placa_s3.html`: **frente 14,
  izquierdo 21, derecho 39** (NA al GPIO, común a GND, pull-up interno); EN 38 y PWM 4–7 de la tracción en LOW. Misma
  lógica que `18` (lectura cada 1 ms, cambio confirmado con 3 lecturas, rebotes contados, aviso si cambia dos veces en
  < 30 ms). Comandos `s`, `r`, `?`.
  - Probado en placa (lo flasheó el usuario): **los tres responden**, cada uno cambia solo el suyo, 0 rebotes, sin
    avisos; apretadas de 177–274 ms. Salida en `24-bumpers-s3/resultados/bumpers_20261106_195403.txt`.
- **`03-hcsr04`** (nueva, era la carpeta reservada): los tres HC-SR04 de la base con los pines de `firmware/base`:
  **TRIG 10 · 41 · 42, ECHO 11 · 12 · 13** (frente · esq. izq. · esq. der.; divisor 1 k / 2 k en cada ECHO, VCC 5 V).
  `lib/HCSR04` es copia del driver de la base (`recolector_de_frutas/firmware/lib/HCSR04`, commit `b2b5b2d`): ECHO por
  interrupción, uno por vez cada 60 ms. Imprime las tres distancias cada 0,5 s (`sin eco` / `NO RESPONDE`), `e [n]`
  estadística, `p` pausa. Probado en placa (lo flasheó el usuario): **los tres funcionan**; salida sin guardar,
  distancias con cinta sin medir.
- Commits: `5900bb4` (24 y notas) y el de 03.

## 2026-11-06 (noche, 2) — IMU en la base de Arturito (01, 02 con RViz)

- Conexiones contra "Cableado Arturito R2D2" (`docs/html/todo.html`): IMU GY-9250/6500 con VCC a 3V3, GND, **SDA 8,
  SCL 9**, AD0 / NCS / INT / FSYNC / EDA / ECL sueltos (0x68); orientación X al frente, Y a la izquierda, Z arriba.
  Coincide con `01`, `02` y `firmware/base` (no se cambió ningún pin).
- **`01`:** `0 dispositivo(s)` en el bus: el SDA estaba en la bornera **46**, la de al lado del 9 (en la Freenove la
  fila es 18 · 8 · 3 · 46 · 9: el 8 y el 9 no están juntos). Se descartaron 45, 46 y 3 para el SDA (strapping; el 46
  además impide entrar al bootloader con BOOT + RST si queda en alto; alternativa libre: el 40). En el 8: MPU-6500
  (`0x70`), acel. (0,01, 0,02, 1,00) g, gyro (−0,1, −5,0, −0,4) °/s, 26,6 °C; signos verificados por el usuario.
  - `01` ahora repite el escaneo cada 2 s si el IMU no inicializa (antes lo decía una vez antes de abrir el monitor
    y quedaba muda).
- **Puertos:** si se pulsa RST con un monitor abierto, la S3 vuelve como `/dev/ttyACM1` y `pio` (que tiene
  `/dev/ttyACM0` fijo) no la encuentra. Ruta estable:
  `/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_94:A9:90:30:24:24-if00` (con `--upload-port` y `-p`).
  Lectura pasiva con pyserial: a veces no recibe nada del USB nativo aunque el firmware imprima.
- **`02`:** la primera compilación (cortada a mitad) dejó `micro_ros_platformio/build` a medias y el reintento falló
  en `git pull` de `rcutils` ("ramas divergentes": micro-ROS reescribió `jazzy`). Se borró
  `.pio/libdeps/serial/micro_ros_platformio/build` y compiló de cero en 6 min. Nuevos `tools/agente.sh`,
  `tools/ver_imu.sh` e `tools/imu.rviz` (sin probar). **No se llegó a flashear `02` ni a abrir RViz.**
- Se le pasó al usuario la lista completa de pruebas de `24` (A1–A6) y `03` (B1–B10); al cerrar estaba flasheando `03`
  (los comandos con `$S3` fallaron porque la variable no estaba definida en esa terminal).
- Commit: el de este cierre (01, 02/tools y notas).
- Después del cierre: `upload_port` / `monitor_port` de `01`, `02`, `03` y `24` pasan a la ruta by-id de esta S3
  (`pio run -t upload` y `pio device monitor` sin `--upload-port` ni `-p`, aunque vuelva como `ttyACM1`).

## 2026-11-10 — Doble helicoidales en J2 y J3: homing, franja y repetibilidad nuevos (20); se rompió el eje de J1

- **Mecánica:** el usuario cambió los helicoidales simples de J2 y J3 por **doble helicoidales** (misma relación
  15 → 75, en seco). Según él: mucho menos juego y sin ruido. La WROOM tenía el firmware del robot: se flasheó `20`.
- **Homing:** primero cortaba por "sin cuentas" en J3: **el 3V3 del encoder de J3 estaba desconectado**. Después,
  "atasco" / "no avanza con el duty al tope": con menos juego J3 retrocedía mientras J2 todavía bajaba y se empujaban
  por el cuatro barras. Cambios en `20/src/main.cpp`: si J3 arranca en su final de carrera, J2 sube antes 8°
  (`HOMING_PRE_SUBIDA_J2`); J3, al llegar a su flanco, **espera a J2** (etapa 4) y recién entonces retrocede; J2
  retrocede a **+20°** (`HOMING_RETROCESO_J2`; con 10° quedaba contra el borde nuevo), J1 y J3 a +3°;
  `HOMING_Q2_MAX_ARRANQUE` 20 → 25°. Funciona.
- **Franja apagable:** comando `fr 0` / `fr 1` (al reiniciar, prendida) y `joystick.py --sin-franja`, para medir los
  bordes con el joystick sin que frene la franja vieja (con (44, 20) quedaban las tres "frenada": q3 − q2 = −24°).
- **Borde de arriba, re-medido** (`limites_20261110_145545.csv`; J2 quieta, subir el número de J3 hasta que arrastre
  a J2; **todos por arrastre, ninguno por traba**, sin margen): 9,9 → 3,0 · 15,1 → 4,0 · 30,1 → 16,1 · 45,1 → 31,3 ·
  60,2 → 52,0 · 74,6 → 75,1 · 80,1 → 83,4; el punto 0 → 0,5 es estimado. Mucho más bajo que el del 04/11
  (15 → 10,8 · 30 → 27,9 · 45 → 54,2 · 60 → 72,2 · 75 → 82,7). Cargado en `config.h`, `cinematica.py` y
  `trayectoria.py`. `limites_20261110_143013` y `_144703` son intentos anteriores del mismo día.
- **Convención aclarada por el usuario:** cuando el número de J3 sube, el antebrazo **baja** (se estira). En las
  tablas, guiarse por el número de la pantalla, no por "subir / bajar el brazo".
- **Poses y reposo:** con la franja nueva `20 20 14` y `40 30 20` quedaron afuera → repetibilidad con
  `20 20 6`, `40 30 14`, `40 74 70`, `60 74 70`, `20 74 70`; reposo `mv 3 10 5` → **`mv 3 20 5`**. Lista de prueba
  `h "mv 20 20 6" "mv 40 30 14" "mv 3 20 5"` sin cortes (`trayectoria_20261110_150805`). Caminos nuevos sin
  verificar contra la caja con `cinematica.py` (en placa no chocó).
- **Repetibilidad** (10 ciclos + 1 de calentamiento): `repetibilidad_20261110_151950`, peor RP **J1 0,18°, J2 0,13°,
  J3 0,07°** (05/11, engranajes viejos, 30 ciclos: 0,18 / 0,05 / 0,12). J3 mejoró; J2 empeoró en 74°.
- **Freno anticipado de J2:** se probó `tAnticipo` 0,055 → 0,01 s (capturas `trayectoria_20261110_152310` y
  `_152706`): mejoraba las llegadas a 20 / 30° pero la repetibilidad global empeoró (`repetibilidad_20261110_153901`:
  J2 0,16°, J3 0,09°) → **revertido a 0,055 s** y reflasheado. En las capturas J2 tarda ~0,4 s en despegar (~36 %
  de duty) y se atrasa hasta ~2° en el recorrido: ganancias y feedforward siguen siendo los de los engranajes viejos.
- **Borde de abajo (bajar el número de J3 con J2 quieta), a medias.** `limites_20261110_154123.csv`, sin notas
  (no se sabe si fue arrastre, traba o paró el usuario): (45,1; 5,0) → J2 − J3 = 40,1 · (60,1; 10,4) → 49,6 ·
  (75,1; 27,8) → 47,3. Segunda tanda con letra en la nota (T traba, A arrastra, L libre),
  `limites_20261110_155350.csv`: (44,8; 3,7) **L** (J3 llega a su final de carrera sin que pase nada) y (50,3; 7,4)
  "J3 al límite cerca de FC". **Ahí se rompió el eje de J1** y se cortó la sesión: faltan 55–80°.
  `Q2_MENOS_Q3_MAX` (49) y `Q2_MENOS_Q3_DESTINO` (25) quedaron sin tocar.
- Los `*_cortado` de `trayectoria_20261110_13*` y `_14*` y `repetibilidad_20261110_134223_cortado` son los intentos
  con el homing fallando o con poses fuera de la franja nueva.
- Sin commitear a propósito: fotos de `12-j1-base/CERO/` y `17-brazo-joystick/LIMITES/` y `20/20_20_24.mp4`
  (aparecen personas). Se borraron tres archivos vacíos creados por error en `20/` (`15%`, `Sosteniendo`, `Telemetría`).
- `/verificar` antes del cierre: `pio run` de `20` limpio, sin warnings (RAM 7,1 %, flash 25,7 %).
- Commit: el de este cierre.

## 2026-11-10 (noche) — J1 con el eje nuevo; homing en (3, 6, 3); franja medida entera de nuevo (20)

- **J1:** el usuario reemplazó el eje roto por la misma pieza (sin cambios en polea, correa ni final de carrera).
  `h` × 2: flancos J1 +0,000°, J2 −0,089°, J3 −0,097° del cero anterior. `j 1 30 / 60 / 90 / 115 / 3` sin problemas
  (volvió a +3,11°). Repetibilidad corta (`repetibilidad_20261110_212539`, 5 ciclos, J2 todavía en el homing de 17°):
  J1 0,00° (las cinco a la misma cuenta), J2 0,07°, J3 0,17°.
- **Homing, a pedido del usuario** (en `20/include/config.h` y `src/main.cpp`):
  - `HOMING_RETROCESO_J2` 20 → 17 → **6°**, con `HOMING_RETROCESO_J3` nuevo (3°). Queda en **2,8 / 6,0 / 3,2**
    leídos (la pose que el usuario veía en el joystick). Se probó antes J3 en 1°, descartado. El reposo de los
    scripts (`trayectoria.py` `VOLVER`) pasó de `mv 3 20 5` a **`mv 3 17 4`** (sigue ahí).
  - **J2 busca más rápido con cero:** `homingVelRapida` 2 → 5 °/s, `homingZonaLenta` 1,5 → 4° (el flanco sigue a
    1,5 °/s; sin cero no cambia). El usuario pidió también J3 en 18,5–21,7° con J2 en ~20°: fuera de la franja de
    la tarde (que después resultó baja); se quedó en 3°.
  - **J3 ya no espera a que J2 quede firme** para retroceder: arranca cuando J2 pasa `HOMING_RETROCESO_J2 − 1°`
    (`j2DejaLugarAJ3()`). Antes, a veces J2 tardaba en asentarse en 6° y J3 se quedaba muchos segundos apretando su
    final de carrera. Mensajes nuevos: `J3 retrocede (esperó X s ...)` y `J3 soltó su final de carrera (Z s ...)`.
    Tres `h` seguidos, bien (según el usuario).
- **Franja re-medida entera** con `17/tools/joystick.py --placa 20 --sin-franja` (notas `arriba|abajo <J2> T/A/L`):
  - **Borde de arriba** (`limites_20261110_214813`, `_222525`, `_224610`): 5,8 → 8,1 L · 10,6 → 10,3 L ·
    15,1 → 15,4 L · 21,0 → 20,3 L · 30,4 → 32,4 A · 45,2 → 51,9 A · 60,1 → 72,8 **T** · 74,6 → 85,3 T · 79,8 → 90,1 T.
    **Todo lo de la tarde quedó bajo** (p. ej. 15,1 → 4,0, 60,2 → 52,0) y se descartó; arriba de 60 coincide con la
    traba de los engranajes viejos (04/11: 60 → 74,2, 75 → 84,7). Cargado: L con lo alcanzado, A sin margen, T con
    medido − 2°; se dejaron (0; 0,5) estimado y (3,4; 1,05) (traba del homing de la tarde).
  - **Borde de abajo** (`limites_20261110_214813`): J2 se corre sola (A) con J2 − J3 de 20 a 27° desde J2 = 60:
    55,1 → 22,5 · 60,9 → 40,3 · 65,2 → 44,2 · 70,0 → 45,2 · 74,7 → 47,8 · 80,0 → 57,5. J2 = 50 y 55 repetidas: J3
    bajó a 20,2 / 19,8 sin nada (el usuario paró por precaución). **Tabla nueva `FRANJA_ABAJO`** (q2 → q3 mínimo)
    que se suma a las rectas `q2 − 49` (camino) y `q2 − 25` (destinos); (50; 1,0) es la recta, para que no haya
    salto. En el CSV se corrigieron dos notas a pedido: `abajo 55 T` → A y `abajo70A` (J2 en 74,65) → 75.
    Las filas 21:49–21:52 (sin texto) son un primer intento; `limites_20261110_212947` es una foto después del homing.
  - Probado con la franja prendida: J2 65 bajando J3 frena en ~45; J2 74 subiendo J3 frena en **82,3** (traba 85,3).
  - Las dos tablas también en `tools/trayectoria.py` (dibujo), `tools/cinematica.py` (`q3_min_tabla`) y
    `tools/punta.py`.
- **Repetibilidad con todo lo nuevo:** `repetibilidad_20261110_224409` (10 ciclos, franja de abajo nueva, la de
  arriba a medias): J1 **0,13°**, J2 **0,20°** (en 74°), J3 **0,06°**. `repetibilidad_20261110_230137` (5 ciclos,
  franja completa): J1 0,06°, J2 0,20° (ahora en (20, 20)), J3 0,08°. Error fijo 0,05–0,17°, siempre cortas. J2 es la
  peor: ganancias de los engranajes viejos.
- Sin commitear a propósito: lo mismo que a la tarde (fotos con personas y `20_20_24.mp4`).
- Commit: el de este cierre.
- **Después del cierre:** caminos contra la caja con `cinematica.py` (modelo del 05/11). El usuario corrigió la
  altura de los ejes de J2 y J3 sobre la tapa: **165 mm** (`H_HOMBRO`, antes 175). Repetibilidad, lista fija y
  calibración: ≥ 12 cm de la caja (lo más cerca, J2 74 / J3 70 con J1 20–60) y ≥ 19 cm del piso. Grilla de todos los
  destinos que acepta la franja nueva: chocan con la tapa los de J1 ≥ ~67° con J2 ≥ ~66° y J3 ≥ ~68–76°, casi todos
  abiertos por la franja nueva. Sin cambios en el firmware (ver pendientes).
- **J1 real contra encoder** (usuario, a ojo): en el homing (2,8) el brazo apunta exacto al costado y en 86,1 exacto al
  frente. En `cinematica.py`: `q1_real = (q1 − 2,8) · 90 / 83,3` (8 % más que la escala del firmware; el 26/10, también
  a ojo, había dado la polea de 84). Firmware sin cambios. Con eso la caja queda a ≥ 11 cm en los caminos de las listas.
- **Caja con el brazo al frente** (`limites_20261110_230917`, franja prendida, J1 ≈ 83–85 del encoder ≈ frente real):
  (J2 66,2, J3 74,8) muñeca a **2 cm** de la tapa; (70,4; 68,9) a **1 cm**; (73,6; 75,6), (77,6; 84,8) y
  (70,0; 78,2): J3 frenó por la franja con la muñeca **ya por delante del borde** de la caja (más baja que la tapa).
  El modelo acierta la altura con 1–2 mm (más ~6 mm del servo de la muñeca bajo su eje) y el borde de adelante con
  1–2 cm. **La franja sola no protege de la caja.** Regla propuesta (modelo, muñeca ≥ 3 cm): con J1 ≥ ~64, J3 máximo
  66 → 67,9 · 70 → 67,2 · 74 → 70,9 · 78 → 74,3 · 80 → 76,0 (sin límite con J2 ≤ 64); sin implementar.

## 2026-11-11 (madrugada, sigue la sesión del 10/11) — Regla de la caja en el firmware (20)

- **Regla nueva en `20`** (`CAJA_ARRIBA` y `CAJA_J1_MIN` en `config.h`, `rangoCaja()`, `excesoCaja()` y
  `q1Camino` en `main.cpp`): con J1 sobre la caja, J3 máximo según J2 (64 → 73,2 · 66 → 68,2 · 68–69 → 65,0 ·
  70 → 66,2 · 74 → 69,5 · 78 → 72,7 · 80 → 74,2 · 83 → 76,2; la muñeca a ≥ 3 cm de la tapa según el modelo). `mv`
  revisa destino y camino con la J1 más alta del movimiento y rechaza si J3 ya arranca alta; el joystick y `j`: con
  J3 alta, J1 no entra; con J1 sobre la caja, J3 y J2 con tope. Protección: `>> CAJA`, frena las tres. Activa
  también con `fr 0`. `c` muestra la línea de la caja.
- **Prueba con `CAJA_J1_MIN` 64:** J1 86,6 / J2 70,3: J3 frenó en 65,2 con la muñeca a **4 cm** (bien). Pero con J1
  en 63,5 y (J2 68,3, J3 71,7) la muñeca quedó a **1 cm sobre la tapa**, y con J1 en 55,6 y (69,6; 71,3) ya estaba
  en el borde. El modelo acierta la altura (1,3 cm) pero ubica la muñeca ~5 cm más afuera de lo real en esa zona.
  **`CAJA_J1_MIN` → 53,5** (55,6 − 2°). La tabla queda igual (es en la práctica una regla de altura).
- **Tapa en T** (`recolector_de_frutas/docs/TPF R2/Entrega 3/Imágenes/Dimensiones_Base.jpg`): 40 cm de ancho en los
  23 cm de atrás (J1 a **12 cm** del borde derecho, usuario) y 34 cm en los 17 cm de adelante (9 cm). Cargada en
  `cinematica.py` (`sobre_la_tapa`). No explica la diferencia: aun así el modelo deja la muñeca 1–5 cm afuera en la
  pose de J1 63,5. Sospecha: el hombro no está sobre el eje de J1, o el ángulo real de J1 (a recalibrar con video).
- **Poses de repetibilidad:** (40|60|20, 74, 70) → **(40|60|20, 74, 68)**: con J2 74 la regla deja J3 hasta 68,5 y
  el camino de un `mv` se revisa con la J1 más alta. Serie simulada con las reglas del firmware: todos los `mv` OK.
- **Al cierre:** la WROOM tiene la versión con `CAJA_J1_MIN` 64 (probada arriba); la de 53,5 quedó compilada y **sin
  flashear ni probar**. Sin commitear a propósito: fotos de `12/CERO/`, `17/LIMITES/` y `20/20_20_24.mp4`.
- Commits: `0f44950` (hombro a 165 mm, caminos contra la caja; push hecho) y el de este cierre (sin push).

## 2026-11-11 — 20: tapa y marco corregidos, cinemática recalibrada con video, inversa probada con cinta

- **Tapa (`~/Imágenes/brazo/tapa.jpeg`, croquis del usuario):** el frente (ultrasonidos) es la parte **ancha**, 40 cm
  en los 23 cm de adelante; atrás la **angosta**, 34 cm en 17 cm (recortes de 3 cm por lado, las ruedas). J1 a 9 cm del
  borde de atrás y 9 del borde izquierdo angosto (12 de la línea del ancho), 31 del frente. **J1 a la izquierda, el
  mástil a la derecha** (afuera del borde ancho, cerca del frente). `cinematica.py` tenía la T al revés (ancha atrás) y
  el marco **espejado** (J1 a la derecha, 0 hacia +x): ahora x hacia la derecha del robot, J1 real 0 = −x (izquierda),
  90° = frente; tapa: ancha x −120…+280, y +80…+310; angosta x −90…+250, y −90…+80; mástil (300, 240) a ojo (en el
  croquis ~(330, 258), sin medir). Los puntos a la izquierda llevan x negativa (`p -500 30 300`).
- **Video de calibración** (`VID_20261111_115425.mp4`, `~/Vídeos/brazo/`, fuera del repo; captura
  `trayectoria_20261111_115727`, 18 poses con J1 en 3 + reposo, todas firmes, errores J2/J3 ≤ 0,16°, J1 0,23° corto).
  Cámara de frente al robot, marcas amarillas en codo, muñeca, pinza y manivela (HSV 17–32, S ≥ 80, V ≥ 70), seguidas
  a 10 Hz; video = captura − 22,8 s (correlación 0,99). **La cámara quedó inclinada ~8° hacia abajo**: corregida con el
  punto de fuga de las verticales (puerta, pared, mástil; f supuesta 1450 px, 1300–1800 da lo mismo a ±1 mm); sin la
  corrección el codo no queda a radio constante (±4 mm, con ella ±1,7). Hombro = centro del círculo de la manivela (el
  del codo a 3,6 mm); escala por el codo a 350,22 mm. Scripts sueltos en el scratchpad (no versionados).
- **El modelo del 05/11 (juego viejo) ubicaba la punta ~3 cm más afuera y ~1 cm más arriba** (media 30 mm, máx 50):
  explica la muñeca "5 cm afuera" del 11/11 madrugada (no era el hombro corrido). Medidas nuevas: antebrazo 328,6 mm
  (antes 334,8), pinza a (174, 31) mm de la muñeca (antes 178,8 / 29,4), ±2 mm entre poses; brazo
  = 109,0 − 1,029·q2 − 0,093·q3 (residuos ≤ 1,3°). **Modelo nuevo** (`resultados/calibracion_punta_20261111_115727.csv`,
  19 poses): error dejando cada pose afuera **10,4 mm de media, 25 máx**; zona medida q2 10–78, q3 5–75.
- **Inversa con `punta.py` y cinta** (usuario): `p -500 30 300` (50 cm al costado, 30 sobre la tapa) bien;
  `p 0 450 200` (`mv 86.10 40.99 43.33`, al frente, 14 cm delante del borde) **perfecto, alineado con J1**;
  `p -400 400 200` (`mv 44.45 50.75 42.81`, 45°) bien → **la escala de J1 de `cinematica.py` (90° reales por 83,3 del
  encoder) es la correcta**: J1 gira 8 % más que lo que cree el firmware (polea ~78, no 84; contar los dientes).
  Medir lo de adelante desde la línea del borde de atrás o del frente (paralelos al eje x), no desde el eje de J1.
- **La punta no llega sobre la tapa:** lo más cerca de J1 que queda es 36 cm (y bien alta, ~35 cm sobre la tapa), y
  en el rango de J1 (hasta ~121° real) la tapa termina antes. Sobre la tapa solo pasan el brazo y el antebrazo.
- La WROOM tiene la versión con `CAJA_J1_MIN` 53,5 (la captura dice "caja con J1 >= 54°"); la regla no se ejercitó.
- Sin commitear a propósito: fotos de `12/CERO/`, `17/LIMITES/` y `20/20_20_24.mp4` (aparecen personas).
- Commit: el de este cierre (sin push).

## 2026-11-11 (tarde) — 20: pinza y muñeca en el firmware, agarre de frente y tarea automática, velocidad de los mv

- **Dónde dejar el limón** (discusión): la punta no llega sobre la tapa ni abriendo la franja (a 10–20 cm de altura,
  lo más cerca de J1 es 43 cm; +3° de franja, 40,5; el frente está a 31 cm; el borde de arriba desde J2 60 es la
  traba − 2°). Propuesta: boca en voladizo adelante a la derecha (p. ej. (100, 430, 120) o (150, 420, 120), planes
  OK desde el reposo), rampa hacia atrás a un depósito sobre la tapa; nada por debajo del nivel de la tapa (HC-SR04 del
  frente ~5 cm bajo la tapa, bumpers abajo). Sin decidir: el usuario quiere probar primero el agarre.
- **Servos en 20** (`src/servos.cpp`, `include/servos.h`; `pz` / `mn` con los valores de 23; LEDC 6/7 a 50 Hz,
  timer 3; se atienden en `loop()`, no cortan un mv). La pinza no se movía ni con 23: cableado (después anduvo). La
  WROOM volvió como `ttyUSB1`: **23 con el puerto by-id**.
- **Homing cortado por J3 "sin cuentas"** (quedaba en +0,00° después de soltar el final de carrera): **3V3 del encoder
  de J3 suelto** (se movió al intercambiar los conectores de los servos). Reconectado: homing bien.
- **`punta.py`:** `ap x y z [d]` (entrar de frente: J2/J3 a la pose del punto previo con J1 donde está, con la punta a
  ≤ r previo + 2 cm; J1 sola; un mv horizontal hacia afuera con J1 quieta), `ret [d] [dz]` (salir de frente,
  horizontal, dz 0 por pedido del usuario), `tarea [A B]` (planea todo, Enter, recoge, `pz a`, entra a A, `pz 1250`,
  `mn a`, sale, igual a B, `pz a`, sale, `mn 0`, reposo; tiempos por tramo; un reintento si un mv corta por "no quedan
  firmes"). El primer plan barría de costado junto al limón (giraba J1 con el brazo estirado): corregido. Cada mv
  llega desde 2° abajo: la punta sube hasta ~1,3 cm en el medio de la entrada / salida.
- **Primer agarre:** con `pz c` (1250 us) J2 no llegó en la salida de A (quedó 1,15° antes, `MV_ERROR,no quedan
  firmes`); con `pz 1150` el mismo mv llegó (no concluyente: arrancaba más cerca). El usuario quiere el agarre firme:
  `tarea` con 1250 y el reintento. **Ciclo completo OK** con un limón de juguete en un soporte de aro de luz
  (`VID_20261111_142958`, a mano, fuera del repo): limón centrado y profundo entre los dedos, entrada y salida de
  frente, giro de la muñeca con el limón en el soporte (como desprenderlo).
- **Velocidad** (`vel <factor> [aprox J2/J3] [asentamiento s]` en vivo, sin flashear; tiempos de `tarea`):
  `vel 0.5 2 2` (lo de `config.h`) **96,4 s**; `vel 0.75 4 0.5` **79,9 s** pero el reposo pasó de 15,9 a 21,3 s;
  `vel 0.75 2 0.5` **76,4 s** (reposo 10,5 s). Telemetría B → reposo (`trayectoria_20261111_150246`): con
  aproximación a 4 °/s J3 se pasa 0,2–0,3° por encima en 4°, queda fuera de su tolerancia (0,20) y bajando con poco
  duty se traba: el integrador tarda ~11 s en despegarla. A 2 °/s no. Queda **"ir frente a A" en 30 s** (esperable
  ~16): sin diagnosticar.
- Commits: `6901545` (servos, ap / ret / tarea) y el de este cierre (`vel` y tiempos de `tarea`). Sin push.

## 2026-11-11 (noche) — 25-teleop-pi: tracción y brazo desde el celular por ROS 2 + micro-ROS en la Pi

- **Decisión del usuario:** ROS 2 / micro-ROS (no serie directo), carpeta nueva en pruebas, página del celular,
  horizontal y cómoda; tracción + brazo + botones de pinza y muñeca; con la seguridad de la base (bumpers, IMU,
  HC-SR04).
- **20, env `ros`** (`include/capa_ros.h`, `src/capa_ros.cpp`; `EnlaceMicroRos` y el colcon.meta de
  `recolector_de_frutas/firmware` por symlink): `/brazo/comando` (String) entra por el mismo `encolar()` que el
  serial (jv, h, s, x, mv, pz, mn, vel, c); publica `/brazo/estado` (`q=..;e=..;c=..;fc=..;pz=..;mn=..`, 10 Hz) y
  `/brazo/respuesta`; sin agente, "s". `Print *out` (Serial o el buffer de /brazo/respuesta); servos.cpp también.
  `default_envs = brazo`. Primera compilación de micro-ROS: 7 min. **Flasheado en la WROOM desde la Pi** (respaldo
  `~/firmware/respaldo_wroom_20261111.bin`); homing, jv, pinza y muñeca desde la página: OK.
- **`25-teleop-pi`** (`tools/teleop.py` rclpy + http, `tools/teleop.html`, `tools/lanzar.sh` = dos agentes + teleop,
  cierra lo que quedó abierto): /cmd_vel cada 100 ms mientras se toca, /base/comando (armar, desarmar, s, r, sens),
  /brazo/comando; muestra /brazo/estado, /base/estado, /bumpers, /range/*, /imu (roll/pitch), /battery. Página:
  barra arriba (PARAR, Homing, Reposo, Armar base, Desarmar, Rearmar, Sensores), tracción izq., brazo der. (pad J1/J2,
  barra J3), pinza y muñeca al centro; probada a 873 × 330 (Poco X6 Pro horizontal). Arreglos en el día: botones
  cortados (layout), `Rearmar` (la EMERGENCIA de la seta queda trabada hasta `r`), "recto fácil" (desvío < 20 % del
  avance = sin giro), rclpy atrapaba SIGTERM y el teleop viejo quedaba con el 8000 (`os._exit`), **latencia de
  18–25 s** (HTTP/1.0 + 13 pedidos/s sin esperar + Nagle: cola en el navegador) → HTTP/1.1 keep-alive, TCP_NODELAY,
  un pedido en vuelo por joystick (19 ms para 40 pedidos en local; ping al celular 137 ms), rangos "libre"/"sin eco".
- **Base:** primero env `ros` (EMERGENCIA (seta), IMU SIN_DATOS → no rearma); después `ros_motores` (sin IMU y con el
  frente forzado a INFINITY: el "imu=ok" y el frente "libre" de esa prueba no eran reales). Con `ros_motores` las
  ruedas se movieron pero **la izquierda se escapa**: `/odom` con w/v = 4,95 siempre (= 2 / trocha de 0,40 m) → **solo
  cuenta el encoder derecho**; el izquierdo (GPIO 15/16) no cuenta: el PI la lleva a fondo y salta `atasco`. El
  usuario había desconectado / reconectado los encoders de la derecha. HC-SR04 con `03` en la notebook: los tres OK.
- **S3:** después de flashear o de reconectar el USB a veces **no arranca** (ni modo descarga ni datos: esptool "No
  serial data") hasta pulsar RST; vuelve como `ttyACM1` (usar el by-id). El enlace de la base tuvo 4–5 cortes (USB).
  La **Pi se reinició** una vez (18:40) y Tailscale se cortó varias veces (SSH timeout).
- **Al cierre:** la S3 en la notebook con `03-hcsr04`; falta flashearle el `ros` completo (`pio run -e ros -t upload
  --upload-port <by-id>` en `recolector_de_frutas/firmware/base`) y volver a la Pi. Binarios en la Pi:
  `~/firmware/brazo20_ros`, `base_ros_20261111`, `base_ros_motores_20261111`; teleop en `~/scripts/25-teleop-pi`.
- Commit: el de este cierre (sin push).
- **Después del cierre:** la rueda izquierda sin cuentas era **una tierra desconectada** (arreglada por el usuario).
  Sin confirmar todavía con `/odom`.
- **RST de la S3:** el USB nativo (USB-Serial/JTAG) conecta DTR/RTS al reset: abrir o cerrar el puerto o reconectar
  el USB a veces la deja en modo descarga o sin arrancar. `lanzar.sh` ahora la reinicia sola antes del agente
  (esptool `--after watchdog-reset read-mac`; `SIN_RESET_S3=1` lo saltea); para flashear desde la Pi,
  `--after watchdog-reset`. Sin probar (la S3 quedó en la notebook). Commit `894469b`.
- **Plan del 12/11** (en `PENDIENTES.md`): cerrar la base, calibrar la estéreo, detección del limón, cámara → brazo
  (marca en la pinza + `directa`), cero del GPS al final. Commits de la noche: `ecbb798`, `0a13eb6`, `894469b`,
  `5950bc9`, `8002f43` y el de este cierre (sin push).

## 2026-11-12 — 25-teleop-pi: registrador de tensión para la prueba del power bank
- `25-teleop-pi/tools/registrar_tension.sh [segundos]` (copiado a la Pi en `~/scripts/25-teleop-pi/tools/`): CSV
  cada 2 s en `~/logs/prueba_powerbank_real_<fecha>.csv` (EXT5V, potencia de los rieles del PMIC, `throttled`,
  temperatura, carga, MHz); avisa si EXT5V < 4,85 V o `throttled` ≠ `0x0`. Probado 2 s: 5,08 V, `0x0`, 2,4-2,6 W.
- Prueba real (teleop + visión v3 + ESP32 con el power bank) sin hacer; detalle de la v3 en la bitácora de
  `recolector_de_frutas` (12/11). La S3 todavía necesita RST físico con `lanzar.sh` (sin mirar `~/logs/reset_s3.log`).

## 2026-11-12 (noche) — 20-brazo-coordinado: calibración cámara → brazo (preparación)
- Objetivo: la TF `brazo_base -> stereo_camera_link` de `recolector_de_frutas/ros2_ws/src/mision/launch/mision.launch.py`
  con pares limón (visión, marco óptico `camera`) ↔ punta del brazo (`cinematica.py`).
- Herramientas nuevas en `20-brazo-coordinado/tools/`: `medir_limon.py` (en la Pi, con `start_limon.sh`: mediana de
  `/limon/posicion` en N s por punto → `resultados/camara_brazo_<fecha>_camara.csv`); `anotar <punto>` en `punta.py`
  (q y punta → `..._brazo.csv`); `ajuste_camara.py` (cara → centro corriendo el radio sobre el rayo como
  `centro_desde_superficie` de la misión, marco de `cinematica.py` → `brazo_base` = (y, −x, z), Kabsch/SVD, residuo
  por punto y dejando cada uno afuera, y los 6 argumentos componiendo con la rotación fija `stereo_camera_link ->
  camera` de `limon.launch.py`). `--prueba` con una TF sintética y 5 mm de ruido por eje: 8 puntos, 7 mm de residuo
  medio, TF a 16 mm y ~1,5° de la verdadera.
- `punta.py` necesita el env `brazo` (serie): binario único `brazo20_serie.bin` (0x0) para flashear desde la Pi,
  con respaldo antes (la WROOM tiene el env `ros`).
- Sin medir todavía.

## 2026-11-12 (noche) — 20-brazo-coordinado: calibración cámara → brazo (medición)
- WROOM de la Pi: respaldo `~/firmware/respaldo_wroom_20261112.bin` (env `ros`, 4 MB, 197 s) y flasheado
  `brazo20_serie.bin` (env `brazo`) con el esptool 4.8.1 de `~/keepon_env` (`read_flash` / `write_flash`, con guion
  bajo). Herramientas en la Pi: `~/scripts/20-brazo-coordinado/` (para `medir_limon.py`, `source /opt/ros/jazzy/setup.bash`).
- Visión: `start_limon.sh` con el v3 y `calibracion_mastil`. Procedimiento: el brazo lleva el limón agarrado
  (`pz 1250`) con `p`, el usuario lo deja colgado de un arbolito, `anotar Pn`, `pz a`, `ret`, `mv 3 17 4`, la cámara
  mide 10 s (20–28 posiciones de ~45 imágenes, dispersión 0,1–1 mm). 10 puntos, x −400…−650, y 100…400, z 60…180.
- `ret` (10 cm) sale de la franja con el brazo bajo y cerca de J1 (P1, P3, `-400 300 *`): se eligieron puntos con
  salida (`-500 300 60`, `-550 100 80`, …). El usuario puede ubicar el limón hasta ~51–55 cm del piso (z ≤ 180).
- Alturas con cinta (centro del limón, desde el piso): P3 (z 59) 33 · P4 (80) 37 · P6 (80) ~39 · P10 (120) ~40 ·
  P7 (119) 44 · P8, P9 (180) ~51 · P5 (179) 52 · P2 (180) 58,5 (dudosa). Entre z 60 y 180 la cinta da ~18 cm, no 12.
- P5 se anotó en (−509, 254, 179), no en el `p -600 300 180` pedido, y queda a 77 mm del ajuste: **afuera**.
- **Ajuste** (`resultados/camara_brazo_20261112_203642_ajuste.txt`, 9 puntos, radio 30 mm): residuo medio 17,7 mm,
  máx 39 (P3); dejando cada uno afuera 22,9 de media, máx 45,8. TF `brazo_base -> stereo_camera_link`:
  x 0,1944 y −0,2736 z 0,3856 m, roll 0,0422 pitch 0,2425 yaw 1,5794 rad (+2,4° / **+13,9° hacia abajo** / +90,5°:
  mira a la izquierda). A 81 mm de lo estimado a cinta (195, −330, 327). Sin P3 y P4: residuo 10,9, pero la TF
  cambia ~3 cm en z: el resultado depende de qué puntos entran.
- **El brazo sube y baja más de lo que dice `cinematica.py`**: la cámara y la cinta coinciden en que los puntos bajos
  están más abajo y los altos más arriba (rígida + escala en z del brazo: k ≈ 1,26, dejando uno afuera 19 mm en vez
  de 23). Es el límite de la precisión: TF ± ~2 cm mientras el modelo de la punta tenga ese error en z.
- WROOM restaurada al env `ros` con `write_flash 0x0 ~/firmware/respaldo_wroom_20261112.bin` (hash verificado; el agente abre sesión y crea sus publicadores/suscriptores).
- Limón de juguete: ~5 cm de diámetro → ajuste con `--radio 25` (el `_ajuste.txt` quedó con 25): x 0,1961 y −0,2694 z 0,3833 m, roll 0,0425 pitch 0,2415 yaw 1,5810 rad; dejando cada punto afuera 22,3 mm de media, máx 45. La misión tiene que correr con `radio_limon` 0,025. Baseline 100,3 mm corregido en `recolector_de_frutas/vision/entrenamiento_limon` (`8ba48ca`).
- **Prueba de agarre con la visión (12/11 noche):** la WROOM otra vez con el env `brazo` (serie). El usuario cuelga
  el limón de juguete a mano en el arbolito, `medir_limon.py` (`L1`, archivo `camara_brazo_20261112_215749_camara.csv`
  en la Pi), `ajuste_camara.py --sin P5 --radio 25 --limon x y z` → `ap` en `punta.py`. Limones en (−547, 420, 156),
  (−528, 419, 86), (−506, 369, 173), …: **agarró todos los que se le pidieron** (usuario). Cerca de J1 y alto
  (r < ~45 cm) no llega (franja); el `ap` normal de 10 cm necesita r ≳ 50 cm.
- La visión se cayó a mitad de la sesión: el `disparity_node` de la copia de las 19:51 murió (segfault) y había una
  segunda copia de `start_limon.sh` (20:35) sin cámaras. Reiniciada limpia en segundo plano
  (log `~/logs/start_limon_20261112.log`). Ojo: `pkill -f` desde ssh con el patrón en la línea de comandos mata la
  propia sesión ssh: usar un script.
- `punta.py`: `ap` gira J1 primero (con la punta recogida o ≥ 15 cm por encima del objeto, como desde el reposo) y
  después estira hacia el objeto (antes estiraba con J1 en el reposo, hacia la izquierda, donde está el árbol);
  `ret` sin números retrocede lo máximo (hasta 40 cm; 18–25 cm desde los limones lejanos). `tarea` sin cambios.
  Commits `e84bc75`, `adbe76b`.
- Cierre del 12/11: commits del día `afd024e`, `2470135`, `ffa3002`, `b079d6a`, `588572c`, `e84bc75`, `adbe76b`,
  `c05f24f` y el de este cierre; en `recolector_de_frutas`, `8ba48ca` (baseline 100,3 en `entrenar_limon`) y
  `bcc611d` (argumento `radio_limon` en `mision.launch.py`). Sin push. Al cierre: la WROOM de la Pi con el env
  `brazo` (serie) y la visión corriendo en segundo plano en la Pi.
- Después del cierre: WROOM restaurada al env `ros` (`respaldo_wroom_20261112.bin`, hash verificado; `punta.py` cerrado antes).
- Visión apagada en la Pi al cierre (cámaras, disparidad, YOLO, localizador y `medir_limon.py`).
- **Power bank (25, prueba real del 12/11):** 1 h con teleop + visión + ESP32 (14:50–15:50,
  `~/logs/prueba_powerbank_real_20261112_1450.csv` en la Pi): EXT5V 4,96–5,13 V, `throttled` 0x0 siempre, 4 W de
  media y 10,5 W de pico, 61 °C máx: **OK** (usuario). Caño del mástil fijado (usuario).

## 2026-11-13 — 20: comando `agarrar` (visión → brazo automático)
- `punta.py`: `agarrar [s]` / `veragarrar [s]` (en la Pi, con `start_limon.sh` y `source /opt/ros/jazzy/setup.bash`):
  mediana de `/limon/posicion` en 5 s (rclpy; no agarra con < 3 posiciones, dispersión > 10 mm o marco ≠ `camera`) →
  centro con la calibración del 12/11 (`ajuste_camara.cargar_tf`: `camara_brazo_20261112_203642_camara.csv` +
  `..._203659_brazo.csv`, sin P5, radio 25) → planea `pz a`, `ap`, `pz`, `ret` (lo máximo), `mv 3 17 4` → Enter.
  Commits `18c05e1`, `37faaac`, `cc421c1`.
- Pedido del usuario: pinza a **1300 us** (`AGARRAR_PINZA_US`) y agarre **1 cm más abajo** (`AGARRAR_DZ = -10`).
- Primera prueba: agarró y al salir el firmware cortó (`saldría de la franja`): el plan pasaba a 1,6° del borde de
  arriba (punto previo de la aproximación de J2/J3) y con la carga se desvió más. Arreglo: la salida y la vuelta al
  reposo de `agarrar` con **3° de margen** (`MARGEN_SALIDA_CARGA`; retrocede ~8 cm en vez de 10). Después: **funciona**
  (usuario). Un limón a 38 cm del piso no lo agarró (sin la salida de `veragarrar`: probablemente r < 55 o > 70 cm).
- WROOM de la Pi con el env `brazo` (`brazo20_serie.bin`, flasheado desde la Pi con los 12 V apagados; respaldo del
  env `ros` = `respaldo_wroom_20261112.bin`). Visión v3 en segundo plano (`~/logs/start_limon_20261113.log`).

## 2026-11-13 — 26-sim-alcance-arbolito: simulación de la estación de trabajo
- Carpeta nueva (sin placa): `tools/alcance.py` (mapa del agarre con `planear_agarre` de `punta.py` desde el reposo,
  3 direcciones de J1 × r × z, 972 puntos, 15 min → `resultados/mapa_alcance_20261113_161717.csv`) y
  `tools/simular.py` (arbolito como cilindro, cámara con la TF del 12/11 y la zona con disparidad, robot de
  `recolector_de_frutas`: tapa en T, tapa a 23 cm; barrido de dónde parar y de 1–6 paradas alrededor del árbol).
  Alturas del piso → z del modelo con la recta de la cinta del 12/11: piso ≈ 256 + 1,43·z mm.
- Alcance del agarre: limón a **55–70 cm de J1** (horizontal), **~30–66 cm del piso**, casi igual en J1 5/25/45°.
- **Arbolito medido (usuario):** 60 cm de alto, limones a 10–14 cm del tronco, el más bajo a 32 cm y el más alto a
  54 cm del piso. Una parada: 31 %; 2: 61 %; 3: 92 %; **4 (cada 90°): 100 %**. **Parada recomendada:** eje del
  árbol a **70 cm a la izquierda de J1 y 15 cm adelante** (100 %; ≥ 86 % con ±5 cm de error). Figuras
  `resultados/sim_20261113_164405_*`. Commits `e0c2f0e`, `6cecf3a`. Sin validar con el robot.

## 2026-11-13 — GPS en la Pi y plan de navegación; 27-aruco-arbol
- GPS UP501 conectado a la Pi por la UART0 (GPIO 14/15, `/dev/ttyAMA0`, `dtparam=uart0=on`): NMEA a **9600 baud**;
  `ros2 run nmea_navsat_driver nmea_serial_driver --ros-args -p port:=/dev/ttyAMA0 -p baud:=9600 -p frame_id:=gps_link
  -r fix:=/gps/fix` publica `/gps/fix` (sin el remapeo sale como `fix`), `/vel` y `/time_reference`. Adentro:
  `status -1`, 0 satélites (fecha 06/01/1980: arranque en frío).
- Decisión (usuario): un solo arbolito (el profesor acepta), en cualquier lugar del aula; se permiten marcas. GPS solo
  para la rúbrica (±20 m). Navegación: buscar girando con marcas ArUco → acercarse con odometría + giróscopo →
  corregir con la marca y los limones → 4 paradas alrededor del árbol (simulación de `26`).
- `27-aruco-arbol`: `tools/generar_marcas.py` → `resultados/marcas_aruco_4x4_150mm.pdf` (DICT_4X4_50, IDs 0–3, 150 mm,
  vectorial; la primera versión con `imshow` salía corrida en el PDF). OpenCV 4.6 con `aruco` en la notebook y en la
  Pi. Marca de 15 cm: ~50 px a 2 m, ~25 px a 4 m.

## 2026-11-13 (noche) — 27: detector ArUco y calibración de la cámara para la navegación
- `ver_marcas.py` en la Pi (visión con `start_limon.sh`): detecta la marca impresa (15 cm medidos) a 1,6 m apoyada en
  la mesa. La Pi se reinició al bajar el robot al piso (visión relanzada, `~/logs/start_limon_20261113c.log`).
- Con la calibración del brazo (12/11) la marca a 1 m de J1 salía a 88,6 cm y z −121 (15 cm más alta de lo real):
  esa TF compensa con 14° de inclinación el error en z del modelo de la punta; sirve para el agarre, no lejos.
- **Calibración de navegación** (`medir_marca.py` + `ajuste_nav.py`, marca ID 0 en el piso, centro a 22 cm): P1–P6 =
  (−1000 / −1500 / −2000) × (300 / 0) mm. P1 se repitió (la primera vez la marca estaba a ~22 cm adelante, no 30).
  Residuo medio 27 mm, máx 44 (P3, en y); dejando cada uno afuera 36 / 52 mm. Cámara: x 241 y 86 z 344 mm (57,4 cm del
  piso), 6,5° hacia abajo, +3,8° hacia adelante. En vivo en P6: (−2017, −17, −10) contra (−2000, 0, −10).
  `resultados/marca_nav_20261113.csv`, `tf_navegacion.json`.
- Marca ID 0 pegada en la maceta (cara a 16–17 cm del eje del tronco; `--radio-maceta 165`; foto del usuario
  `~/Imágenes/arbol_marcador.jpeg`). Tapa la base del tronco desde el robot, no los limones (32–54 cm). Con
  `ver_marcas.py --tf nav --radio-maceta 165`: maceta a ~2 m → tronco a 218 cm, −1 cm; a ~1 m (a ojo) → cara a 97 cm,
  tronco a 114 cm, +13 adelante ("acercarse 44 cm"). **En la parada (tronco a ~70 cm, a ojo) no la detecta: queda
  cortada abajo** (a ~78 cm de la cámara solo se ve desde ~20 cm del piso; la marca va de ~14 a ~29 cm), como se había
  calculado; el árbol y el limón se ven enteros. Decisión: la marca para lejos (1–4 m) y los últimos ~50 cm con
  odometría + los limones (no subir la marca: taparía los limones bajos y quedaría en el camino de la pinza).
- **Agarre desde la parada (13/11 noche):** maceta con el tronco a ~70 cm a la izquierda de J1 y ~15 cm adelante (a
  ojo), `agarrar` en `punta.py`: **funciona** (usuario). Valida la parada de `26-sim-alcance-arbolito`.

## 2026-11-13 (noche) — 25: base en ROS (S3 con el env `ros`)
- `recolector_de_frutas/firmware/base` env `ros` recompilado (sin cambios desde el 11/11: mismo md5 que
  `~/firmware/base_ros_20261111`), copiado a `~/firmware/base_ros_20261113` y flasheado desde la Pi con
  `~/venvs/esptool/bin/esptool --chip esp32s3 --after watchdog-reset write-flash 0x0 bootloader 0x8000 partitions
  0xe000 boot_app0 0x10000 firmware` (12 V apagados): **arrancó sola, sin RST**. Agente de la base solo
  (`micro_ros_agent serial --dev <by-id de la S3>`, log `~/logs/agente_base.log`), sin el del brazo ni el teleop.
- Con 12 V apagados: `/odom` publica (0, 0), `/battery` 1,85 V (BATERIA_BAJA), HC-SR04 `nan`, seta EMERGENCIA, IMU
  `SIN_DATOS` (`sens`: "IMU: sin responder (revisar SDA 8 / SCL 9)"). `ros2 topic list` mostraba tópicos a medias
  hasta reiniciar el daemon (`ros2 daemon stop/start`).
- Con 12 V: batería 11,24 V; HC-SR04 frente 0,95 · izq 0,98–1,00 · der 0,92 m; bumpers 0 0 0; seta suelta.
  **IMU: era un cable** (el usuario lo revisó): acc (−0,05, 0,09, 1,00) g, roll 5,1°, pitch 2,9°; el firmware la
  volvió a encontrar sin reiniciar. Giróscopo con sesgo (−0,11, −5,06, −0,40) °/s → `cal` (2 s quieto) → (0, 0, 0).
  Estado: `DESARMADA modo=libre seguridad=sin comandos imu=ok`, enlace sin cortes. Falta: pruebas de seguridad con
  las ruedas en el aire, `/odom` andando y el error de la odometría (1 m y 90° con cinta). ¿La calibración del
  giróscopo se guarda al reiniciar? (sin ver).
- **Ruedas en el aire (calce):** `v 0.1 0 2` por `/base/comando` apenas mueve (~1 s y zumbido): con micro-ROS el
  watchdog es de 300 ms (`WD_ROS`, no se puede apagar) y un `v` llega una sola vez → hay que mandar `/cmd_vel`
  continuo. `ros2 topic pub -r 10` tarda ~1–2 s en arrancar en la Pi (los primeros números daban "la mitad").
  `25-teleop-pi/tools/prueba_odom.py` (cmd_vel a 20 Hz + /odom; `recto <m>`, `giro <°>`, `tiempo <v> <w> <s>`; arma
  si hace falta): `tiempo 0.1 0 3` → 30,1 cm, v 0,100 m/s, −0,1°; `tiempo 0 0.5 3` → +86,8°, w 0,502 rad/s. Sentidos
  OK (giro +: izquierda atrás, derecha adelante, visto desde atrás). Encoders de las dos ruedas OK.
- **Enlace:** un corte de la sesión micro-ROS durante un giro (la base se desarma sola al reconectar, por diseño;
  `cortes=1`, la S3 no se reinició) y otro ~14 min antes (con el usuario tocando cables). `pings_fallidos` sube
  (22 → 41). Pendiente: ver si los cortes coinciden con los motores (ruido / alimentación del USB).
- **Odometría en el piso (13/11 noche, `prueba_odom.py`):** `recto 1.0` dos veces → odometría 102,2 / 102,8 cm, cinta
  ~102 cm, desvío ~1° a la derecha (odometría −0,1°): **error < 1 % en distancia**. `giro 90` (0,5 rad/s) → ruedas
  96,5°, cinta ~96° (se pasaba al frenar) → frenado proporcional en el script (K_W 1,5, W_MIN 0,12; recto K_V 1,
  V_MIN 0,03): se pasa < 1°. Con el frenado: ruedas −90,9° / +90,8° / −91,0°, cinta ~87–89°; **giróscopo −88,7°**
  (cinta ~88–89°). Las ruedas sobrestiman ~2° cada 90° (patinan al girar en el lugar). **Decisión (usuario): los giros
  con el giróscopo** (`giro` para con el giróscopo; la distancia con las ruedas). `/imu/data_raw` es best effort:
  suscribirse con `qos_profile_sensor_data`. La Pi se reinició al apagarla (`sudo shutdown` = en 1 min); agente con
  `~/scripts/agente_base.sh` (después de reiniciar, `/odom` tarda ~5 s en aparecer en ROS). La base calibra el
  giróscopo sola al arrancar (gyro ya en 0 antes de `cal`).
- **Ir a la parada** (`27-aruco-arbol/tools/ir_a_parada.py`): mide la marca 3 s (`marcas.py`, calibración de
  navegación), tronco = marca − 165 mm sobre su normal, parada (−700, 150) con la marca de frente; plan girar
  (giróscopo) → avanzar (ruedas) → girar, sobre el centro del eje de las ruedas (80, −5) mm desde J1; marcha atrás
  solo si el giro pasaría de 135°; no se mueve por < 5 cm. `--simular X Y MIRA` verifica la cuenta (7 casos: el
  tronco termina en (−700, 150)). Movimientos en `25-teleop-pi/tools/movimiento.py` (`prueba_odom.py` lo usa).
  Probado sin moverse: marca a (−969, 220), mira −4° → tronco a 113 cm, +23 → "girar 86° izq., avanzar 45 cm,
  girar 90° der.". Scripts de la Pi en el repo (`25-teleop-pi/tools/agente_base.sh`, `vision.sh`, `base.sh`; en la
  Pi en `~/scripts/`): `pgrep -f <patrón>` por ssh se encuentra a sí mismo (falsos "ya corre").
- **Ir a la parada sola (13/11 noche): ver la marca → ir a la parada OK; `agarrar` NO se ejecutó (corregido: primero
  se anotó que había agarrado).** `ir_a_parada.py` con la maceta
  a ~1,1 m (marca en (−968, 221), mira −4°, tronco a 113 cm, +23): girar 86° izq. (giróscopo 86,6°) → avanzar 45 cm
  (44,9) → girar 90° der. (giróscopo 90,1°); en la parada la marca ya no se ve completa. Después `agarrar` en
  `punta.py`: **no se ejecutó** (usuario; sin diagnosticar).
- **PRIMERA RECOLECCIÓN AUTÓNOMA COMPLETA (13/11 noche): `27-aruco-arbol/tools/recolectar.py`** (homing del brazo →
  reposo → marca → ir a la parada → medir el limón → agarrar, con 3 Enter: 12 V apagados, 12 V encendidos, ir).
  Corrido por Claude en la Pi con un FIFO para los Enter (salida en `27-aruco-arbol/resultados/recolectar_20261113_salida.txt`). Marca a (−1410,
  251), mira −2° → tronco a 157 cm, +26 → girar 85° izq. (giróscopo 85,4°) → avanzar 88 cm (88,8) → girar 87° der.
  (87,5°); limón (−611, 241, 152) mm (7 posiciones, 0,7 mm); agarre 54 s (pz a, ir frente 19 s, entrar 6 s, pz 1300,
  salir 13 s, reposo 15 s). **95 s desde que arrancó la base. Agarró el limón** (usuario). `punta.agarrar` y `Vision`
  ahora se pueden usar desde otro programa (nodo propio o ajeno, `confirmar=False`, devuelve True si agarró).

## 2026-11-13 — Cierre
- Hecho en el día (detalle en las entradas de arriba): `agarrar` en `punta.py` (visión → brazo, pinza 1300 us, 1 cm
  más abajo, salida con 3° de margen); simulación de la estación (`26`, 4 paradas = 100 %, parada a 70 / +15 cm);
  GPS en la Pi (`/dev/ttyAMA0`, solo rúbrica); marcas ArUco + calibración de navegación (`27`, ~3 cm a 1–2 m); base
  en ROS (S3 env `ros`, IMU era un cable, odometría: recto < 1 %, giros con el giróscopo); `ir_a_parada.py` y
  **`recolectar.py`: primera recolección autónoma completa (95 s)**.
- Al cierre en la Pi: S3 con el env `ros` de la base; **WROOM con el env `brazo` (serie)** (para la misión en ROS:
  `write_flash 0x0 ~/firmware/respaldo_wroom_20261112.bin`, 12 V apagados); visión (`~/scripts/vision.sh`) y agente
  de la base (`~/scripts/agente_base.sh`) corriendo en segundo plano (no arrancan solos al reiniciar).
- Sin commitear (a propósito): fotos de `12-j1-base/CERO/`, `17-brazo-joystick/LIMITES/` y el video
  `20-brazo-coordinado/20_20_24.mp4` (aparecen personas; repo público).
- Commits: `18c05e1`, `37faaac`, `cc421c1`, `e0c2f0e`, `6cecf3a`, `061cd8c`, `37c69de`, `e1bd277`, `c425f7e`,
  `2e9b3a2`, `ff3c8f6`, `dc027c9`, `2a4c3eb`, `dd2d8f3`, `e1beae0`, `7ee08ee`, `fa36f66`, `3f480e8`, `107f7d2`,
  `9921b2f`, `ba907ec` y el de este cierre. Sin push.

## 2026-11-17 — Teleop afuera con el hotspot del celular, HC-SR04 derecho, recuperación de la IMU
- **Pi en el hotspot del celular** (para salir del lab sin la red FIUNA): perfil `POCO X6 Pro 5G` (ya existía; clave
  `sudo nmcli con modify ... wifi-sec.psk`). La Pi **no veía el hotspot en 2,4 GHz: canal 13 (2472 MHz)** y la Pi no
  tiene país del wifi (solo canales 1–11; `brcmf ... Firmware rejected country setting`). **Con el hotspot en 5 GHz
  (5180 MHz) sí.** Cambio a mano: `sudo nmcli con up "POCO X6 Pro 5G"` (en el lab no cambia sola: ya está en FIUNA;
  afuera se conecta sola; al apagar el hotspot vuelve a FIUNA). IP en el hotspot **10.244.71.243** (puede cambiar);
  con datos móviles Tailscale sigue (`100.116.96.71`). Página: `http://10.244.71.243:8000`. MAC de la Pi
  `2c:cf:67:14:b2:cb`. Hubo cortes de unos minutos (hotspot / datos).
- **Brazo "sin datos" en el teleop: la WROOM tenía el env `brazo` (serie)** del 13/11. Vuelta al env `ros`:
  `esptool --chip esp32 --port /dev/ttyUSB0 --baud 230400 write-flash 0x0 ~/firmware/respaldo_wroom_20261112.bin`.
  Antes probé resetearla desde `lanzar.sh` creyendo que quedaba en modo descarga (equivocado): quedó en `lanzar.sh`
  un pulso en EN (solo RTS, DTR suelto) después de abrir el agente, con la pregunta "¿12 V APAGADOS?" (`n` = no
  resetear; `SIN_RESET_WROOM=1`), para no tener que pulsar RST con la caja cerrada.
- **Seta y "sin eco" con 12 V apagados:** normal (los 5 V de los HC-SR04 y la seta salen de los 12 V); con 12 V,
  `Rearmar` y `Armar base`.
- **HC-SR04 derecho (03):** `nan` en `/range/der` (37/37). Con `03-hcsr04`: `NO RESPONDE` y después `sin eco (>4m)`
  aun con la mano a 10 cm. Probado: cambiar sensores (la falla quedó del lado derecho), sensor fuera del soporte, TRIG
  en GPIO 40 (env `trig40`, con el 5 V / GND de la tira 40), ECHO (salida del divisor) en GPIO 40 (env `echo40`):
  **siempre igual**; con el sensor desenchufado el GPIO 13 está en 0 y quieto (la placa en reposo bien); multímetro
  bien (5 V, GND, ECHO en reposo). Al volver a 42 / 13 marcó **3,3 cm fijo** (responde, pero no mide). Conclusión del
  usuario: **el HC-SR04 está mal** (cambiarlo). Sospecha que no se descartó: el hilo de TRIG del cable (los
  disparos espontáneos dan esa mezcla de `NO RESPONDE` / `sin eco`). 03: comando nuevo **`d [f|i|d] [n]`**
  (diagnóstico en crudo del ECHO: reposo, tiempo de subida, ancho, cambios), envs `trig40` y `echo40`; no se llegó a
  correr el `d` con el sensor malo.
- **Base en el pasto: se trancó con "IMU sin datos"**; en el lab, apagando y prendiendo, volvió. Causa: la seguridad
  frena con > 200 ms sin IMU (bien) y el firmware **no reintentaba la IMU** (solo `begin()` al arrancar): un I2C
  colgado (ruido / tensión con los motores forzando) queda así hasta reiniciar. **`recolector_de_frutas/firmware/base`:
  recuperación** (`recuperarImu()` en el loop): sin muestras > 300 ms libera el bus (9 pulsos en SCL + STOP),
  `Wire.begin` y `imu.begin`, cada 1 s como mucho, conserva el bias; `imu_rec=N` en `/base/estado`. Compila (esp32s3 y
  ros), `test_base` 20/20. Binario en la Pi: `~/firmware/base_ros_20261117_imu/`. **Sin probar en placa** (la S3
  quedó con `base_ros_20261113`).
- **Teleop (25):** botón **"Servos: suaves / RÁPIDOS"** (`pz w 0` + `mn w 0`: salto directo, a la velocidad del
  servo; vuelve con 45); **"Pinza cerrar" manda `pz 1400`** (20 % más que `pz c` = 1250; el firmware no cambió:
  `agarrar` usa 1300). Probado por el usuario: funciona bien. `tools/servos_rapido.py` (abrir → muñeca a / b / 0 →
  cerrar por ROS, sin probar).
- Flasheo de la S3 desde la Pi con el puerto by-id (volvió como `ttyACM1`):
  `S3=/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_94:A9:90:30:24:24-if00`;
  `esptool --chip esp32s3 --port $S3 --after watchdog-reset write-flash 0x0 bootloader.bin 0x8000 partitions.bin
  0xe000 boot_app0.bin 0x10000 firmware.bin`. Monitor: `~/venvs/esptool/bin/python -m serial.tools.miniterm $S3 115200`
  (los `~␀␀…` son los pings de micro-ROS: la S3 tiene el env `ros`). En la Pi: `~/firmware/hcsr04_03`,
  `hcsr04_03_original`, `hcsr04_03_trig40`, `hcsr04_03_echo40`, `base_ros_20261117_imu`.
- Al cierre en la Pi: S3 con `base_ros_20261113`, WROOM con 20 env `ros` (para el teleop; para `recolectar.py` hay que
  volver al env `brazo`: `write-flash 0x10000 ~/firmware/brazo20_serie.bin`), Pi en el hotspot.

## 2026-11-18 — HC-SR04 derecho cambiado; seguridad de la base con motores; recuperación de la IMU probada

- **HC-SR04 derecho:** el usuario lo cambió y los tres funcionan (03 desde la Pi: `~/firmware/hcsr04_03`, que ya trae
  el comando `d`; comprobado con `grep PEGADO firmware.bin`). Sin mediciones con cinta (B4–B9 del 03 siguen
  pendientes; no hacen falta para la recolección: solo el del medio frena la base).
- **S3 con `base_ros_20261117_imu`** (recuperación de la IMU). La Pi se reinició sola una vez (~12:16) y la S3 no se
  conectó al agente ni con RST a mano (el `ttyACM0` no se recreó). Lo que funcionó: `pkill -f micro_ros_agent`;
  `esptool --chip esp32s3 --port $S3 --after watchdog-reset chip-id`; `bash ~/scripts/agente_base.sh`.
- **Atasco de la rueda izquierda (una vez):** la primera `prueba_odom.py tiempo 0.10 0 15` (en el aire) cortó a ~1 s
  con `rueda_izq=atasco`; odometría 5,5 cm y 15,8° (w/v = 5 = 2 / trocha: **solo contaba el encoder derecho**, como el
  11/11). El usuario no tocó nada; con `d 30 30` (lazo abierto) giraron las dos y contaron las dos (2,836 / 2,923
  vueltas, th 1,9°), y `tiempo 0.10 0 8` dio 80,6 cm, 0,100 m/s, sin atasco. Sospecha: falso contacto intermitente del
  encoder izquierdo (GPIO 15/16, amarillo / blanco; azul 5 V, verde GND). Los encoders se alimentan de los 5 V de la
  expansión, que salen de los 12 V: con los 12 V apagados no cuentan.
- **Seguridad con motores (pendiente 4 del 17/11), en el aire salvo el último punto:**
  - Frente (`tools/prueba_frenado.py`, nuevo: avisa en pantalla dónde poner la mano y registra distancia, velocidad y
    `no_avanza`; `25-teleop-pi/resultados/frenado_20261118_123100.csv`): a 0,10 m/s pedidos, 29,2 cm → 0,074 m/s
    (tope 0,077), 27,7 → 0,060 (0,064), 23,5 → 0,025 (0,029), 20–21 → 0; ≤ 20 cm `no_avanza`; al sacar la mano vuelve
    a 0,10 m/s en ~1 s. `no_avanza` se ve con retraso en el CSV (el estado se publica más lento que `/range`).
  - **En el piso**, `prueba_odom.py recto 1.5 0.10` contra una caja a ~1 m: **para a 20 cm justos** (fotos
    `25-teleop-pi/imagenes/frenado_hcsr04_20261118_*.jpeg`). A 0,20 m/s sin probar.
  - Sensor del medio sin eco: no se pudo desconectar (cableado dentro); cubierto por `test_frente_sin_eco_no_deja_avanzar`
    de `test_base`.
  - Bumpers: frente para el avance; izquierdo y derecho cortan el giro (`tiempo 0 0.5 12`). OK.
  - Seta: para y queda en `EMERGENCIA (seta)` al soltarla; `r` por `/base/comando` rearma y vuelve a andar. OK.
  - Vuelco (`tools/ver_inclinacion.py`, nuevo: roll / pitch en vivo con la cuenta del firmware): VUELCO a 25,8–26,6°
    de pitch (~0,5 s, filtro), sigue enclavado al bajarla; `r` rearma. Solo un sentido (roll y pitch usan la misma
    regla, cubierta por el test). Los ~5,6° de roll y pitch en reposo eran un calce bajo la base, no la IMU.
- **Recuperación de la IMU probada en placa** sin abrir la caja: la seta corta los 12 V → los 5 V de la expansión →
  la IMU; mientras estaba apretada el firmware reintentó cada 1 s (`reinicio del bus I2C sin respuesta`, 3 intentos) y
  al soltarla volvió sola: **`imu=ok imu_rec=1`**. Los cambios de `recolector_de_frutas/firmware/base` (recuperación)
  siguen sin commit en ese repo.
- **Enlace USB de la S3:** `cortes` llegó a 3 en la sesión (al apretar / soltar la seta y al mover la base);
  `pings_fallidos` subió a 84. Se reconecta solo pero queda DESARMADA.
- Al cierre en la Pi: S3 con `base_ros_20261117_imu`, agente de la base corriendo; la WROOM sin tocar (env `ros`).
- Rearmar por ROS: `ros2 topic pub --once /base/comando std_msgs/msg/String "data: r"`; respuestas en
  `ros2 topic echo /base/respuesta --field data` (`e` = estado con rpm y vueltas de cada rueda, `odo0`, `d <izq> <der>`
  repetido a 10 Hz = lazo abierto). Scripts de la Pi en `~/scripts/25-teleop-pi/tools/` (no en `~/scripts/`).

## 2026-11-18 (tarde) — frenado a 0,20 m/s; RODEAR (sin probar); pose plegada y canasta del limón

- **Frenado en el piso a 0,20 m/s:** también para a 20 cm (el usuario: "no se pasa").
- **RODEAR (27, sin probar en el robot):** `ir_a_parada.planear_rodeo` (desde la parada, ir con la odometría al punto
  de observación de la cara siguiente: 90° antihorario alrededor del tronco, tronco a 1,1 m / +15 cm de J1, donde la
  marca se ve entera; después `medir_y_planear` corrige como en la primera). Simulado: girar 25° izq., avanzar 1,47 m,
  girar 65° izq.; J1 pasa a ≥ 56 cm del tronco. `ir_a_parada.py --rodear N [--auto S]` (solo la base; `--auto`: sin
  Enter, para correrlo con `nohup` afuera y parar con la seta) y `recolectar.py --paradas N`. Marcas 1–3 pegadas por el
  usuario; `ver_marcas.py` vio la ID 3 a 1,97 m. Visión se lanza con `bash ~/scripts/vision.sh` (desde cualquier
  carpeta). N3 de la guía: detención ✓ (hoy), seguimiento ≈ RODEAR (interpretación nuestra, confirmar con la
  cátedra), evitación reactiva sin hacer.
- **WROOM: `brazo20_serie.bin` es una imagen COMPLETA (0x0)**; la nota de ESTADO decía 0x10000 y quedó en bucle de
  `rst:0x3 (SW_RESET)` (se recuperó con `respaldo_wroom_20261112.bin` en 0x0). `esptool image-info` lo detecta
  (magic 0xff). Imágenes nuevas con `esptool merge-bin` en la Pi.
- **Dónde soltar el limón: canasta sobre la tapa** (foto del usuario, no versionada: aparece una persona). Con
  `cinematica.py`, lo que no dejaba llegar sobre la tapa era el borde de arriba de la franja (no la regla de la caja).
  Con el joystick sin franja (`joystick.py --placa 20 --sin-franja`, ahora en la Pi) llegó bien a (J1 115, J2 45,5,
  J3 82,3), (115; 50,2; 85,3) y (130,1; 46,7; 81,7) (`20/resultados/limites_20261118_*.csv`): en J2 ~45 la franja
  vieja daba 51,9 (arrastre del 10/11). **Firmware 20 (`brazo20_serie_20261118b.bin`, flasheado):** zona plegada
  `SOLTAR_*` (J2 42–51: borde de arriba de la franja 85; J1 hasta 133 (130 con margen; el usuario: no topa) solo con
  J2 en la zona y J3 ≥ 78, y con J1 > 115 J2/J3 no salen de ahí; freno `>> PLEGADO`; `mv` que pase J1 de 115 exige
  plegado al salir y al llegar). J3 propio 101,5 → 125 PROVISORIO (el usuario quería ~120 para más recorrido; no se
  midió: con la canasta no hizo falta).
- **`soltar` (punta.py; recolectar.py lo hace después de cada agarre, `--sin-soltar` no):** reposo → (86, 17, 4) →
  (86; 46,7; 40) → (86; 46,7; 80) → (130; 46,7; 80) → `pz a` → vuelta al revés. Con J3 81,7 el `mv` cortó J3 en 80,94
  por "sin cuentas" (cuatro barras duro cerca del punto muerto, aproximación lenta) → 80. **Probado con limón: cae en
  la canasta y vuelve al reposo.**
- Joystick (17): botones de pinza (abrir / `pz 1400`), muñeca (a / 0 / b) y "Servos: suaves / RÁPIDOS", como el teleop.
- Pendiente: `cinematica.py` sigue con Q1 ≤ 115, Q3 ≤ 98,5 y la franja sin la zona plegada (los planes de `p`/`ap` no
  la usan); medir J3 > 100 en la zona antes de dejar el 125; el env `ros` (teleop) no tiene la pose plegada.
- **Pinza: servo nuevo RDS3218** (20 kg·cm; el MG996R vibraba mucho). Calzado con `pz 0` (1500 µs, brazo del servo
  puesto con el dedo en su cero). El usuario: **abierta `pz a` (500 µs, 90° a fondo), cerrada para el limón 1200**.
  `PINZA_CERRADO_US` 1250 → 1200 (firmware 20, `~/firmware/brazo20_serie_20261118c.bin`, flasheado), `punta.py`
  (agarre 1200 en vez de 1300 / 1250), joystick y teleop "Cerrar" = `pz 1200` (antes 1400). Falta en
  `recolector_de_frutas/firmware/brazo` y en el env `ros` del teleop (le manda `pz 1200` explícito: no hace falta).
- **Homing con la pinza nueva:** J2 quedaba en 6,6–7,1° (pedido 6) con 14–27 % de duty, quieta pero sin quedar firme
  → "no termina de retroceder (15 s)" (tres veces; los ceros sí se tomaban y `mv` andaba). Firmware: si a los 15 s
  llegó a ≤ `HOMING_TOL_SIN_FIRME` (2°), se acepta donde está y sigue (`brazo20_serie_20261118d.bin`). `soltar`
  imprime cuánto tarda (para probar `vel`).
- **Soltar más rápido** (log en la Pi `~/logs/punta_20261118_174203.log`; `punta.py` ahora guarda cada sesión en
  `~/logs/punta_*.log` y el tiempo de cada `mv`): con 4 `mv` a `vel 0.5 2 2` soltaba a los 44,5 s (96,9 s ida y
  vuelta); `vel 0.75 3 0.5`: 29 / 60–66 s; `vel 1 4 0.5`: 71,7 s (peor: más tiempo esperando "firme"). El tiempo se iba
  en la aproximación y la espera de firmes de cada `mv` y en J1 (aceleración topada a 10 °/s²). Firmware: **`mvp`**
  (mv de paso: sin aproximación ni esperar firmes, responde `PASO`), J1 hasta 25 °/s² en los `mvp`
  (`MV_ACEL_MAX_PASO`); `soltar`: `mvp` (100; 46,7; 50) [J1 gira mientras J2/J3 suben] → `mvp` (100; 46,7; 80) →
  `mvp` canasta → `pz a` → `mvp` × 2 → `mv` reposo. Con `vel 1 4 0.5`, 3 veces: **soltado a los 12,5–14,4 s, total
  27,7–29,8 s**, sin cortes; J1 se pasa 0,7° en la canasta. El usuario: "vamos a usar esta velocidad" → por defecto
  `MV_FACTOR_VEL` 1, `VEL_APROX` J2/J3 4 °/s, `ASENTAMIENTO_MS` 500 (`brazo20_serie_20261118g.bin`, sin flashear).
  Falta ver el agarre (`agarrar`) a esta velocidad. El retroceso del homing de J2 ahora acepta ≤ 2° sin firme.

## 2026-11-18 — Cierre
- Hecho en el día (detalle arriba): HC-SR04 derecho cambiado; **seguridad de la base con motores** (frente a 0,10 y
  0,20 m/s, bumpers, seta, vuelco; `prueba_frenado.py`, `ver_inclinacion.py`); **recuperación de la IMU probada** y
  commiteada en `recolector_de_frutas` (`cc96d1f`); RODEAR programado (sin probar); **pose plegada y `soltar` en la
  canasta** (12,5–14 s, 28–30 s ida y vuelta, con `mvp` y velocidad 1); pinza RDS3218 (500 / 1200); homing tolerante.
- Al cierre en la Pi: S3 con `base_ros_20261117_imu`; WROOM con `brazo20_serie_20261118f.bin` (env `brazo`; el `g`,
  con la velocidad nueva por defecto, sin flashear); agente de la base corriendo; visión lanzada (no arranca sola).
- Sin commitear (a propósito): fotos de `12-j1-base/CERO/`, `17-brazo-joystick/LIMITES/`, el video
  `20-brazo-coordinado/20_20_24.mp4` y `~/Imágenes/brazo/Pos_canasta.jpeg` (aparecen personas; repo público).
- Commits: `95c8545`, `7a9990d`, `23d1a69`, `73d2bb9`, `4eef923`, `0acc10c`, `df74329`, `89abf52`, `cd5041c`,
  `acab11d` (con push) y el de este cierre (sin push).

## 2026-11-18 (noche) — Agarre con la visión, desprendimiento, cosecha de varios limones, ajuste fino

- **Cámara derecha no detectada** (solo una `imx708` al arrancar desde hace ~17 arranques): la cinta estaba al
  revés; dada vuelta, las dos (`rpicam-hello --list-cameras`). Sin ella no hay `/limon/posicion` (el detector sí ve).
  La Pi se reinició sola ~16:10 y ~18:04 (además de las 12:16): revisar la alimentación. Lanzar la visión:
  `bash ~/scripts/vision.sh`; `punta.py` necesita `source /opt/ros/jazzy/setup.bash` (si no: "No module named rclpy").
- **Altura de la visión** con 3 limones medidos con cinta (33 / 46 / 51 cm; la visión daba 31,2 / 49,8 / 56,1 cm,
  error de escala): `z = 23,1 + 0,718·z_visión` (modelo; piso ≈ 256 + 1,43·z). La distancia a la cámara la mide bien.
- **Agarre (`punta.py`)**, ajustado probando con el usuario: entrar 2,8 cm más allá del centro (`AGARRAR_ADELANTE`;
  40 era demasiado), 1,25 cm a la izquierda de la entrada, hacia arriba +0,25 cm a 35 cm del piso y +1,25 a 50
  (interpolado); entrada desde 10, 7 o 5 cm y, si no llega por poco, menos honda. **Desprendimiento:** cerrar (1200),
  tirar 2 cm, `mn a` (90°), J1 +5° (arrastra la rama), salir, `mn 0`; servos a máxima velocidad (`pz w 0`). Con carga
  (entrar, tirar, arrastrar, salir) a la mitad de velocidad (`vel 0.5 4 0.5`): a velocidad 1 la salida cortaba ("se
  mueve al revés", "no sigue la trayectoria"). Alcance (modelo): centro del limón a ~48–65 cm de J1 para 33–54 cm de
  altura (más allá, J2 ~80° y menos preciso); a 38 cm de J1 no llega.
- **`agarrar` va directo a la canasta** (sin el reposo); con la salida baja o J2 ≥ 63 sube antes de girar (regla de la
  caja del firmware: rechazó "a la canasta" desde J2 66,5). **`cosechar N`**: mide un limón, lo cosecha, mide el
  siguiente desde la canasta (fuera de la vista); confirma con la visión (si el limón sigue a < 6 cm, no cuenta y
  reintenta, 2 veces); si un movimiento corta por atraso, reintenta (2) y si falla el limón, lleva lo que tenga a la
  canasta y sigue. Firmware `brazo20_serie_20261118h.bin`: `mvp` tolera 10° de atraso. `recolectar.py --limones N`.
  **Primera cosecha de 3: 2 en la canasta (~34 s cada uno: ir 10, entrar 2,5, desprender 3,7, salir 3,5, canasta 9,8)**;
  el tercero (borde de la imagen, a 68 cm, J2 79,6°) lo erró y se recuperó solo. En otra, el tercero en el borde
  derecho de la imagen erró "muy a la derecha" (foto de `/yolo/left/image_annotated`: detección correcta, en el borde).
- **Problemas del planificador encontrados y corregidos:** la salida usaba la zona plegada (J2 50,08 → se pasó a 51,01,
  afuera, J3 74,7: "FRANJA") → la zona solo para la canasta y con 2° de margen; la entrada pasaba a 1° del borde de
  abajo de la franja y J3 lo cruzó 0,5° → `MARGEN_CAMINO` 2. Para salir de un corte por franja: `j <n> <°>` de a una,
  esperando que llegue (un comando nuevo corta el anterior).
- **Ajuste fino** (`ajustar`: la pinza abierta va adonde cree, el usuario la centra con `a± i± s±`, `ok` guarda;
  `ajuste fin`): 9 puntos (`20/resultados/ajuste_20261118.csv`). Dejando uno afuera, solo mejora corregir el costado
  según el lado de la imagen (±2,4 → ±1,6 cm; en el borde derecho ~2,7 cm a la izquierda); adelante (±2,0) y arriba
  (±1,0) empeoraban con más parámetros (sobreajuste) → `ajuste fin` elige el modelo por dirección
  (`ajuste_agarre.json`). Sin probar en una cosecha.
- `punta.py` guarda todo lo que imprime en `~/logs/punta_*.log`. Commits: `ad4a492` … `9c4a72f` (18), sin push.

## 2026-11-19 — Banderín único y BUSCAR (programados, sin probar en el robot)

- Push de los 19 commits del 18/11 (`ad4a492` … `89d7291`).
- **Charla de navegación** (decisiones en `DECISIONES.md`): con una sola marca alcanza (la pose da posición y rumbo;
  el error de rumbo pesa más cuanto más lejos esté del árbol: ~5 cm por metro con 3°, sin medir); guardar los limones
  en el marco del banderín solo para planificar, el agarre con la visión; GPS del celular no sirve para navegar
  (3–5 m afuera, peor adentro). Espacio para la prueba: el robot ocupa un anillo de ~1,8 m de radio alrededor del
  árbol → **mínimo 4 × 4 m, mejor 5 × 5**. Meta: cosecha con navegación el viernes 27/11.
- **`ir_a_parada.py --banderin [JSON] [--arbol DERECHA FRENTE] --buscar`** (`d517f88`): árbol = pos. del banderín +
  frente·normal + derecha·(normal girada 90°), mirando la marca de frente; `parada_lado_deg` elige el lado del árbol
  de la parada 1. BUSCAR: mira 1,5 s, gira 30° a la izquierda (giróscopo), hasta 360°. No va si J1 pasa a < 45 cm del
  banderín o del tronco; rectos de hasta 3 m en tramos de 1,5. RODEAR con banderín: directo a la parada siguiente con
  la odometría (girar 34° izq., avanzar 112 cm, girar 56° izq.; J1 a 48 cm del tronco). Verificado con `--simular`
  (sin ROS) en la notebook y en la Pi (copiado a `~/scripts/27-aruco-arbol`). `banderin.json` con los valores en
  `null`: faltan medirlos.
- El usuario: los "reinicios" de la Pi eran apagados suyos (la powerbank anda bien). Hoy afina `cosechar 3` con el
  ajuste fino (sin registro en esta sesión).

## 2026-11-19 (2) — Resumen ilustrado de las pruebas (PDF)

- **`recolector_de_frutas/docs/resumen_pruebas_20261119.pdf`** (13 págs., para no técnicos): por prueba (00–27) qué
  es, cómo se hizo, qué resultó y qué significa; fotos sin personas (robot de costado, arbolito con la marca, frenado
  frente a la caja), gráficos de 06, 12 y 26 y 7 diagramas propios (partes del robot, flujo de trabajo, sensores de la
  base, brazo, lazo abierto / cerrado, pasos de la cosecha, plan con el banderín). Hecho con reportlab; el script
  quedó fuera del repo (scratchpad de la sesión). Las fotos de `~/Imágenes/brazo` con personas quedaron afuera.
- Movido de `notas/` a `docs/` (= `recolector_de_frutas/docs`) a pedido del usuario y anotado en su `INDICE.md`:
  **sin commitear en `recolector_de_frutas`** (falta confirmar si ese repo es público: lleva fotos del robot).
- 13 y 14: el PDF dice que quedaron preparadas y siguieron en 19/20; 15 y 16: sin valores anotados (si el usuario
  recuerda los resultados, agregarlos a sus README y al PDF).
- **Rehecho en orden de fechas (pedido del usuario: "desde el principio hasta el final"):** 16 págs.; portada (robot,
  arbolito, partes) → cómo se trabajó → **línea de tiempo** (barras de las 7 etapas, 23/09 → 19/11, con "hoy" y la
  demo) y **14 fechas clave** → etapas 1–7 (primeros pasos 23–25/09; motores 25–26/09; primer control 1–13/10;
  articulaciones 17–31/10; brazo completo 31/10–11/11; pinza y sensores 6/11; robot completo y cosecha 11–19/11),
  cada prueba con su fecha; la 20 en dos partes (coordinado 31/10–11/11, agarre y cosecha 12–18/11) → dónde está hoy
  → **lo que falta para la demo** (Fig. 10: estado de cada paso de la corrida; 7 tareas con estado; plan día por día
  19–27/11; riesgos y plan B) → glosario. Fechas sacadas de la bitácora, los README y `git log` por carpeta.


## 2026-11-19 (3) — Tirón hacia arriba, J2 más rápida en el homing, cosechar todos los limones a la vista

- **Correa de J1 salida (mañana):** el brazo quedó plegado (J2 47, J3 80) con J1 desconocido y `h` fallaba ("no
  avanza con el duty al tope", todas en +0,00°: sin 12 V en los drivers). Recuperación: girar la base a mano a ~40°,
  calzar la correa, `zq 40 47 80` (cero estimado), y volver **de a una articulación** (un `mv 40 17 4` lo cortó la
  franja por 0,53°, J3 atrasada): `j 3 30`, `j 2 32`, `j 3 15`, `j 2 18`, `j 3 4`, `h`.
- **Tirón con la rama (pedido del usuario: limones colgados con ramas falsas):** después de cerrar la pinza, **sube
  50 mm y retrocede 50 mm** hacia el robot (`TIRON_ARRIBA_MM`, `TIRON_MM`), después gira la muñeca y arrastra con J1.
  Si no hay plan, prueba subir 30 / 15 / 0 mm y retroceder 50 o 20 (el tirón viejo); avisa "tirón: sube X mm y
  retrocede Y". Comando nuevo `tiron [<atrás> <arriba>]` (0–150 mm). En papel, 3 limones planificaron con el 50/50.
- **Homing: J2 busca a 5 °/s sin cero** (firmware, `Articulacion::homingAcelerar()` + `hm.j2Rapida` en `main.cpp`):
  en cuanto J3 está en su final de carrera, J2 acelera (no traba el cuatro barras); al tocar el flanco rápido se aleja
  y lo toma de nuevo a 1,5 °/s. Imagen `~/firmware/brazo20_serie_20261119.bin` (cargada; vuelta atrás
  `brazo20_serie_20261118h.bin`). Medido: desde el reposo **~22 → 20,5 s** (`HOMING,30286`); sin cero, "juntas",
  desde donde quedó, 33 s. (El número de `HOMING,...` son ms desde el arranque, no la duración.) J3 sigue tardando
  ~10 s en retroceder y quedar firme.
- **Cosechar los que se pueda (`cosechar 4` paraba con "J1 = 0,1° fuera de [3, 115]": el de mayor confianza estaba
  al costado):** `localizador_node.py` (repo `vision_estereo`) publica además **`/limon/todos`** (PoseArray, todos los
  localizados por confianza; `/limon/posicion` sigue igual). `punta.py`: `Vision.medir_todos` agrupa los limones de
  varios cuadros (35 mm), `medir_limones` da la lista; `cosechar` confirma el anterior contra la lista, prueba los
  candidatos por distancia a J1, descarta los sin plan y los que fallan `MAX_INTENTOS` veces, y termina con n o sin
  candidatos ("cosecha: N limones en T s; M descartados"). Sin `/limon/todos` usa `/limon/posicion`.
  Resultados (`~/logs/punta_20261119_122933.log`): `cosechar 4` → **2 limones en 123 s, 3 descartados** (uno a J1 0°,
  otro con J2 85°, otro sin camino libre en la franja); `cosechar 2` → **2 en 178 s** (con un reintento).
- **Reposo más retraído / pose de transporte (pedido, sin hacer):** el usuario quiere el antebrazo recogido (hoy
  `mv 3 17 4` queda en "L", punta a r 479 / z 444 mm del modelo) y, cuando la base se mueve, el brazo lo más recogido y
  asegurado (extendido vibra por la inercia). Con J2 17 la franja deja J3 hasta ~15 (r 413, z 322); J2 24 → J3 22.
  Lo más recogido es la **pose plegada** (J2 46,7 / J3 80, r ~25 cm): en la canasta (J1 130) el firmware la traba (J1
  > 118 solo plegado). Propuesta pasada al usuario para probar de a una: `j 2 46.7`, `j 3 80`, `j 1 130`; volver `j 1
  3`, `j 3 4`, `j 2 17`. **Antes hay que cambiar el homing sin cero** (hoy "juntas": desde el plegado traba el cuatro
  barras): J3 → J2 → J1 en orden; y el homing con cero rechaza J2 > 25.
- Pi: `punta.py` y `localizador_node.py` copiados (respaldos `*.antes_tiron_20261119`, `*.antes_todos_20261119`);
  localizador relanzado con `nohup setsid ros2 run yolo_ros localizador_node --ros-args -p z_min:=0.40 -p
  z_max:=0.95 -p clase:=limon` (log `~/logs/localizador_*.log`).
- Commits: `20` (tirón, `cosechar` con todos, homing J2 rápida) y en `vision_estereo` el `localizador_node.py`.

## 2026-11-20/21 — App Arturito (de Mathias) en `recolector_de_frutas/app`: recolección desde la tablet

- **Origen:** la app Android y el puente de la Pi que hizo Mathias con Codex (carpeta `APLICACION_MATHIAS`, con copias
  viejas de los dos repos, borradas tras comprobar que no tenían cambios propios) pasaron a
  **`recolector_de_frutas/app/`** (`android-app/` Kotlin + Compose, Xiaomi Pad 5; `robot-bridge/` FastAPI en la Pi,
  `127.0.0.1:18006`, perfil `--physical-manual`). SDK Android de línea de comandos en la notebook (`~/Android/Sdk`,
  plataforma 36, build-tools 36.0.0); `./gradlew :app:assembleDebug :app:testDebugUnitTest :app:lintDebug`. Tablet por
  USB: `adb reverse tcp:18006 tcp:18006` + túnel `ssh -N -L 127.0.0.1:18006:127.0.0.1:18006 r2d2@100.116.96.71`; MIUI
  no deja instalar una app nueva por USB (se copia el APK a Descargas), sí actualizar (`adb install -r`).
- **WROOM: firmware micro-ROS actual del 20** (env `ros`, fuente `750ba4c`, `.pio/build/ros/firmware.bin`, SHA-256
  `62695d4a…`, grabado solo `write-flash 0x10000`; respaldo previo `~/arturito-build/20261120/respaldo_wroom_20261120.bin`).
  El candidato que había grabado Mathias el 19/11 era la fuente del **11/11** (el ZIP de GitHub estaba atrasado: sin
  `mvp`, sin pose plegada). Verificado con `mvp 0 0 0` → `J1 sin cero` (el viejo decía "Comando desconocido").
  EN por software desde la Pi (RTS con DTR suelto, como `lanzar.sh`), sin abrir la caja.
- **Visión v4** (`Vision_limones_robot_gabi`, YOLO26n con Optuna, NCNN **fijo a 640**): sin el falso limón gigante sobre
  el panel de metal (v3 0,61–0,66 en 20/20 cuadros; v4 nada) y limón real 0,86–0,97 (v3 0,77); ~2,5–4 img/s (v3 ~4–7).
  `start_limon.sh` acepta `IMGSZ` (commit `5eeffd9` en `vision_estereo`), `25/tools/vision.sh` usa el v4 (`52279f9`).
  Un reinicio dejó trabado `rectify_left` por un segmento de Fast DDS corrupto (`/dev/shm/fastrtps_port7421`, que
  `fastdds shm clean` no detectó): se borró a mano.
- **Pi:** se reiniciaba sola por **bajo voltaje** (13 y 8 "Undervoltage detected!" antes de cada corte) con la
  powerbank; con la **fuente oficial de 27 W**, `throttled=0x0`. `~/arturito-bridge-0.9.0/arrancar_pi.sh` levanta
  agentes, visión y puente.
- **App y puente (19 commits en `recolector_de_frutas`, `b707a8e`…`ac7c6ef`; app 0.8.0 → 0.11.1, puente 64 → 92
  pruebas):** homing con un botón (y si el firmware lo rechaza por la franja, `j 2 6` y reintento); vistas Izquierdo
  (YOLO) · Central (imagen normal + cajas) · Derecho (limones proyectados del estéreo) y video en Misión; vistas e
  imagen del ArUco solo a pedido (puente 66 → 46 % CPU, detector 2,5 → 4 img/s); **cero = pose respecto del limón más
  cercano** (ya no el ArUco); la misión cosecha como `punta.cosechar` (correcciones de `limon_de_cara`, `mvp`,
  velocidad de carga, reintentos), con el limón a **50–55 cm de J1** (si ya está, no se mueve; si no, se acerca en su
  dirección hasta 53,5 cm, nunca retrocede), **agarre 2 cm más arriba** (`GRASP_RAISE_MM`), varios limones seguidos,
  **vuelve al cero por la odometría** (también tras un fallo y con el botón "Volver al cero"); en la parada solo vale
  el limón a < 12 cm de donde se esperaba (el estéreo daba un punto del follaje a 42 cm); planificadores de `punta.py`
  en **otro proceso** (en un hilo el estado de la base "envejecía" > 650 ms y se cortaba la sesión); hacia la canasta,
  con el brazo plegado, solo gira J1 (J3 se cortaba por "sin cuentas" en la zona dura de 80°).
- **Resultados en el robot:** 1 limón recogido y a la canasta, vuelta al cero a 0,9 cm / 4° (~2 min); con 2 limones,
  **1 de 2** (el alto, a 53 cm y ~46 cm del piso, al primer intento; el bajo, ~30 cm del piso, falló dos veces) y
  vuelta al cero. Fallas vistas y resueltas: obstáculo delante (`no_avanza`), cero viejo reutilizado, follaje en el
  estéreo, J3 "sin cuentas" hacia la canasta, latidos de la app de 450 ms, GIL del planificador.

## 2026-11-25 (noche) — 20-brazo-coordinado: TFmini-S (Codex + Claude)
- `67f5d7f`: TFmini-S por UART1 (RX GPIO 13, TX sin pin, 115200) → `/range/lidar_izq` (sensor_msgs/Range, 10 Hz,
  metros, `lidar_izq_link`, NaN si inválido o sin trama válida en 300 ms). Parser en `lib/TFminiS` con 5 pruebas
  `pio test -e native`; `pio run -e brazo -e ros` sin warnings.
- Flasheado en la WROOM desde la Pi (12 V apagados): respaldo completo a 115200 (a 460800 el CH340 corrompe)
  `~/arturito-build/20261125_lidar/respaldo_wroom_20261125.bin`, `write-flash 0x10000 firmware.bin`. Mide ~0,28 m quieto.
- Detalle del uso en Rodear árbol: bitácora de recolector_de_frutas (25–26/11).

## 2026-12-04 — 28-corriente-acs712 (firmware sin el sensor montado) y README del repo

- **Prueba nueva `28-corriente-acs712`** (conexionado de `docs/CONEXIONES.md` § ACS712 y `placa_wroom.html` h-acs, sin
  cambios): servo de apertura (GPIO 4, `ServoPWM` de 21 por `symlink://`) y ACS712 por GPIO 15 (ADC2) con divisor
  10 k / 20 k (×1,5). Driver nuevo `lib/ACS712` (sin `Serial` ni pines, para 20 después). Módulo con serigrafía
  "30A range Current Module" → 66 mV/A (confirmar la línea del chip). Cero al arrancar con el servo suelto (500
  lecturas, 11 dB); cada 20 ms promedio de 64 lecturas **repartidas en el período del servo** → CSV
  `t_ms,grados,mV_crudo,I_A`; mensajes con `#`. `a <grados>` (0 = 1500 µs cerrado, 90 = 500 µs abierto; `pz c` =
  27°), `c`, `s`, `w`, `e`. Protección: |I| > 3 A durante 2 s suelta el servo (MEDIR). `pio run` sin warnings con
  `-Wall -Wextra`.
- `tools/acs712.py grabar` (CSV en `resultados/` con fecha y hora, comandos y mensajes como comentarios `# t_ms=`,
  `--secuencia "a 90; 3; a 0"`) y `graficar` (I y grados vs t, marca los comandos). En la Pi va en
  `~/scripts/28-corriente-acs712/tools/` (`~/venvs/esptool/bin/python`; la Pi no tiene matplotlib).
- **Flasheo en la Pi** (12 V apagados): se detuvieron `vigilar_agentes.sh` (relanza el agente si muere) y el agente
  del brazo; respaldo `~/firmware/28-corriente-acs712/respaldo_wroom_20261204.bin` (`a8b481a0…`, 3:15 a 230400; el
  `0xff` en 0x0 es normal en el ESP32: bootloader en 0x1000 y app en 0x10000 válidos con `image-info`); flasheo
  `write-flash 0x1000 bootloader 0x8000 partitions 0xe000 boot_app0 0x10000 firmware`.
- **Sin el sensor montado** (el usuario lo monta después): cero al arrancar 3157 mV y después el pin flota (~210 mV
  bajando). El aviso de cero fuera de 1400–1950 mV saltó. Abrir el puerto esta vez no reinició la WROOM.
- La 28 **queda cargada** en la WROOM (pedido del usuario) con el agente del brazo y el vigilante detenidos.
- `README.md` en la raíz para GitHub (`fae9525`, push): diagrama del robot (mermaid), etapas de las pruebas, métricas
  principales y 5 imágenes de `resultados/` / `simulaciones/`.

## 2026-12-05 — 28-corriente-acs712: sensor montado, ADC2 / DTR y on/off del agarre

- **Conexionado** con el diagrama `28-corriente-acs712/conexiones.html` (también artifact): bifurcación del 6 V
  antes del sensor (muñeca directo, pinza por IP+ → IP−), GND común, VCC a 5 V, OUT por 10 k / 20 k a GPIO 15.
  Medido: VCC 4,95 V, OUT 2,495 V, GPIO 15 1,72 V.
- La Pi se había reiniciado: el vigilante y el agente del brazo arrancaron solos y tenían `/dev/ttyUSB0`; detenidos.
- **Quieto:** 1647 mV en el pin, σ 1,3 mV (0,03 A). **Vacío** `a 0`: 1,3–1,5 A moviéndose; a 0° el dedo hace tope
  (~10–15°) y queda en 4,5 A → CORTE a los 2 s; corriente negativa → `SIGNO = -1` (flasheado solo `firmware.bin` en
  0x10000). Vacío `a 15`: positiva, 1,35 A, quieta 0,14 A.
- **ADC2 / DTR:** el cero del arranque daba ~2130 mV contra ~1647 reales. Con pyserial y `dtr=False` el pin lee
  2124 mV; con `dtr=True` 1647 (RTS no influye; probado con el puerto abierto, sin reinicios). El multímetro
  marcaba 1,72 V en el pin: es la lectura del ADC2 (GPIO 15, pin de arranque) la que se corre. ADC1 (32–39) está
  todo ocupado; el usuario no quiere mover cables → `c` con el puerto abierto y medir por diferencia.
- **Limón (de utilería)** `a 15`: contacto con el mandado en ~35–28°, trabado 4,5–4,6 A. Probado frenar y aflojar 2°
  al pasar 3,5 A × 60 ms (detectó en 20,3° mandado): seguía trabado, y **el RDS3218 sigue apretando ~2 s después de
  quedarse sin pulsos**. Descartado: el usuario quiere solo un on/off (el limón es de utilería y va con el agarre de
  siempre).
- **`g` on/off:** I abierta 200 ms → cierra a 27° (`pz c`) → +300 ms → I cerrada 200 ms → ΔI. **Sin limón
  `AGARRO NO` 0,01 A; con limón `AGARRO SI` 4,54 A.** CSV y PNG en `28-corriente-acs712/resultados/` (5/12).
- La WROOM sigue con la 28; agente del brazo y vigilante detenidos en la Pi.
- Commit `ca73926` (push). Recomendado seguir en una sesión de `recolector_de_frutas`: on/off en `pz c` del firmware
  del brazo → `/brazo/respuesta`, reintento si no agarró y detección de limón suelto después del tirón (DECISIONES).
- 19:52: WROOM restaurada con `respaldo_wroom_20261204.bin` (`write-flash 0x0`, 66 s a 230400, hash verificado);
  `vigilar_agentes.sh` relanzado y este relanzó el agente del brazo → sesión establecida.
