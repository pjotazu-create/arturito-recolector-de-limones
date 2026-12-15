# 30-prueba-final-pablo-95mm — PRUEBA FINAL DE PABLO: trayectoria y control con el balancín de 95 mm

Prueba **independiente**: no cambia ningún archivo de otra carpeta. Si no funciona, el respaldo es `20-brazo-coordinado`
tal como está (firmware micro-ROS del 4/12, `respaldo_wroom_20261204.bin`). Para volver: flashear ese respaldo.

**Geometría:** pivote del antebrazo de 40 → **95 mm**, balancín de J3 95 mm, biela 350 mm (paralelogramo ~1:1,
análisis del 15/12). Todo lo de 95 mm es **ESTIMADO con el modelo** (error ±1–2,5 cm): esta prueba es justamente la que
lo mide.

| | 40 mm (20, respaldo) | 95 mm (esta carpeta) |
|---|---|---|
| Franja J2/J3 | tabla medida, J3 ≤ ~88° | recta **q3 ≤ 32,3 + 1,182·q2**: ángulo entre brazo y antebrazo ≥ 34,82° (CAD, sin verificar) |
| Borde de abajo | q3 − q2 ≥ −34° + tabla | ninguno (no hay punto muerto) |
| Reposo de los scripts | `mv 3 17 4` | **`mv 3 14 35`** (la punta queda donde quedaba) |
| Canasta | (130, 46,7, 63) | **(130, 5, 36)** atrás y **(90, 5, 36)** al frente; zona plegada J2 3–5, J3 ≥ 30 |
| Homing (finales de carrera) | J2 0, J3 0, retroceso (6, 3) | igual (el codo queda a −120°, antebrazo horizontal) |
| Caja | J1 ≥ 53,5, tabla J2 64–83 | **J1 ≥ 30**, solo limita con J2 ≥ 75 |

## Qué hay

- **Firmware** (`platformio.ini`, `include/`, `src/`, `lib/`): copia del firmware de 20 del 05/12 (controlador, pines,
  comandos y micro-ROS iguales). Solo cambia `include/config.h`, en las líneas marcadas "95 mm": `FRANJA_ARRIBA`,
  `FRANJA_ABAJO`, `Q2_MENOS_Q3_MAX/DESTINO`, `CAJA_J1_MIN`, `CAJA_ARRIBA`, `SOLTAR_Q2_MIN/MAX`, `SOLTAR_Q3_MIN/MAX`.
  Las ganancias y el feedforward de J3 NO se cambiaron. Con el paralelogramo el par de gravedad que ve J3 debería
  bajar, pero **no está medido**: si J3 se pasa, sube sola o no queda firme, ajustar con `ff 3 ...` (ver pendientes).
- **`tools/cinematica95.py`**: cinemática directa e inversa de 95 mm y choques con la caja y el mástil. Los límites, la
  franja, la caja, la zona plegada y la aproximación los **lee de `include/config.h`**: Python aplica las mismas reglas
  que `comandoMv()` (comprobado contra el C++ en 186 745 combinaciones de J1/J2/J3: diferencia 0).
- **`tools/plan_prueba.py`** (notebook o Pi) → `plan.json`: los puntos y la secuencia de `mv`.
- **`tools/correr_prueba.py`** (Pi, ROS 2): ejecuta el plan, registra encoders, LLEGO y el ArUco de la muñeca (ID 11).
- **`tools/analizar_prueba.py`** (notebook o Pi): ruido de la visión, repetibilidad RP y exactitud AP (ISO 9283),
  desplazamiento del marcador, alcance, control (duración, error, sobrepaso, cortes) y trayectorias (RT, desvío).
- **`tools/simulador.py`**: brazo y cámaras simulados (`--simular`) para probar sin el robot.
- `tools/calib_camara_brazo.json`: la TF cámara → brazo del 12/11 (no depende del balancín).
- `PROMPT_VERIFICACION.md`: prompt para que otro modelo revise todo.

## Bloques de la prueba (≈ 63 min, 382 mv con los valores por defecto)

| Bloque | Qué | Por defecto |
|---|---|---|
| R | Ruido de la visión: quieto en P1 | 10 s de fotos |
| A | Repetibilidad + exactitud ISO: 5 puntos de un cubo de 110 mm (centro r 560, 30°, z 155), cada visita **ida y vuelta al reposo** | 1 de calentamiento + 10 ciclos = 50 idas y vueltas; `h` cada 5 ciclos |
| M | Mapa / alcance: r {480, 560, 640} × {15, 30, 45}° × z {100, 170, 240} + 3 al borde del alcance | 27 de 30 con IK |
| T | Trayectorias filmadas: T1 P2→P4 y T2 P3→P5 (las diagonales: mueven **las tres**, J1 ~8°), T3 P2→P3 (solo J1), T4 solo J2 (±4° desde P1) y T5 solo J3 (±5° desde P1) | 10 repeticiones ida y vuelta c/u |
| H | (aparte, `--bloques H`) homing → reposo → P1 (foto), para separar el error del cero | 10 repeticiones |

M: de la grilla de 27 quedan 24 (M07, M12 y M25, r 640 z 100, piden J2 81° > 80) más 3 al borde del alcance.

Para un resultado ISO formal: 30 ciclos (`--ciclos 30`) y el homing aparte: A1 `--bloques RA --ciclos 30
--homing-cada 0` (repetibilidad sin volver a tomar el cero) y A2 `--bloques H` (lo que agrega el homing).

Con 95 mm: P1 (30,6, 66,3, 64,7) · P2 (26,1, 69,7, 77,8) · P3 (35,1, 69,7, 77,8) · P4 (34,4, 65,3, 51,4) ·
P5 (26,7, 65,3, 51,4).

## Orden (con la pieza de 95 mm montada)

1. **Flashear** (12 V APAGADOS, agente del brazo detenido; respaldar antes la flash como dice `CLAUDE.md`):
   en la notebook `pio run -e ros` en esta carpeta; en la Pi
   `~/venvs/esptool/bin/esptool --port /dev/ttyUSB0 write-flash 0x10000 firmware.bin`. Relanzar el agente.
2. **Comprobar a mano** con el joystick o `j`: `h`, `mv 3 14 35` (reposo), y subir J3 despacio con J2 en 20/40/60
   hasta ver dónde traba o arrastra: si queda antes de la recta, **bajar `FRANJA_ARRIBA`** en `include/config.h`
   (Python la lee de ahí; volver a planear y a flashear). Las canastas: `mv 3 5 36`, `mv 108 5 36`, `mv 130 5 36` (y `mv 90 5 36`),
   mirando la distancia al mástil.
3. **Planear** (notebook): `python3 tools/plan_prueba.py --ciclos 1 --tray-rep 1 > plan_verif.json` y
   `python3 tools/plan_prueba.py > plan.json`; copiar la carpeta a `~/scripts/30-prueba-final-pablo-95mm` en la Pi.
4. **Verificación** (Pi, puente de la app PARADO, visión prendida, brazo abajo y recogido, seta a mano):
   `python3 tools/correr_prueba.py plan_verif.json --vel 0.5` (~18 min). Mirar `fotos/`: el ID 11 tiene que verse.
5. **Recalibrar** si hace falta: `python3 tools/analizar_prueba.py ~/pruebas_30/<fecha>`; si el bloque M da errores
   grandes (> 3 cm), ajustar `C2`, `K3`, `L3` de `cinematica95.py` con `analisis/pares_q_marcador.csv`.
6. **La prueba**: `python3 tools/correr_prueba.py plan.json` y `python3 tools/analizar_prueba.py ~/pruebas_30/<fecha>`.

Corte, Ctrl+C, SIGTERM o cualquier error: manda `s` tres veces (se sostienen donde están). Seguir: brazo al reposo
(`mv 3 14 35`) y `--desde N` con el paso que indica el corte (el programa avisa si ese paso no arranca en el reposo).

## Límites del CAD (15/12, SIN VERIFICAR en el robot)

Según SolidWorks, el ángulo entre el brazo (J2) y el antebrazo (J3) va de **34,82°** a **156,5°** (el máximo lo puede
achicar el final de carrera). Antes el código solo pedía ≥ 20°. Con el modelo (ángulo = 180 + a3 − a2):

- **Mínimo 34,82°** → `q3 ≤ 32,334 + 1,1824·q2` (`FRANJA_ARRIBA` en `config.h`; Python la lee de ahí). Es ~19,6° más
  restrictiva que antes. El máximo (156,5°) no limita en el rango de J2.
- **La canasta de antes (130, 44, 98) quedaba en 24,5°: imposible.** Con J1 en 130 el mástil solo deja J2 3–10, y la
  franja nueva deja J3 hasta ~35–38. Canasta nueva **(130, 5, 36)**: ángulo 36,6°; la punta (centro de la pinza)
  queda a **32 cm de J1 y 35 cm sobre la tapa**, la muñeca a ~32 cm. Con J1 en **90** la misma pose (90, 5, 36) deja
  la punta en el mismo radio y altura, al frente. Con el limón (51 mm) colgando de la pinza, **la boca de cada
  canasta tiene que quedar a ~29 cm de la tapa como máximo**.
- Zona plegada (J1 > 108): J2 3–5 y J3 ≥ 30 (antes 43–45 / ≥ 97). La aproximación (2° abajo) queda adentro.
- Reposo (3, 14, 35): 45,3°. Es la pose más cerrada de la prueba: todos los puntos quedan ≥ 10° lejos del mínimo,
  así que la prueba no cambió (mismos 382 mv).
- Nuevo bloque **C** (`--bloques C`): reposo → canasta 130 → canasta 90 → reposo, con foto. En 130 las cámaras no ven
  el marcador: la altura de la pinza ahí hay que medirla con cinta.

**Hay que medirlo:** en el paso 2 del orden, subir J3 despacio con J2 en 5, 20, 40 y 60 y anotar dónde traba. Si el
borde real queda antes de la recta, bajar `FRANJA_ARRIBA`; si queda más arriba, se puede subir, pero nunca más allá
de lo que deje el CAD sin medirlo.

## Revisión del 15/12 (ChatGPT, verificada contra el código)

Cada hallazgo se comprobó en el código antes de tocarlo. Lo corregido:

**Antes de mover el robot (lista A de la revisión)**

| # | Hallazgo | Qué se hizo |
|---|---|---|
| 1 | `HOMING_ERROR` se aceptaba como éxito (`"HOMING_ERROR".startswith("HOMING")`) | Los errores se miran **antes** que las respuestas buenas; el homing espera `HOMING,` exacto; después del `h` se pide un estado **nuevo** y se exigen ceros `111`, la pose de retroceso (3, 6, 3) ± 2,5° y ninguna articulación moviéndose o suelta |
| 2 | Reintentaba "no sigue la trayectoria" y "se mueve al revés" | `--reintentos` por defecto **0**; si se pide, solo repite "no quedan firmes". Validado ≥ 0 |
| 3 | Aborto solo con Ctrl+C | Un único camino de corte para **cualquier** excepción, Ctrl+C y SIGTERM: manda `s` tres veces antes de cerrar ROS. `vel 1` solo se repone al terminar bien |
| 4 | `vel` y `mn 0` sin confirmar | `--vel` limitado a 0,2–1,0 y confirmado con la respuesta `>> mv a ...`; `mn 0` confirmado con `SERVO_LLEGO,muneca,1500` (el simulador mandaba otro nombre). Sin confirmación no arranca |
| 5 | OpenCV 4.6: `DetectorParameters()` segfault | La API nueva solo si existe `ArucoDetector` (≥ 4.7); si no, `DetectorParameters_create()` |
| 6 | `LLEGO` no se comparaba con el mv mandado | 8 campos finitos, `q + e` = objetivo (± 0,02°) y \|e\| ≤ 1°; si no, corte |
| 7 | Python no reproducía la aproximación del firmware | `camino_libre()` hace lo de `comandoMv()`: punto previo 2° abajo en J2/J3, J1 en el mismo sentido, caja con la J1 más alta, `MARGEN_CAMINO`, muestreo con `ceil`, extremos con **todos** los límites (incluida J1) y choques para cualquier J1 del camino |
| 8 | Reposo después del homing agregado sin validar | El homing del plan valida el camino (3, 6, 3) → reposo como cualquier mv y revisa que J2 ≤ 24° antes del `h`. `--desde` revisa el rango, un estado nuevo y el brazo quieto en el reposo |
| 9 | Franja de Python ≠ firmware; caja con J1 desde 53,5 | Recta exacta **q3 ≤ 51,895 + 1,1824·q2** (antes 53 + 1,17·q2: hasta 1,1° más permisiva). `CAJA_J1_MIN` 53,5 → **30** (el modelo ve choques con la tapa desde J1 = 32). La tabla `CAJA_ARRIBA` se revisó cada 0,25°: queda ≥ 3,5° por debajo del primer choque. Python **lee** config.h |
| 10 | Zona plegada permitía acercarse al mástil ((130, 51, 92) a 26 mm del eje) | `SOLTAR_Q2` 42–51 → **43–45** y `SOLTAR_Q3_MIN` 92 → **97**: con J1 hasta 130 el modelo deja ≥ 30 mm al mástil. Python también modela el modo plegado (J1 > 108 solo plegado al salir y al llegar) |
| 11 | Límites de J3 con la geometría nueva | No se puede corregir en el código: es una **medición** (paso 2 del orden) |

Además en el ejecutor: el plan se **vuelve a validar** antes de mover (valores finitos, solo `h` y `mv`, cada camino
con las reglas del firmware) y tiene que haberse hecho con el mismo `config.h` (sha256); otro publicador en
`/brazo/comando` se revisa también después del Enter y antes de cada paso; si una captura no recibe imágenes de
ninguna cámara la prueba se corta, y con 3 capturas seguidas sin ver el marcador también; las imágenes respetan
`step` y rechazan encodings desconocidos; `meta.json` guarda la hora de inicio real. La inversa usa Gauss-Newton
amortiguado con paso limitado (no explota cerca de una singularidad).

**Antes de presentar resultados (lista B)**

| Hallazgo | Qué se hizo |
|---|---|
| Pares estéreo por tiempo de recepción, 60 ms, no 1 a 1 | Por **stamp** de la imagen, 1 a 1, tolerancia 20 ms (`--tol-par`); el informe da el dt medio y máximo |
| PnP derecho con la matriz de la cámara izquierda | Cada cámara con su `P[:, :3]`; sin baseline no se usa el PnP derecho |
| `off_z` y `d_z` no identificables (rango 8 de 9) | Se fija `d_z = 0` y `off_z` absorbe la diferencia; residuos pesados con `--sigma` (2 mm) |
| Calibrar con A si M no alcanza | Eliminado: sin 8 capturas de M no se ajusta y la AP ajustada queda "no disponible". Si hay ≥ 8 estéreo, el ajuste usa solo estéreo (no mezcla PnP) |
| RP del marcador ≠ RP de la punta | Se informan las dos (más la de encoders y la de cada articulación) |
| `control_mm` mezclaba la inversa | `control = FK(q medido) − FK(q objetivo)` e `inversa = FK(q objetivo) − pedido`, por separado |
| RP de orientación | ±3·S por componente alrededor de la rotación media (con det = +1) |
| RT no es la de ISO | Renombrada **RT_arco** (métrica propia); estéreo y PnP por separado; recorridos con huecos > 15 % se descartan; con menos de `--min-rep` repeticiones válidas (def. todas) se marca INSUFICIENTE |
| Bloque H, T4/T5, 30 ciclos | Bloque H (homing aparte), T4 solo J2 y T5 solo J3 con J1 quieta; 30 ciclos con `--ciclos 30` |
| Validaciones | Filas incompletas del CSV, focal ≤ 0, baseline ausente, normalización con norma ~0, `np.interp` con tiempos ordenados y sin repetidos; el análisis sigue (control y T) aunque no haya capturas quietas |

**Lo que NO se cambió y por qué**

- *Watchdog en el firmware para el ejecutor (3.4)*: no hace falta para la seguridad de esta prueba. El firmware no
  encadena movimientos solo: si el programa de la Pi muere, el ESP32 termina **ese** mv (con sus cortes por franja,
  caja, atraso y "sin cuentas") y se queda sosteniendo. Agregarlo cambiaría el protocolo de la placa.
- *Registro del control a 50–100 Hz (8.5)*: el firmware ya tiene la telemetría `t 1` a 50 Hz, pero con micro-ROS se
  descarta; sacarla por ROS cambia la capa de comunicación del firmware. Pendiente como prueba aparte (por USB).
- *RT según ISO con planos normales (6.1)*: no implementada; la métrica se llama RT_arco para no confundir.
- *10 ciclos por defecto*: se dejó así para la vuelta preliminar; el ISO formal es con `--ciclos 30`.

## Segunda revisión (15/12, sobre el commit 204ffc3)

| Hallazgo | Qué se hizo |
|---|---|
| 🔴 El aviso normal del homing ">> Alguna sin cero: bajan juntas..." cortaba la prueba (se buscaba "sin cero" en cualquier línea) | Solo es error el rechazo `J1/J2/J3 sin cero: ...` (al principio de la línea). El simulador ahora manda ese aviso real y el homing pasa |
| Aborto sin confirmar; rclpy con sus manejadores de señales | Después de los tres `s` se espera un estado nuevo: "Parada CONFIRMADA" solo si ninguna sigue en mv u homing; si no, "NO CONFIRMADA: usar la SETA". `rclpy.init` sin manejadores de señales (Ctrl+C y SIGTERM pasan por el corte del programa) |
| Se aceptaba `e = 1` (todavía yendo) | Quieta = e 2, 3 o 4 (llegó, firme, frenada); después del homing espera hasta 5 s a que lo estén |
| El estado inicial se revisaba antes del Enter | Se revisa antes y otra vez después del Enter, con un estado nuevo |
| `--desde` en un paso de homing no exigía el reposo | Solo el homing inicial (paso 0) puede arrancar sin ceros; cualquier otro `--desde` exige el brazo quieto en el reposo con ceros |
| Punto previo de la aproximación fuera de la zona plegada (de (130, 44, 98) a (130, 43, 97) pasa por (130, 41, 95)) | `camino_libre()` lo rechaza: con J1 pasada 108, el punto previo también tiene que estar plegado (el freno continuo del firmware cortaría ahí) |
| Plan sin SHA256 aceptado | Ahora se rechaza: hay que volver a generarlo. El SHA compara el `config.h` local, no el firmware flasheado: flashear siempre desde esta carpeta |
| Lectura de config.h frágil | Además de leerlo, se revisa que los valores tengan sentido (límites, tablas crecientes, zona plegada); si no, no sigue |

## Pendiente de medir en el robot

1. Franja real de J2/J3 con la pieza de 95 mm (joystick o `j`): el mínimo de 34,82° del CAD y el máximo con el final de carrera.
1. Las canastas (130, 5, 36) y (90, 5, 36): altura real de la pinza y distancia al mástil (bloque C + cinta).
2. Límite de J3 (125° PROVISORIO) y el feedforward de J3 (`ff 3 ...`) con la geometría nueva.
3. Que el homing termine en (3, 6, 3) y que J3 no se trabe al retroceder (la lógica del homing es la de 40 mm).
4. La caja con J2 ≥ 75 (el modelo tiene ±1–2,5 cm de error).
5. La versión de OpenCV de la Pi (con 4.6 ahora funciona; confirmarlo en la vuelta de verificación).
6. La calibración cámara-brazo con 3–4 puntos medidos a cinta (referencia independiente del ajuste).

## Probado / sin probar

- Simulador: plan de verificación y plan intermedio (3 ciclos, 3 repeticiones) completos, con el análisis sin errores.
  El desplazamiento del marcador simulado (50, −110, 45) sale (49,9, −109,9, 45,1) (antes, con el ajuste viejo, (53,
  −108, 44)). Con 3 ciclos: RP de la punta 0,5–2,0 mm, AP con el
  desplazamiento ajustado 0,4–1,0 mm (con el previo 3,4–4,2), 171 mv sin cortes ni reintentos. Bloque T (3
  repeticiones): RT_arco estéreo 2,6–6,8 mm y PnP 19–35 mm (por eso no se mezclan). Son números SINTÉTICOS: solo
  prueban que el código mide lo que el simulador puso.
- Cortes probados en el simulador: `HOMING_ERROR`, un `LLEGO` de otro movimiento, "no sigue la trayectoria" con
  `--reintentos 1` (no reintenta), `vel` sin confirmar y una excepción de Python: en todos se manda `s` y se corta.
  Un plan con un destino sobre la caja, un comando no permitido o con otro `config.h` se rechaza sin mover nada.
- Franja, caja y zona plegada de `main.cpp` con este `config.h` compiladas con g++ en la PC y comparadas con Python en
  186 745 puntos (iguales). **El firmware completo no se compiló con PlatformIO** (la red de la sesión no lo deja
  bajar): compilarlo antes de flashear.
- **Nada probado en el robot.**
