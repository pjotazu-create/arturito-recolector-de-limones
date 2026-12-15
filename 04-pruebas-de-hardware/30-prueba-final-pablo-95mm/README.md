# 30-prueba-final-pablo-95mm — PRUEBA FINAL DE PABLO: trayectoria y control con el balancín de 95 mm

Prueba **independiente**: no cambia ningún archivo de otra carpeta. Si no funciona, el respaldo es `20-brazo-coordinado`
tal como está (firmware micro-ROS del 4/12, `respaldo_wroom_20261204.bin`). Para volver: flashear ese respaldo.

**Geometría:** pivote del antebrazo de 40 → **95 mm**, balancín de J3 95 mm, biela 350 mm (paralelogramo ~1:1,
análisis del 15/12). Todo lo de 95 mm es **ESTIMADO con el modelo** (error ±1–2,5 cm): esta prueba es justamente la que
lo mide.

| | 40 mm (20, respaldo) | 95 mm (esta carpeta) |
|---|---|---|
| Franja J2/J3 | tabla medida, J3 ≤ ~88° | recta **q3 ≤ 53 + 1,17·q2** (codo ≥ −160°, μ ≥ 20°) |
| Borde de abajo | q3 − q2 ≥ −34° + tabla | ninguno (no hay punto muerto) |
| Reposo de los scripts | `mv 3 17 4` | **`mv 3 14 35`** (la punta queda donde quedaba) |
| Canasta | (130, 46,7, 63) | **(130, 44, 98)** |
| Homing (finales de carrera) | J2 0, J3 0, retroceso (6, 3) | igual (el codo queda a −120°, antebrazo horizontal) |
| Caja (J1 ≥ 53,5) | tabla J2 64–83 | solo limita con J2 ≥ 75 |

## Qué hay

- **Firmware** (`platformio.ini`, `include/`, `src/`, `lib/`): copia del firmware de 20 del 05/12 (controlador, pines,
  comandos y micro-ROS iguales). Solo cambia `include/config.h`, en las líneas marcadas "95 mm": `FRANJA_ARRIBA`,
  `FRANJA_ABAJO`, `Q2_MENOS_Q3_MAX/DESTINO`, `CAJA_ARRIBA`, `SOLTAR_Q3_MIN/MAX`. Las ganancias y el feedforward de J3
  NO se cambiaron (el peso que ve J3 baja a ~1/4: si J3 se pasa o sube sola, ajustar con `ff 3 ...`).
- **`tools/cinematica95.py`**: cinemática directa e inversa de 95 mm, límites, franja, choques con la caja y el mástil.
- **`tools/plan_prueba.py`** (notebook o Pi) → `plan.json`: los puntos y la secuencia de `mv`.
- **`tools/correr_prueba.py`** (Pi, ROS 2): ejecuta el plan, registra encoders, LLEGO y el ArUco de la muñeca (ID 11).
- **`tools/analizar_prueba.py`** (notebook o Pi): ruido de la visión, repetibilidad RP y exactitud AP (ISO 9283),
  desplazamiento del marcador, alcance, control (duración, error, sobrepaso, cortes) y trayectorias (RT, desvío).
- **`tools/simulador.py`**: brazo y cámaras simulados (`--simular`) para probar sin el robot.
- `tools/calib_camara_brazo.json`: la TF cámara → brazo del 12/11 (no depende del balancín).
- `PROMPT_VERIFICACION.md`: prompt para que otro modelo revise todo.

## Bloques de la prueba (≈ 55 min, 334 mv)

| Bloque | Qué | Por defecto |
|---|---|---|
| R | Ruido de la visión: quieto en P1 | 10 s de fotos |
| A | Repetibilidad + exactitud ISO: 5 puntos de un cubo de 110 mm (centro r 560, 30°, z 155), cada visita **ida y vuelta al reposo** | 1 de calentamiento + 10 ciclos = 50 idas y vueltas; `h` cada 5 ciclos |
| M | Mapa / alcance: r {480, 560, 640} × {15, 30, 45}° × z {100, 170, 240} + 3 al borde del alcance | 27 de 30 con IK |
| T | Trayectorias: P2→P4, P3→P5 (J2+J3) y P2→P3 (solo J1), filmadas | 10 repeticiones ida y vuelta c/u |

Con 95 mm: P1 (30,6, 66,3, 64,7) · P2 (26,1, 69,7, 77,8) · P3 (35,1, 69,7, 77,8) · P4 (34,4, 65,3, 51,4) ·
P5 (26,7, 65,3, 51,4).

## Orden (con la pieza de 95 mm montada)

1. **Flashear** (12 V APAGADOS, agente del brazo detenido; respaldar antes la flash como dice `CLAUDE.md`):
   en la notebook `pio run -e ros` en esta carpeta; en la Pi
   `~/venvs/esptool/bin/esptool --port /dev/ttyUSB0 write-flash 0x10000 firmware.bin`. Relanzar el agente.
2. **Comprobar a mano** con el joystick o `j`: `h`, `mv 3 14 35` (reposo), y subir J3 despacio con J2 en 20/40/60
   hasta ver dónde traba o arrastra: si queda antes de la recta, **bajar `FRANJA_ARRIBA`** y la misma recta en
   `tools/cinematica95.py` (`FRANJA_A`, `FRANJA_B`). La canasta `mv 130 44 98` se prueba sola (pasa por `mv 100 44 98`).
3. **Planear** (notebook): `python3 tools/plan_prueba.py --ciclos 1 --tray-rep 1 > plan_verif.json` y
   `python3 tools/plan_prueba.py > plan.json`; copiar la carpeta a `~/scripts/30-prueba-final-pablo-95mm` en la Pi.
4. **Verificación** (Pi, puente de la app PARADO, visión prendida, brazo abajo y recogido, seta a mano):
   `python3 tools/correr_prueba.py plan_verif.json --vel 0.5` (~18 min). Mirar `fotos/`: el ID 11 tiene que verse.
5. **Recalibrar** si hace falta: `python3 tools/analizar_prueba.py ~/pruebas_30/<fecha>`; si el bloque M da errores
   grandes (> 3 cm), ajustar `C2`, `K3`, `L3` de `cinematica95.py` con `analisis/pares_q_marcador.csv`.
6. **La prueba**: `python3 tools/correr_prueba.py plan.json` y `python3 tools/analizar_prueba.py ~/pruebas_30/<fecha>`.

Corte o Ctrl+C: manda `s` (se sostienen). Seguir: brazo al reposo (`mv 3 14 35`) y `--desde N`.

## Probado / sin probar

- Simulador: corrida completa y análisis sin errores; el desplazamiento del marcador simulado (50, −110, 45) sale
  (53, −108, 44).
- Las funciones de franja/caja/soltar de `main.cpp` con este `config.h` compiladas con g++ en la PC y revisadas en
  (14, 35), (44, 98), (6, 3) y los puntos del cubo. **El firmware completo no se compiló con PlatformIO** (la red de la
  sesión no lo deja bajar): compilarlo antes de flashear.
- **Nada probado en el robot.**
