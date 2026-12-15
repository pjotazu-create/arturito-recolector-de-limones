# 28-corriente-acs712

Corriente del **servo de apertura de la pinza** (RDS3218, GPIO 4) con un módulo **ACS712** en serie con su +, en la
**WROOM-32D del brazo** (en la Pi, `/dev/ttyUSB0`). Al cerrar sobre el limón el servo se traba y la corriente sube:
sirve para confirmar el agarre y para dejar de apretar. Servo con el driver `ServoPWM` de 21 (`symlink://`); el
ACS712 con `lib/ACS712` (sin `Serial` ni pines, para usarlo después en 20). **No** está integrado en 20.

**Para qué (5/12):** un **on/off** "¿agarró el limón?" después de `pz c`, no regular la fuerza. Resultado: sin limón
la corriente cerrada es ~0 A y con limón ~4,5 A (servo trabado) → `g` lo decide por diferencia (ver Resultados).
Diagrama del conexionado paso a paso: `conexiones.html`.

## Conexiones

Las de `docs/CONEXIONES.md` ("Sensor de corriente ACS712") y `docs/html/placa_wroom.html` (sección h-acs):

| Borne del ACS712 | Conexión |
|---|---|
| IP+ | Riel de 6 V (buck 3), alambre grueso |
| IP− | Cable rojo (V+) del servo de apertura. El servo de giro no pasa por el sensor |
| VCC | 5 V (VIN) |
| GND | GND común |
| OUT | 10 kΩ en serie → **GPIO 15**; 20 kΩ de GPIO 15 a GND (2,5 V → 1,67 V). **Sin el divisor no conectar nunca** |

- Módulo con serigrafía "30A range Current Module" → **66 mV/A** (`SENS_MV_POR_A`). Confirmar en el chip:
  `ACS712ELCTR-05B` → 185, `-20A` → 100. Con 30A, un paso del ADC (~0,8 mV en el pin) son ~18 mA.
- GPIO 15 = ADC2 (sin WiFi; acá no hay) y pin de arranque (en alto solo silencia el log del ROM).
- **VCC del ACS712 a 5 V (VIN), no al riel de 6 V**: es ratiométrico (cero = VCC/2, sensibilidad ∝ VCC) y el riel
  cae cuando el servo tira 4,5 A. Medido montado (5/12): VCC 4,95 V, OUT 2,495 V, GPIO 15 1,72 V.
- **⚠ El ADC2 del GPIO 15 lee ~480 mV de más (≈ 11 A) si la línea DTR del CH340 está inactiva** (puerto cerrado,
  arranque, o abierto con `dtr=False`); con DTR activa (pyserial por defecto, `acs712.py`) lee bien. Lo manda DTR,
  no RTS (probado las combinaciones). Por eso **el cero del arranque no vale: mandar `c` con el puerto abierto**, y la
  prueba de agarre mide **por diferencia** (cerrada − abierta), que no depende del cero. Arreglo de fondo (no se hizo:
  el usuario prefiere no cambiar cables): pasar OUT a un pin ADC1 (p. ej. GPIO 33, moviendo el final de J2 al 5).
- El firmware pone el EN 23 de los IBT-2 y sus PWM en LOW: los motores no se usan.

## Firmware

- Al arrancar, con el servo **suelto**, mide el cero: promedio de 500 lecturas en 150 ms (`analogReadMilliVolts`,
  11 dB). Si queda fuera de 1400–1950 mV avisa (`# AVISO cero fuera...`).
- Cada 20 ms (un período del servo, que consume a pulsos) promedia 64 lecturas repartidas en esos 20 ms → línea CSV
  `t_ms,grados,mV_crudo,I_A` (grados = apertura, `nan` si está suelto; mV en el pin;
  `I = SIGNO · (mV − cero) · 1,5 / 66`). Los mensajes empiezan con `#`.
- `SIGNO = -1` (5/12): con el cableado montado la corriente daba negativa al cerrar.
- Protección: si |I| > 3 A durante 2 s, suelta el servo (`# CORTE`). **El RDS3218 sigue apretando ~2 s después de
  quedarse sin pulsos**: el corte real llega a ~4 s.
- **`g` (prueba on/off del agarre):** con la pinza abierta y quieta promedia I 200 ms, cierra a 27° (= `pz c` de 20),
  espera 300 ms, promedia I 200 ms → `# AGARRO SI` si ΔI > 2 A, `NO` si ΔI < 1 A, si no `DUDOSO`.

| Comando | Qué hace |
|---|---|
| `a <grados>` | apertura: 0 = cerrado del todo (1500 µs) … 90 = abierto (500 µs), rampa 45 °/s. El agarre de 20 (`pz c` = 1200 µs) es **27°** |
| `g [grados]` | prueba on/off del agarre (pinza abierta antes; cierra a 27° o `grados`) |
| `c` | recalibrar el cero (servo quieto, mejor suelto) |
| `s` | soltar el servo |
| `w <°/s>` | velocidad de la rampa (0 = salto) |
| `e` / `?` | estado / ayuda |

## Flasheo (WROOM en la Pi)

Con los **12 V apagados**. En la Pi, detener `vigilar_agentes.sh` y el agente del brazo (si no, el vigilante lo
relanza y toma el puerto). Compilar acá (`$PIO run`), copiar `bootloader.bin`, `partitions.bin`, `firmware.bin` y
`boot_app0.bin` a `~/firmware/28-corriente-acs712/` y en la Pi:

```bash
E=~/venvs/esptool/bin/esptool
$E --chip esp32 --port /dev/ttyUSB0 --baud 230400 read-flash 0 0x400000 respaldo_wroom_AAAAMMDD.bin   # ~3 min
$E --chip esp32 --port /dev/ttyUSB0 --baud 230400 write-flash 0x1000 bootloader.bin 0x8000 partitions.bin \
   0xe000 boot_app0.bin 0x10000 firmware.bin
# al terminar, volver al micro-ROS de 20 y relanzar el agente del brazo y el vigilante (o arrancar_pi.sh):
$E --chip esp32 --port /dev/ttyUSB0 --baud 230400 write-flash 0x0 respaldo_wroom_AAAAMMDD.bin
```

Respaldo del 4/12 (micro-ROS de 20; app con checksum y hash válidos):
`~/firmware/28-corriente-acs712/respaldo_wroom_20261204.bin` (`a8b481a0…`). El `0xff` del offset 0 es normal.

## Grabar y graficar

`tools/acs712.py` (en la Pi en `~/scripts/28-corriente-acs712/tools/`, con el pyserial del venv de esptool; la Pi
no tiene matplotlib: graficar en la notebook):

```bash
~/venvs/esptool/bin/python acs712.py grabar --ensayo quieto --segundos 20     # interactivo: a 90, a 0, c, s...
~/venvs/esptool/bin/python acs712.py grabar --ensayo vacio --secuencia "a 90; 3; a 0; 3; s; 1"
python3 tools/acs712.py graficar resultados/acs712_vacio_*.csv                  # PNG al lado del CSV
```

Guarda `resultados/acs712_<ensayo>_AAAAMMDD_HHMMSS.csv`; los comandos enviados y los mensajes `#` quedan como
comentarios `# t_ms=…` y el gráfico los marca. Abrir el puerto puede reiniciar la WROOM: abrirlo con los 12 V
apagados y prenderlos después; con los 12 V prendidos y el servo suelto, `c` recalibra.

## Ensayos

1. **Quieto** (servo suelto, 12 V prendidos): ruido del cero.
2. **Abrir / cerrar en vacío** (`a 90` ↔ `a 0`): pico al arrancar y consumo en movimiento.
3. **Cerrar sobre un limón** hasta trabar (`a 90`, poner el limón, `a 0`).

Si al cerrar la corriente da negativa: `SIGNO = -1` en `main.cpp` (o invertir IP+ / IP−).

## Resultados

| Fecha | Ensayo | Resultado |
|---|---|---|
| 2026-12-04 | Firmware sin el sensor montado | Compila sin warnings, flasheado. Cero al arrancar 3157 mV y después el pin flota (~210 mV bajando): GPIO 15 al aire. El aviso de cero fuera de rango funcionó. `grabar` y `--secuencia` probados |
| 2026-12-05 | Quieto (servo suelto, batería prendida) | 1647 mV en el pin (2470 en el chip); ruido σ 1,3 mV ≈ 0,03 A, picos ±0,14 A. Servo suelto ~0,02 A (`acs712_quieto_20261205_190334`) |
| | Vacío `a 90` ↔ `a 0` | Moviéndose 1,3–1,5 A (picos 2,2 A). **A 0° el dedo hace tope (~10–15°) y queda trabado en 4,5 A** → CORTE a los 2 s. Signo negativo → `SIGNO = -1` (`acs712_vacio_20261205_191045`) |
| | Vacío `a 90` ↔ `a 15` | Signo ya positivo. Cerrando y abriendo 1,35 A de media, picos 2,3 A; quieta en 15° 0,14 A (sin tope) (`acs712_vacio15_20261205_192852`) |
| | Limón (de utilería) `a 90` → `a 15` | Contacto con el mandado en ~35–28° (el dedo real va atrás del mandado); trabado **4,5–4,6 A** plano; al abrir no baja hasta que el mandado pasa ~30° (`acs712_limon_20261205_193109`) |
| | Frenar y aflojar 2° al detectar (descartado) | Detectó (> 3,5 A × 60 ms) con el mandado en 20,3°; aflojado a 22,3° seguía trabado (`acs712_g2_20261205_193545`). No hace falta: el usuario quiere solo el on/off |
| | **On/off `g`** | **Sin limón `AGARRO NO` ΔI = 0,01 A; con limón `AGARRO SI` ΔI = 4,54 A** (`acs712_onoff_vacio_20261205_194137`, `acs712_onoff_limon_20261205_194316`) |

Para 20: después de `pz c`, ΔI = I(cerrada, +300 ms, 200 ms) − I(abierta) → **> 2 A agarró, < 1 A no**. Con el limón el servo queda trabado a ~4,5 A mientras lo lleva (así fue siempre; ahora medido).
