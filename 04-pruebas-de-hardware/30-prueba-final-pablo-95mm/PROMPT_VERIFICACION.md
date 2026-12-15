# Prompt para verificar la prueba 30 con otro modelo

> 15/12: este prompt se usó para la primera revisión (ChatGPT). Lo que se corrigió está en el README, sección
> "Revisión del 15/12"; la franja ahora es q3 ≤ 51,895 + 1,1824·q2 y Python lee los límites de `include/config.h`.
> Para una segunda revisión, pedir además que verifique esa sección contra el código.

Adjuntar estos archivos de `30-prueba-final-pablo-95mm/` (o el zip de la carpeta): `README.md`, `include/config.h`,
`src/main.cpp`, `tools/cinematica95.py`, `tools/plan_prueba.py`, `tools/correr_prueba.py`, `tools/analizar_prueba.py`,
`tools/simulador.py`, `tools/calib_camara_brazo.json`. Para comparar, también `20-brazo-coordinado/include/config.h`
(el firmware de respaldo, balancín de 40 mm). Después pegar el texto de abajo.

---

Sos un revisor técnico de robótica y software embebido. Revisá a fondo, con espíritu crítico, una prueba de
trayectoria y control para un brazo robótico. No reescribas todo: encontrá errores concretos, decí en qué archivo y
línea están, por qué son un problema y cómo corregirlos. Separá lo que es un error seguro de lo que es una duda.
Respondé en español.

**El robot.** Brazo 3R recolector de limones: J1 base (motor 36GP-555 + correa 18→84), J2 hombro y J3 codo (motores
36-555 139:1 + engranajes doble helicoidales 15→75, encoders Hall, cascada P de posición → PI de velocidad con
feedforward, lazo a 100 Hz en una ESP32-WROOM-32D con micro-ROS Jazzy). J3 mueve el antebrazo por un cuatro barras.
Cambio de geometría que se prueba: pivote del antebrazo de 40 → 95 mm, balancín 95 mm, biela 350 mm (casi un
paralelogramo 1:1). Modelo estimado: brazo a2 = 120,684 − 1,0288·q2 − 0,0934·q3 (°), antebrazo a3 = −(0,851·q3 +
0,133·q2), codo = a3 − a2 ≥ −160° (ángulo de transmisión ≥ 20°) → franja q3 ≤ 53 + 1,17·q2. L2 350,22, L3 328,58,
punta = muñeca + (174, 31) mm, hombro a 165 mm sobre la tapa. Reposo nuevo (3, 14, 35), canasta (130, 44, 98),
homing a los finales de carrera (0, 0) con retroceso (6, 3).

**La prueba.** Un ArUco (DICT_4X4_50, ID 11, 33,6 mm) en el lado derecho de la muñeca, visto por dos cámaras
estéreo (Pi Camera 3 NoIR, 640×480, baseline ~100 mm) en un mástil. `plan_prueba.py` planea 4 bloques: R (ruido de la
visión), A (repetibilidad/exactitud ISO 9283: 5 puntos de un cubo × 10 ciclos, ida y vuelta al reposo, homing cada 5
ciclos), M (mapa de 27 puntos para exactitud y alcance) y T (3 trayectorias × 10 repeticiones filmadas).
`correr_prueba.py` (nodo ROS 2) manda `mv q1 q2 q3` por /brazo/comando, espera `LLEGO,t,q1,q2,q3,e1,e2,e3` en
/brazo/respuesta, registra /brazo/estado a 10 Hz y las esquinas del ArUco. `analizar_prueba.py` calcula PnP y estéreo,
pasa a la base del brazo con la TF del 12/11, ajusta el desplazamiento marcador→muñeca (+ una corrección chica de la
TF) con el bloque M y evalúa con el A, y calcula RP = l̄ + 3·S_l, AP, alcance, métricas de control y RT de trayectorias.

**Revisá en particular:**
1. `include/config.h`: ¿los cambios de 95 mm (FRANJA_ARRIBA, FRANJA_ABAJO con un solo punto, Q2_MENOS_Q3_*,
   CAJA_ARRIBA, SOLTAR_*) son coherentes con cómo los usa `src/main.cpp` (q3MaxTablaArriba, q2MinFranja, q3MinTabla,
   q2MaxTabla, plegado, q3MaxCaja)? ¿Algún borde de interpolación, división por cero o caso con un solo punto que falle?
   ¿Queda algo de la geometría de 40 mm que debería haber cambiado (homing, límites de J3, J1_MAX_NORMAL, feedforward)?
2. `tools/cinematica95.py`: ¿la directa/inversa es coherente con el modelo de arriba? ¿El reposo (3, 14, 35) deja la
   punta a ~375 mm y ~365 mm sobre la tapa, y (0, 0) con el antebrazo horizontal? ¿La franja y los márgenes coinciden
   con el firmware (MARGEN_FRANJA 1°, MARGEN_LIMITE 3°, J3 hasta 125)? ¿`camino_libre` revisa bien el camino del `mv`
   (recta en J2/J3, J1 con su propia duración)?
3. Seguridad de `correr_prueba.py`: cortes (`s` ante MV_ERROR, timeout, Ctrl+C), `--desde` solo desde el reposo, otro
   publicador en /brazo/comando, reintentos, homing. ¿Hay alguna forma de que el brazo haga un movimiento no revisado?
4. Matemática de `analizar_prueba.py`: rectificación (`undistortPoints` con R y P), PnP IPPE_SQUARE (orden de esquinas
   del ArUco), estéreo (disparidad con cx de cada cámara, baseline de P derecha), conversión al marco del brazo
   (CIN, R, t), ajuste Gauss-Newton con priors, separación ajuste (M) / evaluación (A), RP y AP según ISO 9283,
   remuestreo de trayectorias por longitud de arco y RT.
5. Diseño del experimento: ¿5 puntos × 10 ciclos + 27 puntos + 3 trayectorias × 10 alcanza para repetibilidad,
   exactitud, alcance, control y trayectoria? ¿Qué cambiarías (cantidad de ciclos, velocidad, orden, homing)?
6. Cualquier bug de Python (tipos, índices, CSV vacíos, división por cero, OpenCV 4.6 vs 4.7+).

Terminá con una lista priorizada: (a) lo que hay que corregir antes de mover el robot, (b) lo que conviene mejorar,
(c) lo que está bien.
