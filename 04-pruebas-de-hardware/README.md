# 🍋 pruebas-esp32 · Robot recolector de limones

Banco de pruebas del robot **Arturito**, un móvil con brazo de 3 articulaciones + pinza que encuentra un limón con
visión estéreo, lo agarra y lo deja en una canasta. Acá se probó **cada sensor y cada motor por separado**, cada uno
en su carpeta con su firmware (PlatformIO), sus scripts y sus mediciones, antes de integrarlos en el robot.

![ESP32](https://img.shields.io/badge/ESP32--S3_%2B_WROOM--32D-E7352C?logo=espressif&logoColor=white)
![PlatformIO](https://img.shields.io/badge/PlatformIO-Arduino_2.0.17-F5822A?logo=platformio&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_%2B_micro--ROS-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-scripts_y_gr%C3%A1ficos-3776AB?logo=python&logoColor=white)
![Pruebas](https://img.shields.io/badge/pruebas-28-2ea44f)

## Cómo está armado el robot

```mermaid
flowchart LR
    APP["📱 App en la tablet<br/>misión: homing → cero → recolectar"] -->|red| PI
    subgraph PI["🧠 Raspberry Pi 5 · ROS 2 Jazzy"]
        VIS["Visión: YOLO + estéreo<br/>posición 3D del limón"]
        PLAN["Planificador del agarre"]
    end
    PI -->|micro-ROS USB| S3
    PI -->|micro-ROS USB| WR
    subgraph S3["ESP32-S3 · base"]
        T["2 motores de tracción + encoders"]
        SEG["IMU · 3 ultrasonidos · bumpers · seta"]
    end
    subgraph WR["ESP32-WROOM · brazo"]
        J["J1 base · J2 hombro · J3 codo<br/>motores DC + encoder + IBT-2"]
        P["Pinza y muñeca (servos)<br/>finales de carrera"]
    end
```

## Del componente suelto al robot

| Etapa | Pruebas | Qué se validó |
|---|---|---|
| 🔌 Sensores sueltos | `01` `03` `04` `18` `24` | IMU, ultrasonidos, GPS, finales de carrera, bumpers |
| 📡 Publicados en ROS 2 | `02` `05` | IMU a 50 Hz y GPS a 1 Hz por micro-ROS |
| ⚙️ Motores en lazo abierto | `06` `07` `08` | Curva duty → rpm, zona muerta, constante de tiempo |
| 🎯 Lazo cerrado por articulación | `10` `12` `13` `14` `19` | Cascada posición → velocidad, con J2 y J3 acopladas |
| 🦾 Brazo coordinado | `17` `20` `21`–`23` | Las 3 articulaciones a 100 Hz, homing, pinza y muñeca |
| 🤖 Robot completo | `25` `26` `27` | Teleop desde el celular, simulación de alcance, marcas ArUco |
| 🔋 En curso | `28` | Corriente de la pinza (ACS712) para detectar el agarre |

## Métricas principales

| | Resultado |
|---|---|
| Motor 36GP-555 (lazo abierto) | 142 rpm máx · zona muerta ~11 % · τ ≈ 74 ms |
| Posición de cada articulación | error ≤ ±0,3° al llegar |
| **Repetibilidad del brazo** (J1 / J2 / J3) | **0,13° / 0,20° / 0,06°** |
| Odometría de la base | < 1 % en recta · ~±1° en giros (con el giróscopo) |
| Seguridad de la base | baja la velocidad desde 50 cm y frena a 20 cm del obstáculo |
| Visión en la Pi | 2,5–4 imágenes/s · estéreo útil de 0,40 a 0,95 m |
| Alcance simulado | 31 % de los limones del árbol desde una sola parada |
| **Recolección completa** | limón a la canasta en ~49 s · vuelta al punto de partida a 0,9 cm / 4° |

## Algunas mediciones

<table>
<tr>
<td width="50%"><img src="10-control-lazo-cerrado/simulaciones/diagrama_control.png" alt="Control en cascada"><br>
<sub><b>Control en cascada</b> de cada articulación: un lazo de posición (P) le pide la velocidad a uno de
velocidad (PI).</sub></td>
<td width="50%"><img src="06-motor-36gp555/resultados/perfil_20260925_175338.png" alt="Perfil del motor"><br>
<sub><b>Motor en lazo abierto</b> (<code>06</code>): escalones de duty y la velocidad que resulta. De acá sale el
modelo del motor.</sub></td>
</tr>
<tr>
<td><img src="10-control-lazo-cerrado/simulaciones/j1/j1_5_comparacion_posicion_sim_vs_real.png" alt="J1 simulado vs real"><br>
<sub><b>J1, simulado vs real</b> (<code>10</code>): escalones de ±20°; el modelo sigue al encoder.</sub></td>
<td><img src="20-brazo-coordinado/resultados/trayectoria_20261105_144744.png" alt="Trayectoria del brazo"><br>
<sub><b>Brazo coordinado</b> (<code>20</code>): J2 y J3 van juntas dentro de la franja permitida por el
mecanismo de cuatro barras; error final < 0,15°.</sub></td>
</tr>
<tr>
<td colspan="2" align="center"><img src="26-sim-alcance-arbolito/resultados/sim_20261113_164405_estacion_3d.png" alt="Simulación de alcance" width="65%"><br>
<sub><b>Simulación de alcance</b> (<code>26</code>): en verde, los limones que el brazo agarra y la cámara ve
desde esa parada.</sub></td>
</tr>
</table>

## 🎬 Videos

Todas las pruebas filmadas están en el [canal de YouTube](https://www.youtube.com/@hectordejesusvelazquezojed6437/playlists),
una lista por entrega. Tocá una miniatura para abrir la lista.

<table>
<tr>
<td width="33%" align="center"><a href="https://www.youtube.com/playlist?list=PLWtzqMv9awVo"><img src="https://i.ytimg.com/vi/RdY4UUS9w7Y/hqdefault.jpg" alt="Entrega 5 Robótica 1"></a><br><sub><b>Robótica 1 · Entrega 5</b></sub></td>
<td width="33%" align="center"><a href="https://www.youtube.com/playlist?list=PLQCLakFxinI0"><img src="https://i.ytimg.com/vi/N8ZAt2xnw8k/hqdefault.jpg" alt="Entrega 6 Robótica 1"></a><br><sub><b>Robótica 1 · Entrega 6</b></sub></td>
<td width="33%" align="center"><a href="https://www.youtube.com/playlist?list=PLCqFYF4AEA5M"><img src="https://i.ytimg.com/vi/bvTBD7E0DD0/hqdefault.jpg" alt="Entrega 8 Robótica 1"></a><br><sub><b>Robótica 1 · Entrega 8</b></sub></td>
</tr>
<tr>
<td align="center"><a href="https://www.youtube.com/playlist?list=PLfR0IEEcg7ws"><img src="https://i.ytimg.com/vi/G4drQcdQL2o/hqdefault.jpg" alt="Entrega 9 Robótica 1"></a><br><sub><b>Robótica 1 · Entrega 9</b></sub></td>
<td align="center"><a href="https://www.youtube.com/playlist?list=PLa3OAG4TCwaY"><img src="https://i.ytimg.com/vi/UKhHBwPL9gA/hqdefault.jpg" alt="Entrega 1 Robótica 2"></a><br><sub><b>Robótica 2 · Entrega 1</b></sub></td>
<td align="center"><a href="https://www.youtube.com/playlist?list=PLUWFQWl_KQVU"><img src="https://i.ytimg.com/vi/9pYp3Bza95c/hqdefault.jpg" alt="Entrega 7 Robótica 2"></a><br><sub><b>Robótica 2 · Entrega 7</b></sub></td>
</tr>
</table>

## Cómo está organizado

```
NN-<tipo>-<modelo>/          una prueba = un proyecto PlatformIO
├── src/main.cpp             programa de prueba (comandos por el monitor serie)
├── include/pins.h           los GPIO, en un solo lugar
├── lib/<Driver>/            driver reutilizable (otras pruebas lo enlazan, no lo copian)
├── tools/                   scripts de PC en Python: grabar CSV y graficar
├── resultados/              CSV y PNG con fecha y hora
└── README.md                conexiones, cómo probar y resultados
notas/                       estado, bitácora, decisiones y pendientes
```

```bash
cd 06-motor-36gp555
pio run -t upload && pio device monitor     # 115200 baudios
```

El firmware final del robot está en otro repositorio (`recolector_de_frutas`). Este repo guarda el camino: cada
prueba con sus mediciones.
