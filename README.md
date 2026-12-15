# 🍋 Arturito R2D2 · Robot móvil recolector de limones

Proyecto final de **Robótica I** (el brazo, robot v1) y **Robótica II** (el robot móvil con ROS 2, robot v2) —
Ingeniería Mecatrónica, FIUNA (Facultad de Ingeniería, Universidad Nacional de Asunción), 2026 segundo semestre, Grupo 2.

El robot encuentra el arbolito, se estaciona, **detecta los limones con YOLO**, los **ubica en 3D con visión estéreo**,
los **agarra con un brazo de 3 articulaciones** en lazo cerrado y los deja en su canasta.

<table>
<tr>
<td width="50%"><img src="01-robot-v1-brazo-robotica-I/entregas/Entrega%209/Imagenes/Fig01_robot_completo.jpg" alt="Arturito"><br>
<sub><b>Arturito</b>: base en T con la canasta, brazo tipo uArm con su pinza, mástil con las dos cámaras.</sub></td>
<td width="50%"><img src="03-codigo/vision/entrenamiento_limon/versiones/v3/resultados/val_batch0_pred.jpg" alt="YOLO"><br>
<sub><b>Detector de limones</b> (YOLO26n v3) sobre las fotos de validación.</sub></td>
</tr>
</table>

## Resultados

| | Resultado |
|---|---|
| Detector YOLO26n (validación) | P 1,00 · R 0,93 · **mAP50 0,97** · 68 ms por imagen en la Raspberry Pi 5 |
| Visión estéreo | útil de 0,40 a 1,15 m; error lateral del agarre ±1,6 cm |
| **Repetibilidad del brazo** (J1 / J2 / J3, encoders) | **0,13° / 0,20° / 0,06°** |
| Recolección autónoma | limón a la canasta en ~49 s; vuelta al punto de partida a 0,9 cm / 4° |
| Pruebas automáticas | firmware 38 · ROS 2 80 · puente 174 |

## Cómo está ordenado

| Carpeta | Qué hay |
|---|---|
| [`01-robot-v1-brazo-robotica-I/`](01-robot-v1-brazo-robotica-I/) | **Robot v1, el brazo.** Las 9 entregas de Robótica I (cuadernos de Colab, imágenes, diagramas): morfología, diseño, cinemática directa e inversa, motores, control en lazo cerrado, diseño final, visión, integración |
| [`02-robot-v2-base-movil-robotica-II/`](02-robot-v2-base-movil-robotica-II/) | **Robot v2, el robot móvil.** Las entregas de Robótica II: sensores, plataforma, actuadores y autonomía, visión del entorno (segmentación), app y puente ROS 2 |
| [`03-codigo/`](03-codigo/) | El código del robot: `firmware/` (ESP32-S3 base y ESP32-WROOM brazo, PlatformIO + micro-ROS), `ros2_ws/` (cinemática inversa, misión, simulación en Gazebo), `app/` (app Android y puente FastAPI) y `vision/` (entrenamiento de YOLO) |
| [`04-pruebas-de-hardware/`](04-pruebas-de-hardware/) | El banco de pruebas: cada sensor y motor por separado, con sus mediciones (IMU, GPS, ultrasonidos, motores, control de J1–J3, finales de carrera, servos, ArUco...). Incluye la **prueba final de 95 mm** (abajo) |
| [`docs/`](docs/) | Arquitectura, conexionado, decisiones, bitácora, manual, fotos y resúmenes |

## Prueba final: trayectoria y control con el balancín de 95 mm

[`04-pruebas-de-hardware/30-prueba-final-pablo-95mm/`](04-pruebas-de-hardware/30-prueba-final-pablo-95mm/):
rediseño del cuatro barras del codo (pivote del antebrazo de 40 a 95 mm, casi un paralelogramo 1:1, que baja ~4 veces
la carga en los dientes de J3 y hace la ganancia del codo casi constante) y una prueba automática estilo **ISO 9283**
que mide **repetibilidad, exactitud, alcance, control y trayectoria** desde afuera, con un ArUco en la muñeca y las
cámaras estéreo: 5 puntos × 10 ciclos de ida y vuelta, un mapa de 27 puntos y 3 trayectorias × 10 repeticiones.
Firmware propio con la geometría nueva, cinemática de 95 mm, registro en ROS 2, análisis y simulador.

## Tecnologías

ESP32-S3 y ESP32-WROOM-32D (PlatformIO, Arduino, FreeRTOS, micro-ROS) · Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy) ·
control en cascada P + PI con feedforward · cinemática de un brazo con cuatro barras · OpenCV, visión estéreo,
ArUco · YOLO26n (Ultralytics, NCNN) · Gazebo Harmonic · Kotlin / Jetpack Compose · FastAPI · Google Colab · SolidWorks.

## Equipo y créditos

Trabajo en grupo. **Robótica I:** Pablo Junior Otazu Lujan, Gabriela Belén Orrego Arzamendia, Héctor Dejesús Velázquez
Ojeda, Mathias Ramón Aguilar Delvalle. **Robótica II:** Pablo Otazu, Pedro Daniel Vera Ramírez, Héctor Velázquez,
Mathias Aguilar.

**Mi aporte (Pablo):** _completar_ (por ejemplo: diseño mecánico del brazo y del cuatro barras, documentación de las
entregas, integración, prueba final de 95 mm).

El código de `03-codigo/` y `04-pruebas-de-hardware/` es una copia (diciembre de 2026) de los repositorios del grupo,
con su historia completa: [`HecVelaz/recolector_de_frutas`](https://github.com/HecVelaz/recolector_de_frutas) y
[`HecVelaz/pruebas-esp32`](https://github.com/HecVelaz/pruebas-esp32). Videos de las pruebas en el
[canal de YouTube del grupo](https://www.youtube.com/@hectordejesusvelazquezojed6437/playlists).

> Nota: las carpetas de PlatformIO enlazan drivers de carpetas hermanas (`symlink://../06-motor-36gp555/...`) y el
> entorno micro-ROS apunta a `../../recolector_de_frutas/`. Para compilar, usar los repos originales.
