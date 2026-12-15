---
**UNIVERSIDAD NACIONAL DE ASUNCIÓN**

**FACULTAD DE INGENIERÍA**

# **ROBÓTICA II**

TRABAJO PRÁCTICO FINAL 2026S2

## **"Robot recolector de Limones"**

<!-- celda -->
---
###**Grupo [2]:**

---

*   Pablo Junior Otazu Lujan
*   Pedro Daniel Vera Ramírez
*   Héctor Dejesús Velázquez Ojeda
*   Mathias Ramón Aguilar Delvalle

**ENTREGA [7]:**  Software de interfaz con el usuario (app de celular)

**Fecha:** 27/11/2026

**Versión:** [1.0]

<!-- celda -->
---
## **Resumen**

Esta entrega presenta Arturito, la aplicación de celular con la que se maneja el robot "Arturito R2D2". La app no habla directamente con los motores ni con los sensores: se conecta a un programa en la Raspberry Pi, el puente, que traduce los botones de la app a mensajes de ROS 2 y los mensajes de ROS 2 a datos que la app puede mostrar. La versión descrita es la 0.15.7, instalada en un Poco X6 Pro.

El informe sigue los puntos de la consigna:

| # | Sección | Punto de la consigna |
| :---: | :--- | :--- |
| 1 | Control remoto manual: cómo se comunican la app y el robot, pantallas Conexión y Control, funcionamiento con ROS 2 y protecciones ante cortes | 1 |
| 2 | Tarea autónoma: modos de recolección, iniciar y detener, estados de la misión, pantalla Visión y funcionamiento con ROS 2 | 2 |
| 3 | Mapa y posición del robot en línea: pantallas Mapa y Estado, sonidos de alerta | 3 |
| 4 | Límites de operación: geocerca con puntos en el mapa | 4 |
| 5 | Video demo y código | Entrega |
| 6 | Limitaciones y trabajo pendiente | — |
| 7 | Referencias | — |

#### Estado de la app en esta entrega

| Punto de la consigna | Estado |
| :--- | :--- |
| 1. Control remoto manual | Hecho y probado con el robot: móvil, brazo, pinza y homing |
| 2. Iniciar y parar la tarea autónoma | Hecho y probado con el robot: tres modos de recolección, con parada desde la app |
| 3. Mapa y posición en línea | Mapa y capa de posición hechos. La posición se probó con el GPS simulado del puente; falta publicar el GPS real en ROS 2 |
| 4. Límites con puntos en el mapa | Hecho: editor del polígono, validación, GeoJSON y envío a la Pi. El robot todavía no lo usa para frenar |

<!-- celda -->
---
## **1. Control remoto manual del robot**

<!-- celda -->
### **1.1 Cómo se comunican la app y el robot**

El robot tiene tres computadoras: la Raspberry Pi 5, que hace la visión, la planificación y la comunicación con la app, y dos ESP32, una para la base (tracción y sensores) y otra para el brazo. La app corre en el celular. La Fig. 1 muestra cómo se conectan.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1DvnGaf1bBQzUIs-1hiduW0q74S9kat7Y=w2400" width="900" />
  <br>
  <b>Fig. 1.</b> Camino de los datos entre la app, la Raspberry Pi y los dos ESP32.
</p>

Hay tres tramos, cada uno con su protocolo:

| Tramo | Medio físico | Protocolo | Qué viaja |
|---|---|---|---|
| Celular ↔ Raspberry Pi | Wi-Fi o datos móviles, dentro de una red privada Tailscale | HTTP (pedidos) y WebSocket (telemetría continua) | Órdenes de la app, estado del robot, imágenes de las cámaras, geocerca |
| Dentro de la Raspberry Pi | Memoria del sistema | Tópicos de ROS 2 (DDS) | Velocidades, comandos del brazo, sensores, posiciones de los limones |
| Raspberry Pi ↔ ESP32 | Cable USB (puerto serie) | micro-ROS (DDS-XRCE) | Los mismos tópicos de ROS 2, en versión reducida para microcontroladores |

<!-- celda -->
#### Tramo 1: celular ↔ Raspberry Pi

La app y la Pi se encuentran por Tailscale, una red privada virtual (VPN) que da a cada equipo una dirección fija aunque cambie la red Wi-Fi [1]. Así la app llega al robot con la misma dirección en el laboratorio, en la casa de un integrante o en el campo, sin configurar el router. Si no hay Tailscale, el celular puede conectarse por cable USB con un túnel (`adb reverse`).

Se usan dos formas de comunicación sobre esa red:

- HTTP para las órdenes. Cada botón de la app es un pedido HTTP (POST, PUT, DELETE o GET) a una dirección del puente, por ejemplo `POST /api/v1/physical/input` para mover el robot. El puente responde si aceptó o rechazó la orden y por qué.
- WebSocket para la telemetría. Es una conexión que queda abierta [2]: el puente envía al celular, una vez por segundo, un resumen en JSON con el estado de la base y del brazo, la batería, los sensores, las alarmas y los limones detectados. La app no tiene que preguntar cada vez.

Todas las rutas exigen una clave de conexión que la app manda en la cabecera `Authorization: Bearer <clave>`. La clave la genera la Pi la primera vez y se carga una sola vez en la pantalla Conexión. Sin clave, el puente responde 401 y no acepta la conexión.

Las rutas principales del puente son:

| Ruta | Método | Para qué | Punto de la consigna |
|---|---|---|---|
| `/api/v1/telemetry` | WebSocket | Estado del robot, una vez por segundo | 1, 2 y 3 |
| `/api/v1/physical/session` | POST / DELETE | Abrir o cerrar el mando manual (móvil, brazo, ambos u homing) | 1 |
| `/api/v1/physical/input` | POST | Joysticks, velocidad, pinza y muñeca | 1 |
| `/api/v1/navigation/origin` | POST | Medir el cero de la recolección (limón más cercano) | 2 |
| `/api/v1/mission/session` | POST / DELETE | Iniciar o detener la tarea autónoma | 2 |
| `/api/v1/mission/heartbeat` | POST | Latido de la app mientras dura la misión | 2 |
| `/api/v1/mission/return` | POST | Brazo al reposo y móvil de vuelta al cero | 2 |
| `/api/v1/vision/{cámara}/frame` | GET | Último cuadro JPEG de una cámara | 2 |
| `/api/v1/geofence` | GET / PUT | Leer o guardar el polígono de trabajo (GeoJSON) | 4 |

<!-- celda -->
#### El puente en la Raspberry Pi

El puente es un programa en Python hecho con FastAPI, el servidor web que atiende a la app, que además es un nodo de ROS 2 (con `rclpy`). Por eso puede hacer las dos cosas: recibir pedidos HTTP y publicar o leer tópicos de ROS 2. Arranca solo al prender la Pi con un servicio de `systemd` que, en orden, lanza los agentes micro-ROS de los dos ESP32, la visión y el puente.

El puente no deja pasar las órdenes sin revisarlas: verifica que la telemetría de la placa esté vigente, limita la velocidad (0,25 m/s y 1 rad/s, los mismos máximos del firmware), rechaza mover las articulaciones del brazo si no se hizo el homing y admite un solo dueño del mando a la vez.

<!-- celda -->
#### Tramo 2: ROS 2 dentro de la Pi

En ROS 2 cada programa es un nodo y los nodos se pasan datos por tópicos: uno publica en un tópico con nombre (por ejemplo `/cmd_vel`) y cualquier otro que se suscriba a ese nombre recibe los mensajes [3]. El que publica no necesita saber quién escucha. Así el puente, la visión y los ESP32 funcionan como piezas separadas que se pueden probar por su cuenta.

La Fig. 2 muestra los tópicos que usa la app a través del puente. Los amarillos los publica el robot y el puente los lee para la telemetría; los rojos los publica el puente para dar órdenes.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1rQOVCskG5UNAD92nb4jqe2wSLP4RJ6em=w2400" width="750" />
  <br>
  <b>Fig. 2.</b> Tópicos de ROS 2 entre los ESP32, la visión y el puente de la app.
</p>

| Tópico | Tipo de mensaje | Quién publica | Qué lleva |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Puente | Velocidad del móvil: avance (m/s) y giro (rad/s) |
| `/base/comando` | `std_msgs/String` | Puente | Órdenes de texto a la base, por ejemplo `armar` |
| `/brazo/comando` | `std_msgs/String` | Puente | Órdenes al brazo: velocidades de J1-J3 (`jv`), posición (`mv`), homing (`h`), pinza (`pz`), parar (`s`) |
| `/odom` | `nav_msgs/Odometry` | ESP32-S3 | Posición y velocidad del móvil según los encoders |
| `/imu/data_raw` | `sensor_msgs/Imu` | ESP32-S3 | Aceleración y velocidad angular |
| `/range/frente`, `/izq`, `/der` | `sensor_msgs/Range` | ESP32-S3 | Distancias de los tres HC-SR04 (m) |
| `/bumpers` | `std_msgs/UInt8` | ESP32-S3 | Contactos de los bumpers |
| `/battery` | `sensor_msgs/BatteryState` | ESP32-S3 | Tensión de la LiPo (V) |
| `/base/estado`, `/brazo/estado` | `std_msgs/String` | ESP32-S3, ESP32-WROOM | Estado de cada placa (armada, emergencia, ángulos del brazo, servos) |
| `/brazo/respuesta` | `std_msgs/String` | ESP32-WROOM | Respuesta del brazo a cada orden |
| `/range/lidar_izq` | `sensor_msgs/Range` | ESP32-WROOM | Distancia del lidar TFmini-S a la maceta (m) |
| `/limon/todos` | `geometry_msgs/PoseArray` | Visión | Posición 3D de cada limón detectado (m, marco de la cámara izquierda) |
| `/yolo/left/image_annotated` | `sensor_msgs/Image` | Visión | Imagen con las cajas de YOLO, para la pantalla Visión |

Todos los valores van en unidades del SI y con el marco de referencia indicado en el mensaje, como pide la convención de ROS [4].

<!-- celda -->
#### Tramo 3: micro-ROS entre la Pi y los ESP32

Los ESP32 no tienen memoria para correr ROS 2 completo. Usan micro-ROS [5], una versión reducida que habla el protocolo DDS-XRCE por el cable USB. En la Pi corre un agente micro-ROS por placa: recibe los mensajes del ESP32 por el puerto serie y los publica como tópicos normales de ROS 2, y al revés. Para el resto del sistema, la S3 y la WROOM son dos nodos más.

La variable `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` hace que los tópicos queden dentro de la Pi y no se mezclen con otras computadoras de la red que también usan ROS 2.

<!-- celda -->
### **1.2 La aplicación y la pantalla Conexión**

La app es nativa de Android, escrita en Kotlin con Jetpack Compose para la interfaz. Usa OkHttp para HTTP y WebSocket, y MapLibre con la cartografía de OpenStreetMap para el mapa. Funciona desde Android 8.0 y se adapta a tablet o celular acostado (en vertical pide girarlo, porque los joysticks no entran).

Arriba hay una barra con cinco pestañas: Control, Visión, Mapa, Estado y Conexión, un botón de modo claro u oscuro y, debajo del título de cada pantalla, una luz con el estado del enlace («Puente conectado» o «Buscando el robot»).

Las capturas de las Fig. 3, 4, 6, 8, 9, 10 y 11 son de la versión 0.15.7 en el Poco X6 Pro, tomadas el 30/11 con la app conectada al robot en el laboratorio, frente al arbolito con 3 limones.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1AK_hc3tIhg4W_999mZz5Q_erFMGTyjeZ=w2401" width="800" />
  <br>
  <b>Fig. 3.</b> Pantalla Conexión con el robot conectado: puente, ROS 2, móvil y brazo en línea.
</p>

En la Fig. 3 la app está conectada al robot: la luz de arriba dice «Puente conectado» y las cuatro tarjetas están en línea, es decir, el puente responde, ROS 2 corre en la Pi y llegan mensajes de las dos ESP32. El recuadro verde «Acceso al robot» indica que la conexión está activa; para cambiar la dirección hay que tocar Desconectar.

| Elemento | Qué hace |
|---|---|
| Tarjetas Puente, ROS 2, Móvil y Brazo | Muestran si cada eslabón responde: el puente (HTTP y WebSocket), ROS 2 en la Pi, la ESP32-S3 y la ESP32-WROOM |
| Dirección del puente | Dirección de la Pi en Tailscale (puerto 18006); se edita después de tocar Desconectar |
| Clave de conexión | La clave que genera la Pi; queda guardada en el celular |
| Conectar al robot | Abre el WebSocket de telemetría; la luz de arriba pasa a «Puente conectado» |
| Desconectar | Detiene cualquier mando, libera la sesión y vuelve a la simulación local |

<!-- celda -->
### **1.3 Pantalla Control: modo manual**

En la pestaña Control se elige el modo: Modo manual, Modo Recolector, Modo Recolección o Rodear árbol. En el modo manual se elige qué mandar: el móvil, el brazo o ambos, y se toca Habilitar mando.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1huspY9vVmlV6LWnBntKXkMHfyhGdsblk=w2401" width="800" />
  <br>
  <b>Fig. 4.</b> Control, modo manual con el móvil y el brazo, antes de tocar Habilitar mando. El puente anuncia su límite (25 cm/s) y la velocidad medida por la odometría (0 cm/s).
</p>

En la Fig. 4 están marcados Control del móvil y Control del brazo, así que se ven los dos tableros: a la izquierda el joystick de tracción con su deslizador de velocidad (4 cm/s pedidos, sobre un máximo de 25 cm/s; la franja roja del final marca la zona que pide confirmación) y a la derecha el joystick de hombro y codo, los botones de giro de J1 y los deslizadores de la pinza. Los joysticks están en gris porque el mando todavía no se habilitó, y el texto junto a Hacer homing avisa que, hasta buscar el cero, solo responden la pinza y la muñeca.

| Control | Qué hace | Qué publica el puente |
|---|---|---|
| Habilitar mando / Parar mando | Abre o cierra la sesión; al abrir, el puente frena el móvil y arma la base | `armar` en `/base/comando` |
| Joystick de tracción | Adelante, atrás y giro a la vez; soltarlo frena | `/cmd_vel` (Twist) |
| Deslizador de velocidad | Velocidad máxima pedida, hasta el límite que anuncia el puente (25 cm/s); arriba de 24 cm/s pide confirmar | Escala el Twist |
| Joystick de hombro y codo | Mueve J2 (arriba/abajo) y J3 (izquierda/derecha) | `jv` en `/brazo/comando` |
| Giro J1 | Gira la base del brazo | `jv` en `/brazo/comando` |
| Velocidad del brazo | Porcentaje de la velocidad máxima de las articulaciones | Escala `jv` |
| Apertura de la pinza | Abre o cierra de 0 a 100 %; el servo mantiene la posición | `pz` en `/brazo/comando` |
| Giro de la pinza | Gira la muñeca de −90° (antihorario) a +90° (horario) | Comando del servo de la muñeca |
| Velocidad de apertura / de giro | Rapidez con que se mueven los servos de la pinza (°/s) | `pz w` en `/brazo/comando` |
| Hacer homing / Cancelar homing | Busca los finales de carrera, fija los ceros de J1, J2 y J3 y lleva el brazo al reposo (J1 3°, J2 17°, J3 4°) | `h` y `mv 3 17 4` |

Los joysticks mandan su posición cada 50 a 70 ms mientras se tocan. Las articulaciones del brazo no se mueven hasta que el homing termine bien; la pinza y la muñeca sí, para poder soltar un limón. Al terminar el homing aparece el aviso «Brazo en reposo» con los ángulos medidos.

<!-- celda -->
### **1.4 Cómo funciona con ROS 2**

Cuando el usuario mueve el joystick de tracción:

1. La app convierte la posición del joystick en dos números entre −1 y 1 (avance y giro) y los manda cada 50-70 ms con `POST /api/v1/physical/input`.
2. El puente verifica la clave y la sesión, escala los números a la velocidad elegida (máximo 0,25 m/s y 1 rad/s) y publica un mensaje `Twist` en `/cmd_vel`.
3. El agente micro-ROS de la base pasa el mensaje por USB a la ESP32-S3.
4. La S3 convierte el avance y el giro en la velocidad de cada rueda (tracción diferencial), y un lazo cerrado de velocidad con los encoders ajusta el PWM de los IBT-2.
5. La S3 publica `/odom` y `/base/estado`; el puente los lee y los incluye en la siguiente telemetría que llega al celular por el WebSocket.

Cuando el usuario mueve el brazo o la pinza, el puente traduce los joysticks a velocidades de articulación y publica un texto en `/brazo/comando`, por ejemplo `jv 0.0000 0.5000 0.0000` (J2 a la mitad de su velocidad). La ESP32-WROOM lo recibe por micro-ROS, mueve los motores con su control de posición y responde en `/brazo/respuesta` y `/brazo/estado`. La pinza usa el mismo tópico con el comando `pz`.

<!-- celda -->
### **1.5 Qué pasa si se corta la comunicación**

Un robot manejado por Wi-Fi tiene que frenar solo si la señal se pierde. Por eso hay varias protecciones encadenadas, cada una independiente de la anterior (Fig. 5):

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1RTT-34s4fiD72Vc8uxvWV8LlOEiGMpN3=w2400" width="900" />
  <br>
  <b>Fig. 5.</b> Secuencia del mando manual y protecciones ante un corte del enlace.
</p>

| Si falta… | Durante… | Reacción |
|---|---|---|
| Una entrada de la app (joystick) | 220 ms | El puente publica velocidad cero y frena el brazo; el siguiente movimiento exige soltar el joystick |
| Un mensaje en `/cmd_vel` | 300 ms | La S3 frena los motores por su cuenta (watchdog del firmware) |
| Entradas de la app | 3 s | El puente cierra la sesión de mando |
| El latido de la app durante una misión | 1,25 s | El puente detiene la misión |
| Telemetría en la app | 5 s | La app marca los datos como vencidos y se reconecta (espera 1, 2, 4, 8 y hasta 15 s) |
| Todo lo anterior | — | La seta de emergencia corta los 12 V de los motores |

Además, la base arranca desarmada cada vez que el agente micro-ROS se reconecta: no obedece `/cmd_vel` hasta recibir `armar`, que el puente manda solo al abrir una sesión con velocidad cero. Si la app pasa a segundo plano o se cierra, detiene el mando y libera la sesión.

<!-- celda -->
---
## **2. Iniciar y parar la tarea autónoma**

<!-- celda -->
### **2.1 Modos de recolección**

La recolección se maneja desde la pestaña Control, en tres modos:

- Modo Recolección: con el móvil quieto y el arbolito a la vista, Calcular cero con el limón mide durante 3 s el limón más cercano y guarda esa posición como cero. Iniciar recolección acerca el móvil hasta dejar el limón a alcance del brazo, el brazo lo agarra, lo deja en la canasta y vuelve al reposo, y el móvil vuelve al cero desandando el camino.
- Modo Recolector: el móvil se acerca a la maceta con el lidar lateral, escanea todos los limones con el estéreo y los cosecha de a uno, reubicándose para cada limón; al final vuelve al origen.
- Rodear árbol: igual que el anterior, pero con paradas cada 90° alrededor del árbol (la cantidad de paradas se elige en la app).

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/11mtUCXO4vW8-mG-aaJDuglyr-CJ9cgNy=w2401" width="800" />
  <br>
  <b>Fig. 6.</b> Control en Modo Recolector: estado del brazo, imagen de la cámara con los 3 limones detectados y su distancia, coordenadas de cada limón y botón para iniciar la misión.
</p>

En la Fig. 6 la cámara izquierda ve el arbolito del laboratorio con 3 limones, cada uno con su caja de YOLO y su distancia (64, 83 y 90 cm); a la derecha está la lista con las coordenadas de cada limón respecto de la cámara. El brazo todavía no tiene el homing hecho (etiqueta roja «Buscar finales de carrera»), por eso el botón Iniciar Modo Recolector está desactivado y el estado de la misión es Inactivo.

Las tres pantallas de recolección tienen la misma forma (Fig. 6): arriba el estado del brazo con su botón de homing, en el medio la imagen de la cámara con los limones localizados y abajo los controles de la misión. Cambian los controles de abajo; los de la misión son:

| Control | Modo | Qué hace |
|---|---|---|
| Hacer homing | Todos | Fija los ceros del brazo; sin homing no se puede iniciar |
| Visión estéreo | Todos | Imagen de la cámara con los limones detectados, su distancia y la lista de coordenadas |
| Calcular cero con el limón | Recolección | Mide el limón más cercano y guarda la posición del móvil como cero |
| Limones a la canasta (− / +) | Recolección | Cuántos limones cosechar (1 a 5) |
| Paradas (− / +) | Rodear árbol | Cuántas paradas alrededor del árbol |
| Iniciar recolección / Iniciar Modo Recolector / Iniciar Rodear árbol | Cada uno en su modo | Pide confirmar que el recorrido está despejado y que el operador está junto a la seta; después arranca la misión |
| Detener | Todos | Cancela la misión en cualquier momento; el móvil y el brazo frenan |
| Volver al cero | Recolección | Lleva el brazo al reposo y el móvil al punto de partida |
| Abrir mapa de trabajo | Todos | Va a la pestaña Mapa |

<!-- celda -->
### **2.2 Estados de la misión**

Durante la misión la app muestra el estado (Buscando, Navegando, Recogiendo, Finalizado o Requiere revisión), un texto con lo que está haciendo el robot y la lista de limones con sus coordenadas en centímetros. La Fig. 7 muestra cómo pasa la misión de un estado a otro.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1vGlVaCmr1PLGtMPjFrgnSYM4YPf7hWbC=w2400" width="900" />
  <br>
  <b>Fig. 7.</b> Estados de la tarea autónoma.
</p>

Mientras la misión corre, la app manda un latido cada 250 ms. Si el puente no recibe latidos durante 1,25 s (la app se cerró o se cortó la red), detiene la misión. Cada misión deja en la Pi un registro de eventos y un rosbag con los tópicos, para revisarla después.

<!-- celda -->
### **2.3 Pantalla Visión**

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/17mqeKN6Qhd8GGDQ3efY3Iea130XHoajH=w2401" width="800" />
  <br>
  <b>Fig. 8.</b> Pantalla Visión en vivo: cámara izquierda con las cajas de YOLO, la confianza y la distancia de cada limón, y sus coordenadas.
</p>

En la Fig. 8 la vista Izquierdo está en vivo y muestra los 3 limones del arbolito: cada caja azul lleva la clase y la confianza de YOLO (entre 0,65 y 0,84), el círculo amarillo marca el limón y el número, su distancia a la cámara (64, 84 y 89 cm). Debajo, la lista «Limones localizados · 3» da la posición de cada uno en centímetros: X hacia la derecha, Y hacia abajo y Z hacia adelante de la cámara.

Antes y durante la recolección, el operador puede ver lo que ve el robot. El interruptor Ver cámaras pide las imágenes al puente y la luz de al lado indica si están En vivo, Conectando, Sin imagen o Apagadas. Los botones Izquierdo, Central y Derecho eligen la vista: la cámara izquierda con las cajas de YOLO, la izquierda rectificada y la derecha rectificada; en todas se marca cada limón con su caja, la confianza del detector y su distancia. Debajo de la imagen está la lista de limones localizados con sus coordenadas X, Y, Z en centímetros respecto de la cámara izquierda. Para no cargar la Pi, el puente se suscribe a una cámara solo mientras la app la pide y deja de hacerlo 3 s después. Si la visión estaba apagada, el puente la prende.

<!-- celda -->
### **2.4 Cómo funciona con ROS 2**

Cuando el usuario toca Iniciar:

1. La app manda `POST /api/v1/mission/session` con el modo y la confirmación del operador.
2. El puente lee `/limon/todos` durante unos segundos (la visión publica allí la posición 3D de cada limón) y elige el más cercano.
3. Calcula dónde parar el móvil, publica `/cmd_vel` para acercarse y comprueba con `/odom` (y con el lidar, en los modos Recolector y Rodear árbol) que llegó y quedó quieto.
4. Con el móvil quieto, calcula la cinemática inversa del brazo y le manda la secuencia de movimientos por `/brazo/comando`: acercarse, cerrar la pinza, desprender con un giro, llevar a la canasta y volver al reposo.
5. Vuelve a mirar con la cámara si el limón sigue en el árbol; si sigue, lo intenta otra vez.
6. Al terminar, el móvil vuelve al cero desandando el camino y la misión pasa a Finalizado.

En cada paso el puente actualiza el estado de la misión, que viaja en la telemetría y se ve en la app. Cuando el usuario toca Detener, la app manda `DELETE /api/v1/mission/session`: el puente cancela la tarea, publica velocidad cero en `/cmd_vel` y frena el brazo con `s` en `/brazo/comando`.

<!-- celda -->
---
## **3. Mapa y posición actual del robot**

<!-- celda -->
### **3.1 Pantalla Mapa**

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1gdg3YksCcYVpKtyJPEFRbLg-gghdOR07=w2401" width="800" />
  <br>
  <b>Fig. 9.</b> Pestaña Mapa: cartografía de OpenStreetMap, área de trabajo frente a la facultad y estado del GPS.
</p>

En la Fig. 9 el mapa muestra el área de trabajo guardada (el polígono rojo de 4 vértices) sobre la cartografía de OpenStreetMap, frente a la facultad. La etiqueta «GPS sin datos» indica que todavía no llega una posición real del robot. A la derecha, «Área lista» confirma que hay un polígono válido y el botón Enviar área a la Pi está habilitado.

El mapa se carga con MapLibre y la cartografía de OpenStreetMap, y se puede desplazar y ampliar. Cuando la telemetría trae una coordenada GPS, la app dibuja el robot como un punto, con una línea que marca su recorrido (hasta 600 puntos) y la cámara lo sigue. Una luz indica «Posición recibida» o «GPS sin datos».

La posición llega por el mismo WebSocket de telemetría, en el campo `gps` (latitud y longitud en grados WGS84, con la hora de la medición). La app solo agrega un punto al recorrido si es más nuevo que el anterior.

Estado actual: la capa de posición se probó el 19/11 (versión 0.4) con el GPS simulado del puente, que publica una trayectoria alrededor de la facultad; desde entonces, conectada al robot, la app dibuja solo posiciones reales, para no confundir una simulación con el robot. El módulo GPS UP501 está conectado a la Pi, pero todavía no publica un tópico de ROS 2 que el puente lea, así que con el robot real el mapa muestra «GPS sin datos». Falta un nodo que publique `/gps/fix` (`sensor_msgs/NavSatFix`) y agregarlo a la telemetría; la app no necesita cambios porque ya espera esos datos.

<!-- celda -->
### **3.2 Pantalla Estado: el robot en línea**

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/12BMaFRFRigs3_kfcaSE20J4lA8CGRRg4=w2401" width="800" />
  <br>
  <b>Fig. 10.</b> Pantalla Estado con el robot conectado: batería a 11,86 V, móvil quieto, distancias de los ultrasonidos y del lidar, bumpers sin contacto y brazo con el homing pendiente.
</p>

En la Fig. 10 el robot está quieto en el laboratorio: la LiPo tiene 11,86 V, la odometría mide 0,0 cm/s, el ultrasonido del frente ve un obstáculo a 40 cm, el izquierdo a 133 cm y el derecho a 37 cm, el lidar izquierdo mide 50 cm hasta la maceta y ningún bumper está tocado. Arriba a la derecha, «Ningún sensor activo» indica que no hay alertas de sensores. En Alertas aparece «Seguridad del móvil: sin comandos», que es el estado normal de la base cuando nadie la está manejando, y el brazo figura con el homing pendiente.

Es el tablero del robot en línea, que se actualiza con cada mensaje de telemetría:

| Parte | Qué muestra |
|---|---|
| Puente, ROS 2, Móvil, Brazo | Si cada eslabón está en línea |
| Sensores del Móvil | Dibujo de la base vista de arriba: cada ultrasonido, bumper, la IMU y la seta se pintan según su estado |
| Alimentación | Tensión de la LiPo (V) |
| Tracción | Velocidad del móvil según la odometría (cm/s) |
| Brazo y pinza | Estado del brazo informado por la WROOM |
| Sensores de distancia | Frente, izquierda, derecha, lidar izquierdo y bumpers |
| Alertas | Seta de emergencia, bumper tocado, obstáculo a 20 cm o menos, inclinación mayor a 25°, batería baja |
| Ver lecturas técnicas | Valores crudos de cada tópico y su antigüedad |

Cada fuente puede estar Reciente, Sin mensajes, Dato inválido o Datos vencidos (más de 3 s sin recibir). Cuando aparece una alerta, la app emite un pitido; el sonido se puede silenciar. Las alertas son solo avisos: la seta, el vuelco, los bumpers y el ultrasonido frontal los atiende el firmware de la base, con o sin la app.

<!-- celda -->
### **3.3 Sonidos de alerta**

Cada alerta de la pantalla Estado tiene su propio sonido, para que el operador sepa qué pasó sin mirar el celular. Los sonidos suenan en cualquier pestaña mientras la app está conectada al robot, con el volumen multimedia del celular; con el celular en silencio o en vibración no suenan. El interruptor «Sonidos de alerta activados» de la pantalla Estado los apaga.

| # | Alerta | Cuándo se activa | Prioridad | Cómo suena |
|:---:|---|---|:---:|---|
| 1 | Seta de emergencia | La base informa la seta apretada | 1 (máxima) | Sirena: tres pares de tonos agudo-grave (1,2 kHz / 0,7 kHz), 1,7 s |
| 2 | IMU: inclinación | Inclinación mayor a 25° o vuelco informado por la base | 2 | Tono sostenido de 0,9 s (~0,86 kHz) |
| 3 | Bumper izquierdo | Contacto del bumper izquierdo | 3 | Dos golpes cortos graves |
| 4 | Bumper frontal | Contacto del bumper frontal | 3 | Un golpe grave largo (0,44 s) |
| 5 | Bumper derecho | Contacto del bumper derecho | 3 | Tres golpes cortos graves |
| 6 | Ultrasonido izquierdo | Obstáculo a 20 cm o menos a la izquierda | 4 | Dos tonos que suben (0,6 → 1,0 kHz) |
| 7 | Ultrasonido central | Obstáculo a 20 cm o menos adelante | 4 | Tres pitidos agudos rápidos (1,5-2 kHz) |
| 8 | Ultrasonido derecho | Obstáculo a 20 cm o menos a la derecha | 4 | Tres tonos que bajan (1,4 → 0,5 kHz) |

Reglas para que los sonidos no se pisen:

- Suena uno por vez. Si hay dos alertas activas, suena la de mayor prioridad y las de menor prioridad esperan a que se despeje.
- La seta, la IMU y los bumpers suenan una sola vez, cuando se activan.
- Los ultrasonidos se repiten cada 1,5 s mientras el obstáculo siga cerca; si hay dos ultrasonidos activos, se alternan.
- Los umbrales (20 cm y 25°) son los mismos que usa el firmware de la base para frenar, así el aviso coincide con lo que hace el robot.

Los archivos están en la carpeta `sonidos/` (Sonido1 a Sonido8, en el orden de la tabla) y son los mismos que lleva la app. Cada uno se puede escuchar acá abajo con el botón de reproducir.

<div style="background:#d9fdd3;border-radius:8px 8px 8px 0;padding:8px 10px 4px;margin:8px 0;max-width:360px;box-shadow:0 1px 1px rgba(0,0,0,.15);font-family:sans-serif;color:#111">
  <div style="font-size:13px;color:#1f7a4d;margin-bottom:4px">Arturito · Sonido 1</div>
  <div style="font-size:14px;margin-bottom:6px">Seta de emergencia</div>
  <audio controls preload="none" style="width:100%;height:36px" src="https://drive.google.com/uc?export=download&id=18dg7XyzSCPr0OJ8LAUxnDmm43u6OyKs9"></audio>
  <div style="font-size:11px;color:#667781;text-align:right">0:02 ✓✓</div>
</div>

<div style="background:#d9fdd3;border-radius:8px 8px 8px 0;padding:8px 10px 4px;margin:8px 0;max-width:360px;box-shadow:0 1px 1px rgba(0,0,0,.15);font-family:sans-serif;color:#111">
  <div style="font-size:13px;color:#1f7a4d;margin-bottom:4px">Arturito · Sonido 2</div>
  <div style="font-size:14px;margin-bottom:6px">IMU: inclinación mayor a 25°</div>
  <audio controls preload="none" style="width:100%;height:36px" src="https://drive.google.com/uc?export=download&id=1L7MwKk0kiw0Cj-DicW8-Ql6Fu8Ehj-jk"></audio>
  <div style="font-size:11px;color:#667781;text-align:right">0:01 ✓✓</div>
</div>

<div style="background:#d9fdd3;border-radius:8px 8px 8px 0;padding:8px 10px 4px;margin:8px 0;max-width:360px;box-shadow:0 1px 1px rgba(0,0,0,.15);font-family:sans-serif;color:#111">
  <div style="font-size:13px;color:#1f7a4d;margin-bottom:4px">Arturito · Sonido 3</div>
  <div style="font-size:14px;margin-bottom:6px">Bumper izquierdo</div>
  <audio controls preload="none" style="width:100%;height:36px" src="https://drive.google.com/uc?export=download&id=1PjEqg_yfn2uu4EdSO6J-gk-fpv9Izq2Y"></audio>
  <div style="font-size:11px;color:#667781;text-align:right">0:01 ✓✓</div>
</div>

<div style="background:#d9fdd3;border-radius:8px 8px 8px 0;padding:8px 10px 4px;margin:8px 0;max-width:360px;box-shadow:0 1px 1px rgba(0,0,0,.15);font-family:sans-serif;color:#111">
  <div style="font-size:13px;color:#1f7a4d;margin-bottom:4px">Arturito · Sonido 4</div>
  <div style="font-size:14px;margin-bottom:6px">Bumper frontal</div>
  <audio controls preload="none" style="width:100%;height:36px" src="https://drive.google.com/uc?export=download&id=1Ixda5E6H2ZPgpYiBpcYr3M3u4V8Q2aFG"></audio>
  <div style="font-size:11px;color:#667781;text-align:right">0:01 ✓✓</div>
</div>

<div style="background:#d9fdd3;border-radius:8px 8px 8px 0;padding:8px 10px 4px;margin:8px 0;max-width:360px;box-shadow:0 1px 1px rgba(0,0,0,.15);font-family:sans-serif;color:#111">
  <div style="font-size:13px;color:#1f7a4d;margin-bottom:4px">Arturito · Sonido 5</div>
  <div style="font-size:14px;margin-bottom:6px">Bumper derecho</div>
  <audio controls preload="none" style="width:100%;height:36px" src="https://drive.google.com/uc?export=download&id=1CxhikeCXQRa8RYREiAzVKdcD25Lx0Bto"></audio>
  <div style="font-size:11px;color:#667781;text-align:right">0:01 ✓✓</div>
</div>

<div style="background:#d9fdd3;border-radius:8px 8px 8px 0;padding:8px 10px 4px;margin:8px 0;max-width:360px;box-shadow:0 1px 1px rgba(0,0,0,.15);font-family:sans-serif;color:#111">
  <div style="font-size:13px;color:#1f7a4d;margin-bottom:4px">Arturito · Sonido 6</div>
  <div style="font-size:14px;margin-bottom:6px">Ultrasonido izquierdo</div>
  <audio controls preload="none" style="width:100%;height:36px" src="https://drive.google.com/uc?export=download&id=1j74zd1M8snZcCE7lcdnn4KxajX0Gbz1v"></audio>
  <div style="font-size:11px;color:#667781;text-align:right">0:01 ✓✓</div>
</div>

<div style="background:#d9fdd3;border-radius:8px 8px 8px 0;padding:8px 10px 4px;margin:8px 0;max-width:360px;box-shadow:0 1px 1px rgba(0,0,0,.15);font-family:sans-serif;color:#111">
  <div style="font-size:13px;color:#1f7a4d;margin-bottom:4px">Arturito · Sonido 7</div>
  <div style="font-size:14px;margin-bottom:6px">Ultrasonido central</div>
  <audio controls preload="none" style="width:100%;height:36px" src="https://drive.google.com/uc?export=download&id=1v6pJXt34ADZMY5NvIdyGGHNYnEVy2OPk"></audio>
  <div style="font-size:11px;color:#667781;text-align:right">0:01 ✓✓</div>
</div>

<div style="background:#d9fdd3;border-radius:8px 8px 8px 0;padding:8px 10px 4px;margin:8px 0;max-width:360px;box-shadow:0 1px 1px rgba(0,0,0,.15);font-family:sans-serif;color:#111">
  <div style="font-size:13px;color:#1f7a4d;margin-bottom:4px">Arturito · Sonido 8</div>
  <div style="font-size:14px;margin-bottom:6px">Ultrasonido derecho</div>
  <audio controls preload="none" style="width:100%;height:36px" src="https://drive.google.com/uc?export=download&id=1w7I6tCekEwIBtZeJlqTHB0ldpIol5gIv"></audio>
  <div style="font-size:11px;color:#667781;text-align:right">0:01 ✓✓</div>
</div>

<!-- celda -->
---
## **4. Límites de operación en el mapa**

<!-- celda -->
### **4.1 Editor de la geocerca**

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1zvlSqct6MWQ6ZUSUvF1dzz12PzM7tvM5=w2401" width="800" />
  <br>
  <b>Fig. 11.</b> Editor de la geocerca: polígono de 4 vértices y 732 m² sobre el mapa.
</p>

En la Fig. 11 el editor está abierto («Edición de área»): el polígono «Zona de operación» tiene 4 vértices y 732,1 m², y el mensaje «Geocerca guardada cargada. Sin enviar al robot.» aclara que es la copia del celular. Para mover o agregar puntos hay que activar Editar puntos y tocar el mapa.

| Control | Qué hace |
|---|---|
| Editar área / Abrir para agregar puntos | Cada toque en el mapa agrega un vértice (latitud y longitud) |
| Tocar un vértice | Lo selecciona para moverlo o eliminarlo |
| Deshacer / Vaciar | Quita el último cambio o todos los puntos |
| Cerrar polígono | Cierra el área; la app rechaza polígonos con lados cruzados |
| Guardar geocerca / Cargar guardada | Guarda el polígono en el celular o lo recupera |
| Exportar GeoJSON | Guarda el polígono como archivo GeoJSON [6] |
| Enviar área a la Pi | Manda el polígono al puente (`PUT /api/v1/geofence`) |

La app muestra la cantidad de vértices (3 a 64) y el área aproximada en m².

<!-- celda -->
### **4.2 Del mapa a la Raspberry Pi**

El polígono viaja como una Feature GeoJSON de tipo Polygon: una lista de puntos `[longitud, latitud]` en grados, cerrada (el último punto repite el primero), con el nombre del área. El puente vuelve a validar el polígono antes de guardarlo: anillo cerrado, sin cruces, vértices separados al menos 0,25 m y área mínima de 1 m². Si es válido, lo guarda en la Pi (reemplazando el archivo anterior de una sola vez, para que un corte no lo deje a medias) y responde con el área calculada; si no, conserva el anterior y responde con el error.

Estado actual: el polígono queda guardado en la Pi, pero el robot todavía no lo usa para frenar. Como el GPS tiene un error de varios metros (más que el tamaño de la zona de la demo), la geocerca se usa para planificar el área; la seguridad del robot depende de los sensores de distancia, los bumpers y la seta.

<!-- celda -->
---
## **5. Video demo y código**

Video demo (YouTube): lista de reproducción «Entrega 7 Robótica 2». Tocar la imagen para abrirla.

<p align="center"><a href="https://www.youtube.com/watch?v=fHViPpditls&list=PLUWFQWl_KQVU"><img src="https://img.youtube.com/vi/fHViPpditls/hqdefault.jpg" width="560" /></a><br><a href="https://www.youtube.com/playlist?list=PLUWFQWl_KQVU">Ver la lista completa</a></p>

El código está en la carpeta del proyecto: la app en `app/android-app/` (Kotlin) y el puente en `app/robot-bridge/` (Python). El puente tiene 138 pruebas automáticas (validación de órdenes, cortes del enlace, geocerca, sesiones), que pasan en la Pi; la app tiene pruebas unitarias del protocolo y de la geocerca, y compila sin errores con `assembleDebug` y `lintDebug`.

Los diagramas de este cuaderno están hechos en draw.io y se pueden editar: carpeta `diagramas/` (Fig. 1, 2, 5 y 7).

<!-- celda -->
---
## **6. Limitaciones y trabajo pendiente**

| Limitación | Consecuencia | Qué falta |
|---|---|---|
| El GPS UP501 no publica en ROS 2 | Con el robot real el mapa muestra «GPS sin datos» | Nodo que publique `/gps/fix` (`NavSatFix`) y leerlo en el puente |
| La geocerca no se aplica al movimiento | El robot puede salir del polígono | Frenar el móvil fuera del área; con el error del GPS (varios metros), sirve solo para áreas grandes |
| El brazo se reimprimió después de romperse el 26/11 y la pieza nueva deja girar más a J1 (llegó a tocar el mástil) | Hasta ajustar sus límites no se repite una recolección completa | Medir los límites de J1, J2 y J3 con el joystick, hacer el homing y grabar una recolección para el video |
| Enlace por Wi-Fi o datos móviles | Con mala señal el mando se corta seguido | Las protecciones de la sección 1.5 frenan el robot; en la demo, operar cerca del robot |

<!-- celda -->
---
## **7. Referencias**

<!-- celda -->
Las referencias siguen el formato IEEE y se citan en el texto con su número entre corchetes.

[1] A. Pennarun, "How Tailscale works," Tailscale Blog, 20 mar. 2020. Consultado: 27 nov. 2026. [En línea]. Disponible en: [https://tailscale.com/blog/how-tailscale-works](https://tailscale.com/blog/how-tailscale-works)

[2] I. Fette y A. Melnikov, "The WebSocket protocol," IETF, RFC 6455, dic. 2011. [En línea]. Disponible en: [https://www.rfc-editor.org/rfc/rfc6455](https://www.rfc-editor.org/rfc/rfc6455)

[3] Open Robotics, "Understanding topics," ROS 2 Documentation: Jazzy. Consultado: 27 nov. 2026. [En línea]. Disponible en: [https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html](https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html)

[4] T. Foote y M. Purvis, "Standard units of measure and coordinate conventions," ROS Enhancement Proposal REP 103, oct. 2010. [En línea]. Disponible en: [https://www.ros.org/reps/rep-0103.html](https://www.ros.org/reps/rep-0103.html)

[5] micro-ROS, "Features and architecture," micro-ROS Documentation. Consultado: 27 nov. 2026. [En línea]. Disponible en: [https://micro.vulcanexus.org/docs/overview/features/](https://micro.vulcanexus.org/docs/overview/features/)

[6] H. Butler, M. Daly, A. Doyle, S. Gillies, S. Hagen y T. Schaub, "The GeoJSON format," IETF, RFC 7946, ago. 2016. [En línea]. Disponible en: [https://www.rfc-editor.org/rfc/rfc7946](https://www.rfc-editor.org/rfc/rfc7946)

<!-- celda -->
---
### **Carpeta del proyecto**
En el link se encuentra la carpeta del proyecto.
PENDIENTE (enlace a la carpeta del TPF R2)
