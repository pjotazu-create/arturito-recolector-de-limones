# Código del robot

Copia de [`HecVelaz/recolector_de_frutas`](https://github.com/HecVelaz/recolector_de_frutas) (diciembre de 2026).

| Carpeta | Qué es |
|---|---|
| `firmware/base` | ESP32-S3: tracción diferencial, odometría con IMU, ultrasonidos, bumpers, seta, batería (PlatformIO + micro-ROS) |
| `firmware/brazo` | ESP32-WROOM-32D: J1–J3 en lazo cerrado, pinza y muñeca |
| `firmware/lib` | Drivers compartidos (IBT-2, encoders PCNT, HC-SR04, MPU, GPS, control, micro-ROS) |
| `ros2_ws/src/brazo_ik` | Cinemática inversa (`/brazo/objetivo` → `/brazo/joint_cmd`) |
| `ros2_ws/src/mision` | Máquina de estados de la recolección y TF cámara → brazo |
| `ros2_ws/src/simulacion` | Gazebo Harmonic: robot, arbolitos y banderín ArUco |
| `app/android-app` | App Arturito (Kotlin, Jetpack Compose) |
| `app/robot-bridge` | Puente FastAPI en la Pi: misiones, seguridad, telemetría |
| `vision/` | Entrenamiento del detector YOLO de limones (v1–v3, con resultados) |
