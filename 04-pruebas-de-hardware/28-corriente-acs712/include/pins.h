#pragma once

// ESP32-WROOM-32D del brazo, conexionado del robot (docs/CONEXIONES.md "Sensor de corriente ACS712" y
// docs/html/placa_wroom.html, sección h-acs). Único lugar con GPIO de esta prueba.

// ACS712: OUT → 10 kΩ → GPIO 15, 20 kΩ de GPIO 15 a GND (2,5 V → 1,67 V). Sin el divisor no conectar nunca.
// GPIO 15 es ADC2 (no anda con WiFi; acá no hay WiFi) y pin de arranque (en alto solo silencia el log del ROM).
constexpr int PIN_ACS712 = 15;

// Servo de apertura de la pinza (RDS3218): señal a 3,3 V, 6 V del buck 3 pasando por IP+ → IP− del ACS712.
constexpr int PIN_SERVO_PINZA = 4;
constexpr int CANAL_PINZA = 0;

// Los IBT-2 del brazo: EN común y PWM se fijan en LOW para que los motores no se muevan.
constexpr int PIN_BRAZO_EN = 23;
constexpr int PINES_PWM_BRAZO[] = {21, 22, 25, 26, 16, 17};
