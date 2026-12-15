// 28-corriente-acs712: corriente del servo de apertura de la pinza (GPIO 4) con un ACS712 en serie con su + (6 V del
// buck 3), OUT por divisor 10 k / 20 k al GPIO 15, en la WROOM-32D del brazo. Ver README.md.
//
// Al arrancar (servo suelto = sin pulsos) mide el cero: promedio de N_CERO lecturas. Después, cada 20 ms (un período
// del servo, que consume a pulsos), promedio de 64 lecturas repartidas en esos 20 ms → una línea CSV:
//   t_ms,grados,mV_crudo,I_A
// grados = apertura del dedo (0 = cerrado, 1500 us; 90 = abierto, 500 us), "nan" si el servo está suelto;
// mV_crudo = promedio en el pin (después del divisor); I_A = corriente del servo.
// Los mensajes empiezan con "#" para que no se mezclen con el CSV.
// Comandos (115200): a <grados> | g [grados] | c | s | w <°/s> | e | ?
// Cero: el ADC2 del GPIO 15 lee ~480 mV de más si la línea DTR del CH340 está inactiva (puerto cerrado, arranque):
// el cero que se mide al arrancar no vale. Mandar "c" con el puerto ya abierto (acs712.py deja DTR activa).
#include <Arduino.h>
#include <math.h>
#include "pins.h"
#include "ACS712.h"
#include "ServoPWM.h"

// ---------- Sensor ----------
// Módulo "30A range Current Module" (usuario, 4/12): 66 mV/A. Si el chip dice ACS712ELCTR-05B → 185, -20A → 100.
constexpr float SENS_MV_POR_A = 66;
constexpr float FACTOR_DIVISOR = (10.0f + 20.0f) / 20.0f;  // 10 kΩ en serie, 20 kΩ a GND: ×1,5
constexpr int SIGNO = -1;           // 5/12: al cerrar daba negativa con el cableado montado (ensayo vacío)
constexpr int N_CERO = 500;
constexpr uint32_t SEPARACION_CERO_US = 300;  // 500 × 0,3 ms = 150 ms (más de 7 períodos del servo)
constexpr uint32_t PERIODO_US = 20000;        // una línea CSV cada 20 ms
constexpr int N_PROMEDIO = 64;                // lecturas por línea, repartidas en el período

// ---------- Servo de apertura (RDS3218, valores de 20-brazo-coordinado/include/config.h) ----------
constexpr uint16_t PINZA_CERO_US = 1500;      // dedo cerrado del todo (brazo del servo calzado en 1500)
constexpr uint16_t PINZA_ABIERTO_US = 500;    // 90°, a fondo
constexpr float US_POR_GRADO = 2000.0f / 180; // 11,1 us/°
constexpr float GRADOS_MAX = (PINZA_CERO_US - PINZA_ABIERTO_US) / US_POR_GRADO;  // 90
constexpr float W_INICIAL = 45;               // °/s, como en 23

// ---------- Protección (MEDIR) ----------
// Si |I| pasa I_CORTE_A durante T_CORTE_MS seguidos, se suelta el servo (deja de apretar y no se calienta).
constexpr float I_CORTE_A = 3.0f;
constexpr uint32_t T_CORTE_MS = 2000;

// ---------- Prueba on/off del agarre (comando g) ----------
// 5/12: con el limón el dedo se traba a ~30° y queda en ~4,5 A; sin limón, quieto en 15°, 0,14 A. Se mide por
// diferencia (cerrada − abierta) para que no importe el error del cero (ADC2 / DTR: ~11 A de corrimiento).
constexpr float G_AGARRE = 27;                // ° = pz c del firmware 20 (1200 us)
constexpr uint32_t T_ASENTAR_MS = 300;        // después de llegar al destino
constexpr int N_MEDIR = 10;                   // ventanas de 20 ms = 200 ms
constexpr float DI_SI_A = 2.0f;               // ΔI > 2 A → agarró
constexpr float DI_NO_A = 1.0f;               // ΔI < 1 A → no agarró (entre los dos: dudoso)

ACS712 acs;
ServoPWM pinza;
float w = W_INICIAL;

float gradosDeUs(float us) { return (PINZA_CERO_US - us) / US_POR_GRADO; }
uint16_t usDeGrados(float g) { return (uint16_t)lroundf(PINZA_CERO_US - g * US_POR_GRADO); }

// Ventana de promedio: una lectura cada PERIODO_US / N_PROMEDIO.
uint32_t t0Ventana = 0;
int nVentana = 0;
uint32_t sumaVentana = 0;
uint32_t tInicioSobre = 0;
bool sobreCorte = false;

// Prueba on/off en curso (comando g): REF (abierta, quieta) → CERRANDO → ASENTAR → MEDIR.
enum class Fase { NADA, REF, CERRANDO, ASENTAR, MEDIR };
Fase fase = Fase::NADA;
float gCierre = G_AGARRE;
float sumaI = 0, iRef = 0;
int nI = 0;
uint32_t tFase = 0;

void ayuda() {
  Serial.println(F("# Comandos:"));
  Serial.println(F("#   a <grados>  apertura del dedo: 0 = cerrado (1500 us) .. 90 = abierto (500 us); con rampa"));
  Serial.println(F("#   g [grados]  prueba on/off: I abierta, cierra a 27 (o grados), I cerrada -> AGARRO SI / NO"));
  Serial.println(F("#   c           recalibrar el cero (con el servo quieto; mejor suelto: \"s\" primero)"));
  Serial.println(F("#   s           soltar el servo (sin pulsos, no hace fuerza)"));
  Serial.println(F("#   w <grad/s>  velocidad de la rampa (0 = salto directo)"));
  Serial.println(F("#   e           estado      ? ayuda"));
}

void estado() {
  Serial.printf("# ESTADO servo %s actual=%u us (%.1f grados) destino=%u us w=%.1f grados/s | cero=%.1f mV signo=%+d "
                "sens=%.0f mV/A divisor=x%.2f corte=%.1f A en %u ms\n",
                pinza.suelto() ? "SUELTO" : "ACTIVO", pinza.actualUs(), gradosDeUs(pinza.actualUs()),
                pinza.destinoUs(), w, acs.cero(), acs.signo(), acs.mvPorA(), acs.factorDivisor(), I_CORTE_A,
                (unsigned)T_CORTE_MS);
}

void calibrar() {
  if (!pinza.suelto()) Serial.println(F("# AVISO el servo está activo: el cero incluye su consumo en reposo"));
  float mv = acs.calibrarCero(N_CERO, SEPARACION_CERO_US);
  Serial.printf("# CERO %.1f mV en el pin = %.0f mV en el chip (%d lecturas; esperado ~1667 / 2500)\n", mv,
                mv * FACTOR_DIVISOR, N_CERO);
  if (mv < 1400 || mv > 1950)
    Serial.println(F("# AVISO cero fuera de 1400..1950 mV: revisar VCC (5 V), GND y el divisor"));
  t0Ventana = micros();
  nVentana = 0;
  sumaVentana = 0;
}

void procesar(String linea) {
  linea.trim();
  if (linea.isEmpty()) return;
  char cmd = linea[0];
  String resto = linea.substring(1);
  resto.trim();
  switch (cmd) {
    case 'a': {
      if (resto.isEmpty()) { Serial.println(F("# ERROR uso: a <grados> (0..90)")); return; }
      float g = resto.toFloat();
      if (g < 0 || g > GRADOS_MAX) {
        Serial.printf("# AVISO %.1f grados fuera de 0..%.0f: se recorta\n", g, GRADOS_MAX);
        g = constrain(g, 0.0f, GRADOS_MAX);
      }
      bool estabaSuelto = pinza.suelto();
      fase = Fase::NADA;
      pinza.irA(usDeGrados(g));
      Serial.printf("# VA %.1f grados (%u us)%s\n", gradosDeUs(pinza.destinoUs()), pinza.destinoUs(),
                    estabaSuelto ? " (estaba suelto: salto directo)" : "");
      break;
    }
    case 'g': {
      float g = resto.isEmpty() ? G_AGARRE : constrain(resto.toFloat(), 0.0f, GRADOS_MAX);
      if (pinza.suelto() || !pinza.enDestino() || gradosDeUs(pinza.actualUs()) < g + 10) {
        Serial.printf("# ERROR la pinza tiene que estar abierta y quieta (a 90) antes de g\n");
        return;
      }
      gCierre = g;
      fase = Fase::REF;
      sumaI = 0;
      nI = 0;
      Serial.printf("# AGARRE: midiendo abierta (%.1f grados), después cierra a %.1f\n", gradosDeUs(pinza.actualUs()), g);
      break;
    }
    case 'c': calibrar(); break;
    case 's': fase = Fase::NADA; pinza.soltar(); Serial.println(F("# SUELTO")); break;
    case 'w':
      if (!resto.isEmpty()) {
        w = max(0.0f, resto.toFloat());
        pinza.velocidad(w * US_POR_GRADO);
      }
      Serial.printf("# W %.1f grados/s\n", w);
      break;
    case 'e': estado(); break;
    case '?': ayuda(); break;
    default: Serial.printf("# ERROR comando desconocido: %s (\"?\" para ayuda)\n", linea.c_str());
  }
}

void leerSerie() {
  static String buf;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { procesar(buf); buf = ""; }
    else if (ch >= 0x20 && ch <= 0x7E && buf.length() < 40) buf += ch;  // descarta basura (p. ej. al arrancar)
  }
}

void setup() {
  // Primero los motores del brazo: EN y PWM en LOW.
  pinMode(PIN_BRAZO_EN, OUTPUT);
  digitalWrite(PIN_BRAZO_EN, LOW);
  for (int p : PINES_PWM_BRAZO) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

  Serial.begin(115200);
  delay(300);
  Serial.println(F("\n# 28-corriente-acs712: servo de apertura (GPIO 4) + ACS712 (GPIO 15)"));
  Serial.printf("# Chip %s rev %d. Motores del brazo deshabilitados (EN %d en LOW).\n", ESP.getChipModel(),
                ESP.getChipRevision(), PIN_BRAZO_EN);
  if (!acs.begin(PIN_ACS712, SENS_MV_POR_A, FACTOR_DIVISOR, SIGNO)) {
    Serial.println(F("# ERROR parámetros del ACS712"));
    while (true) delay(1000);
  }
  if (!pinza.begin(PIN_SERVO_PINZA, CANAL_PINZA, PINZA_ABIERTO_US, PINZA_CERO_US)) {
    Serial.printf("# ERROR no se pudo configurar el LEDC del GPIO %d\n", PIN_SERVO_PINZA);
    while (true) delay(1000);
  }
  pinza.velocidad(w * US_POR_GRADO);
  Serial.println(F("# Servo SUELTO (sin pulsos). Midiendo el cero..."));
  calibrar();
  ayuda();
  estado();
  Serial.println(F("t_ms,grados,mV_crudo,I_A"));
}

void loop() {
  leerSerie();
  pinza.update();

  uint32_t ahora = micros();
  // Lectura k de la ventana en t0 + k · PERIODO / N (sin acumular error de redondeo).
  if (nVentana < N_PROMEDIO && (int32_t)(ahora - (t0Ventana + (uint32_t)nVentana * PERIODO_US / N_PROMEDIO)) >= 0) {
    sumaVentana += acs.leerMv();
    nVentana++;
  }
  if (nVentana >= N_PROMEDIO && (int32_t)(ahora - (t0Ventana + PERIODO_US)) >= 0) {
    float mv = (float)sumaVentana / nVentana;
    float i = acs.amperes(mv);
    t0Ventana += PERIODO_US;
    if ((int32_t)(ahora - t0Ventana) > (int32_t)PERIODO_US) t0Ventana = ahora;  // se atrasó (p. ej. calibrar): sin ráfaga
    nVentana = 0;
    sumaVentana = 0;

    if (pinza.suelto()) Serial.printf("%lu,nan,%.1f,%.3f\n", (unsigned long)millis(), mv, i);
    else Serial.printf("%lu,%.1f,%.1f,%.3f\n", (unsigned long)millis(), gradosDeUs(pinza.actualUs()), mv, i);

    // Prueba on/off del agarre.
    if (fase != Fase::NADA && pinza.suelto()) {
      fase = Fase::NADA;
      Serial.println(F("# AGARRE cancelado: servo suelto"));
    }
    switch (fase) {
      case Fase::REF:
      case Fase::MEDIR:
        sumaI += i;
        if (++nI >= N_MEDIR) {
          float im = sumaI / nI;
          sumaI = 0;
          nI = 0;
          if (fase == Fase::REF) {
            iRef = im;
            pinza.irA(usDeGrados(gCierre));
            fase = Fase::CERRANDO;
          } else {
            float di = im - iRef;
            const char *r = di > DI_SI_A ? "SI" : (di < DI_NO_A ? "NO" : "DUDOSO");
            Serial.printf("# AGARRO %s: dI=%.2f A (abierta %.2f, cerrada %.2f)\n", r, di, iRef, im);
            fase = Fase::NADA;
          }
        }
        break;
      case Fase::CERRANDO:
        if (pinza.enDestino()) { fase = Fase::ASENTAR; tFase = millis(); }
        break;
      case Fase::ASENTAR:
        if (millis() - tFase >= T_ASENTAR_MS) fase = Fase::MEDIR;
        break;
      default: break;
    }

    // Protección: soltar si se queda arriba del corte demasiado tiempo.
    if (!pinza.suelto() && fabsf(i) > I_CORTE_A) {
      if (!sobreCorte) { sobreCorte = true; tInicioSobre = millis(); }
      else if (millis() - tInicioSobre >= T_CORTE_MS) {
        pinza.soltar();
        Serial.printf("# CORTE |I| > %.1f A durante %u ms: servo SUELTO\n", I_CORTE_A, (unsigned)T_CORTE_MS);
        sobreCorte = false;
      }
    } else {
      sobreCorte = false;
    }
  }
}
