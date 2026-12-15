#pragma once
#include <Arduino.h>

// ACS712 por el ADC del ESP32 (Arduino core 2.x, analogReadMilliVolts, atenuación 11 dB). Sin Serial ni pines fijos.
// La salida del chip (2,5 V con 0 A a VCC = 5 V) llega al pin a través de un divisor: mV_chip = mV_pin · factorDivisor.
//   I [A] = signo · (mV_pin − cero) · factorDivisor / mvPorA
// Sensibilidad: 185 mV/A (05B), 100 (20A), 66 (30A).
class ACS712 {
public:
  bool begin(int pin, float mvPorA, float factorDivisor, int signo = 1);

  uint32_t leerMv() const { return analogReadMilliVolts(pin_); }  // una lectura del pin, mV

  // Cero bloqueante: promedio de n lecturas separadas separacionUs (llamar con 0 A en el sensor). Devuelve mV del pin.
  float calibrarCero(int n, uint32_t separacionUs);
  void cero(float mvPin) { cero_ = mvPin; }
  float cero() const { return cero_; }

  float amperes(float mvPin) const { return signo_ * (mvPin - cero_) * factor_ / mvPorA_; }

  void signo(int s) { signo_ = s < 0 ? -1 : 1; }
  int signo() const { return signo_; }
  float mvPorA() const { return mvPorA_; }
  float factorDivisor() const { return factor_; }

private:
  int pin_ = -1;
  float mvPorA_ = 185, factor_ = 1, cero_ = 0;
  int signo_ = 1;
};
