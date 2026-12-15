#include "ACS712.h"

bool ACS712::begin(int pin, float mvPorA, float factorDivisor, int signo) {
  if (pin < 0 || mvPorA <= 0 || factorDivisor <= 0) return false;
  pin_ = pin;
  mvPorA_ = mvPorA;
  factor_ = factorDivisor;
  signo_ = signo < 0 ? -1 : 1;
  pinMode(pin_, INPUT);
  analogSetPinAttenuation(pin_, ADC_11db);
  leerMv();  // la primera lectura configura el canal
  return true;
}

float ACS712::calibrarCero(int n, uint32_t separacionUs) {
  if (n < 1) n = 1;
  uint64_t suma = 0;
  for (int i = 0; i < n; i++) {
    suma += leerMv();
    delayMicroseconds(separacionUs);
  }
  cero_ = (float)suma / n;
  return cero_;
}
