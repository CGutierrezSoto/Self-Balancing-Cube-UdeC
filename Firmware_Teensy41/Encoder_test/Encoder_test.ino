// ============================================================================
//  TEST UNITARIO DE ENCODER MAGNETICO AS5048A (PWM 14-bit) + TEENSY 4.1
//  Memoria de Titulo — Ingenieria Civil Aeroespacial, Universidad de Concepcion
// ============================================================================
//  Senal PWM AS5048A (~1 kHz): pulso minimo ~3-4 us (0°), maximo ~900-920 us (360°).
//  Pin por defecto: Pin 9 (en Placa Madre FR4: ENC1=Pin 10, ENC2=Pin 9, ENC3=Pin 8).
// ============================================================================

#include <SimpleFOC.h>

const int PIN_PWM_ENCODER = 9;
MagneticSensorPWM sensor = MagneticSensorPWM(PIN_PWM_ENCODER, 3, 915);
void doPWM() { sensor.handlePWM(); }

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println("==================================================");
  Serial.println("      PRUEBA ENCODER AS5048A (PWM) + TEENSY       ");
  Serial.println("==================================================");

  sensor.init();
  sensor.enableInterrupt(doPWM);

  Serial.printf("Encoder inicializado en Pin %d!\n", PIN_PWM_ENCODER);
  Serial.println("Gira la campana del motor lentamente con los dedos (0 a 360°).");
  Serial.println("--------------------------------------------------");
}

void loop() {
  sensor.update();

  float angulo_rad = sensor.getAngle();
  float angulo_deg = fmodf(angulo_rad * 180.0f / PI, 360.0f);
  if (angulo_deg < 0.0f) angulo_deg += 360.0f;

  Serial.printf("Angulo: %5.1f°  |  Radianes: %+6.2f  |  Pulso: %d us\n",
                angulo_deg, angulo_rad, sensor.pulse_length_us);
  delay(100);
}
