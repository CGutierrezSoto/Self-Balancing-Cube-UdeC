// ============================================================================
//  TEST UNITARIO IMU GY-BNO085 (I2C0 Pines 18/19) + TEENSY 4.1
//  Memoria de Titulo — Ingenieria Civil Aeroespacial, Universidad de Concepcion
// ============================================================================
//  Verifica comunicacion I2C a 400 kHz, lectura de cuaterniones (q), velocidades
//  angulares calibradas [p, q, r] y frecuencia real de muestreo (200 Hz).
// ============================================================================

#include <Wire.h>
#include <Adafruit_BNO08x.h>

Adafruit_BNO08x   bno08x;
sh2_SensorValue_t sensorValue;

float         qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
float         p = 0.0f, q_gyro = 0.0f, r = 0.0f; // [rad/s]
unsigned long contador_muestras = 0;
unsigned long tiempo_tasa       = 0;
unsigned long tiempo_print      = 0;
float         tasa_hz           = 0.0f;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2500);

  Serial.println("==================================================");
  Serial.println("   BNO085: LECTURA DE CUATERNIONES (q) Y GYRO     ");
  Serial.println("==================================================");

  Wire.begin();
  Wire.setClock(400000);

  if (!bno08x.begin_I2C(0x4B)) {
    Serial.println("Aviso: No detectado en 0x4B. Intentando en 0x4A...");
    if (!bno08x.begin_I2C(0x4A)) {
      Serial.println("¡ERROR: No se pudo comunicar con el BNO085!");
      while (1) delay(10);
    }
  }

  Serial.println(">>> ¡BNO085 CONECTADO EXITOSAMENTE! <<<");
  if (!bno08x.enableReport(SH2_ROTATION_VECTOR, 5000)) {
    Serial.println("Error habilitando SH2_ROTATION_VECTOR");
  }
  if (!bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 5000)) {
    Serial.println("Error habilitando SH2_GYROSCOPE_CALIBRATED");
  }

  Serial.println("--------------------------------------------------");
  tiempo_tasa  = millis();
  tiempo_print = millis();
}

void loop() {
  if (bno08x.wasReset()) {
    Serial.println("Alerta: El BNO085 se reinicio. Reconfigurando reportes...");
    bno08x.enableReport(SH2_ROTATION_VECTOR, 5000);
    bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 5000);
  }

  while (bno08x.getSensorEvent(&sensorValue)) {
    contador_muestras++;
    if (sensorValue.sensorId == SH2_ROTATION_VECTOR) {
      qw = sensorValue.un.rotationVector.real;
      qx = sensorValue.un.rotationVector.i;
      qy = sensorValue.un.rotationVector.j;
      qz = sensorValue.un.rotationVector.k;
    } else if (sensorValue.sensorId == SH2_GYROSCOPE_CALIBRATED) {
      p      = sensorValue.un.gyroscope.x;
      q_gyro = sensorValue.un.gyroscope.y;
      r      = sensorValue.un.gyroscope.z;
    }
  }

  if (millis() - tiempo_tasa >= 1000) {
    tasa_hz           = contador_muestras * 1000.0f / (float)(millis() - tiempo_tasa);
    contador_muestras = 0;
    tiempo_tasa       = millis();
  }

  if (millis() - tiempo_print >= 50) {
    tiempo_print = millis();

    float sinr_cosp = 2.0f * (qw * qx + qy * qz);
    float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
    float roll_deg  = atan2f(sinr_cosp, cosr_cosp) * 180.0f / PI;

    float sinp      = 2.0f * (qw * qy - qz * qx);
    float pitch_deg = (fabsf(sinp) >= 1.0f) ? copysignf(90.0f, sinp) : asinf(sinp) * 180.0f / PI;

    float siny_cosp = 2.0f * (qw * qz + qx * qy);
    float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
    float yaw_deg   = atan2f(siny_cosp, cosy_cosp) * 180.0f / PI;

    Serial.printf("Tasa: %3d Hz | q:[%+.3f,%+.3f,%+.3f,%+.3f] | Gyro:[%+.2f,%+.2f,%+.2f] r/s | Euler:[%+5.1f,%+5.1f,%+5.1f]°\n",
                  (int)tasa_hz, qw, qx, qy, qz, p, q_gyro, r, roll_deg, pitch_deg, yaw_deg);
  }
}
