#include <Wire.h>
#include <Adafruit_BNO08x.h>

// ============================================================================
//  AUTODIAGNOSTICO ELECTRONICO I2C / GY-BNO085 PARA TEENSY 4.1 + PLACA FR4
//  Memoria de Titulo — Ingenieria Civil Aeroespacial, Universidad de Concepcion
//  - Prueba 1: Osciloscopio ADC (12 bits) en Pin 19 (SCL) y Pin 18 (SDA)
//  - Prueba 2: Escaner de cortocircuitos/fugas contra pines vecinos en la PCB
//  - Prueba 3: Escaner I2C detallado (ACK / NACK / Timeout)
//  - Prueba 4: Arranque BNO085 probando 0x4A primero (y 0x4B) + 10 cuaterniones
// ============================================================================

Adafruit_BNO08x bno08x(-1);
sh2_SensorValue_t sensorValue;

const int otros_pines[] = {
  0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 13, 14, 15, 16, 17, 20, 21, 22, 23, 24, 28, 29, 36
};
const int N_OTROS = sizeof(otros_pines) / sizeof(otros_pines[0]);

float adcAVoltios(int raw) {
  return (raw * 3.30f) / 4095.0f;
}

void medirOsciloscopioADC(int pin, const char* nombre, float &v_min, float &v_max, float &v_prom) {
  int raw_min = 4095;
  int raw_max = 0;
  uint32_t suma = 0;
  const int N_MUESTRAS = 2000;

  for (int i = 0; i < N_MUESTRAS; i++) {
    int r = analogRead(pin);
    if (r < raw_min) raw_min = r;
    if (r > raw_max) raw_max = r;
    suma += (uint32_t)r;
    delayMicroseconds(10); // ~20 ms en total -> cubre 1 ciclo completo de 50 Hz
  }

  v_min  = adcAVoltios(raw_min);
  v_max  = adcAVoltios(raw_max);
  v_prom = adcAVoltios((int)(suma / N_MUESTRAS));

  const char* diag = "";
  if (v_min > 3.15f && (v_max - v_min) < 0.08f) {
    diag = "OK (pull-up 1.8 kOhm externo / 4.7 kOhm modulo firme en 3.3V)";
  } else if ((v_max - v_min) > 0.30f) {
    diag = "FLOTANTE / FALSO CONTACTO (oscila captando 50 Hz)";
  } else if (v_prom < 3.05f) {
    diag = "CAIDA DE TENSION / FUGA hacia GND u otro pin";
  } else {
    diag = "LEVE RUIDO / revisar firmeza del conector";
  }

  Serial.printf("  %-13s -> min=%.2fV | max=%.2fV | prom=%.2fV  => %s\n",
                nombre, v_min, v_max, v_prom, diag);
}

void recuperarBusI2C() {
  const int PIN_SDA = 18;
  const int PIN_SCL = 19;
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, OUTPUT);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(10);

  for (int i = 0; i < 16; i++) {
    digitalWrite(PIN_SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_SCL, HIGH);
    delayMicroseconds(10);
  }

  pinMode(PIN_SDA, OUTPUT);
  digitalWrite(PIN_SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(PIN_SCL, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_SDA, HIGH);
  delayMicroseconds(10);
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  delay(20);
}

void ejecutarDiagnostico() {
  Serial.println("\n======================================================================");
  Serial.println("  DIAGNOSTICO I2C + IMU GY-BNO085 (Teensy 4.1 Pines 18/19)");
  Serial.println("======================================================================");

  // --------------------------------------------------------------------------
  // PRUEBA 1: Osciloscopio ADC en alta impedancia
  // --------------------------------------------------------------------------
  pinMode(18, INPUT);
  pinMode(19, INPUT);
  analogReadResolution(12);
  delay(5);

  Serial.println("[PRUEBA 1] Osciloscopio ADC (20 ms, sin pull-ups internos Teensy):");
  float min19, max19, prom19;
  float min18, max18, prom18;
  medirOsciloscopioADC(19, "Pin 19 (SCL)", min19, max19, prom19);
  medirOsciloscopioADC(18, "Pin 18 (SDA)", min18, max18, prom18);

  // --------------------------------------------------------------------------
  // PRUEBA 2: Escaner de cortocircuitos / fugas cruzadas
  // --------------------------------------------------------------------------
  Serial.println("[PRUEBA 2] Buscando cortos/fugas entre 18/19 y pines vecinos FR4:");
  bool hallo_fuga = false;

  // Corto directo 18 <-> 19
  pinMode(18, OUTPUT);
  digitalWrite(18, LOW);
  delay(1);
  float v19_con_18low = adcAVoltios(analogRead(19));
  pinMode(18, INPUT);

  pinMode(19, OUTPUT);
  digitalWrite(19, LOW);
  delay(1);
  float v18_con_19low = adcAVoltios(analogRead(18));
  pinMode(19, INPUT);
  delay(2);

  if (v19_con_18low < 2.50f || v18_con_19low < 2.50f) {
    Serial.printf("  [!] CORTO ENTRE SDA(18) Y SCL(19)! (V19=%.2fV, V18=%.2fV)\n",
                  v19_con_18low, v18_con_19low);
    hallo_fuga = true;
  }

  float base19 = adcAVoltios(analogRead(19));
  float base18 = adcAVoltios(analogRead(18));
  for (int i = 0; i < N_OTROS; i++) {
    int p = otros_pines[i];
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
    delay(1);
    float v19 = adcAVoltios(analogRead(19));
    float v18 = adcAVoltios(analogRead(18));
    pinMode(p, INPUT);

    if ((base19 - v19) > 0.25f) {
      Serial.printf("  [!] FUGA / CONTACTO DETECTADO entre Pin 19 (SCL) y Pin %d (cayo %.2fV -> %.2fV)\n",
                    p, base19, v19);
      hallo_fuga = true;
    }
    if ((base18 - v18) > 0.25f) {
      Serial.printf("  [!] FUGA / CONTACTO DETECTADO entre Pin 18 (SDA) y Pin %d (cayo %.2fV -> %.2fV)\n",
                    p, base18, v18);
      hallo_fuga = true;
    }
  }
  if (!hallo_fuga) {
    Serial.println("  -> Cero fugas ni cortos detectados contra los pines vecinos.");
  }

  // --------------------------------------------------------------------------
  // PRUEBA 3: Escaner I2C detallado
  // --------------------------------------------------------------------------
  Serial.println("[PRUEBA 3] Escaner I2C (Wire 18/19 a 100 kHz):");
  recuperarBusI2C();
  Wire.begin();
  Wire.setClock(100000);
  delay(50);

  int cnt_ack = 0, cnt_nack = 0, cnt_err4 = 0;
  uint8_t err_4A = 255, err_4B = 255;

  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      cnt_ack++;
      Serial.printf("  -> ACK recibido en direccion 0x%02X\n", addr);
    } else if (err == 2) {
      cnt_nack++;
    } else {
      cnt_err4++;
    }
    if (addr == 0x4A) err_4A = err;
    if (addr == 0x4B) err_4B = err;
  }
  Serial.printf("  Resumen scan: %d ACK (err=0) | %d NACK (err=2) | %d bloqueos/timeout (err=4/otros)\n",
                cnt_ack, cnt_nack, cnt_err4);
  Serial.printf("  Detalle IMU -> 0x4A: codigo=%u | 0x4B: codigo=%u  (0=OK, 2=No responde, 4=Bus trabado)\n",
                err_4A, err_4B);

  // --------------------------------------------------------------------------
  // PRUEBA 4: Intento bno08x.begin_I2C (0x4A primero, luego 0x4B)
  // --------------------------------------------------------------------------
  Serial.println("[PRUEBA 4] Intentando inicializar Adafruit_BNO08x (0x4A primero)...");
  delay(300);
  bool ok = false;
  uint8_t addr_ok = 0;
  if (bno08x.begin_I2C(0x4A, &Wire)) {
    ok = true; addr_ok = 0x4A;
  } else {
    delay(200);
    if (bno08x.begin_I2C(0x4B, &Wire)) {
      ok = true; addr_ok = 0x4B;
    }
  }

  if (ok) {
    Serial.printf("  >>> EXITO TOTAL: BNO085 inicializado en 0x%02X! Leyendo 10 cuaterniones:\n", addr_ok);
    Wire.setClock(400000);
    bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 5000);
    int leidos = 0;
    unsigned long t0 = millis();
    while (leidos < 10 && (millis() - t0) < 2000) {
      if (bno08x.getSensorEvent(&sensorValue) &&
          sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
        leidos++;
        Serial.printf("    [%2d/10] q = [%.4f, %.4f, %.4f, %.4f]\n",
                      leidos,
                      sensorValue.un.gameRotationVector.real,
                      sensorValue.un.gameRotationVector.i,
                      sensorValue.un.gameRotationVector.j,
                      sensorValue.un.gameRotationVector.k);
      }
    }
    if (leidos == 0) {
      Serial.println("    [!] Se abrio I2C pero no llegaron paquetes SH2 en 2 s.");
    }
  } else {
    Serial.println("  [!] Fallo begin_I2C tanto en 0x4A como en 0x4B.");
  }
}

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && (millis() - t0 < 2500));

  // Espera limpia de arranque SIN tocar pines 18/19 para que el BNO085 complete su boot
  delay(1500);
}

void loop() {
  ejecutarDiagnostico();
  Serial.println("\n(Repitiendo diagnostico en 4 segundos... puedes probar desconectando/moviendo conectores)");
  delay(4000);
}
