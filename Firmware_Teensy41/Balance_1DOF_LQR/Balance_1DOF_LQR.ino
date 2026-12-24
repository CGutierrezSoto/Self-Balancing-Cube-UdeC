// ============================================================================
//  ETAPA INTERMEDIA (1-DOF): PENDULO INVERTIDO CON 1 RUEDA DE REACCION (LQI)
//  Memoria de Titulo — Ingenieria Civil Aeroespacial, Universidad de Concepcion
//  Banco de Pruebas Fisico ADCS basado en un Pendulo Invertido Tridimensional
// ============================================================================
//  Arquitectura de tiempo real:
//    - Actuacion : 1x iFlight GM3506 + SimpleFOCMini (DRV8313) a 25 kHz (SVPWM)
//    - Encoder   : 1x AS5048A (14 bits PWM, Pin 9) con autocalibracion de reloj
//    - IMU       : GY-BNO085 en I2C0 (Pines 18/19, 400 kHz) a 200 Hz (GRV+Gyro)
//    - Control   : LQI en voltaje u_q a 1 kHz con perfiles 's'/'b'/'r' (diseno_LQR_1DOF.m)
//                  y auto-centrado integral anti-windup (K4) del centro de masa
// ============================================================================

#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <SimpleFOC.h>

// ============================================================================
//  1. PINOUT Y PARAMETROS ELECTRICOS / CONTROL LQI
// ============================================================================
const int PIN_IN1         = 4;
const int PIN_IN2         = 5;
const int PIN_IN3         = 6;
const int PIN_EN          = 7;
const int PIN_PWM_ENCODER = 9;
const int PIN_I2C_SDA     = 18;
const int PIN_I2C_SCL     = 19;

const float V_FUENTE = 12.0f;    // [V] Tension DC de la fuente de laboratorio
const float V_MAX    = 7.0f;     // [V] Limite lineal SpaceVectorPWM @ 12 V (12/sqrt(3))
const float R_FASE   = 5.6f;     // [Ohm] Resistencia fase-fase GM3506
const float KT_MOTOR = 0.07845f; // [N*m/A] Constante de par nominal GM3506

// Ventanas de enganche automatico con histeresis y corte de seguridad
const float         ANGULO_ENGANCHE_DEG       = 2.0f;  // [deg] Zona vertical para enganchar
const float         VEL_ENGANCHE_RADS         = 0.30f; // [rad/s] Quietud angular maxima
const unsigned long TIEMPO_QUIETO_ENGANCHE_MS = 200;   // [ms] Espera continua antes de activar
const float         ANGULO_CORTE_DEG          = 15.0f; // [deg] Corte y frenado si supera +-15 deg

// Ganancias LQI 1-DOF (Q = diag([600, 25, 0.004, 0.0005]), barrido en R):
//   - Suave ('s', R=2.50):       K1 = 1.01, K2 =  6.63, K3 = 0.1927, K4 = 0.0141
//   - Equilibrado ('b', R=0.50): K1 = 1.42, K2 = 10.49, K3 = 0.2306, K4 = 0.0316 [POR DEFECTO]
//   - Rigido ('r', R=0.25):      K1 = 1.78, K2 = 13.74, K3 = 0.2665, K4 = 0.0447
float K1_ang   = 1.42f;   // [V / deg]
float K2_gyro  = 10.49f;  // [V / (rad/s)]
float K3_rueda = 0.2306f; // [V / (rad/s)] (> Ke_eff = 0.0892)
float K4_trim  = 0.0316f; // [V / rad]

// ============================================================================
//  2. INSTANCIAS DE HARDWARE E INTERRUPCION DE ENCODER PWM
// ============================================================================
Adafruit_BNO08x   bno08x(-1);
sh2_SensorValue_t sensorValue;

BLDCMotor         motor  = BLDCMotor(11);
BLDCDriver3PWM    driver = BLDCDriver3PWM(PIN_IN1, PIN_IN2, PIN_IN3, PIN_EN);
MagneticSensorPWM sensor = MagneticSensorPWM(PIN_PWM_ENCODER, 3, 915);

void doPWM() { sensor.handlePWM(); }

// Variables ISR para autocalibracion del reloj interno PWM del AS5048A (4115 clocks)
volatile unsigned long ultimo_flanco_subida_us = 0;
volatile unsigned long suma_periodos_us        = 0;
volatile unsigned int  conteo_periodos         = 0;

void medirPeriodoISR() {
  unsigned long ahora = micros();
  if (ultimo_flanco_subida_us > 0) {
    unsigned long dt = ahora - ultimo_flanco_subida_us;
    if (dt >= 750 && dt <= 1150) {
      suma_periodos_us += dt;
      conteo_periodos++;
    }
  }
  ultimo_flanco_subida_us = ahora;
}

// ============================================================================
//  3. VARIABLES DE ESTADO INERCIAL, RUEDA Y CONTROL
// ============================================================================
float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
float gyro_x = 0.0f, gyro_y = 0.0f, gyro_z = 0.0f;
float roll_deg = 0.0f, pitch_deg = 0.0f;
float roll_ref = 0.0f, pitch_ref = 0.0f;
float rate_roll_rads  = 0.0f; // d(roll)/dt proyectado en 3D [rad/s]
float rate_pitch_rads = 0.0f; // d(pitch)/dt proyectado en 3D [rad/s]
float omega_filt_rads = 0.0f;

float angulo_prev_vel = 0.0f;
float vel_rueda_rads  = 0.0f;
float int_vel_rueda   = 0.0f;

// Configuracion de operacion verificada en montaje 1-DOF
int   eje_activo     = 1;     // 0 = Roll (X), 1 = Pitch (Y)
float signo_control  = -1.0f; // -1.0 para que el torque de reaccion se oponga a la caida
bool  sistema_armado = true;  // '0' desarma, '1' arma
bool  balance_activo = false;
bool  frenando_rueda = false;
bool  auto_trim_on   = true;  // 'a' activa/desactiva integrador K4
bool  modo_csv       = false; // 'm' alterna telemetria legible (10 Hz) <-> CSV (50 Hz)

unsigned long ultimo_lqr_us           = 0;
unsigned long ultimo_imu_us           = 0;
unsigned long ultimo_vel_us           = 0;
unsigned long ultimo_print_ms         = 0;
unsigned long inicio_zona_enganche_ms = 0;

// ============================================================================
//  4. ADQUISICION IMU, CINEMATICA 3D Y RECUPERACION DEL BUS I2C
// ============================================================================
void recuperarBusI2C() {
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, OUTPUT);
  digitalWrite(PIN_I2C_SCL, HIGH);
  delayMicroseconds(10);

  for (int i = 0; i < 16; i++) {
    digitalWrite(PIN_I2C_SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(10);
  }

  pinMode(PIN_I2C_SDA, OUTPUT);
  digitalWrite(PIN_I2C_SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(PIN_I2C_SCL, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_I2C_SDA, HIGH);
  delayMicroseconds(10);
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, INPUT_PULLUP);
  delay(20);
}

bool leerEventoIMU() {
  if (!bno08x.getSensorEvent(&sensorValue)) return false;
  if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
    qw = sensorValue.un.gameRotationVector.real;
    qx = sensorValue.un.gameRotationVector.i;
    qy = sensorValue.un.gameRotationVector.j;
    qz = sensorValue.un.gameRotationVector.k;
    return true;
  }
  if (sensorValue.sensorId == SH2_GYROSCOPE_CALIBRATED) {
    gyro_x = sensorValue.un.gyroscope.x;
    gyro_y = sensorValue.un.gyroscope.y;
    gyro_z = sensorValue.un.gyroscope.z;
    return true;
  }
  return false;
}

void actualizarEulerYTasas() {
  float sinr_cosp = 2.0f * (qw * qx + qy * qz);
  float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
  roll_deg        = atan2f(sinr_cosp, cosr_cosp) * 180.0f / PI;

  float sinp = 2.0f * (qw * qy - qz * qx);
  if (fabsf(sinp) >= 1.0f) pitch_deg = copysignf(90.0f, sinp);
  else                     pitch_deg = asinf(sinp) * 180.0f / PI;

  // Proyeccion cinematica exacta 3D del vector giroscopio sobre d(pitch)/dt y d(roll)/dt
  float cosp_sq = sinr_cosp * sinr_cosp + cosr_cosp * cosr_cosp;
  float cosp    = sqrtf(cosp_sq);
  if (cosp > 0.05f) {
    rate_pitch_rads = (cosr_cosp * gyro_y - sinr_cosp * gyro_z) / cosp;
    rate_roll_rads  = gyro_x + (sinp * (sinr_cosp * gyro_y + cosr_cosp * gyro_z)) / cosp_sq;
  } else {
    rate_pitch_rads = gyro_y;
    rate_roll_rads  = gyro_x;
  }
}

// ============================================================================
//  5. PERFILES LQI, TARA Y DIAGNOSTICO DE ROCE LIBRE
// ============================================================================
void calibrarEquilibrio() {
  actualizarEulerYTasas();
  roll_ref                = roll_deg;
  pitch_ref               = pitch_deg;
  balance_activo          = false;
  inicio_zona_enganche_ms = 0;
  int_vel_rueda           = 0.0f;
  omega_filt_rads         = 0.0f;
  if (fabsf(vel_rueda_rads) > 1.5f) {
    frenando_rueda = true;
    motor.enable();
  } else {
    frenando_rueda = false;
    motor.move(0.0f);
    motor.disable();
  }
  Serial.printf("\n[%6.1fs] >>> [TARA OK] Posicion actual de la IMU fijada como 0.00° de equilibrio.\n",
                millis() * 0.001f);
}

void cargarPerfil(const char* nombre, float k1, float k2, float k3, float k4) {
  // Preserva el angulo de equilibrio aprendido por K4_trim al cambiar de perfil en vuelo
  float trim_deg = (K1_ang > 0.01f) ? (K4_trim * int_vel_rueda / K1_ang) : 0.0f;
  K1_ang = k1; K2_gyro = k2; K3_rueda = k3; K4_trim = k4;
  float max_int = (K1_ang * 6.0f) / max(K4_trim, 0.001f);
  int_vel_rueda = constrain((trim_deg * K1_ang) / max(K4_trim, 0.001f), -max_int, max_int);
  Serial.printf("\n[%6.1fs] >>> [PERFIL %s] K1=%.2f | K2=%.2f | K3=%.4f | K4=%.4f\n",
                millis() * 0.001f, nombre, K1_ang, K2_gyro, K3_rueda, K4_trim);
}

void ejecutarTestRoceRueda() {
  balance_activo          = false;
  frenando_rueda          = false;
  inicio_zona_enganche_ms = 0;
  Serial.printf("\n[%6.1fs] >>> [TEST DE ROCE] 1/2: Acelerando rueda con +5.0 V durante 1.2 s...\n",
                millis() * 0.001f);
  motor.enable();
  unsigned long t_ini = millis();
  while (millis() - t_ini < 1200) {
    motor.loopFOC();
    motor.move(5.0f);
  }
  sensor.update();
  float ang0 = sensor.getAngle();
  delay(20);
  sensor.update();
  float ang1        = sensor.getAngle();
  float rpm_inicial = fabsf((ang1 - ang0) / 0.020f) * 60.0f / (2.0f * PI);

  // Cortar corriente por completo (0 A) y medir desaceleracion libre
  motor.move(0.0f);
  motor.disable();
  Serial.printf("[%6.1fs] >>> [TEST DE ROCE] 2/2: Motor APAGADO (0 A) a %.0f RPM. Midiendo giro libre...\n",
                millis() * 0.001f, rpm_inicial);

  unsigned long t_corte    = millis();
  float         rpm_actual = rpm_inicial;
  float         ang_prev   = ang1;
  while (rpm_actual > 15.0f && (millis() - t_corte) < 15000) {
    delay(50);
    sensor.update();
    float ang_now = sensor.getAngle();
    rpm_actual    = fabsf((ang_now - ang_prev) / 0.050f) * 60.0f / (2.0f * PI);
    ang_prev      = ang_now;
  }
  float t_libre_s = (millis() - t_corte) * 0.001f;
  Serial.printf("[%6.1fs] >>> [RESULTADO ROCE] De %.0f RPM a 0 RPM en %.2f s (sin corriente):\n",
                millis() * 0.001f, rpm_inicial, t_libre_s);
  if (rpm_inicial < 50.0f) {
    Serial.println("    -> ¡ALERTA! La rueda NO giro (<50 RPM). Revisa fuente 12V o conexiones.");
  } else if (t_libre_s < 2.2f) {
    Serial.println("    -> ¡ROCE MECANICO ALTO! Se frena rapido (<2.2 s). Revisa pernos M4.");
  } else {
    Serial.println("    -> Giro libre de la rueda OK (>2.2 s sin roce critico).");
  }

  angulo_prev_vel = sensor.getAngle();
  vel_rueda_rads  = 0.0f;
  ultimo_vel_us   = micros();
  ultimo_imu_us   = ultimo_vel_us;
  ultimo_lqr_us   = ultimo_vel_us;
}

// ============================================================================
//  6. MENU E INTERFAZ DE COMANDOS SERIE
// ============================================================================
void imprimirMenu() {
  Serial.println("==========================================================================");
  Serial.println("  COMANDOS INTERACTIVOS EN MONITOR SERIE (envia el caracter y Enter):     ");
  Serial.println("  'z' -> Fijar posicion vertical actual como 0.00° (Tara de equilibrio)   ");
  Serial.println("  't' -> Test automatico de ROCE LIBRE de la rueda (acelera y suelta 0 A) ");
  Serial.println("  'i' -> Invertir sentido de giro de la reaccion (+1 <-> -1)              ");
  Serial.println("  'e' -> Cambiar eje activo de la IMU: Roll (X) <-> Pitch (Y)             ");
  Serial.println("  's' / 'b' / 'r' -> Cargar perfil MATLAB: Suave / Equilibrado / Rigido   ");
  Serial.println("  'p' / 'P' -> Subir / Bajar ganancia de angulo K1 (+0.20 / -0.20)        ");
  Serial.println("  'd' / 'D' -> Subir / Bajar ganancia de giroscopio K2 (+0.50 / -0.50)    ");
  Serial.println("  'w' / 'W' -> Subir / Bajar ganancia de rueda K3 (+0.010 / -0.010)       ");
  Serial.println("  'a' -> Activar / Desactivar auto-centrado integral del CoM (K4)         ");
  Serial.println("  'm' -> Alternar formato Monitor Serie (10 Hz) <-> CSV (50 Hz MATLAB)    ");
  Serial.println("  '1' -> Armar controlador LQI  |  '0' -> Apagar motor (0 W)              ");
  Serial.println("  'h' -> Mostrar este menu                                                ");
  Serial.println("==========================================================================");
  Serial.printf("  [GANANCIAS ACTIVAS] K1=%.2f V/deg | K2=%.2f V/(rad/s) | K3=%.4f | K4=%.4f\n",
                K1_ang, K2_gyro, K3_rueda, K4_trim);
  Serial.println("==========================================================================");
}

void procesarComandosSerie() {
  if (Serial.available() <= 0) return;
  char c = Serial.read();

  if (c == 'z' || c == 'Z') {
    calibrarEquilibrio();
  } else if (c == 't' || c == 'T') {
    ejecutarTestRoceRueda();
  } else if (c == 'i' || c == 'I') {
    signo_control           = -signo_control;
    int_vel_rueda           = 0.0f;
    inicio_zona_enganche_ms = 0;
    Serial.printf("\n[%6.1fs] >>> Sentido de reaccion invertido. Signo actual: %s\n",
                  millis() * 0.001f, signo_control > 0 ? "+1.0" : "-1.0");
  } else if (c == 'e' || c == 'E') {
    eje_activo              = (eje_activo == 0) ? 1 : 0;
    int_vel_rueda           = 0.0f;
    inicio_zona_enganche_ms = 0;
    Serial.printf("\n[%6.1fs] >>> Eje IMU activo cambiado a: %s\n",
                  millis() * 0.001f, eje_activo == 0 ? "ROLL (X)" : "PITCH (Y)");
  } else if (c == 'p') {
    K1_ang += 0.20f;
    Serial.printf("\n[%6.1fs] >>> K1_ang = %.2f V/deg\n", millis() * 0.001f, K1_ang);
  } else if (c == 'P') {
    K1_ang = max(0.20f, K1_ang - 0.20f);
    Serial.printf("\n[%6.1fs] >>> K1_ang = %.2f V/deg\n", millis() * 0.001f, K1_ang);
  } else if (c == 'd') {
    K2_gyro += 0.50f;
    Serial.printf("\n[%6.1fs] >>> K2_gyro = %.2f V/(rad/s)\n", millis() * 0.001f, K2_gyro);
  } else if (c == 'D') {
    K2_gyro = max(0.0f, K2_gyro - 0.50f);
    Serial.printf("\n[%6.1fs] >>> K2_gyro = %.2f V/(rad/s)\n", millis() * 0.001f, K2_gyro);
  } else if (c == 'w') {
    K3_rueda += 0.010f;
    Serial.printf("\n[%6.1fs] >>> K3_rueda = %.4f V/(rad/s)\n", millis() * 0.001f, K3_rueda);
  } else if (c == 'W') {
    K3_rueda = max(0.0f, K3_rueda - 0.010f);
    Serial.printf("\n[%6.1fs] >>> K3_rueda = %.4f V/(rad/s)\n", millis() * 0.001f, K3_rueda);
  } else if (c == 's' || c == 'S') {
    cargarPerfil("LQI SUAVE (R=2.50)", 1.01f, 6.63f, 0.1927f, 0.0141f);
  } else if (c == 'b' || c == 'B') {
    cargarPerfil("LQI EQUILIBRADO (R=0.50)", 1.42f, 10.49f, 0.2306f, 0.0316f);
  } else if (c == 'r' || c == 'R') {
    cargarPerfil("LQI RIGIDO (R=0.25)", 1.78f, 13.74f, 0.2665f, 0.0447f);
  } else if (c == 'a' || c == 'A') {
    auto_trim_on = !auto_trim_on;
    if (!auto_trim_on) int_vel_rueda = 0.0f;
    Serial.printf("\n[%6.1fs] >>> Auto-centrado integral (K4): %s\n",
                  millis() * 0.001f, auto_trim_on ? "ACTIVO" : "APAGADO");
  } else if (c == 'm' || c == 'M') {
    modo_csv = !modo_csv;
    if (modo_csv) {
      Serial.println("\nt_ms,theta_deg,omega_rads,vel_rueda_rpm,u_q_V,tau_est_mNm");
    }
  } else if (c == '0') {
    sistema_armado          = false;
    balance_activo          = false;
    frenando_rueda          = false;
    inicio_zona_enganche_ms = 0;
    motor.move(0.0f);
    motor.disable();
    Serial.printf("\n[%6.1fs] >>> MOTOR APAGADO (0 W). Envia '1' para volver a armar.\n",
                  millis() * 0.001f);
  } else if (c == '1') {
    sistema_armado          = true;
    inicio_zona_enganche_ms = 0;
    int_vel_rueda           = 0.0f;
    Serial.printf("\n[%6.1fs] >>> CONTROLADOR ARMADO (Sosten la cara vertical a +-%.1f° por %.1fs para enganchar).\n",
                  millis() * 0.001f, ANGULO_ENGANCHE_DEG, TIEMPO_QUIETO_ENGANCHE_MS * 0.001f);
  } else if (c == 'h' || c == '?') {
    imprimirMenu();
  }
}

// ============================================================================
//  7. SETUP Y LOOP PRINCIPAL EN TIEMPO REAL (1 kHz)
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println("==========================================================================");
  Serial.println("  PRUEBA EQUILIBRIO 1-DOF (LQI): TEENSY 4.1 + FUENTE 12V + PROTOBOARD     ");
  Serial.println("  Driver: Pines 4,5,6 (EN=7) | Encoder PWM: Pin 9 | IMU I2C: Pines 18/19  ");
  Serial.println("==========================================================================");

  // Paso 1/3: Inicializar IMU GY-BNO085 por I2C con recuperacion automatica
  Serial.println(">>> Paso 1/3: Inicializando IMU BNO085 en bus I2C0 (Pines 18/19)...");
  bool imu_ok = false;
  for (int intento = 1; intento <= 5; intento++) {
    recuperarBusI2C();
    Wire.begin();
    Wire.setClock(100000);
    delay(50);
    if (bno08x.begin_I2C(0x4B) || bno08x.begin_I2C(0x4A)) {
      imu_ok = true;
      break;
    }
    Serial.printf("    [Reintento %d/5] Liberando bus I2C del BNO085...\n", intento);
    Wire.end();
    delay(200);
  }
  if (!imu_ok) {
    Serial.println("¡ERROR: No se detecto el BNO085 tras 5 intentos! Verifica SDA(18) y SCL(19).");
    while (1) delay(100);
  }

  Wire.setClock(400000);
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 5000); // 200 Hz sin deriva magnetica
  bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 5000); // 200 Hz
  Serial.println("    -> BNO085 conectado y reportando a 200 Hz.");

  // Paso 2/3: Medir periodo exacto del reloj PWM del AS5048A
  Serial.println(">>> Paso 2/3: Midiendo periodo del reloj PWM del AS5048A (Pin 9)...");
  pinMode(PIN_PWM_ENCODER, INPUT);
  ultimo_flanco_subida_us = 0;
  suma_periodos_us        = 0;
  conteo_periodos         = 0;
  attachInterrupt(digitalPinToInterrupt(PIN_PWM_ENCODER), medirPeriodoISR, RISING);
  delay(150);
  detachInterrupt(digitalPinToInterrupt(PIN_PWM_ENCODER));

  float periodo_pwm_us = 915.0f;
  if (conteo_periodos >= 10) {
    periodo_pwm_us = (float)suma_periodos_us / (float)conteo_periodos;
  }
  int min_us = lroundf(periodo_pwm_us * (12.0f / 4115.0f));
  int max_us = lroundf(periodo_pwm_us * (4107.0f / 4115.0f));
  Serial.printf("    -> Periodo PWM medido: %.1f us | Rango exacto: min = %d us, max = %d us\n",
                periodo_pwm_us, min_us, max_us);

  sensor = MagneticSensorPWM(PIN_PWM_ENCODER, min_us, max_us);
  sensor.enableInterrupt(doPWM);
  delay(50);
  sensor.init();
  delay(50);
  sensor.update();

  // Paso 3/3: Inicializar Driver a 25 kHz y calibrar cero electrico FOC
  driver.voltage_power_supply = V_FUENTE;
  driver.voltage_limit        = V_FUENTE;
  driver.pwm_frequency        = 25000;
  if (!driver.init()) {
    Serial.println("ERROR: Fallo driver.init()");
    while (1) delay(100);
  }

  motor.linkDriver(&driver);
  motor.linkSensor(&sensor);
  motor.voltage_sensor_align = 2.2f;
  motor.voltage_limit        = V_MAX;
  motor.controller           = MotionControlType::torque;
  motor.foc_modulation       = FOCModulationType::SpaceVectorPWM;
  motor.init();

  Serial.println(">>> Paso 3/3: Calibrando cero electrico FOC (NO TOCAR LA RUEDA)...");
  if (!motor.initFOC()) {
    Serial.println("ERROR en initFOC(). Revisa alimentacion 12V y las 3 fases del motor.");
    motor.disable();
    while (1) delay(100);
  }

  unsigned long t0 = millis();
  while (millis() - t0 < 250) leerEventoIMU();

  sensor.update();
  angulo_prev_vel = sensor.getAngle();
  vel_rueda_rads  = 0.0f;
  ultimo_vel_us   = micros();
  calibrarEquilibrio();

  imprimirMenu();
  Serial.println(">>> INSTRUCCION:");
  Serial.println("    1) Sosten la cara vertical en su punto de equilibrio y envia 'z'.");
  Serial.printf("    2) Tras una caida, basta llevarla a +-%.1f° y mantenerla quieta %.1f s:\n",
                ANGULO_ENGANCHE_DEG, TIEMPO_QUIETO_ENGANCHE_MS * 0.001f);
  Serial.println("       reenganchara suave sin necesidad de reenviar 'z'.");
  Serial.println("    3) El integrador auto-centrara el CoM hasta +-8° devolviendo la rueda a 0 RPM.");

  ultimo_lqr_us   = micros();
  ultimo_imu_us   = ultimo_lqr_us;
  ultimo_print_ms = millis();
}

void loop() {
  // 0. Conmutacion FOC continua
  if (balance_activo || frenando_rueda) {
    motor.loopFOC();
  } else {
    sensor.update();
  }

  procesarComandosSerie();

  unsigned long ahora_us = micros();
  unsigned long ahora_ms = millis();

  // 1. Lectura IMU BNO085 cada 2.0 ms (500 Hz)
  if (ahora_us - ultimo_imu_us >= 2000) {
    ultimo_imu_us = ahora_us;
    if (bno08x.wasReset()) {
      bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 5000);
      bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 5000);
    }
    if (leerEventoIMU()) {
      actualizarEulerYTasas();
    }
    if (balance_activo || frenando_rueda) {
      motor.loopFOC();
    }
  }

  // 2. Estado angular del pendulo 1-DOF respecto a la tara
  float theta_deg      = (eje_activo == 0) ? (roll_deg - roll_ref) : (pitch_deg - pitch_ref);
  float omega_raw_rads = (eje_activo == 0) ? rate_roll_rads : rate_pitch_rads;
  while (theta_deg >  180.0f) theta_deg -= 360.0f;
  while (theta_deg < -180.0f) theta_deg += 360.0f;

  // 3. Logica de enganche con histeresis y quietud (+-2.0° durante 0.2 s; corte > +-15.0°)
  if (sistema_armado) {
    if (!balance_activo && !frenando_rueda) {
      bool en_reposo = (fabsf(theta_deg) < ANGULO_ENGANCHE_DEG) &&
                       (fabsf(omega_filt_rads) < VEL_ENGANCHE_RADS) &&
                       (fabsf(vel_rueda_rads) < 3.0f);
      if (en_reposo) {
        if (inicio_zona_enganche_ms == 0) {
          inicio_zona_enganche_ms = ahora_ms;
        } else if (ahora_ms - inicio_zona_enganche_ms >= TIEMPO_QUIETO_ENGANCHE_MS) {
          balance_activo          = true;
          inicio_zona_enganche_ms = 0;
          int_vel_rueda           = 0.0f;
          omega_filt_rads         = 0.0f;
          motor.enable();
          if (!modo_csv) {
            Serial.printf("[%6.1fs] >>> [ENGANCHADO] Lazo cerrado LQI estabilizando!\n",
                          ahora_ms * 0.001f);
          }
        }
      } else {
        inicio_zona_enganche_ms = 0;
      }
    } else if (balance_activo && fabsf(theta_deg) > ANGULO_CORTE_DEG) {
      balance_activo          = false;
      frenando_rueda          = true;
      inicio_zona_enganche_ms = 0;
      int_vel_rueda           = 0.0f;
      if (!modo_csv) {
        Serial.printf("[%6.1fs] >>> [CORTE SEGURIDAD] Inclinacion > %.1f°. Frenando rueda a 0 RPM...\n",
                      ahora_ms * 0.001f, ANGULO_CORTE_DEG);
      }
    }
  }

  // 4. Ley de control LQI a 1 kHz (cada 1000 us)
  if (ahora_us - ultimo_lqr_us >= 1000) {
    float dt      = (ahora_us - ultimo_lqr_us) * 1e-6f;
    ultimo_lqr_us = ahora_us;

    omega_filt_rads = 0.65f * omega_raw_rads + 0.35f * omega_filt_rads;

    if (balance_activo) {
      if (auto_trim_on && fabsf(theta_deg) < 8.0f && fabsf(omega_filt_rads) < 0.8f) {
        float max_int = (K1_ang * 6.0f) / max(K4_trim, 0.001f);
        int_vel_rueda = constrain(int_vel_rueda + vel_rueda_rads * dt, -max_int, max_int);
      }
      float u_q = signo_control * (K1_ang * theta_deg + K2_gyro * omega_filt_rads)
                  + K3_rueda * vel_rueda_rads
                  + K4_trim  * int_vel_rueda;
      motor.move(constrain(u_q, -V_MAX, V_MAX));
    } else if (frenando_rueda) {
      if (fabsf(vel_rueda_rads) > 1.5f) {
        motor.move(constrain(-0.12f * vel_rueda_rads, -6.0f, 6.0f));
      } else {
        frenando_rueda = false;
        motor.move(0.0f);
        motor.disable();
      }
    }
  }

  // 5. Estimador filtrado de velocidad de rueda a 200 Hz (cada 5 ms) con banda muerta
  if (ahora_us - ultimo_vel_us >= 5000) {
    float dt_vel     = (ahora_us - ultimo_vel_us) * 1e-6f;
    ultimo_vel_us    = ahora_us;
    float ang_actual = sensor.getAngle();
    float vel_inst   = (ang_actual - angulo_prev_vel) / dt_vel;
    angulo_prev_vel  = ang_actual;
    vel_rueda_rads   = 0.75f * vel_rueda_rads + 0.25f * vel_inst;
    if (fabsf(vel_rueda_rads) < 0.35f) vel_rueda_rads = 0.0f;
  }

  // 6. Telemetria por Monitor Serie (10 Hz legible / 50 Hz CSV de 6 columnas)
  unsigned long intervalo_ms = modo_csv ? 20 : 100;
  if (ahora_ms - ultimo_print_ms >= intervalo_ms) {
    ultimo_print_ms = ahora_ms;
    float rpm_rueda = vel_rueda_rads * 60.0f / (2.0f * PI);
    float uq_actual = balance_activo ? motor.voltage.q : 0.0f;
    float tau_mNm   = (uq_actual / R_FASE) * KT_MOTOR * 1000.0f;

    if (modo_csv) {
      Serial.printf("%lu,%.2f,%.3f,%.1f,%.2f,%.1f\n",
                    ahora_ms, theta_deg, omega_filt_rads, rpm_rueda, uq_actual, tau_mNm);
    } else {
      Serial.printf("[%6.1fs | %s | %s] Ang: %+6.2f° | Gyro: %+6.2f rad/s || Uq: %+5.2f V (%+5.1f mNm) | Rueda: %+6.0f RPM\n",
                    ahora_ms * 0.001f,
                    balance_activo ? "ACTIVO" : "ESPERA",
                    eje_activo == 0 ? "ROLL(X)" : "PITCH(Y)",
                    theta_deg, omega_filt_rads, uq_actual, tau_mNm, rpm_rueda);
    }
  }
}
