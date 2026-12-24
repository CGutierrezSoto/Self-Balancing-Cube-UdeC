// ============================================================================
//  CONTROLADOR CUBLI 3-DOF + 3 ARISTAS (TEENSY 4.1 + PLACA MADRE FR4)
//  Memoria de Titulo — Ingenieria Civil Aeroespacial, Universidad de Concepcion
//  Banco de Pruebas Fisico ADCS basado en un Pendulo Invertido Tridimensional
// ============================================================================
//  Arquitectura de tiempo real:
//    - Actuacion  : 3x iFlight GM3506 + 3x SimpleFOCMini (DRV8313) a 25 kHz
//                   con submodulos FlexPWM1..4 sincronizados por hardware
//    - Encoders   : 3x AS5048A (14 bits PWM) con autocalibracion de reloj
//    - IMU        : GY-BNO085 en I2C0 (400 kHz, pull-ups externos 1.8 kOhm),
//                   callback directo SH-2 > 200 Hz (GRV + Gyro + Acc)
//    - Estimacion : Observador Dinamico Discreto (Kalman estacionario 1 kHz,
//                   OE3) basado en (A, B) + u_q, con compensacion en S^2
//    - Control    : LQI 3-DOF / 1-DOF a 1 kHz con filtro Notch 30 Hz + 2 polos
//                   en rama derivativa y calibracion ortonormal 3D en EEPROM
// ============================================================================

#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_BNO08x.h>
#include <SimpleFOC.h>

// ============================================================================
//  1. CONFIGURACION DE HARDWARE Y PINOUT (PLACA MADRE FR4 + TEENSY 4.1)
// ============================================================================
// Eje 1 (Driver 1 en C14, compatible con 1-DOF)
#define M1_IN1        4
#define M1_IN2        5
#define M1_IN3        6
#define M1_EN         7
#define ENC1_PIN     10  // Emparejado con Motor 1 (Driver 1 en C14)

// Eje 2 (Driver 2 en C19)
#define M2_IN1        2
#define M2_IN2       22
#define M2_IN3       23
#define M2_EN         3
#define ENC2_PIN      9  // Emparejado con Motor 2 (Driver 2 en C19)

// Eje 3 (Driver 3 en C24)
#define M3_IN1       28
#define M3_IN2       29
#define M3_IN3       36
#define M3_EN        24
#define ENC3_PIN      8  // Emparejado con Motor 3 (Driver 3 en C24)

// IMU GY-BNO085 en I2C0 (SDA = Pin 18, SCL = Pin 19)
#define BNO08X_RESET -1
#define PIN_I2C_SDA  18
#define PIN_I2C_SCL  19

// ============================================================================
//  2. PARAMETROS FISICOS, LIMITES DE SEGURIDAD Y CONSTANTES KALMAN (OE3)
// ============================================================================
// NOTA: Ajustar V_FUENTE al voltaje DC real medido en bornera (ej. 13.86f en
// fuente de laboratorio o ~11.8f / 12.0f con bateria LiPo 3S, con V_MAX <= V/sqrt(3)).
const float V_FUENTE = 13.86f;    // [V] Tension DC medida de la fuente
const float V_MAX    = 8.00f;     // [V] Limite lineal exacto SVPWM (13.86/sqrt(3))
const float R_FASE   = 5.6f;      // [Ohm] Resistencia fase-fase GM3506
const float KT_MOTOR = 0.07845f;  // [N*m/A] Constante de par GM3506

// Ventanas de enganche automatico con histeresis y corte de seguridad
const float         ANGULO_ENGANCHE_DEG = 2.0f;  // [deg] Cono vertical para enganchar
const float         VEL_ENGANCHE_RADS   = 0.30f; // [rad/s] Quietud angular del cubo
const float         RUEDA_QUIETA_RADS   = 3.0f;  // [rad/s] (~29 RPM) rueda casi detenida
const unsigned long TIEMPO_QUIETO_MS    = 250;   // [ms] Permanencia continua antes de activar
const float         ANGULO_CORTE_DEG    = 12.0f; // [deg] Corte y frenado activo si supera 12 deg

// Temporizacion SH-2 GY-BNO085 (GRV -> Gyro -> Acc en orden estricto, Datasheet p.44)
const uint32_t IMU_REPORT_US = 4000; // [us] Intervalo solicitado (GRV/Gyro ~330 Hz, Acc ~155 Hz)
const uint32_t IMU_POLL_US   = 1100; // [us] Sondeo I2C sin saturar ISR del Cortex-M0+

// Filtro Biquad Notch amortiguado (f0 = 30 Hz, zz = 0.20, zp = 0.90 a fs = 1 kHz)
// seguido de cascada de 2 polos (fc ~28-30 Hz) en modo VERTICE
const float NOTCH_B0     =  0.8877614f;
const float NOTCH_B1     = -1.6810730f;
const float NOTCH_B2     =  0.8236250f;
const float NOTCH_A1     = -1.6810730f;
const float NOTCH_A2     =  0.7113864f;
const float ALPHA_GYRO_V =  0.24f;
const float ALPHA_OBS_W  =  0.24f;

// Constantes del modelo fisico y ganancias Kalman discretas (diseno_observador_3DOF.m)
const float OBS_G        = 9.810f;       // [m/s^2]
const float OBS_M_GL_JV  = 62.618591f;   // M*g*l_v / J_v [1/s^2] (Vertice O)
const float OBS_M_GL_JE  = 70.657442f;   // M*g*l_e / J_e [1/s^2] (Arista)
const float OBS_INV_JV   = 53.410244f;   // 1/J_v [1/(kg*m^2)]
const float OBS_INV_JE   = 73.811633f;   // 1/J_e [1/(kg*m^2)]
const float OBS_INV_JYAW = 73.811633f;   // 1/J_yaw aprox [1/(kg*m^2)]
const float OBS_INV_JW   = 5128.205128f; // 1/J_w_eff [1/(kg*m^2)] (rotor + rueda PETG)
const float OBS_G_TAU    = 0.015500f;    // [N*m/V] ganancia par SimpleFOC u_q identificada
const float OBS_CM       = 0.000919f;    // [N*m*s/rad] amortiguamiento electromecanico
const float OBS_R_IMU    = 0.1250f;      // [m] distancia pivote O -> GY-BNO085

// Ganancias Kalman discretas L_v (4x3, Vertice O, Ts = 1 ms, DARE idare)
const float OBS_LV[4][3] = {
  { +0.000178f, +0.001397f, -0.000029f },
  { +0.000004f, +0.537684f, +0.000005f },
  { -0.001487f, +0.000225f, +0.457698f },
  { +0.000311f, -0.000311f, +0.000010f }
};

// Ganancias Kalman discretas L_e (4x3, Arista, Ts = 1 ms, DARE idare)
const float OBS_LE[4][3] = {
  { +0.000132f, +0.001384f, -0.000027f },
  { -0.000009f, +0.617631f, +0.000006f },
  { -0.004018f, +0.000456f, +0.457689f },
  { +0.000469f, -0.000224f, +0.000006f }
};

// ============================================================================
//  3. ALGEBRA VECTORIAL 3D, FILTRO BIQUAD NOTCH Y ESTRUCTURA EEPROM
// ============================================================================
struct Vec3 {
  float x, y, z;
};

static inline Vec3  v3(float x, float y, float z) { return {x, y, z}; }
static inline Vec3  v3_add(Vec3 a, Vec3 b)        { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline Vec3  v3_sub(Vec3 a, Vec3 b)        { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline Vec3  v3_scale(Vec3 a, float s)     { return {a.x * s, a.y * s, a.z * s}; }
static inline float v3_dot(Vec3 a, Vec3 b)        { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3  v3_cross(Vec3 a, Vec3 b) {
  return {
    a.y * b.z - a.z * b.y,
    a.z * b.x - a.x * b.z,
    a.x * b.y - a.y * b.x
  };
}
static inline float v3_norm(Vec3 a) { return sqrtf(v3_dot(a, a)); }
static inline Vec3  v3_normed(Vec3 a) {
  float n = v3_norm(a);
  if (n < 1e-6f) return {0.0f, 0.0f, 1.0f};
  return v3_scale(a, 1.0f / n);
}

// Vector de inclinacion eje-angulo entre u_act y u_ref en S^2 (escala = 1 rad o 180/PI deg)
static inline Vec3 calcularVectorInclinacion(Vec3 u_act, Vec3 u_ref, float escala, float &tilt_out) {
  Vec3  cr   = v3_cross(u_act, u_ref);
  float cr_n = v3_norm(cr);
  float dot  = constrain(v3_dot(u_act, u_ref), -1.0f, 1.0f);
  tilt_out   = atan2f(cr_n, dot) * escala;
  return (cr_n > 1e-6f) ? v3_scale(cr, tilt_out / cr_n) : v3(0.0f, 0.0f, 0.0f);
}

// Filtro Biquad Notch amortiguado a 30 Hz (1 kHz) por componente vectorial
static inline Vec3 filtrarNotch30Hz(Vec3 x, Vec3 &x1, Vec3 &x2, Vec3 &y1, Vec3 &y2) {
  Vec3 y = {
    NOTCH_B0 * x.x + NOTCH_B1 * x1.x + NOTCH_B2 * x2.x - NOTCH_A1 * y1.x - NOTCH_A2 * y2.x,
    NOTCH_B0 * x.y + NOTCH_B1 * x1.y + NOTCH_B2 * x2.y - NOTCH_A1 * y1.y - NOTCH_A2 * y2.y,
    NOTCH_B0 * x.z + NOTCH_B1 * x1.z + NOTCH_B2 * x2.z - NOTCH_A1 * y1.z - NOTCH_A2 * y2.z
  };
  x2 = x1;
  x1 = x;
  y2 = y1;
  y1 = y;
  return y;
}

// Firma y estructura binaria de EEPROM (NO alterar orden ni tipos para preservar calibracion)
const uint32_t CALIB_MAGIC = 0xC0B13D0FUL;

struct CalibCubli {
  uint32_t magic;
  float e_axis[3][3];     // Vectores unitarios de las 3 aristas desde O en marco IMU
  float u_ref_edge[3][3]; // Direcciones verticales "arriba" para Arista 1, 2 y 3
  float u_ref_vert[3];    // Direccion vertical "arriba" para el Vertice O
  float signo[3];         // Signos de reaccion (+1.0 / -1.0) para M1, M2, M3
};

// ============================================================================
//  4. INSTANCIAS DE PERIFERICOS Y ESTADO GLOBAL EN TIEMPO REAL
// ============================================================================
Adafruit_BNO08x bno08x(BNO08X_RESET);

BLDCMotor motor[3] = { BLDCMotor(11), BLDCMotor(11), BLDCMotor(11) };

BLDCDriver3PWM driver[3] = {
  BLDCDriver3PWM(M1_IN1, M1_IN2, M1_IN3, M1_EN),
  BLDCDriver3PWM(M2_IN1, M2_IN2, M2_IN3, M2_EN),
  BLDCDriver3PWM(M3_IN1, M3_IN2, M3_IN3, M3_EN)
};

MagneticSensorPWM sensor[3] = {
  MagneticSensorPWM(ENC1_PIN, 3, 915),
  MagneticSensorPWM(ENC2_PIN, 3, 915),
  MagneticSensorPWM(ENC3_PIN, 3, 915)
};

const int ENC_PINS[3] = { ENC1_PIN, ENC2_PIN, ENC3_PIN };
bool      motor_ok[3] = { false, false, false };

void doPWM0() { sensor[0].handlePWM(); }
void doPWM1() { sensor[1].handlePWM(); }
void doPWM2() { sensor[2].handlePWM(); }
typedef void (*ISRFunc)(void);
ISRFunc pwm_isrs[3] = { doPWM0, doPWM1, doPWM2 };

// Calibracion activa y asistente interactivo ('c' -> 'n' x3)
CalibCubli calib;
bool       calib_eeprom_ok  = false;
int        paso_calibracion = 0; // 0=inactivo, 1..3=Rueda 1..3 mirando al techo
Vec3       vec_capturado[3];

// Modo de operacion y banderas de seguridad (siempre arranca desarmado a 0 W)
int  modo_operacion   = 1;     // 1..3 = Arista k (1-DOF), 4 = Vertice O (3-DOF)
char perfil_activo    = 'b';   // 's' = Suave, 'b' = Equilibrado, 'r' = Rigido
bool sistema_armado   = false;
bool balance_activo   = false;
bool frenando_rueda   = false;
bool auto_trim_on     = true;
bool modo_csv         = false;
bool usar_obs_control = false; // false = IMU nativa (modo sombra), true = Observador OE3

// Ganancias LQI activas (actualizadas automaticamente segun modo y perfil)
float K1_ang   = 5.00f;   // [V / deg]
float K2_gyro  = 33.50f;  // [V / (rad/s)]
float K3_rueda = 0.2300f; // [V / (rad/s)]
float K4_trim  = 0.0316f; // [V / rad]
float K2_yaw   = 4.00f;   // [V / (rad/s)] amortiguamiento guiñada sobre vertice
float K3_yaw   = 0.080f;  // [V / (rad/s)] freno suave de giro comun ruedas

// Variables de IMU GY-BNO085 y filtros derivativos
float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
Vec3  u_imu      = {0.0f, 0.0f, 1.0f};
Vec3  gyro_raw   = {0.0f, 0.0f, 0.0f};
Vec3  acc_raw    = {0.0f, 0.0f, 9.81f};
float acc_sign   = 1.0f;  // Auto-verificado en setup() contra u_imu
bool  acc_valido = false;
bool  grv_nuevo  = false;

Vec3 gyro_filt = {0.0f, 0.0f, 0.0f}; // 1 polo (alpha 0.65) -> modo ARISTA
Vec3 gyro_n    = {0.0f, 0.0f, 0.0f}; // Salida Notch 30 Hz -> modo VERTICE
Vec3 gyro_nx1  = {0.0f, 0.0f, 0.0f};
Vec3 gyro_nx2  = {0.0f, 0.0f, 0.0f};
Vec3 gyro_ny1  = {0.0f, 0.0f, 0.0f};
Vec3 gyro_ny2  = {0.0f, 0.0f, 0.0f};
Vec3 gyro_v1   = {0.0f, 0.0f, 0.0f}; // Cascada 2 polos tras Notch -> modo VERTICE
Vec3 gyro_v    = {0.0f, 0.0f, 0.0f};

// Estados del Observador Dinamico OE3 (1 kHz)
Vec3  u_obs         = {0.0f, 0.0f, 1.0f};
Vec3  w_obs         = {0.0f, 0.0f, 0.0f};
Vec3  wo_nx1        = {0.0f, 0.0f, 0.0f}; // Memoria Notch 30 Hz exclusivo en rama derivativa w_obs
Vec3  wo_nx2        = {0.0f, 0.0f, 0.0f};
Vec3  wo_ny1        = {0.0f, 0.0f, 0.0f};
Vec3  wo_ny2        = {0.0f, 0.0f, 0.0f};
Vec3  w_obs_v1      = {0.0f, 0.0f, 0.0f};
Vec3  w_obs_v       = {0.0f, 0.0f, 0.0f};
Vec3  w_dot_acc     = {0.0f, 0.0f, 0.0f}; // Aceleracion suavizada emparejada al retardo de acc_raw
float ww_obs[3]     = {0.0f, 0.0f, 0.0f};
float ww_pred_f[3]  = {0.0f, 0.0f, 0.0f}; // Prediccion rueda emparejada al filtro encoder 200 Hz
Vec3  theta_off_obs = {0.0f, 0.0f, 0.0f};

// Cache 3D para transferencia bumpless al conmutar 'o' en vuelo
Vec3 ult_u_ref             = {0.0f, 0.0f, 1.0f};
Vec3 ult_theta_vec_deg     = {0.0f, 0.0f, 0.0f};
Vec3 ult_obs_theta_vec_deg = {0.0f, 0.0f, 0.0f};

// Estados de actuacion e integradores anti-windup
float ang_prev[3]    = {0.0f, 0.0f, 0.0f};
float vel_rueda[3]   = {0.0f, 0.0f, 0.0f};
float u_cmd[3]       = {0.0f, 0.0f, 0.0f};
float int_rueda_edge = 0.0f;
Vec3  int_ww_perp    = {0.0f, 0.0f, 0.0f};

// Telemetria instantanea y estadisticas internas OE3 (tasa nativa IMU > 200 Hz)
float         disp_ang_deg    = 0.0f, disp_ang_x_deg = 0.0f, disp_ang_y_deg = 0.0f, disp_omega     = 0.0f;
float         disp_obs_deg    = 0.0f, disp_obs_x_deg = 0.0f, disp_obs_y_deg = 0.0f, disp_omega_obs = 0.0f;
uint32_t      obs_exec_us     = 0;
uint32_t      cnt_grv         = 0, cnt_gyro = 0, cnt_acc = 0;
float         hz_grv          = 0.0f, hz_gyro = 0.0f, hz_acc = 0.0f, hz_imu_real = 0.0f;
uint32_t      obs_rmse_n      = 0, obs_cnt_us = 0;
double        obs_sse_tot     = 0.0, obs_sse_x = 0.0, obs_sse_y = 0.0, obs_sum_us = 0.0;
float         obs_max_err_deg = 0.0f;
bool          obs_en_vuelo    = false;
bool          obs_congelado   = false;

// Temporizadores de lazos en tiempo real
unsigned long ultimo_imu_us           = 0;
unsigned long ultimo_lqr_us           = 0;
unsigned long ultimo_vel_us           = 0;
unsigned long ultimo_print_ms         = 0;
unsigned long ultimo_hz_ms            = 0;
unsigned long inicio_zona_enganche_ms = 0;

// Variables ISR para medicion de periodo PWM de los encoders AS5048A
volatile unsigned long t_rise_prev      = 0;
volatile unsigned long suma_periodos_us = 0;
volatile unsigned int  cuenta_periodos  = 0;

// ============================================================================
//  5. ADQUISICION SH-2 (>200 Hz), RECUPERACION I2C Y SINCRONIZACION FLEXPWM
// ============================================================================
void medirPeriodoISR() {
  unsigned long ahora = micros();
  if (t_rise_prev > 0) {
    unsigned long dt = ahora - t_rise_prev;
    if (dt >= 700 && dt <= 1200) {
      suma_periodos_us += dt;
      cuenta_periodos++;
    }
  }
  t_rise_prev = ahora;
}

void calibrarRelojEncoder(int idx, int &min_out, int &max_out) {
  int pin_enc = ENC_PINS[idx];
  pinMode(pin_enc, INPUT);
  t_rise_prev      = 0;
  suma_periodos_us = 0;
  cuenta_periodos  = 0;

  attachInterrupt(digitalPinToInterrupt(pin_enc), medirPeriodoISR, RISING);
  delay(150);
  detachInterrupt(digitalPinToInterrupt(pin_enc));

  float periodo_us = 915.0f;
  if (cuenta_periodos >= 10) {
    periodo_us = (float)suma_periodos_us / (float)cuenta_periodos;
  } else {
    Serial.printf("    [!] ADVERTENCIA Encoder %d (Pin %d): Sin pulsos PWM. Revisa conector F20.\n",
                  idx + 1, pin_enc);
  }

  min_out = lroundf(periodo_us * (12.0f / 4115.0f));
  max_out = lroundf(periodo_us * (4107.0f / 4115.0f));
  if (min_out < 2) min_out = 2;

  Serial.printf("    -> Encoder %d (Pin %d): Periodo = %.1f us | Rango = [%d .. %d] us\n",
                idx + 1, pin_enc, periodo_us, min_out, max_out);
}

void sincronizarRelojesFlexPWM() {
  IMXRT_FLEXPWM1.MCTRL &= ~FLEXPWM_MCTRL_RUN(15);
  IMXRT_FLEXPWM2.MCTRL &= ~FLEXPWM_MCTRL_RUN(15);
  IMXRT_FLEXPWM3.MCTRL &= ~FLEXPWM_MCTRL_RUN(15);
  IMXRT_FLEXPWM4.MCTRL &= ~FLEXPWM_MCTRL_RUN(15);

  for (int sm = 0; sm < 4; sm++) {
    IMXRT_FLEXPWM1.SM[sm].CTRL2 |= FLEXPWM_SMCTRL2_FRCEN | FLEXPWM_SMCTRL2_FORCE;
    IMXRT_FLEXPWM2.SM[sm].CTRL2 |= FLEXPWM_SMCTRL2_FRCEN | FLEXPWM_SMCTRL2_FORCE;
    IMXRT_FLEXPWM3.SM[sm].CTRL2 |= FLEXPWM_SMCTRL2_FRCEN | FLEXPWM_SMCTRL2_FORCE;
    IMXRT_FLEXPWM4.SM[sm].CTRL2 |= FLEXPWM_SMCTRL2_FRCEN | FLEXPWM_SMCTRL2_FORCE;
  }

  IMXRT_FLEXPWM1.MCTRL |= FLEXPWM_MCTRL_LDOK(15) | FLEXPWM_MCTRL_RUN(15);
  IMXRT_FLEXPWM2.MCTRL |= FLEXPWM_MCTRL_LDOK(15) | FLEXPWM_MCTRL_RUN(15);
  IMXRT_FLEXPWM3.MCTRL |= FLEXPWM_MCTRL_LDOK(15) | FLEXPWM_MCTRL_RUN(15);
  IMXRT_FLEXPWM4.MCTRL |= FLEXPWM_MCTRL_LDOK(15) | FLEXPWM_MCTRL_RUN(15);
}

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

void actualizarVectorIMU() {
  // Tercera fila de R(q)_{W<-B}: vector unitario "Arriba" en el marco local IMU
  float ux = 2.0f * (qx * qz - qw * qy);
  float uy = 2.0f * (qy * qz + qw * qx);
  float uz = 1.0f - 2.0f * (qx * qx + qy * qy);
  u_imu = v3_normed(v3(ux, uy, uz));
}

// Callback directo SH-2: decodifica todos los reportes concatenados en un mismo paquete SHTP
void callbackEventosSH2(void *cookie, sh2_SensorEvent_t *pEvent) {
  (void)cookie;
  sh2_SensorValue_t val;
  if (sh2_decodeSensorEvent(&val, pEvent) != SH2_OK) return;

  if (val.sensorId == SH2_GAME_ROTATION_VECTOR) {
    qw = val.un.gameRotationVector.real;
    qx = val.un.gameRotationVector.i;
    qy = val.un.gameRotationVector.j;
    qz = val.un.gameRotationVector.k;
    actualizarVectorIMU();
    cnt_grv++;
    grv_nuevo = true;
  } else if (val.sensorId == SH2_GYROSCOPE_CALIBRATED) {
    gyro_raw.x = val.un.gyroscope.x;
    gyro_raw.y = val.un.gyroscope.y;
    gyro_raw.z = val.un.gyroscope.z;
    cnt_gyro++;
  } else if (val.sensorId == SH2_ACCELEROMETER) {
    acc_raw.x = val.un.accelerometer.x;
    acc_raw.y = val.un.accelerometer.y;
    acc_raw.z = val.un.accelerometer.z;
    cnt_acc++;
    acc_valido = true;
  }
}

void habilitarReportesIMU() {
  sh2_setSensorCallback(callbackEventosSH2, NULL);
  sh2_setCalConfig(0); // Congela ZGO en vuelo (evita deriva del 0.00 deg); ZRO en mesa activo
  // Orden estricto GRV -> Gyro -> Acc (Datasheet BNO085 p.44)
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, IMU_REPORT_US);
  delay(15); sh2_service();
  bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, IMU_REPORT_US);
  delay(15); sh2_service();
  bno08x.enableReport(SH2_ACCELEROMETER,        IMU_REPORT_US);
  delay(15); sh2_service();
}

void servirIMU() {
  if (bno08x.wasReset()) habilitarReportesIMU();
  sh2_service();
}

static float leerHzConfigSensor(sh2_SensorId_t sid) {
  sh2_SensorConfig_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  if (sh2_getSensorConfig(sid, &cfg) == SH2_OK && cfg.reportInterval_us > 0) {
    return 1000000.0f / (float)cfg.reportInterval_us;
  }
  return 0.0f;
}

Vec3 promediarVectorArriba(unsigned long ms) {
  Vec3 suma = {0.0f, 0.0f, 0.0f};
  int  cnt  = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    uint32_t prev = cnt_grv;
    servirIMU();
    if (cnt_grv != prev) {
      suma = v3_add(suma, u_imu);
      cnt++;
    }
    delay(2);
  }
  return (cnt > 0) ? v3_normed(suma) : u_imu;
}

static inline void correrLoopFOCActivo() {
  if (modo_operacion <= 3) {
    int k = modo_operacion - 1;
    if (motor_ok[k]) motor[k].loopFOC();
  } else {
    for (int i = 0; i < 3; i++) {
      if (motor_ok[i]) motor[i].loopFOC();
    }
  }
}

// ============================================================================
//  6. OBSERVADOR DINAMICO DE ACTITUD (KALMAN ESTACIONARIO DISCRETO A 1 kHz)
// ============================================================================
void resetearEstadisticasObs() {
  obs_rmse_n      = 0;
  obs_sse_tot     = 0.0;
  obs_sse_x       = 0.0;
  obs_sse_y       = 0.0;
  obs_max_err_deg = 0.0f;
  obs_sum_us      = 0.0;
  obs_cnt_us      = 0;
  obs_en_vuelo    = false;
  obs_congelado   = false;
}

void imprimirResumenOE3(bool reiniciar) {
  if (obs_rmse_n > 0) {
    float rmse_tot = sqrtf((float)(obs_sse_tot / (double)obs_rmse_n));
    float rmse_x   = sqrtf((float)(obs_sse_x   / (double)obs_rmse_n));
    float rmse_y   = sqrtf((float)(obs_sse_y   / (double)obs_rmse_n));
    float mean_us  = (obs_cnt_us > 0) ? (float)(obs_sum_us / (double)obs_cnt_us) : (float)obs_exec_us;
    Serial.printf("\n================ RESUMEN OE3 EN HARDWARE (>200 Hz)%s ================\n",
                  obs_congelado ? " [CONGELADO]" : "");
    Serial.printf("  Muestras contrastadas (tasa IMU): N = %lu | GRV=%.0f Hz | Gyro=%.0f Hz | Acc=%.0f Hz\n",
                  (unsigned long)obs_rmse_n, hz_grv, hz_gyro, hz_acc);
    Serial.printf("  RMSE Total = %.3f° | RMSE_x = %.3f° | RMSE_y = %.3f° | Err Pico = %.3f°\n",
                  rmse_tot, rmse_x, rmse_y, obs_max_err_deg);
    Serial.printf("  Tiempo CPU Observador (1 kHz): medio = %.1f us (ultimo = %lu us) | Ctrl = %s\n",
                  mean_us, (unsigned long)obs_exec_us, usar_obs_control ? "OBSERVADOR" : "IMU NATIVA");
    Serial.println("===================================================================");
  } else {
    Serial.println("\n>>> [OE3] Sin muestras acumuladas aun.");
  }

  if (reiniciar) {
    resetearEstadisticasObs();
    if (balance_activo) obs_en_vuelo = true;
    Serial.println(">>> [OE3] Acumulador RMSE reiniciado.");
  }
}

void resetearObservador() {
  u_obs         = u_imu;
  w_obs         = gyro_raw;
  wo_nx1        = gyro_raw;
  wo_nx2        = gyro_raw;
  wo_ny1        = gyro_n;
  wo_ny2        = gyro_n;
  w_obs_v1      = gyro_v1;
  w_obs_v       = gyro_v;
  w_dot_acc     = {0.0f, 0.0f, 0.0f};
  theta_off_obs = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < 3; i++) {
    ww_obs[i]    = vel_rueda[i];
    ww_pred_f[i] = vel_rueda[i];
  }
}

void actualizarObservadorDinamico(float dt, Vec3 u_ref) {
  unsigned long t_ini = micros();

  Vec3 e0 = v3(calib.e_axis[0][0], calib.e_axis[0][1], calib.e_axis[0][2]);
  Vec3 e1 = v3(calib.e_axis[1][0], calib.e_axis[1][1], calib.e_axis[1][2]);
  Vec3 e2 = v3(calib.e_axis[2][0], calib.e_axis[2][1], calib.e_axis[2][2]);
  Vec3 e_ax[3]  = { e0, e1, e2 };
  Vec3 a_sig[3] = {
    v3_scale(e0, calib.signo[0]),
    v3_scale(e1, calib.signo[1]),
    v3_scale(e2, calib.signo[2])
  };

  // 1) Torques electromecanicos predichos desde las tensiones comandadas u_cmd y ww_obs
  float tau_m[3] = { 0.0f, 0.0f, 0.0f };
  Vec3  tau_vec  = { 0.0f, 0.0f, 0.0f };
  if (balance_activo || frenando_rueda) {
    for (int i = 0; i < 3; i++) {
      if (modo_operacion <= 3 && i != (modo_operacion - 1)) continue;
      tau_m[i] = OBS_G_TAU * u_cmd[i] - OBS_CM * ww_obs[i];
      tau_vec  = v3_add(tau_vec, v3_scale(a_sig[i], tau_m[i]));
    }
  }

  // 2) Vector de inclinacion estimado actual respecto a u_ref [rad]
  float tilt_o_rad = 0.0f;
  Vec3  th_o_rad   = calcularVectorInclinacion(u_obs, u_ref, 1.0f, tilt_o_rad);

  // 3) Aceleracion angular predicha por el modelo dinamico Newton-Euler linealizado
  bool modelo_activo = balance_activo;
  Vec3 w_dot_pred    = { 0.0f, 0.0f, 0.0f };
  if (modelo_activo) {
    if (modo_operacion == 4) {
      float tau_yaw    = v3_dot(tau_vec, u_ref);
      Vec3  tau_perp   = v3_sub(tau_vec, v3_scale(u_ref, tau_yaw));
      Vec3  th_eff     = v3_sub(th_o_rad, theta_off_obs);
      Vec3  w_dot_perp = v3_sub(v3_scale(th_eff, OBS_M_GL_JV), v3_scale(tau_perp, OBS_INV_JV));
      float w_dot_yaw  = -tau_yaw * OBS_INV_JYAW;
      w_dot_pred       = v3_add(w_dot_perp, v3_scale(u_ref, w_dot_yaw));
    } else {
      int   k       = modo_operacion - 1;
      Vec3  ek      = e_ax[k];
      float th_k    = v3_dot(v3_sub(th_o_rad, theta_off_obs), ek);
      float tau_k   = v3_dot(tau_vec, ek);
      float w_dot_k = OBS_M_GL_JE * th_k - OBS_INV_JE * tau_k;
      w_dot_pred    = v3_scale(ek, w_dot_k);
    }
  }

  // 4) Prediccion discreta a 1 kHz (cinematica punto medio en S^2 + dinamica ruedas)
  Vec3  w_mid  = v3_add(w_obs, v3_scale(w_dot_pred, 0.5f * dt));
  Vec3  u_pred = v3_normed(v3_sub(u_obs, v3_scale(v3_cross(w_mid, u_obs), dt)));
  Vec3  w_pred = v3_add(w_obs, v3_scale(w_dot_pred, dt));
  float ww_pred[3];
  for (int i = 0; i < 3; i++) {
    float ww_dot_i = OBS_INV_JW * tau_m[i] - v3_dot(w_dot_pred, a_sig[i]);
    ww_pred[i]   = ww_obs[i] + ww_dot_i * dt;
    ww_pred_f[i] = 0.95f * ww_pred_f[i] + 0.05f * ww_pred[i];
  }

  // 5) Compensacion fisica de aceleracion tangencial/centripeta (retardo emparejado)
  Vec3 f_acc  = v3_scale(acc_raw, acc_sign);
  Vec3 f_corr = f_acc;
  if (modelo_activo) {
    w_dot_acc   = v3_add(v3_scale(w_dot_pred, 0.15f), v3_scale(w_dot_acc, 0.85f));
    Vec3 r_vec  = v3_scale(u_ref, OBS_R_IMU);
    Vec3 a_tan  = v3_cross(w_dot_acc, r_vec);
    Vec3 a_cent = v3_cross(w_pred, v3_cross(w_pred, r_vec));
    f_corr      = v3_sub(f_acc, v3_add(a_tan, a_cent));
  } else {
    w_dot_acc = {0.0f, 0.0f, 0.0f};
  }

  float f_norm     = v3_norm(f_corr);
  float w_acc_gate = (acc_valido && f_norm > 2.0f) ? 1.0f : 0.0f;
  if (modelo_activo && w_acc_gate > 0.0f) {
    w_acc_gate /= (1.0f + 0.50f * v3_dot(w_dot_acc, w_dot_acc));
  }
  if (w_acc_gate > 0.0f && fabsf(f_norm - OBS_G) > 2.5f) {
    w_acc_gate *= 0.15f; // Compuerta anti-choque ante impactos mecanicos severos
  }
  Vec3 u_acc_corr = (f_norm > 2.0f) ? v3_scale(f_corr, 1.0f / f_norm) : u_pred;

  // Innovaciones: actitud en S^2, giroscopo directo (sin retardo Notch en u_obs) y encoders
  Vec3  e_th = v3_scale(v3_cross(u_acc_corr, u_pred), w_acc_gate);
  Vec3  e_w  = v3_sub(gyro_raw, w_pred);
  float e_ww[3];
  Vec3  e_ww_vec = { 0.0f, 0.0f, 0.0f };
  for (int i = 0; i < 3; i++) {
    e_ww[i]  = vel_rueda[i] - ww_pred_f[i];
    e_ww_vec = v3_add(e_ww_vec, v3_scale(a_sig[i], e_ww[i]));
  }

  // 6) Correccion optima Kalman con L_v (Vertice) o L_e (Arista)
  const float (*L)[3] = (modo_operacion == 4) ? OBS_LV : OBS_LE;

  float k_th_acc = modelo_activo ? L[0][0] : 0.020f;
  Vec3  delta_th = v3_add(v3_scale(e_th,     k_th_acc),
                   v3_add(v3_scale(e_w,      L[0][1]),
                          v3_scale(e_ww_vec, L[0][2])));
  u_obs = v3_normed(v3_sub(u_pred, v3_cross(delta_th, u_pred)));

  Vec3 delta_w = v3_add(v3_scale(e_th,     L[1][0]),
                 v3_add(v3_scale(e_w,      L[1][1]),
                        v3_scale(e_ww_vec, L[1][2])));
  w_obs = v3_add(w_pred, delta_w);

  for (int i = 0; i < 3; i++) {
    ww_obs[i] = ww_pred[i]
                + L[2][0] * v3_dot(e_th, a_sig[i])
                + L[2][1] * v3_dot(e_w,  a_sig[i])
                + L[2][2] * e_ww[i];
  }

  // Actualizacion del sesgo CoM bajo compuerta estricta de quietud (evita rectificacion DC)
  float max_ucmd = max(fabsf(u_cmd[0]), max(fabsf(u_cmd[1]), fabsf(u_cmd[2])));
  if (balance_activo) {
    if (tilt_o_rad < (2.0f * PI / 180.0f) && v3_norm(w_obs) < 0.12f && max_ucmd < 2.0f) {
      Vec3 delta_off = v3_add(v3_scale(e_th,     L[3][0]),
                       v3_add(v3_scale(e_w,      L[3][1]),
                              v3_scale(e_ww_vec, L[3][2])));
      theta_off_obs = v3_add(theta_off_obs, delta_off);
      if (modo_operacion == 4) {
        theta_off_obs = v3_sub(theta_off_obs, v3_scale(u_ref, v3_dot(theta_off_obs, u_ref)));
      } else {
        Vec3 ek = e_ax[modo_operacion - 1];
        theta_off_obs = v3_scale(ek, v3_dot(theta_off_obs, ek));
      }
      float n_off = v3_norm(theta_off_obs);
      const float MAX_OFF_RAD = 5.0f * PI / 180.0f;
      if (n_off > MAX_OFF_RAD) theta_off_obs = v3_scale(theta_off_obs, MAX_OFF_RAD / n_off);
    }
  } else {
    theta_off_obs = v3_scale(theta_off_obs, 0.990f);
  }

  // 7) Notch 30 Hz + 2 polos (ALPHA_OBS_W = 0.24) exclusivo sobre rama derivativa w_obs
  Vec3 w_obs_n = filtrarNotch30Hz(w_obs, wo_nx1, wo_nx2, wo_ny1, wo_ny2);
  w_obs_v1 = v3_add(v3_scale(w_obs_n,  ALPHA_OBS_W), v3_scale(w_obs_v1, 1.0f - ALPHA_OBS_W));
  w_obs_v  = v3_add(v3_scale(w_obs_v1, ALPHA_OBS_W), v3_scale(w_obs_v,  1.0f - ALPHA_OBS_W));

  obs_exec_us = (uint32_t)(micros() - t_ini);
  if (balance_activo || !obs_congelado) {
    obs_sum_us += (double)obs_exec_us;
    obs_cnt_us++;
  }
}

// ============================================================================
//  7. CALIBRACION ORTONORMAL 3D (DESCOMPOSICION POLAR) Y PERSISTENCIA EEPROM
// ============================================================================
static inline Vec3 getCol(const float m[3][3], int j) { return {m[0][j], m[1][j], m[2][j]}; }
static inline void setCol(float m[3][3], int j, Vec3 v) { m[0][j] = v.x; m[1][j] = v.y; m[2][j] = v.z; }

// Ortogonalizacion polar simetrica: E_{k+1} = 0.5 * (E_k + (E_k^-1)^T)
bool ortogonalizarPolar3x3(float M[3][3]) {
  for (int it = 0; it < 8; it++) {
    Vec3 c0 = getCol(M, 0), c1 = getCol(M, 1), c2 = getCol(M, 2);
    Vec3 r0 = v3_cross(c1, c2);
    Vec3 r1 = v3_cross(c2, c0);
    Vec3 r2 = v3_cross(c0, c1);
    float det = v3_dot(c0, r0);
    if (fabsf(det) < 0.25f) return false;
    float inv_det = 1.0f / det;
    setCol(M, 0, v3_scale(v3_add(c0, v3_scale(r0, inv_det)), 0.5f));
    setCol(M, 1, v3_scale(v3_add(c1, v3_scale(r1, inv_det)), 0.5f));
    setCol(M, 2, v3_scale(v3_add(c2, v3_scale(r2, inv_det)), 0.5f));
  }
  for (int j = 0; j < 3; j++) setCol(M, j, v3_normed(getCol(M, j)));
  return true;
}

void recalcularVerticalesDesdeEjes() {
  Vec3 e0  = v3(calib.e_axis[0][0], calib.e_axis[0][1], calib.e_axis[0][2]);
  Vec3 e1  = v3(calib.e_axis[1][0], calib.e_axis[1][1], calib.e_axis[1][2]);
  Vec3 e2  = v3(calib.e_axis[2][0], calib.e_axis[2][1], calib.e_axis[2][2]);

  Vec3 ue0 = v3_normed(v3_add(e1, e2));
  Vec3 ue1 = v3_normed(v3_add(e0, e2));
  Vec3 ue2 = v3_normed(v3_add(e0, e1));
  Vec3 uv  = v3_normed(v3_add(e0, v3_add(e1, e2)));

  calib.u_ref_edge[0][0] = ue0.x; calib.u_ref_edge[0][1] = ue0.y; calib.u_ref_edge[0][2] = ue0.z;
  calib.u_ref_edge[1][0] = ue1.x; calib.u_ref_edge[1][1] = ue1.y; calib.u_ref_edge[1][2] = ue1.z;
  calib.u_ref_edge[2][0] = ue2.x; calib.u_ref_edge[2][1] = ue2.y; calib.u_ref_edge[2][2] = ue2.z;
  calib.u_ref_vert[0]    = uv.x;  calib.u_ref_vert[1]    = uv.y;  calib.u_ref_vert[2]    = uv.z;
}

void cargarCalibracionPorDefecto() {
  calib.magic = CALIB_MAGIC;
  calib.e_axis[0][0] = 1.0f; calib.e_axis[0][1] = 0.0f; calib.e_axis[0][2] = 0.0f;
  calib.e_axis[1][0] = 0.0f; calib.e_axis[1][1] = 1.0f; calib.e_axis[1][2] = 0.0f;
  calib.e_axis[2][0] = 0.0f; calib.e_axis[2][1] = 0.0f; calib.e_axis[2][2] = 1.0f;
  calib.signo[0] = -1.0f;
  calib.signo[1] = -1.0f;
  calib.signo[2] = -1.0f;
  recalcularVerticalesDesdeEjes();
}

void guardarEEPROM() {
  calib.magic = CALIB_MAGIC;
  EEPROM.put(0, calib);
  calib_eeprom_ok = true;
  Serial.println(">>> [EEPROM OK] Ejes 3D, puntos de equilibrio y signos guardados.");
}

void cargarEEPROM() {
  EEPROM.get(0, calib);
  if (calib.magic == CALIB_MAGIC &&
      isfinite(calib.u_ref_vert[0]) && isfinite(calib.e_axis[0][0])) {
    calib_eeprom_ok = true;
    Serial.println("    -> Calibracion 3D cargada desde EEPROM.");
  } else {
    calib_eeprom_ok = false;
    cargarCalibracionPorDefecto();
    Serial.println("    [!] EEPROM virgen: se cargaron valores por defecto. Ejecuta 'c' antes de equilibrar.");
  }
}

// ============================================================================
//  8. PERFILES DE CONTROL LQI, SEGURIDAD Y DIAGNOSTICO DE ACTUADORES
// ============================================================================
void apagarTodosLosMotores() {
  if (balance_activo && obs_en_vuelo && obs_rmse_n > 0) {
    obs_congelado = true;
    obs_en_vuelo  = false;
  }
  balance_activo          = false;
  frenando_rueda          = false;
  inicio_zona_enganche_ms = 0;
  int_rueda_edge          = 0.0f;
  int_ww_perp             = {0.0f, 0.0f, 0.0f};
  for (int i = 0; i < 3; i++) {
    u_cmd[i] = 0.0f;
    if (motor_ok[i]) {
      motor[i].move(0.0f);
      motor[i].disable();
    } else {
      driver[i].disable();
    }
  }
}

void desarmarSistema(const char* motivo) {
  sistema_armado = false;
  apagarTodosLosMotores();
  Serial.printf("\n[%6.1fs] >>> [DESARMADO 0 W] %s\n", millis() * 0.001f, motivo);
}

void aplicarGananciasPerfil(char p) {
  bool es_vertice = (modo_operacion == 4);
  if (p == 's' || p == 'S') {
    perfil_activo = 's';
    if (!es_vertice) { K1_ang = 4.20f; K2_gyro = 28.0f; K3_rueda = 0.2000f; K4_trim = 0.0150f; }
    else             { K1_ang = 8.20f; K2_gyro = 25.0f; K3_rueda = 0.1750f; K4_trim = 0.0160f; K2_yaw = 3.0f; K3_yaw = 0.080f; }
  } else if (p == 'r' || p == 'R') {
    perfil_activo = 'r';
    if (!es_vertice) { K1_ang = 5.80f; K2_gyro = 39.0f; K3_rueda = 0.2600f; K4_trim = 0.0447f; }
    else             { K1_ang = 9.50f; K2_gyro = 31.0f; K3_rueda = 0.2350f; K4_trim = 0.0240f; K2_yaw = 4.0f; K3_yaw = 0.100f; }
  } else {
    perfil_activo = 'b';
    if (!es_vertice) { K1_ang = 5.00f; K2_gyro = 33.5f; K3_rueda = 0.2300f; K4_trim = 0.0316f; }
    else             { K1_ang = 8.90f; K2_gyro = 28.5f; K3_rueda = 0.2050f; K4_trim = 0.0200f; K2_yaw = 3.5f; K3_yaw = 0.080f; }
  }
}

void cambiarModoOperacion(int nuevo_modo) {
  desarmarSistema("Cambio de modo.");
  modo_operacion = constrain(nuevo_modo, 1, 4);
  aplicarGananciasPerfil(perfil_activo);
  resetearObservador();
  resetearEstadisticasObs();
  if (modo_operacion <= 3) {
    Serial.printf(">>> MODO ARISTA %d activo (usa solo M%d) | Perfil '%c': K1=%.2f K2=%.1f K3=%.4f K4=%.4f | Signo=%.0f\n",
                  modo_operacion, modo_operacion, perfil_activo,
                  K1_ang, K2_gyro, K3_rueda, K4_trim, calib.signo[modo_operacion - 1]);
  } else {
    Serial.printf(">>> MODO VERTICE O (3-DOF) activo | Perfil '%c': K1=%.2f K2=%.1f K3=%.4f K4=%.4f | Yaw=(%.1f, %.2f)\n",
                  perfil_activo, K1_ang, K2_gyro, K3_rueda, K4_trim, K2_yaw, K3_yaw);
  }
}

bool calibrarMotorIndividual(int idx) {
  Serial.printf("--------------------------------------------------------------------------\n");
  Serial.printf("    -> Probando Motor %d (Encoder %d, Pin %d)...\n", idx + 1, idx + 1, ENC_PINS[idx]);

  motor[idx].linkDriver(&driver[idx]);
  motor[idx].voltage_sensor_align = 2.2f;
  motor[idx].voltage_limit        = V_MAX;
  motor[idx].velocity_limit       = 40.0f;
  motor[idx].controller           = MotionControlType::torque;
  motor[idx].foc_modulation       = FOCModulationType::SpaceVectorPWM;

  // Verificar giro Open-Loop y correspondencia con su propio encoder (> 10 deg)
  driver[idx].enable();
  delay(25);
  for (int k = 0; k < 3; k++) sensor[k].update();
  delay(10);
  for (int k = 0; k < 3; k++) sensor[k].update();

  float a_ini[3] = { sensor[0].getAngle(), sensor[1].getAngle(), sensor[2].getAngle() };
  float max_d[3] = { 0.0f, 0.0f, 0.0f };

  const int PASOS = 240;
  for (int i = 0; i <= PASOS; i++) {
    float ang_el = _3PI_2 + (2.5f * _2PI * (float)i) / (float)PASOS;
    motor[idx].setPhaseVoltage(2.2f, 0.0f, ang_el);
    delay(2);
    for (int k = 0; k < 3; k++) {
      sensor[k].update();
      float d = fabsf(sensor[k].getAngle() - a_ini[k]) * 180.0f / PI;
      if (d > max_d[k]) max_d[k] = d;
    }
  }
  for (int i = PASOS; i >= 0; i--) {
    float ang_el = _3PI_2 + (2.5f * _2PI * (float)i) / (float)PASOS;
    motor[idx].setPhaseVoltage(2.2f, 0.0f, ang_el);
    delay(2);
    sensor[idx].update();
  }
  motor[idx].setPhaseVoltage(0.0f, 0.0f, 0.0f);
  delay(80);

  if (max_d[idx] < 10.0f) {
    Serial.printf("    [!] ERROR en Motor %d: Encoder %d solo marco %.1f deg (Enc1=%.1f, Enc2=%.1f, Enc3=%.1f).\n",
                  idx + 1, idx + 1, max_d[idx], max_d[0], max_d[1], max_d[2]);
    Serial.println("        Verifica fases M1-M3, 12V en bornera azul o conectores ENC1..ENC3.");
    motor[idx].disable();
    driver[idx].disable();
    return false;
  }

  motor[idx].linkSensor(&sensor[idx]);
  motor[idx].init();

  Serial.printf("    -> Calibrando cero electrico FOC de Motor %d (NO TOCAR RUEDA %d)...\n", idx + 1, idx + 1);
  if (!motor[idx].initFOC()) {
    Serial.printf("    [!] ERROR initFOC() en Motor %d. Queda apagado (0 W).\n", idx + 1);
    motor[idx].disable();
    driver[idx].disable();
    return false;
  }

  motor[idx].move(0.0f);
  motor[idx].disable();
  Serial.printf("    -> Motor %d listo!\n", idx + 1);
  return true;
}

void ejecutarTestMotores() {
  desarmarSistema("Inicio test de motores 't'.");
  Serial.println("\n==================== TEST DE MOTORES Y ROCE LIBRE ('t') ====================");
  for (int idx = 0; idx < 3; idx++) {
    if (!motor_ok[idx]) {
      Serial.printf("  Motor %d: DESHABILITADO (no supero initFOC en setup).\n", idx + 1);
      continue;
    }
    Serial.printf("  [M%d] Acelerando con +4.0 V durante 0.8 s (no tocar rueda %d)...\n", idx + 1, idx + 1);
    for (int k = 0; k < 3; k++) sensor[k].update();

    motor[idx].enable();
    unsigned long t0 = millis();
    while (millis() - t0 < 800) {
      motor[idx].loopFOC();
      motor[idx].move(4.0f);
    }
    for (int k = 0; k < 3; k++) sensor[k].update();
    float ang0 = sensor[idx].getAngle();
    delay(20);
    sensor[idx].update();
    float ang1    = sensor[idx].getAngle();
    float rpm_ini = fabsf((ang1 - ang0) / 0.020f) * 60.0f / (2.0f * PI);

    // Soltar a 0 A y medir tiempo de giro libre hasta < 15 RPM
    motor[idx].move(0.0f);
    motor[idx].disable();

    unsigned long t_corte = millis();
    float rpm_act = rpm_ini;
    float ap      = ang1;
    while (rpm_act > 15.0f && (millis() - t_corte) < 12000) {
      delay(50);
      sensor[idx].update();
      float an = sensor[idx].getAngle();
      rpm_act = fabsf((an - ap) / 0.050f) * 60.0f / (2.0f * PI);
      ap = an;
    }
    float t_libre = (millis() - t_corte) * 0.001f;
    Serial.printf("    -> M%d OK: Pico = %.0f RPM | Giro libre en 0 A = %.2f s %s\n",
                  idx + 1, rpm_ini, t_libre, (t_libre < 1.8f) ? "[!] ROCE ALTO" : "(Roce OK)");
  }

  for (int i = 0; i < 3; i++) {
    sensor[i].update();
    ang_prev[i]  = sensor[i].getAngle();
    vel_rueda[i] = 0.0f;
  }
  ultimo_vel_us = micros();
  ultimo_lqr_us = ultimo_vel_us;
  Serial.println("============================================================================");
}

void iniciarCalibracionEjes() {
  desarmarSistema("Asistente calibracion 3D 'c'.");
  paso_calibracion = 1;
  Serial.println("\n=============== ASISTENTE DE CALIBRACION DE EJES ('c') ===============");
  Serial.println("  Paso 1/3: Apoya el cubo PLANO sobre la mesa con la RUEDA 1 mirando");
  Serial.println("            horizontalmente al TECHO. Cuando este quieto, envia 'n'.");
}

void capturarPasoCalibracion() {
  if (paso_calibracion == 0) {
    Serial.println(">>> Primero inicia el asistente enviando 'c'.");
    return;
  }
  int  idx = paso_calibracion - 1;
  Vec3 up  = promediarVectorArriba(300);
  vec_capturado[idx] = v3_scale(up, -1.0f);
  Serial.printf("  -> Capturado Eje %d: [%.4f, %.4f, %.4f]\n",
                idx + 1, vec_capturado[idx].x, vec_capturado[idx].y, vec_capturado[idx].z);

  if (paso_calibracion < 3) {
    paso_calibracion++;
    Serial.printf("  Paso %d/3: Ahora apoya la cara ciega opuesta para que la RUEDA %d\n",
                  paso_calibracion, paso_calibracion);
    Serial.println("            quede mirando horizontalmente al TECHO. Envia 'n'.");
    return;
  }

  float ang12 = acosf(constrain(v3_dot(vec_capturado[0], vec_capturado[1]), -1.0f, 1.0f)) * 180.0f / PI;
  float ang23 = acosf(constrain(v3_dot(vec_capturado[1], vec_capturado[2]), -1.0f, 1.0f)) * 180.0f / PI;
  float ang31 = acosf(constrain(v3_dot(vec_capturado[2], vec_capturado[0]), -1.0f, 1.0f)) * 180.0f / PI;
  Serial.printf("  -> Angulos crudos medidos entre ejes: (1-2)=%.1f° | (2-3)=%.1f° | (3-1)=%.1f°\n",
                ang12, ang23, ang31);

  float M[3][3];
  for (int j = 0; j < 3; j++) setCol(M, j, vec_capturado[j]);

  if (!ortogonalizarPolar3x3(M)) {
    Serial.println("  [!] ERROR: Los 3 ejes no son ortogonales (repetiste alguna cara?).");
    Serial.println("      Vuelve a enviar 'c' y asegurate de medir las 3 caras con rueda distintas.");
    paso_calibracion = 0;
    return;
  }

  for (int j = 0; j < 3; j++) {
    Vec3 ej = getCol(M, j);
    calib.e_axis[j][0] = ej.x;
    calib.e_axis[j][1] = ej.y;
    calib.e_axis[j][2] = ej.z;
  }
  recalcularVerticalesDesdeEjes();
  guardarEEPROM();
  paso_calibracion = 0;
  Serial.println("  -> ¡Calibracion completa! Ya puedes pasar a '1', '2', '3' o '4' y tarar con 'z'.");
}

void tararModoActivo() {
  // En vuelo usa u_imu instantaneo sin bloquear loopFOC()
  Vec3 up = balance_activo ? u_imu : promediarVectorArriba(200);
  if (modo_operacion <= 3) {
    int  k     = modo_operacion - 1;
    Vec3 ek    = v3(calib.e_axis[k][0], calib.e_axis[k][1], calib.e_axis[k][2]);
    Vec3 u_ort = v3_normed(v3_sub(up, v3_scale(ek, v3_dot(up, ek))));
    calib.u_ref_edge[k][0] = u_ort.x;
    calib.u_ref_edge[k][1] = u_ort.y;
    calib.u_ref_edge[k][2] = u_ort.z;
    if (!modo_csv) {
      Serial.printf("\n[%6.1fs] >>> [TARA ARISTA %d %s] Vertical ortogonalizada a Eje %d fijada como 0.00°.\n",
                    millis() * 0.001f, modo_operacion, balance_activo ? "EN VIVO" : "OK", modo_operacion);
    }
  } else {
    calib.u_ref_vert[0] = up.x;
    calib.u_ref_vert[1] = up.y;
    calib.u_ref_vert[2] = up.z;
    if (!modo_csv) {
      Serial.printf("\n[%6.1fs] >>> [TARA VERTICE O %s] Centro de masa actual fijado como 0.00°.\n",
                    millis() * 0.001f, balance_activo ? "EN VIVO" : "OK");
    }
  }
  int_rueda_edge          = 0.0f;
  int_ww_perp             = {0.0f, 0.0f, 0.0f};
  theta_off_obs           = {0.0f, 0.0f, 0.0f};
  u_obs                   = u_imu;
  inicio_zona_enganche_ms = 0;
}

// ============================================================================
//  9. INTERFAZ SERIE, PUESTA EN MARCHA (SETUP) Y LAZO DE TIEMPO REAL (LOOP)
// ============================================================================
void imprimirMenu() {
  Serial.println("==========================================================================");
  Serial.println("  CONTROL CUBLI 3-DOF + 3 ARISTAS — COMANDOS MONITOR SERIE (115200 baud) ");
  Serial.println("  't' -> Test motores + encoders + roce libre (haz esto PRIMERO)          ");
  Serial.println("  'c' -> Iniciar calibracion 3D guiada de los 3 ejes (con 'n' x3)         ");
  Serial.println("  '1' / '2' / '3' -> Modo ARISTA 1 / 2 / 3 (solo 1 motor activo)          ");
  Serial.println("  '4' -> Modo VERTICE O (3 motores en equilibrio 3D completo)             ");
  Serial.println("  'z' -> Tarar 0.00° (tambien EN VIVO en CoM) | 'g' -> Guardar en EEPROM  ");
  Serial.println("  'a' -> ARMAR (listo para enganchar)  | '0' -> DESARMAR / APAGAR (0 W)   ");
  Serial.println("  'i' -> Invertir signo del eje activo (o 'x','y','k' para M1, M2, M3)    ");
  Serial.println("  's' / 'b' / 'r' -> Perfil Suave / Equilibrado / Rigido                  ");
  Serial.println("  'p'/'P' (K1), 'd'/'D' (K2), 'w'/'W' (K3), 'q' (Integrador K4 ON/OFF)    ");
  Serial.println("  'o' -> Alternar control: IMU nativa (sombra) <-> Observador Dinamico    ");
  Serial.println("  'e' -> Imprimir y reiniciar RMSE del Observador OE3 (>200 Hz en vivo)   ");
  Serial.println("  'm' -> Alternar Monitor Serie legible (10 Hz) <-> CSV dual (50 Hz)      ");
  Serial.println("  'h' -> Mostrar este menu                                                ");
  Serial.println("==========================================================================");
  Serial.printf("  Estado: %s | EEPROM: %s | Signos M1/2/3 = [%+.0f, %+.0f, %+.0f] | Ctrl: %s\n",
                modo_operacion <= 3 ? "ARISTA" : "VERTICE O",
                calib_eeprom_ok ? "CALIBRADA" : "POR DEFECTO (ejecuta 'c')",
                calib.signo[0], calib.signo[1], calib.signo[2],
                usar_obs_control ? "OBSERVADOR" : "IMU NATIVA");
  Serial.println("==========================================================================");
}

void procesarComandosSerie() {
  if (Serial.available() <= 0) return;
  char c = Serial.read();

  if      (c == '0') desarmarSistema("Comando '0'.");
  else if (c == 't' || c == 'T') ejecutarTestMotores();
  else if (c == 'c' || c == 'C') iniciarCalibracionEjes();
  else if (c == 'n' || c == 'N') capturarPasoCalibracion();
  else if (c == 'z' || c == 'Z') tararModoActivo();
  else if (c == 'g' || c == 'G') {
    if (balance_activo) {
      Serial.println("\n>>> Tara activa en RAM. Desarma primero con '0' antes de guardar en EEPROM ('g').");
    } else {
      guardarEEPROM();
    }
  } else if (c == '1') cambiarModoOperacion(1);
    else if (c == '2') cambiarModoOperacion(2);
    else if (c == '3') cambiarModoOperacion(3);
    else if (c == '4') cambiarModoOperacion(4);
    else if (c == 'a' || c == 'A') {
      if (modo_operacion <= 3 && !motor_ok[modo_operacion - 1]) {
        Serial.printf("\n[!] No se puede armar Arista %d: Motor %d no calibro.\n", modo_operacion, modo_operacion);
      } else if (modo_operacion == 4 && (!motor_ok[0] || !motor_ok[1] || !motor_ok[2])) {
        Serial.println("\n[!] No se puede armar Vertice O: al menos un motor fallo en initFOC.");
      } else {
        sistema_armado          = true;
        frenando_rueda          = false;
        balance_activo          = false;
        inicio_zona_enganche_ms = 0;
        int_rueda_edge          = 0.0f;
        int_ww_perp             = {0.0f, 0.0f, 0.0f};
        Serial.printf("\n[%6.1fs] >>> [ARMADO] Sosten el cubo en el equilibrio (+-%.1f°) 0.25 s para enganchar.\n",
                      millis() * 0.001f, ANGULO_ENGANCHE_DEG);
      }
  } else if (c == 'i' || c == 'I') {
    if (modo_operacion <= 3) {
      int k = modo_operacion - 1;
      calib.signo[k] = -calib.signo[k];
      int_rueda_edge = 0.0f;
      Serial.printf("\n>>> Signo de Motor %d invertido a %+.0f\n", k + 1, calib.signo[k]);
    } else {
      Serial.println("\n>>> En Modo Vertice usa 'x' (M1), 'y' (M2) o 'k' (M3) para invertir un eje puntual.");
    }
  } else if (c == 'x' || c == 'X') {
    calib.signo[0] = -calib.signo[0];
    Serial.printf("\n>>> Signo M1 = %+.0f\n", calib.signo[0]);
  } else if (c == 'y' || c == 'Y') {
    calib.signo[1] = -calib.signo[1];
    Serial.printf("\n>>> Signo M2 = %+.0f\n", calib.signo[1]);
  } else if (c == 'k' || c == 'K') {
    calib.signo[2] = -calib.signo[2];
    Serial.printf("\n>>> Signo M3 = %+.0f\n", calib.signo[2]);
  } else if (c == 's' || c == 'S' || c == 'b' || c == 'B' || c == 'r' || c == 'R') {
    aplicarGananciasPerfil(c);
    Serial.printf("\n>>> Perfil '%c': K1=%.2f | K2=%.1f | K3=%.4f | K4=%.4f\n",
                  perfil_activo, K1_ang, K2_gyro, K3_rueda, K4_trim);
  } else if (c == 'p') { K1_ang += 0.30f; Serial.printf("\n>>> K1 = %.2f\n", K1_ang); }
    else if (c == 'P') { K1_ang = max(0.50f, K1_ang - 0.30f); Serial.printf("\n>>> K1 = %.2f\n", K1_ang); }
    else if (c == 'd') { K2_gyro += 2.0f; Serial.printf("\n>>> K2 = %.1f\n", K2_gyro); }
    else if (c == 'D') { K2_gyro = max(2.0f, K2_gyro - 2.0f); Serial.printf("\n>>> K2 = %.1f\n", K2_gyro); }
    else if (c == 'w') { K3_rueda += 0.010f; Serial.printf("\n>>> K3 = %.4f\n", K3_rueda); }
    else if (c == 'W') { K3_rueda = max(0.0f, K3_rueda - 0.010f); Serial.printf("\n>>> K3 = %.4f\n", K3_rueda); }
    else if (c == 'q' || c == 'Q') {
      auto_trim_on = !auto_trim_on;
      if (!auto_trim_on) { int_rueda_edge = 0.0f; int_ww_perp = {0.0f, 0.0f, 0.0f}; }
      Serial.printf("\n>>> Auto-centrado integral K4: %s\n", auto_trim_on ? "ACTIVO" : "APAGADO");
  } else if (c == 'o' || c == 'O') {
    bool era_obs     = usar_obs_control;
    usar_obs_control = !usar_obs_control;
    // Transferencia bumpless (salto 0.00 V): al activar el Observador en vuelo alinea x_hat(t0) = x(t0)
    if (balance_activo) {
      if (usar_obs_control) {
        resetearObservador();
        if (modo_operacion == 4) {
          theta_off_obs = v3_scale(ult_theta_vec_deg, PI / 180.0f);
          theta_off_obs = v3_sub(theta_off_obs, v3_scale(ult_u_ref, v3_dot(theta_off_obs, ult_u_ref)));
        } else {
          int  k  = modo_operacion - 1;
          Vec3 ek = v3(calib.e_axis[k][0], calib.e_axis[k][1], calib.e_axis[k][2]);
          theta_off_obs = v3_scale(ek, disp_ang_deg * (PI / 180.0f));
        }
        ult_obs_theta_vec_deg = ult_theta_vec_deg;
        disp_obs_deg          = disp_ang_deg;
        resetearEstadisticasObs();
        obs_en_vuelo = true;
      } else if (auto_trim_on && K4_trim > 0.001f) {
        if (modo_operacion <= 3) {
          int   k       = modo_operacion - 1;
          float th_ant  = era_obs ? disp_obs_deg : disp_ang_deg;
          float th_nvo  = disp_ang_deg;
          float max_int = (K1_ang * 5.0f) / max(K4_trim, 0.001f);
          int_rueda_edge = constrain(int_rueda_edge + calib.signo[k] * (th_ant - th_nvo) * (K1_ang / K4_trim),
                                     -max_int, max_int);
        } else {
          Vec3  d_int    = v3_scale(v3_sub(ult_obs_theta_vec_deg, ult_theta_vec_deg), K1_ang / K4_trim);
          int_ww_perp    = v3_add(int_ww_perp, d_int);
          int_ww_perp    = v3_sub(int_ww_perp, v3_scale(ult_u_ref, v3_dot(int_ww_perp, ult_u_ref)));
          float max_norm = (K1_ang * 5.0f) / max(K4_trim, 0.001f);
          float n_int    = v3_norm(int_ww_perp);
          if (n_int > max_norm) int_ww_perp = v3_scale(int_ww_perp, max_norm / n_int);
        }
      }
    }
    if (!modo_csv) {
      Serial.printf("\n>>> Realimentacion LQI cambiada a: %s%s\n",
                    usar_obs_control ? "OBSERVADOR DINAMICO (OE3)" : "IMU NATIVA (modo sombra)",
                    balance_activo ? " [BUMPLESS OK]" : "");
    }
  } else if (c == 'e' || c == 'E') {
    imprimirResumenOE3(true);
  } else if (c == 'm' || c == 'M') {
    modo_csv = !modo_csv;
    if (modo_csv) {
      bool en_vuelo = balance_activo;
      resetearEstadisticasObs();
      obs_en_vuelo = en_vuelo;
      Serial.println("\nt_ms,modo,ang_deg,ang_x_deg,ang_y_deg,rpm1,rpm2,rpm3,uq1,uq2,uq3,obs_deg,obs_x_deg,obs_y_deg,omega_imu,omega_obs,hz_imu,obs_us,ctrl_obs");
    } else {
      imprimirResumenOE3(false);
    }
  } else if (c == 'h' || c == '?') {
    imprimirMenu();
  }
}

void setup() {
  Serial.begin(115200);
  unsigned long t_ser = millis();
  while (!Serial && (millis() - t_ser < 2500));
  delay(400);

  Serial.println("==========================================================================");
  Serial.println("  PUESTA EN MARCHA CUBLI 3-DOF — TEENSY 4.1 + PLACA MADRE FR4            ");
  Serial.printf("  V_FUENTE = %.2f V | V_MAX = %.2f V | Jumper UBEC 5V = DESENCHUFADO     \n",
                V_FUENTE, V_MAX);
  Serial.println("==========================================================================");

  // Paso 1/4: Inicializar IMU GY-BNO085 en I2C0 (Pines 18/19)
  Serial.println(">>> Paso 1/4: Inicializando GY-BNO085 (I2C0 Pines 18/19)...");
  bool imu_ok = false;
  for (int intento = 1; intento <= 5; intento++) {
    recuperarBusI2C();
    Wire.begin();
    Wire.setClock(100000);
    delay(95);
    if (bno08x.begin_I2C(0x4B, &Wire) || bno08x.begin_I2C(0x4A, &Wire)) {
      imu_ok = true;
      break;
    }
    Serial.printf("    [Reintento %d/5] Liberando bus I2C...\n", intento);
    Wire.end();
    delay(200);
  }
  if (!imu_ok) {
    Serial.println("[!] ERROR CRITICO: No se detecto BNO085. Verifica pines 18/19, 3.3V y cables IMU.");
    while (1) delay(100);
  }

  Wire.setClock(400000);
  for (int d = 0; d < 5; d++) { delay(10); sh2_service(); }
  habilitarReportesIMU();
  for (int d = 0; d < 3; d++) { delay(10); sh2_service(); }
  Serial.printf("    -> BNO085 OK | Cfg(GRV=%.0f / Gyro=%.0f / Acc=%.0f Hz) | Contraste > 200 Hz.\n",
                leerHzConfigSensor(SH2_GAME_ROTATION_VECTOR),
                leerHzConfigSensor(SH2_GYROSCOPE_CALIBRATED),
                leerHzConfigSensor(SH2_ACCELEROMETER));

  // Paso 2/4: Autocalibrar los 3 encoders AS5048A
  Serial.println(">>> Paso 2/4: Midiendo periodo PWM de los 3 encoders AS5048A...");
  int min_us[3], max_us[3];
  for (int i = 0; i < 3; i++) {
    calibrarRelojEncoder(i, min_us[i], max_us[i]);
    sensor[i] = MagneticSensorPWM(ENC_PINS[i], min_us[i], max_us[i]);
    sensor[i].init();
    sensor[i].enableInterrupt(pwm_isrs[i]);
  }
  delay(60);
  for (int i = 0; i < 3; i++) sensor[i].update();

  // Paso 3/4: Inicializar los 3 drivers a 25 kHz y sincronizar FlexPWM1..4
  Serial.println(">>> Paso 3/4: Inicializando los 3 SimpleFOCMini a 25 kHz...");
  for (int i = 0; i < 3; i++) {
    driver[i].voltage_power_supply = V_FUENTE;
    driver[i].voltage_limit        = V_FUENTE;
    driver[i].pwm_frequency        = 25000;
    if (!driver[i].init()) {
      Serial.printf("    [!] ERROR: driver[%d].init() fallo!\n", i);
    }
    driver[i].disable();
  }
  delay(5);
  sincronizarRelojesFlexPWM();
  Serial.println("    -> FlexPWM1..4 sincronizados a 25 kHz.");

  // Paso 4/4: Calibrar cero electrico FOC uno por uno (cubo apoyado en cara ciega)
  Serial.println(">>> Paso 4/4: Calibrando cero electrico FOC (NO TOCAR LAS RUEDAS)...");
  for (int i = 0; i < 3; i++) {
    motor_ok[i] = calibrarMotorIndividual(i);
  }
  Serial.printf(">>> RESUMEN: M1=%s | M2=%s | M3=%s\n",
                motor_ok[0] ? "OK" : "FALLO(0W)",
                motor_ok[1] ? "OK" : "FALLO(0W)",
                motor_ok[2] ? "OK" : "FALLO(0W)");

  // Cargar calibracion 3D y auto-verificar signo del acelerometro respecto a u_imu
  cargarEEPROM();
  Vec3 acc_sum = {0.0f, 0.0f, 0.0f};
  int  acc_cnt = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < 300) {
    uint32_t prev_a = cnt_acc;
    servirIMU();
    if (cnt_acc != prev_a) {
      acc_sum = v3_add(acc_sum, acc_raw);
      acc_cnt++;
    }
    delayMicroseconds(IMU_POLL_US);
  }
  if (acc_cnt > 0) {
    Vec3  acc_med     = v3_scale(acc_sum, 1.0f / (float)acc_cnt);
    acc_sign          = (v3_dot(acc_med, u_imu) >= 0.0f) ? 1.0f : -1.0f;
    float a_norm      = v3_norm(acc_med);
    Vec3  u_acc0      = v3_normed(v3_scale(acc_med, acc_sign));
    float err_dir_deg = acosf(constrain(v3_dot(u_acc0, u_imu), -1.0f, 1.0f)) * 180.0f / PI;
    Serial.printf("    -> Acelerometro OE3 OK: ||a|| = %.2f m/s^2 (nominal 9.81+-0.35, normalizado en S^2) | Desvio vs GRV = %.2f° | acc_sign = %+.0f (%d muestras)\n",
                  a_norm, err_dir_deg, acc_sign, acc_cnt);
  }

  for (int i = 0; i < 3; i++) {
    sensor[i].update();
    ang_prev[i]  = sensor[i].getAngle();
    vel_rueda[i] = 0.0f;
  }
  gyro_n = gyro_nx1 = gyro_nx2 = gyro_ny1 = gyro_ny2 = gyro_raw;
  gyro_filt = gyro_v1 = gyro_v = gyro_raw;
  resetearObservador();
  resetearEstadisticasObs();
  cnt_grv = cnt_gyro = cnt_acc = 0;

  aplicarGananciasPerfil('b');
  desarmarSistema("Inicio seguro completo.");
  imprimirMenu();

  ultimo_imu_us   = micros();
  ultimo_lqr_us   = ultimo_imu_us;
  ultimo_vel_us   = ultimo_imu_us;
  ultimo_print_ms = millis();
  ultimo_hz_ms    = ultimo_print_ms;
}

void loop() {
  // 0. Conmutacion FOC continua en motores activos
  if (balance_activo || frenando_rueda) {
    correrLoopFOCActivo();
  } else {
    for (int i = 0; i < 3; i++) sensor[i].update();
  }

  procesarComandosSerie();

  unsigned long ahora_us = micros();
  unsigned long ahora_ms = millis();

  // 1. Lectura IMU GY-BNO085 cada IMU_POLL_US (sin saturar ISR del Cortex-M0+)
  if (ahora_us - ultimo_imu_us >= IMU_POLL_US) {
    ultimo_imu_us = ahora_us;
    servirIMU();
    if (balance_activo || frenando_rueda) correrLoopFOCActivo();
    ahora_us = micros();
    ahora_ms = millis();
  }

  // Medicion cada 1 s de las frecuencias reales de los reportes IMU (> 200 Hz)
  if (ahora_ms - ultimo_hz_ms >= 1000) {
    float dt_hz  = (ahora_ms - ultimo_hz_ms) * 0.001f;
    ultimo_hz_ms = ahora_ms;
    hz_grv       = (float)cnt_grv  / dt_hz;
    hz_gyro      = (float)cnt_gyro / dt_hz;
    hz_acc       = (float)cnt_acc  / dt_hz;
    hz_imu_real  = (hz_grv > 1.0f) ? hz_grv : hz_gyro;
    cnt_grv = cnt_gyro = cnt_acc = 0;
  }

  // 2. Error de inclinacion 3D respecto a la vertical de equilibrio activa
  Vec3 u_ref;
  if (modo_operacion <= 3) {
    int k = modo_operacion - 1;
    u_ref = v3(calib.u_ref_edge[k][0], calib.u_ref_edge[k][1], calib.u_ref_edge[k][2]);
  } else {
    u_ref = v3(calib.u_ref_vert[0], calib.u_ref_vert[1], calib.u_ref_vert[2]);
  }

  float tilt_deg      = 0.0f;
  Vec3  theta_vec_deg = calcularVectorInclinacion(u_imu, u_ref, 180.0f / PI, tilt_deg);

  // 3. Lazo de Observador Dinamico OE3 + Control LQI + Enganche/Corte a 1 kHz
  if (ahora_us - ultimo_lqr_us >= 1000) {
    float dt      = constrain((ahora_us - ultimo_lqr_us) * 1e-6f, 0.0005f, 0.0025f);
    ultimo_lqr_us = ahora_us;

    // 3a. Filtros derivativos de giroscopio (Notch 30 Hz + 2 polos para Vertice; 1 polo para Arista)
    gyro_n = filtrarNotch30Hz(gyro_raw, gyro_nx1, gyro_nx2, gyro_ny1, gyro_ny2);

    // 3b. Observador Dinamico discreto (A, B) + u_q a 1 kHz
    actualizarObservadorDinamico(dt, u_ref);

    float obs_tilt_deg      = 0.0f;
    Vec3  obs_theta_vec_deg = calcularVectorInclinacion(u_obs, u_ref, 180.0f / PI, obs_tilt_deg);

    ult_u_ref             = u_ref;
    ult_theta_vec_deg     = theta_vec_deg;
    ult_obs_theta_vec_deg = obs_theta_vec_deg;

    // Proteccion OE3: si el observador diverge >6 deg en modo control, retornar a IMU nativa
    if (usar_obs_control && fabsf(obs_tilt_deg - tilt_deg) > 6.0f) {
      usar_obs_control = false;
      if (!modo_csv) Serial.println("\n[!] [SEGURIDAD OE3] Divergencia >6° -> volviendo a IMU nativa.");
    }

    gyro_filt.x = 0.65f * gyro_raw.x + 0.35f * gyro_filt.x;
    gyro_filt.y = 0.65f * gyro_raw.y + 0.35f * gyro_filt.y;
    gyro_filt.z = 0.65f * gyro_raw.z + 0.35f * gyro_filt.z;

    gyro_v1 = v3_add(v3_scale(gyro_n,  ALPHA_GYRO_V), v3_scale(gyro_v1, 1.0f - ALPHA_GYRO_V));
    gyro_v  = v3_add(v3_scale(gyro_v1, ALPHA_GYRO_V), v3_scale(gyro_v,  1.0f - ALPHA_GYRO_V));

    if (modo_operacion <= 3) {
      // ---------------------- MODO ARISTA k (1-DOF) ----------------------
      int   k               = modo_operacion - 1;
      Vec3  ek              = v3(calib.e_axis[k][0], calib.e_axis[k][1], calib.e_axis[k][2]);
      float theta_k_deg     = v3_dot(theta_vec_deg, ek);
      float omega_k_filt    = v3_dot(gyro_filt, ek);
      float obs_theta_k_deg = v3_dot(obs_theta_vec_deg, ek);
      float obs_omega_k     = v3_dot(w_obs, ek);

      disp_ang_deg   = theta_k_deg;
      disp_ang_x_deg = theta_k_deg;
      disp_ang_y_deg = 0.0f;
      disp_omega     = omega_k_filt;
      disp_obs_deg   = obs_theta_k_deg;
      disp_obs_x_deg = obs_theta_k_deg;
      disp_obs_y_deg = 0.0f;
      disp_omega_obs = obs_omega_k;

      if (grv_nuevo) {
        grv_nuevo = false;
        bool quieto_mesa = (!sistema_armado && !balance_activo && !frenando_rueda && !obs_congelado &&
                            v3_norm(gyro_raw) < 0.08f && fabsf(v3_norm(acc_raw) - OBS_G) < 0.90f);
        if (balance_activo || quieto_mesa) {
          float err_k = obs_theta_k_deg - theta_k_deg;
          obs_sse_tot += (double)(err_k * err_k);
          obs_sse_x   += (double)(err_k * err_k);
          obs_rmse_n++;
          if (fabsf(err_k) > obs_max_err_deg) obs_max_err_deg = fabsf(err_k);
        }
      }

      float ctrl_theta_k = usar_obs_control ? obs_theta_k_deg : theta_k_deg;
      float ctrl_omega_k = usar_obs_control ? obs_omega_k     : omega_k_filt;

      if (sistema_armado) {
        if (!balance_activo && !frenando_rueda) {
          bool quieto = (fabsf(theta_k_deg) < ANGULO_ENGANCHE_DEG) &&
                        (fabsf(omega_k_filt) < VEL_ENGANCHE_RADS) &&
                        (fabsf(vel_rueda[k]) < RUEDA_QUIETA_RADS);
          if (quieto) {
            if (inicio_zona_enganche_ms == 0) inicio_zona_enganche_ms = ahora_ms;
            else if (ahora_ms - inicio_zona_enganche_ms >= TIEMPO_QUIETO_MS) {
              balance_activo          = true;
              inicio_zona_enganche_ms = 0;
              int_rueda_edge          = 0.0f;
              resetearObservador();
              ctrl_theta_k            = theta_k_deg;
              ctrl_omega_k            = omega_k_filt;
              resetearEstadisticasObs();
              obs_en_vuelo            = true;
              motor[k].enable();
              if (!modo_csv) Serial.printf("[%6.1fs] >>> [ENGANCHADO ARISTA %d] LQI activo!\n", ahora_ms * 0.001f, k + 1);
            }
          } else {
            inicio_zona_enganche_ms = 0;
          }
        } else if (balance_activo && fabsf(theta_k_deg) > ANGULO_CORTE_DEG) {
          if (obs_en_vuelo && obs_rmse_n > 0) {
            obs_congelado = true;
            obs_en_vuelo  = false;
          }
          balance_activo          = false;
          frenando_rueda          = true;
          inicio_zona_enganche_ms = 0;
          int_rueda_edge          = 0.0f;
          if (!modo_csv) Serial.printf("[%6.1fs] >>> [CORTE ARISTA %d] >%.0f°. Frenando rueda %d...\n",
                                       ahora_ms * 0.001f, k + 1, ANGULO_CORTE_DEG, k + 1);
        }
      }

      if (balance_activo) {
        if (auto_trim_on && fabsf(ctrl_theta_k) < 7.0f && fabsf(ctrl_omega_k) < 0.8f) {
          float max_int  = (K1_ang * 5.0f) / max(K4_trim, 0.001f);
          int_rueda_edge = constrain(int_rueda_edge + vel_rueda[k] * dt, -max_int, max_int);
        }
        float uq = calib.signo[k] * (K1_ang * ctrl_theta_k + K2_gyro * ctrl_omega_k)
                   + K3_rueda * vel_rueda[k]
                   + K4_trim  * int_rueda_edge;
        uq       = constrain(uq, -V_MAX, V_MAX);
        u_cmd[k] = uq;
        motor[k].move(uq);
      } else if (frenando_rueda) {
        if (fabsf(vel_rueda[k]) > 1.5f) {
          float uf = constrain(-0.12f * vel_rueda[k], -6.0f, 6.0f);
          u_cmd[k] = uf;
          motor[k].move(uf);
        } else {
          frenando_rueda = false;
          u_cmd[k]       = 0.0f;
          motor[k].move(0.0f);
          motor[k].disable();
        }
      } else {
        u_cmd[k] = 0.0f;
      }
      for (int i = 0; i < 3; i++) if (i != k) u_cmd[i] = 0.0f;

    } else {
      // ---------------------- MODO VERTICE O (3-DOF) ----------------------
      Vec3 e0 = v3(calib.e_axis[0][0], calib.e_axis[0][1], calib.e_axis[0][2]);
      Vec3 e1 = v3(calib.e_axis[1][0], calib.e_axis[1][1], calib.e_axis[1][2]);
      Vec3 e2 = v3(calib.e_axis[2][0], calib.e_axis[2][1], calib.e_axis[2][2]);

      // Base horizontal ortonormal (p1, p2) ortogonal a u_ref para telemetria legible
      Vec3 p1        = v3_normed(v3_sub(e0, v3_scale(u_ref, v3_dot(e0, u_ref))));
      Vec3 p2        = v3_cross(u_ref, p1);
      disp_ang_deg   = tilt_deg;
      disp_ang_x_deg = v3_dot(theta_vec_deg, p1);
      disp_ang_y_deg = v3_dot(theta_vec_deg, p2);
      disp_obs_deg   = obs_tilt_deg;
      disp_obs_x_deg = v3_dot(obs_theta_vec_deg, p1);
      disp_obs_y_deg = v3_dot(obs_theta_vec_deg, p2);

      float w_yaw_imu  = v3_dot(gyro_v, u_ref);
      Vec3  w_perp_imu = v3_sub(gyro_v, v3_scale(u_ref, w_yaw_imu));
      disp_omega       = v3_norm(w_perp_imu);

      float w_yaw_obs  = v3_dot(w_obs_v, u_ref);
      Vec3  w_perp_obs = v3_sub(w_obs_v, v3_scale(u_ref, w_yaw_obs));
      disp_omega_obs   = v3_norm(w_perp_obs);

      if (grv_nuevo) {
        grv_nuevo = false;
        bool quieto_mesa = (!sistema_armado && !balance_activo && !frenando_rueda && !obs_congelado &&
                            v3_norm(gyro_raw) < 0.08f && fabsf(v3_norm(acc_raw) - OBS_G) < 0.90f);
        if (balance_activo || quieto_mesa) {
          float ex = disp_obs_x_deg - disp_ang_x_deg;
          float ey = disp_obs_y_deg - disp_ang_y_deg;
          float et = sqrtf(ex * ex + ey * ey);
          obs_sse_x   += (double)(ex * ex);
          obs_sse_y   += (double)(ey * ey);
          obs_sse_tot += (double)(et * et);
          obs_rmse_n++;
          if (et > obs_max_err_deg) obs_max_err_deg = et;
        }
      }

      Vec3  ctrl_theta_vec = usar_obs_control ? obs_theta_vec_deg : theta_vec_deg;
      float ctrl_tilt_deg  = usar_obs_control ? obs_tilt_deg      : tilt_deg;
      float w_yaw          = usar_obs_control ? w_yaw_obs         : w_yaw_imu;
      Vec3  w_perp         = usar_obs_control ? w_perp_obs        : w_perp_imu;
      float ctrl_omega     = v3_norm(w_perp);

      if (sistema_armado) {
        if (!balance_activo && !frenando_rueda) {
          float max_rueda = max(fabsf(vel_rueda[0]), max(fabsf(vel_rueda[1]), fabsf(vel_rueda[2])));
          bool  quieto    = (tilt_deg < ANGULO_ENGANCHE_DEG) &&
                            (v3_norm(gyro_v) < VEL_ENGANCHE_RADS) &&
                            (max_rueda < RUEDA_QUIETA_RADS);
          if (quieto) {
            if (inicio_zona_enganche_ms == 0) inicio_zona_enganche_ms = ahora_ms;
            else if (ahora_ms - inicio_zona_enganche_ms >= TIEMPO_QUIETO_MS) {
              balance_activo          = true;
              inicio_zona_enganche_ms = 0;
              resetearObservador();
              ctrl_theta_vec          = theta_vec_deg;
              ctrl_tilt_deg           = tilt_deg;
              w_yaw                   = w_yaw_imu;
              w_perp                  = w_perp_imu;
              ctrl_omega              = v3_norm(w_perp);
              resetearEstadisticasObs();
              obs_en_vuelo            = true;
              // Precarga bumpless: arranca en 0 V con CoM alineado en la actitud quieta de enganche
              if (auto_trim_on && K4_trim > 0.001f) {
                int_ww_perp   = v3_scale(ctrl_theta_vec, -K1_ang / K4_trim);
                int_ww_perp   = v3_sub(int_ww_perp, v3_scale(u_ref, v3_dot(int_ww_perp, u_ref)));
                theta_off_obs = v3_scale(theta_vec_deg, PI / 180.0f);
                theta_off_obs = v3_sub(theta_off_obs, v3_scale(u_ref, v3_dot(theta_off_obs, u_ref)));
              } else {
                int_ww_perp   = {0.0f, 0.0f, 0.0f};
                theta_off_obs = {0.0f, 0.0f, 0.0f};
              }
              for (int i = 0; i < 3; i++) if (motor_ok[i]) motor[i].enable();
              if (!modo_csv) Serial.printf("[%6.1fs] >>> [ENGANCHADO VERTICE O] LQI 3D activo!\n", ahora_ms * 0.001f);
            }
          } else {
            inicio_zona_enganche_ms = 0;
          }
        } else if (balance_activo && tilt_deg > ANGULO_CORTE_DEG) {
          if (obs_en_vuelo && obs_rmse_n > 0) {
            obs_congelado = true;
            obs_en_vuelo  = false;
          }
          balance_activo          = false;
          frenando_rueda          = true;
          inicio_zona_enganche_ms = 0;
          int_ww_perp             = {0.0f, 0.0f, 0.0f};
          if (!modo_csv) Serial.printf("[%6.1fs] >>> [CORTE VERTICE O] Inclinacion >%.0f°. Frenando ruedas...\n",
                                       ahora_ms * 0.001f, ANGULO_CORTE_DEG);
        }
      }

      if (balance_activo) {
        Vec3 a_sig[3] = {
          v3_scale(e0, calib.signo[0]),
          v3_scale(e1, calib.signo[1]),
          v3_scale(e2, calib.signo[2])
        };

        Vec3  ww_vec  = v3_add(v3_scale(a_sig[0], vel_rueda[0]),
                        v3_add(v3_scale(a_sig[1], vel_rueda[1]),
                               v3_scale(a_sig[2], vel_rueda[2])));
        float ww_yaw  = v3_dot(ww_vec, u_ref);
        Vec3  ww_perp = v3_sub(ww_vec, v3_scale(u_ref, ww_yaw));

        Vec3  u_tilt_pre = v3_add(v3_scale(ctrl_theta_vec, K1_ang),
                           v3_add(v3_scale(w_perp,         K2_gyro),
                           v3_add(v3_scale(ww_perp,        K3_rueda),
                                  v3_scale(int_ww_perp,    K4_trim))));
        float max_uq_pre = 0.0f;
        for (int i = 0; i < 3; i++) {
          float ui = fabsf(v3_dot(u_tilt_pre, a_sig[i]));
          if (ui > max_uq_pre) max_uq_pre = ui;
        }

        // Anti-windup direccional: rapido (65 rad/s) hacia CoM real, suave (20 rad/s) tras impacto
        if (auto_trim_on && ctrl_tilt_deg < 7.0f && ctrl_omega < 0.55f && max_uq_pre < 0.95f * V_MAX) {
          float clamp_ww = (v3_dot(ww_perp, u_tilt_pre) > 0.0f) ? 65.0f : 20.0f;
          float ww_norm  = v3_norm(ww_perp);
          Vec3  ww_step  = (ww_norm > clamp_ww) ? v3_scale(ww_perp, clamp_ww / ww_norm) : ww_perp;
          int_ww_perp    = v3_add(int_ww_perp, v3_scale(ww_step, dt));
          int_ww_perp    = v3_sub(int_ww_perp, v3_scale(u_ref, v3_dot(int_ww_perp, u_ref)));
          float max_norm = (K1_ang * 5.0f) / max(K4_trim, 0.001f);
          float n_int    = v3_norm(int_ww_perp);
          if (n_int > max_norm) int_ww_perp = v3_scale(int_ww_perp, max_norm / n_int);
        }

        Vec3  u_tilt    = v3_add(v3_scale(ctrl_theta_vec, K1_ang),
                          v3_add(v3_scale(w_perp,         K2_gyro),
                          v3_add(v3_scale(ww_perp,        K3_rueda),
                                 v3_scale(int_ww_perp,    K4_trim))));
        Vec3  u_yaw_vec = v3_scale(u_ref, (K2_yaw * w_yaw - K3_yaw * ww_yaw));

        float uq_tilt[3];
        float max_uq_tilt = 0.0f;
        for (int i = 0; i < 3; i++) {
          uq_tilt[i] = constrain(v3_dot(u_tilt, a_sig[i]), -V_MAX, V_MAX);
          if (fabsf(uq_tilt[i]) > max_uq_tilt) max_uq_tilt = fabsf(uq_tilt[i]);
        }

        // Prioridad absoluta a la inclinacion 2D: atenua Yaw si se exige >75% de V_MAX
        float escala_yaw = constrain((0.95f * V_MAX - max_uq_tilt) / (0.20f * V_MAX), 0.0f, 1.0f);
        for (int i = 0; i < 3; i++) {
          float uq_y = escala_yaw * v3_dot(u_yaw_vec, a_sig[i]);
          float uq   = constrain(uq_tilt[i] + uq_y, -V_MAX, V_MAX);
          u_cmd[i]   = uq;
          if (motor_ok[i]) motor[i].move(uq);
        }
      } else if (frenando_rueda) {
        bool alguna_girando = false;
        for (int i = 0; i < 3; i++) {
          if (motor_ok[i] && fabsf(vel_rueda[i]) > 1.5f) {
            alguna_girando = true;
            float uf = constrain(-0.12f * vel_rueda[i], -6.0f, 6.0f);
            u_cmd[i] = uf;
            motor[i].move(uf);
          } else {
            u_cmd[i] = 0.0f;
            if (motor_ok[i]) {
              motor[i].move(0.0f);
              motor[i].disable();
            }
          }
        }
        if (!alguna_girando) frenando_rueda = false;
      } else {
        for (int i = 0; i < 3; i++) u_cmd[i] = 0.0f;
      }
    }
  }

  // 4. Estimador filtrado de velocidad de las 3 ruedas a 200 Hz (cada 5 ms)
  if (ahora_us - ultimo_vel_us >= 5000) {
    float dt_vel  = (ahora_us - ultimo_vel_us) * 1e-6f;
    ultimo_vel_us = ahora_us;
    for (int i = 0; i < 3; i++) {
      float a_now  = sensor[i].getAngle();
      float v_inst = (a_now - ang_prev[i]) / dt_vel;
      ang_prev[i]  = a_now;
      vel_rueda[i] = 0.75f * vel_rueda[i] + 0.25f * v_inst;
      if (fabsf(vel_rueda[i]) < 0.35f) vel_rueda[i] = 0.0f;
    }
  }

  // 5. Telemetria por Monitor Serie (10 Hz legible / 50 Hz CSV dual de 19 columnas)
  unsigned long intervalo_ms = modo_csv ? 20 : 100;
  if (ahora_ms - ultimo_print_ms >= intervalo_ms) {
    ultimo_print_ms = ahora_ms;
    float rpm[3];
    for (int i = 0; i < 3; i++) rpm[i] = vel_rueda[i] * 60.0f / (2.0f * PI);

    if (modo_csv) {
      Serial.printf("%lu,%d,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.1f,%lu,%d\n",
                    ahora_ms, modo_operacion, disp_ang_deg, disp_ang_x_deg, disp_ang_y_deg,
                    rpm[0], rpm[1], rpm[2], u_cmd[0], u_cmd[1], u_cmd[2],
                    disp_obs_deg, disp_obs_x_deg, disp_obs_y_deg, disp_omega, disp_omega_obs,
                    hz_imu_real, (unsigned long)obs_exec_us, usar_obs_control ? 1 : 0);
    } else if (paso_calibracion == 0) {
      const char* estado = balance_activo ? "ACTIVO" : (sistema_armado ? "ARMADO" : "0W");
      if (modo_operacion <= 3) {
        int k = modo_operacion - 1;
        Serial.printf("[%6.1fs | ARISTA %d | %-6s] Ang:%+6.2f° Obs:%+6.2f° | U%d:%+5.2fV | R%d:%+4.0f RPM | %.0fHz\n",
                      ahora_ms * 0.001f, k + 1, estado,
                      disp_ang_deg, disp_obs_deg, k + 1, u_cmd[k], k + 1, rpm[k], hz_imu_real);
      } else {
        Serial.printf("[%6.1fs | VERTICE | %-6s] IMU:%5.2f°(%+5.2f,%+5.2f) Obs:%5.2f° | U:[%+.1f,%+.1f,%+.1f]V | RPM:[%+.0f,%+.0f,%+.0f] | %.0fHz\n",
                      ahora_ms * 0.001f, estado,
                      disp_ang_deg, disp_ang_x_deg, disp_ang_y_deg, disp_obs_deg,
                      u_cmd[0], u_cmd[1], u_cmd[2], rpm[0], rpm[1], rpm[2], hz_imu_real);
      }
    }
  }
}
