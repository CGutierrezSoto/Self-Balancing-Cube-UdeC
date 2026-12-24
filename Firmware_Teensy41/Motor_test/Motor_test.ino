// ============================================================================
//  TEST UNITARIO DE MOTOR BLDC GM3506 + SIMPLEFOCMINI (LAZO ABIERTO)
//  Memoria de Titulo — Ingenieria Civil Aeroespacial, Universidad de Concepcion
// ============================================================================
//  Verifica continuidad post-soldadura de las 3 fases (IN1=4, IN2=5, IN3=6, EN=7)
//  y giro continuo bidireccional con rampa de aceleracion suave.
// ============================================================================

#include <SimpleFOC.h>

BLDCMotor      motor  = BLDCMotor(11); // GM3506: 24N22P -> 11 pares de polos
BLDCDriver3PWM driver = BLDCDriver3PWM(4, 5, 6, 7);

float         velocidad_objetivo = 0.0f;
float         velocidad_actual   = 0.0f;
const float   ACELERACION        = 20.0f; // [rad/s^2]
unsigned long ultimo_loop_us     = 0;
unsigned long ultimo_cambio_ms   = 0;
int           fase_prueba        = -1;

void verificarTresFases() {
  const float V_TEST = 2.5f;
  Serial.println("----------------------------------------------------------");
  Serial.println("VERIFICANDO SOLDADURA DE LAS 3 FASES (1.5 s cada una):");
  driver.enable();

  Serial.println("  [1/3] Probando FASE 1 (IN1 / M1)...");
  driver.setPwm(V_TEST, 0.0f, 0.0f);
  delay(1500);

  Serial.println("  [2/3] Probando FASE 2 (IN2 / M2)...");
  driver.setPwm(0.0f, V_TEST, 0.0f);
  delay(1500);

  Serial.println("  [3/3] Probando FASE 3 (IN3 / M3)...");
  driver.setPwm(0.0f, 0.0f, V_TEST);
  delay(1500);

  driver.setPwm(0.0f, 0.0f, 0.0f);
  driver.disable();
  Serial.println("  -> Fin chequeo de 3 fases. Iniciando giro continuo...");
  Serial.println("----------------------------------------------------------");
  delay(1000);
}

void setup() {
  Serial.begin(115200);
  delay(1500);

  Serial.println("==========================================================");
  Serial.println("  PRUEBA POST-SOLDADURA: CHEQUEO 3 FASES + GIRO CONTINUO  ");
  Serial.println("  Conexiones: IN1=Pin 4, IN2=Pin 5, IN3=Pin 6, EN=Pin 7   ");
  Serial.println("==========================================================");

  driver.voltage_power_supply = 12.0f;
  driver.voltage_limit        = 12.0f;
  driver.pwm_frequency        = 25000;
  if (!driver.init()) {
    Serial.println("ERROR: driver.init() fallo.");
    while (1) delay(100);
  }

  motor.linkDriver(&driver);
  motor.voltage_limit  = 2.2f; // ~0.7 A por fase
  motor.velocity_limit = 30.0f;
  motor.controller     = MotionControlType::velocity_openloop;
  motor.init();
  motor.disable();

  verificarTresFases();

  Serial.println("Comandos opcionales en Monitor Serie:");
  Serial.println("  '+' -> Sube voltaje +0.3 V | '-' -> Baja voltaje -0.3 V");
  Serial.println("  'p' -> Repetir chequeo de las 3 fases");
  Serial.println("----------------------------------------------------------");

  ultimo_loop_us   = micros();
  ultimo_cambio_ms = millis();
}

void loop() {
  if (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '+') {
      motor.voltage_limit = constrain(motor.voltage_limit + 0.3f, 0.8f, 3.8f);
      Serial.printf("Nuevo voltage_limit: %.2f V\n", motor.voltage_limit);
    } else if (c == '-') {
      motor.voltage_limit = constrain(motor.voltage_limit - 0.3f, 0.8f, 3.8f);
      Serial.printf("Nuevo voltage_limit: %.2f V\n", motor.voltage_limit);
    } else if (c == 'p' || c == 'P') {
      velocidad_actual   = 0.0f;
      velocidad_objetivo = 0.0f;
      verificarTresFases();
      ultimo_loop_us   = micros();
      ultimo_cambio_ms = millis();
      fase_prueba      = -1;
    }
  }

  // Bucle open-loop determinista a 5 kHz (200 us)
  unsigned long ahora_us = micros();
  if (ahora_us - ultimo_loop_us >= 200) {
    float dt       = (ahora_us - ultimo_loop_us) * 1e-6f;
    ultimo_loop_us = ahora_us;

    float error_vel = velocidad_objetivo - velocidad_actual;
    float paso_max  = ACELERACION * dt;
    if (fabsf(error_vel) <= paso_max) {
      velocidad_actual = velocidad_objetivo;
    } else {
      velocidad_actual += (error_vel > 0.0f ? paso_max : -paso_max);
    }

    if (velocidad_objetivo == 0.0f && fabsf(velocidad_actual) < 0.05f) {
      velocidad_actual = 0.0f;
      if (motor.enabled) motor.disable();
    } else {
      if (!motor.enabled) motor.enable();
      motor.loopFOC();
      motor.move(velocidad_actual);
    }
  }

  // Secuencia automatica bidireccional cada 3.5 s
  if (millis() - ultimo_cambio_ms >= 3500) {
    ultimo_cambio_ms = millis();
    fase_prueba      = (fase_prueba + 1) % 6;

    switch (fase_prueba) {
      case 0: velocidad_objetivo =  6.0f; Serial.println(">>> 1/6 Giro (+): +6.0 rad/s (~57 RPM)");  break;
      case 1: velocidad_objetivo = 15.0f; Serial.println(">>> 2/6 Giro (+): +15.0 rad/s (~143 RPM)"); break;
      case 2: velocidad_objetivo =  0.0f; Serial.println(">>> 3/6 Frenando y apagando bobinas (0 W)"); break;
      case 3: velocidad_objetivo = -6.0f; Serial.println(">>> 4/6 Giro (-): -6.0 rad/s (~57 RPM)");  break;
      case 4: velocidad_objetivo = -15.0f; Serial.println(">>> 5/6 Giro (-): -15.0 rad/s (~143 RPM)"); break;
      case 5: velocidad_objetivo =  0.0f; Serial.println(">>> 6/6 Frenando y apagando bobinas (0 W)"); break;
    }
  }
}
