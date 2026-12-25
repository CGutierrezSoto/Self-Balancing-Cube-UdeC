# Self-Balancing-Cube-UdeC

**Banco de Pruebas Físico de Actitud Aeroespacial (ADCS) basado en un Péndulo Invertido Tridimensional**

*Manual de Usuario y Operación en Laboratorio — Departamento de Ingeniería Mecánica (DIM), Universidad de Concepción.*

<p align="center">
  <img src="pictures/demo_vertice_udec.gif" alt="Demostración en vivo: equilibrio 3-DOF sobre el vértice con inclinación de base y rechazo de impactos" width="680"/>
</p>

<p align="center">
  <em>Equilibrio autónomo sobre el vértice O (0,920 kg): inclinación de la base (~19°) y rechazo de impactos externos sin chattering.</em>
</p>

---

## Acerca del Proyecto

Este repositorio contiene el manual de operación en laboratorio, el firmware para **Teensy 4.1**, los scripts de modelado y diseño en **MATLAB**, los archivos CAD (`.stl`) y los datos experimentales (`.csv`) del banco de pruebas tridimensional desarrollado para docencia en **Sistemas de Control** e investigación en control de actitud (ADCS).

> **Memoria de Título (Ingeniería Civil Aeroespacial):** *Desarrollo de un banco de pruebas físico para sistemas de control de actitud aeroespacial basado en un péndulo invertido tridimensional*  
> **Autor:** Carlos Nicolás Gutiérrez Soto ([CGutierrezSoto](https://github.com/CGutierrezSoto))  
> **Profesor Patrocinante:** Dr.-Ing. Bernardo Hernández V.  
> **Institución:** Facultad de Ingeniería, Universidad de Concepción, Chile (2026)

<p align="center">
  <img src="pictures/vertice_base_inclinada.jpg" alt="Equilibrio vertical con base inclinada a 19 grados" width="49%"/>
  <img src="pictures/vertice_telemetria.jpg" alt="Prototipo en equilibrio sobre el vértice con telemetría activa" width="49%"/>
</p>

### Especificaciones Principales

| Elemento | Especificación |
| :--- | :--- |
| **Estructura y masa** | Cubo de 150 × 150 × 150 mm impreso en PETG, masa total 0,920 kg |
| **Microcontrolador** | Teensy 4.1 (ARM Cortex-M7 a 600 MHz, FPU de doble precisión) |
| **Actuadores y drivers** | 3× iFlight GM3506 + 3× SimpleFOC Mini (DRV8313), SVPWM a 25 kHz |
| **Sensores** | IMU GY-BNO085 (`I2C0` a 400 kHz, 324–335 Hz) y 3× encoders AS5048A (14 bits PWM, 200 Hz) |
| **Controlador** | LQI en tensión a 1 kHz con filtro Notch (30 Hz) + doble polo pasabajos en la rama derivativa |
| **Observador de estado** | Filtro de Kalman estacionario discreto a 1 kHz (1,7–2,3 µs de CPU; RMSE = 0,104° en lazo cerrado) |
| **Desempeño en vértice** | Apuntamiento estacionario de 0,09°–0,11° (0,25 V RMS) y recuperación < 1,0 s ante impactos hasta 1,51° |

---

## Normas de Seguridad Antes de Energizar

Verificar siempre estas cuatro reglas antes de encender el banco en el laboratorio:

1. **Jumper `UBEC 5V` ABIERTO al conectar USB:** Retirar siempre el puente `UBEC 5V` de la placa madre FR4 antes de conectar el cable USB al computador. Cerrarlo con el USB conectado provoca conflicto entre `VUSB` y los 5 V del regulador; solo se coloca en operación portátil con batería LiPo 3S sin cable USB.
2. **Fuente DC regulada a `13,86 V` (mínimo `4,0 A`):** Ajustar la fuente entre `12,0 V` y `13,9 V` (`13,86 V` nominal) revisando polaridad antes de energizar. Si se usa otra tensión (ej. batería LiPo 3S), actualizar `V_FUENTE` y `V_MAX` (`<= V_FUENTE / √3`) en `Balance_3DOF_Cubli.ino`. Los pines de Teensy 4.1 son de `3,3 V` y no toleran `5 V`.
3. **No tocar las ruedas durante los primeros ~20 segundos:** Al encender, cada motor realiza un giro breve automático para calibrar su cero eléctrico FOC. Frenar una rueda en ese instante desajusta el par del motor.
4. **Usar siempre la base con lija y desarmar antes de manipular:** Apoyar el vértice sobre la tabla con superficie antideslizante, mantener cables y dedos fuera de las ruedas y enviar `0` en el Monitor Serie antes de tocar la electrónica.

---

## Estructura del Repositorio

```text
Self-Balancing-Cube-UdeC/
├── README.md                          # Manual de Usuario y Operación de Laboratorio
├── LICENSE                            # Licencia MIT (UdeC, 2026)
├── Firmware_Teensy41/                 # Códigos Arduino/C++ para Teensy 4.1
│   ├── Balance_3DOF_Cubli/            # Firmware principal: 3 Aristas + Vértice 3D + LQI + Kalman 1 kHz
│   ├── Balance_1DOF_LQR/              # Firmware para el banco didáctico 1-DOF (una cara)
│   ├── Diagnostico_I2C_IMU/           # Escáner I2C y prueba de tasa >320 Hz de la IMU
│   ├── Motor_test/                    # Prueba unitaria de motores GM3506 + DRV8313
│   ├── Encoder_test/                  # Prueba unitaria de lectura PWM de encoders AS5048A
│   └── IMU_test/                      # Lectura básica de actitud y giróscopo
├── MATLAB_Simulacion_y_Diseno/        # Scripts de modelado, diseño LQI/Kalman y gráficos
│   ├── parametros_cubo.m              # Parámetros físicos reales del cubo (0,920 kg)
│   ├── modelo_nolineal_cubo.m         # Dinámica no lineal Newton-Euler (9 estados)
│   ├── linealizacion_cubo.m           # Matrices jacobianas analíticas (A, B)
│   ├── linealizacion_modelo.m         # Verificación numérica, controlabilidad y observabilidad
│   ├── simulacion_lazo_abierto.m      # Respuesta libre y caída sin control
│   ├── simulacion_lazo_cerrado.m      # Simulación LQR 3D con saturación de torque y ruido
│   ├── barrido_angulo_critico.m       # Cálculo del ángulo máximo recuperable
│   ├── diseno_LQR_1DOF.m              # Síntesis LQI en tensión para banco 1-DOF
│   ├── diseno_LQR_3DOF.m              # Síntesis LQI 3-DOF y filtrado Notch 30 Hz + 2 polos
│   ├── diseno_observador_3DOF.m       # Diseño DARE del filtro de Kalman discreto (1 kHz)
│   ├── graficar_experimento_1DOF.m    # Gráficas experimentales desde CSV 1-DOF
│   └── generar_figuras_informe_v3.m   # Generación completa de figuras desde los CSV
├── CAD_STL_GM3506/                    # Piezas STL adaptadas para impresión en PETG
├── Datos_Experimentales/              # Registros CSV (50 Hz) de los ensayos validados
└── pictures/                          # Fotografías, GIF demostrativo, esquemático y resultados
```

---

## Arquitectura Electrónica y Mapa de Pines

La electrónica está soldada sobre una placa madre en **FR4** ubicada en la bandeja central del cubo, con tres líneas independientes sobre tierra común (`GND`): potencia primaria (`11,1–13,9 V` para los drivers y entrada del UBEC), lógica (`5 V` por USB con jumper abierto, o por UBEC con batería LiPo 3S en la bahía interna de 75 × 33 × 22 mm) e instrumentación (`3,3 V` desde Teensy hacia IMU y encoders). La placa incorpora dos resistencias *pull-up* externas de **1,8 kΩ a 3,3 V** en `SDA` y `SCL` para mantener estable el bus `I2C0` a 400 kHz mientras operan los tres motores.

<p align="center">
  <img src="pictures/schematic_fr4.png" alt="Esquemático eléctrico del banco de pruebas Cubli 3-DOF" width="88%"/>
</p>

<p align="center">
  <img src="pictures/pcb_fr4_componentes.jpg" alt="Placa madre FR4 instalada dentro del cubo" width="50%"/>
</p>

| Subsistema | `IN1` / `SDA` | `IN2` / `SCL` | `IN3` | `EN` | Encoder PWM | Interfaz |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **Motor 1 (Eje X, Driver C14)** | `4` | `5` | `6` | `7` | `10` | `FlexPWM` (25 kHz) |
| **Motor 2 (Eje Y, Driver C19)** | `2` | `22` | `23` | `3` | `9` | `FlexPWM` (25 kHz) |
| **Motor 3 (Eje Z, Driver C24)** | `28` | `29` | `36` | `24` | `8` | `FlexPWM` (25 kHz) |
| **IMU GY-BNO085** | `18` (`SDA0`) | `19` (`SCL0`) | — | — | — | `I2C0` (400 kHz, pull-up 1,8 kΩ) |

---

## Configuración del Entorno de Software

### Arduino IDE 2.x + Teensyduino
1. En **Archivo → Preferencias → URLs adicionales de gestor de tarjetas**, agregar:
   ```text
   https://www.pjrc.com/teensy/package_teensy_index.json
   ```
2. En **Gestor de Tarjetas**, instalar **`Teensy`** (Paul Stoffregen).
3. En **Gestor de Bibliotecas**, instalar **`Simple FOC`** (`v2.3.x` o superior) y **`Adafruit BNO08x`** (con sus dependencias).
4. En el menú **Herramientas**, seleccionar: `Board: Teensy 4.1`, `USB Type: Serial`, `CPU Speed: 600 MHz`, `Optimize: Faster`.
5. Abrir el Monitor Serie a **`115200 baud`**.

### MATLAB
- Requiere **MATLAB R2022b o superior** con **Control System Toolbox**.
- Fijar `MATLAB_Simulacion_y_Diseno/` como carpeta actual (`Current Folder`); los scripts de graficado leen automáticamente los archivos CSV ubicados en `../Datos_Experimentales/`.

---

## Operación Paso a Paso en Laboratorio

### Paso 1 — Encendido y Autochequeo Inicial
1. Verificar que el **jumper `UBEC 5V` esté abierto**, conectar el cable USB al PC y encender la fuente DC en **`13,86 V`** (límite de corriente ≥ 4,0 A).
2. Abrir el Monitor Serie a `115200 baud` y esperar ~18 segundos **sin tocar las ruedas** mientras el firmware inicializa la IMU, mide el período PWM de los 3 encoders, configura `FlexPWM` a 25 kHz y calibra el cero eléctrico FOC de los 3 motores.
3. Confirmar en pantalla que los tres ejes quedaron operativos y el sistema inicia desarmado:
   ```text
   >>> RESUMEN: M1=OK | M2=OK | M3=OK
       -> Calibracion 3D cargada desde EEPROM.
   [  18.7s] >>> [DESARMADO 0 W] Inicio seguro completo.
   ```
   *(Si hubo cambios de cableado o se desea comprobar giro y roce libre antes de equilibrar, enviar `t`).*

### Paso 2 — Equilibrio en Arista (1-DOF) o en Vértice (3-DOF)

<p align="center">
  <img src="pictures/banco_1dof.jpg" alt="Banco didáctico 1-DOF de una cara" width="46%"/>
  <img src="pictures/arista_equilibrio.jpg" alt="Cubo completo equilibrándose sobre la Arista 1" width="46%"/>
</p>

- **Para equilibrar sobre una Arista (solo 1 motor activo):**
  1. Enviar `1`, `2` o `3` para elegir la arista.
  2. Enviar `a` para armar el controlador.
  3. Sostener el cubo vertical sobre la arista (dentro de ±2,0° durante 0,25 s) hasta ver `[ENGANCHADO ARISTA]` y soltar suavemente.
- **Para equilibrar sobre el Vértice O (3 motores acoplados):**
  1. Apoyar el vértice inferior sobre la tabla con lija antideslizante.
  2. Enviar `4` (arranca en el perfil Equilibrado `'b'`) y luego `a` para armar.
  3. Mantener el cubo vertical hasta ver `[ENGANCHADO VERTICE O]` y soltar.
  4. Con el cubo estable se pueden aplicar pequeños golpes con el dedo, inclinar suavemente la tabla hasta ~19° o cambiar en vuelo al **Observador Dinámico de Kalman** enviando `o`.
- **Para detener:** enviar `0` en cualquier momento (frena las ruedas y apaga potencia a `0 W`). El firmware también corta automáticamente si la inclinación supera `12°`.

### Paso 3 — Recalibración 3D y Centrado del Centro de Masa (Solo si es necesario)
La calibración geométrica queda guardada en la memoria `EEPROM` de la Teensy y no requiere repetirse en cada sesión. Solo si se desarma el cubo o se cambia la superficie de apoyo:
- **Centrado fino rápido en vivo (recomendado al cambiar de mesa):** con el cubo equilibrándose en calma sobre el vértice, enviar `z` para fijar su posición actual como `0,00°`; luego desarmar con `0` y enviar `g` para guardarlo en `EEPROM`.
- **Calibración geométrica completa desde cero:** enviar `c`, apoyar el cubo plano con la **Rueda 1 mirando al techo** y enviar `n`; repetir colocando la **Rueda 2 al techo** (`n`) y luego la **Rueda 3 al techo** (`n`). El firmware ortogonaliza los ejes y guarda la calibración automáticamente.

---

## Comandos por Monitor Serie (`115200 baud`) y Telemetría CSV

### Comandos de `Balance_3DOF_Cubli.ino`

| Tecla | Acción | Observaciones |
| :---: | :--- | :--- |
| `h` o `?` | Muestra el menú y estado actual | Indica modo activo, estado `EEPROM`, signos y controlador (`IMU` / `OBS`). |
| `t` | Test de motores, encoders y roce libre | Ejecutar en reposo para diagnóstico rápido de hardware. |
| `c` / `n` | Calibración 3D guiada (3 caras × `n`) | Desarma el cubo y guarda los 3 ejes ortonormales en `EEPROM`. |
| `1` / `2` / `3` | Selecciona Modo Arista 1, 2 o 3 | Activa únicamente el motor del eje indicado. |
| `4` | Selecciona Modo Vértice O (3-DOF) | Activa el lazo multivariable completo de los 3 motores. |
| `a` / `0` | **Armar** / **Desarmar (`0 W`)** | Enganche automático dentro de ±2,0° y < 0,30 rad/s durante 250 ms. |
| `z` / `g` | Tarar `0,00°` (en reposo o en vivo) / Guardar | Para guardar con `g` en `EEPROM`, desarmar primero con `0`. |
| `s` / `b` / `r` | Perfiles Suave / Equilibrado / Rígido | En Vértice se recomienda `'b'` (`K1 = 8,90`, `K2 = 28,5`). |
| `p` / `P` | Subir / bajar `K1` (proporcional) | Paso de ±0,30 V/°. |
| `d` / `D` | Subir / bajar `K2` (derivativa) | Paso de ±2,0 V/(rad/s). |
| `w` / `W` | Subir / bajar `K3` (velocidad rueda) | Paso de ±0,010 V/(rad/s). |
| `q` | Activar / desactivar integrador `K4` | Permite observar el embalamiento de ruedas sin acción integral. |
| `i` / `x` `y` `k` | Invertir signo de actuación | `i` en Arista activa; `x` (M1), `y` (M2), `k` (M3) en Vértice. |
| `o` | Alternar **IMU nativa ↔ Observador Kalman** | Conmutación sin saltos (*bumpless*), usable en pleno equilibrio. |
| `e` | Imprimir y reiniciar `RMSE` del Observador | Reporta `RMSE` acumulado a tasa nativa (> 320 Hz) y tiempo CPU (µs). |
| `m` | Alternar texto legible (`10 Hz`) ↔ **CSV (`50 Hz`)** | Al salir de `m` imprime el resumen `RMSE` del tramo capturado. |

### Formato CSV de Telemetría (`50 Hz`, 19 Columnas)

```text
t_ms,modo,ang_deg,ang_x_deg,ang_y_deg,rpm1,rpm2,rpm3,uq1,uq2,uq3,obs_deg,obs_x_deg,obs_y_deg,omega_imu,omega_obs,hz_imu,obs_us,ctrl_obs
```

- `t_ms`, `modo`: tiempo en milisegundos y modo (`1–3` Arista, `4` Vértice).
- `ang_deg`, `ang_x_deg`, `ang_y_deg`: ángulo total y proyecciones `(x, y)` de la IMU en grados.
- `rpm1..3`, `uq1..3`: velocidad de cada rueda (RPM) y voltaje comandado (V).
- `obs_deg`, `obs_x_deg`, `obs_y_deg`: ángulo total y proyecciones `(x, y)` del Observador de Kalman en grados.
- `omega_imu`, `omega_obs`: velocidad angular filtrada (rad/s) de la IMU y del observador.
- `hz_imu`, `obs_us`, `ctrl_obs`: tasa real de la IMU (Hz), cómputo del observador (µs) y fuente de control (`0` = IMU, `1` = Observador).

---

## Prácticas de Laboratorio Sugeridas (Docencia UdeC)

1. **Modelado y propiedades estructurales:** Ejecutar `linealizacion_modelo.m`, `simulacion_lazo_abierto.m` y `simulacion_lazo_cerrado.m` para analizar los polos inestables, la controlabilidad/observabilidad (rango 7 de 9) y el límite angular por saturación de torque (`barrido_angulo_critico.m`).
2. **Sintonización LQR/LQI (`Q` vs. `R`):** Modificar las ponderaciones en `diseno_LQR_1DOF.m` o `diseno_LQR_3DOF.m`, editar `aplicarGananciasPerfil()` en `Balance_3DOF_Cubli.ino` y contrastar en el cubo los perfiles `'s'`, `'b'`, `'r'` y el efecto de apagar la acción integral (`'q'`).
3. **Vibraciones estructurales y filtrado *Notch*:** Ejecutar `diseno_LQR_3DOF.m` para comparar el *chattering* de un filtro derivativo de primer orden frente a la cascada *Notch* (30 Hz) + doble polo implementada en `filtrarNotch30Hz()` dentro de `Balance_3DOF_Cubli.ino`.
4. **Observador dinámico (Filtro de Kalman discreto):** Revisar la síntesis DARE en `diseno_observador_3DOF.m` y, con el cubo equilibrándose en el vértice, conmutar en vivo con `o` y registrar con `m` y `e` para comparar el `RMSE` y los conos de apuntamiento con `generar_figuras_informe_v3.m`.

<p align="center">
  <img src="pictures/resultados_vertice_kalman.png" alt="Validación experimental 3-DOF con el observador dinámico de Kalman" width="90%"/>
</p>

---

## Solución de Problemas Frecuentes

| Síntoma | Causa probable | Solución |
| :--- | :--- | :--- |
| `No se detecto BNO085` | Conector `SDA/SCL` suelto o falta de 3,3 V | Apagar fuente, revisar pines 18/19 y correr `Diagnostico_I2C_IMU.ino`. |
| Falla de un motor en arranque (`FALLO`) | Fuente apagada, corriente baja o rueda tocada al encender | Fijar fuente en `13,86 V` (≥ 4 A), reiniciar sin tocar ruedas y probar con `t`. |
| El cubo empuja hacia el lado contrario | Signo de motor invertido | Enviar `i` (Arista) o `x`/`y`/`k` (Vértice), desarmar (`0`) y guardar (`g`). |
| Las ruedas aceleran sin detenerse | Tara `0,00°` desviada del CoM o `K4` desactivado | Verificar `K4` activo (`q`), equilibrar y enviar `z` → `0` → `g`. |
| El vértice resbala al inclinar la base | Superficie demasiado lisa | Apoyar siempre el cubo sobre la tabla con lija antideslizante. |
| Vibración o zumbido excesivo | `K2` demasiado alta o tornillo flojo en volante | Restablecer perfil equilibrado (`b`) y revisar apriete de pernos M4. |

---

## Referencias y Licencia

Arquitectura mecánica inspirada en **The Cubli** (Gajamohan et al., ETH Zürich, 2012; Muehlebach & D'Andrea, *IEEE TCST*, 2017) y en la organización abierta de [remrc/Self-Balancing-Cube](https://github.com/remrc/Self-Balancing-Cube). Si utilizas este material en docencia o investigación, puedes citarlo mediante:

```bibtex
@mastersthesis{gutierrez2026cubli,
  author  = {Guti{\'e}rrez Soto, Carlos Nicol{\'a}s},
  title   = {Desarrollo de un banco de pruebas f{\'i}sico para sistemas de control de actitud aeroespacial basado en un p{\'e}ndulo invertido tridimensional},
  school  = {Facultad de Ingenier{\'i}a, Universidad de Concepci{\'o}n},
  address = {Concepci{\'o}n, Chile},
  year    = {2026},
  note    = {Memoria de T{\'i}tulo en Ingenier{\'i}a Civil Aeroespacial. Profesor gu{\'i}a: Dr.-Ing. Bernardo Hern{\'a}ndez V.}
}
```

Distribuido bajo licencia **MIT** (ver [`LICENSE`](LICENSE)).
