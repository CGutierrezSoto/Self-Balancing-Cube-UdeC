# Self-Balancing-Cube-UdeC

**Banco de Pruebas Físico de Actitud Aeroespacial (ADCS) basado en un Péndulo Invertido Tridimensional con Tres Ruedas de Reacción**

*Manual de Usuario, Operación Segura y Prácticas de Laboratorio — Departamento de Ingeniería Mecánica (DIM), Facultad de Ingeniería, Universidad de Concepción (UdeC).*

<p align="center">
  <img src="pictures/demo_vertice_udec.gif" alt="Demostración en vivo: equilibrio 3-DOF sobre el vértice con inclinación de base y rechazo de impactos" width="680"/>
</p>

<p align="center">
  <em>Equilibrio tridimensional autónomo sobre el vértice O (M = 0,920 kg): invariancia gravitacional al inclinar la base ≈ 19° y rechazo de perturbaciones impulsivas multiaxiales sin chattering (perfil Equilibrado <code>'b'</code> a 1 kHz).</em>
</p>

---

## Acerca del Proyecto

Este repositorio reúne el **manual de operación en laboratorio**, los **firmwares embebidos para Teensy 4.1**, los **scripts de modelado, simulación y síntesis en MATLAB**, las **piezas CAD adaptadas (.stl)** y los **conjuntos de datos experimentales (.csv)** desarrollados en la Memoria de Título de Ingeniería Civil Aeroespacial:

> **Título:** *Desarrollo de un banco de pruebas físico para sistemas de control de actitud aeroespacial basado en un péndulo invertido tridimensional*  
> **Autor:** Carlos Nicolás Gutiérrez Soto ([CGutierrezSoto](https://github.com/CGutierrezSoto))  
> **Profesor Patrocinante:** Dr.-Ing. Bernardo Hernández V.  
> **Institución:** Departamento de Ingeniería Mecánica, Universidad de Concepción, Chile (2026)

El prototipo físico fue concebido como una estación experimental abierta, modular y de bajo costo ($\approx \$283.142\,\text{CLP}$ en electrónica y actuación principal) orientada a la docencia práctica en asignaturas como **Sistemas de Control** y a futuros trabajos de investigación en determinación y control de actitud para nanosatélites CubeSat.

<p align="center">
  <img src="pictures/vertice_base_inclinada.jpg" alt="Invariancia gravitacional con base inclinada a 19 grados" width="49%"/>
  <img src="pictures/vertice_telemetria.jpg" alt="Prototipo en equilibrio sobre el vértice con telemetría en vivo" width="49%"/>
</p>

### Especificaciones Técnicas e Indicadores Validados

| Parámetro / Indicador | Valor Medido / Especificación |
| :--- | :--- |
| **Geometría y masa ensamblada** | Cubo de $150 \times 150 \times 150\text{ mm}$ en PETG, masa real $M = 0{,}920\text{ kg}$ |
| **Microcontrolador** | Teensy 4.1 (ARM Cortex-M7 @ $600\text{ MHz}$, FPU de doble precisión) |
| **Actuadores (3 ejes ortogonales)** | 3× iFlight iPower GM3506 (24N22P, $R_f = 5{,}6\,\Omega$, $\tau_{\max} = 78{,}45\text{ mNm}$) |
| **Drivers trifásicos** | 3× SimpleFOC Mini (DRV8313), SVPWM sincronizado en hardware a $25\text{ kHz}$ |
| **Codificadores rotatorios** | 3× AS5048A magnéticos absolutos (14 bits PWM, lectura filtrada a $200\text{ Hz}$) |
| **Unidad de medición inercial (IMU)** | GY-BNO085 en `I2C0` ($400\text{ kHz}$, *pull-up* externos $1{,}8\text{ k}\Omega$), flujo SHTP a $324\text{--}335\text{ Hz}$ |
| **Estimador dinámico (OE3)** | Filtro de Kalman estacionario discreto a $1\text{ kHz}$ ($1{,}7\text{--}2{,}3\,\mu\text{s}$ de CPU; $\text{RMSE} = 0{,}104^\circ$ en lazo cerrado) |
| **Controlador multivariable (OE4)** | Regulador LQI en tensión a $1\text{ kHz}$ + cascada *Notch* ($30\text{ Hz}$) + doble polo ($\alpha_v = 0{,}24$) |
| **Apuntamiento estacionario (vértice)** | $0{,}11^\circ \pm 0{,}03^\circ$ (IMU nativa) / $0{,}09^\circ \pm 0{,}05^\circ$ (Observador Kalman), esfuerzo $0{,}25\text{ V}_{\text{RMS}}$ |
| **Rechazo de impactos 3D** | Recuperación $< 1{,}0\text{ s}$ ante golpes hasta $1{,}51^\circ$, saturación transitoria $\le 0{,}41\%$, ruedas $< 25\%$ RPM máx. |

---

## ⚠️ Normas Críticas de Seguridad (LEER ANTES DE ENERGIZAR)

Antes de conectar el banco de pruebas en el laboratorio, **todo operador (docente o estudiante) debe verificar obligatoriamente estas cuatro reglas**:

1. **PUENTE (`Jumper`) DEL REGULADOR `UBEC 5V` SIEMPRE DESCONECTADO AL USAR USB:**
   - Siempre que la Teensy 4.1 esté conectada por cable USB al computador para programar o leer telemetría, el *jumper* de selección del regulador `UBEC 5V` en la placa madre FR4 **debe permanecer ABIERTO (retirado)**.
   - Cerrar el *jumper* con el USB conectado provoca conflicto directo entre `VUSB` y los `5 V` del regulador conmutado, con riesgo de dañar el microcontrolador o el puerto USB del computador. El *jumper* **solo** se cierra en operación portátil autónoma con batería LiPo 3S **sin cable USB**.
2. **TENSIÓN Y POLARIDAD DE LA FUENTE DC DE LABORATORIO:**
   - Configurar la fuente regulada en **`13,86 V` DC** (rango admisible: `12,0 V` a `13,9 V`) con límite de corriente de al menos **`4,0 A`** antes de conectar las bananas a la bornera principal.
   - Si se opera con otra tensión (por ejemplo una batería LiPo 3S a `11,8 V`), actualizar las constantes `V_FUENTE` y `V_MAX` ($\le V_{\text{fuente}}/\sqrt{3}$) al inicio de `Balance_3DOF_Cubli.ino`.
   - Los pines GPIO de la Teensy 4.1 trabajan estrictamente a **`3,3 V`** y **NO son tolerantes a `5 V`**.
3. **NO TOCAR LAS RUEDAS DURANTE LOS PRIMEROS ~20 SEGUNDOS AL ENCENDER:**
   - Al energizar, el firmware ejecuta automáticamente la alineación del cero eléctrico FOC (`initFOC`) moviendo levemente cada volante. Sujetar o frenar una rueda durante esa secuencia descalibrará el ángulo eléctrico del motor y degradará el par.
4. **SUPERFICIE DE APOYO Y MANIPULACIÓN SEGURA:**
   - Apoyar siempre el vértice inferior $O$ sobre la **tabla de madera con lija antideslizante** para impedir deslizamiento horizontal del pivote.
   - Mantener cables y dedos fuera del plano de giro de los tres volantes y enviar **`0`** en el Monitor Serie (o desconectar la fuente DC) antes de manipular la electrónica interna.

---

## Estructura del Repositorio

```text
Self-Balancing-Cube-UdeC/
├── README.md                          # Este Manual de Usuario y Operación de Laboratorio
├── LICENSE                            # Licencia MIT académica (UdeC, 2026)
├── Firmware_Teensy41/                 # Códigos C++/Arduino para Teensy 4.1
│   ├── Balance_3DOF_Cubli/            # ★ Firmware maestro: 3 Aristas + Vértice 3D + LQI + Observador Kalman
│   ├── Balance_1DOF_LQR/              # Firmware para el banco didáctico 1-DOF (cara aislada)
│   ├── Diagnostico_I2C_IMU/           # Escáner I2C y prueba de tasa >320 Hz de la GY-BNO085
│   ├── Motor_test/                    # Prueba unitaria SVPWM a 25 kHz de motores GM3506 + DRV8313
│   ├── Encoder_test/                  # Prueba unitaria de lectura PWM 14 bits de encoders AS5048A
│   └── IMU_test/                      # Lectura básica de actitud y velocidades angulares de la IMU
├── MATLAB_Simulacion_y_Diseno/        # Scripts MATLAB de modelado, diseño LQI/Kalman y graficado
│   ├── parametros_cubo.m              # Parámetros geométricos e inerciales reales (M = 0.920 kg)
│   ├── modelo_nolineal_cubo.m         # Ecuaciones no lineales acopladas Newton-Euler (9 estados)
│   ├── linealizacion_cubo.m           # Matrices jacobianas analíticas (A, B) en el vértice
│   ├── linealizacion_modelo.m         # Verificación numérica (Taylor), controlabilidad y observabilidad
│   ├── simulacion_lazo_abierto.m      # Divergencia exponencial y colapso en lazo abierto
│   ├── simulacion_lazo_cerrado.m      # Simulación LQR 3D con saturación de torque y ruido MEMS
│   ├── barrido_angulo_critico.m       # Envolvente de recuperación angular máxima por bisección
│   ├── diseno_LQR_1DOF.m              # Síntesis LQI en tensión para banco 1-DOF (perfiles s, b, r)
│   ├── diseno_LQR_3DOF.m              # Síntesis LQI 3-DOF en vértice + cascada Notch 30 Hz + 2 polos
│   ├── diseno_observador_3DOF.m       # Síntesis DARE del observador de Kalman discreto (1 kHz)
│   ├── graficar_experimento_1DOF.m    # Postprocesamiento automático de CSVs del banco 1-DOF
│   └── generar_figuras_informe_v3.m   # Generador maestro de figuras de simulación y validación
├── CAD_STL_GM3506/                    # Piezas 3D adaptadas para impresión FDM en PETG
├── Datos_Experimentales/              # Registros CSV reales (50 Hz) de todas las campañas de prueba
└── pictures/                          # Fotografías, GIF demostrativo, esquemático y resultados
```

---

## Arquitectura Electrónica y Mapa de Pines (Placa Madre FR4)

Toda la interconexión está soldada sobre una **placa madre rígida en sustrato FR4** montada en la bandeja central del cubo, separando tres dominios de tensión con tierra común (`GND`):
1. **Potencia primaria (`11,1–13,9 V DC`):** alimenta exclusivamente los 3 controladores SimpleFOC Mini y la entrada del regulador `UBEC 5V`.
2. **Alimentación lógica (`5,0 V`):** suministrada por USB en laboratorio (con *jumper* `UBEC` abierto) o por el `UBEC` en modo autónomo con batería LiPo 3S (bahía disponible de $75 \times 33 \times 22\text{ mm}$).
3. **Instrumentación (`3,3 V`):** provista por el regulador interno de la Teensy 4.1 hacia la IMU `GY-BNO085`, los 3 codificadores `AS5048A` y las señales lógicas de los `DRV8313`.

> **Nota crítica sobre el bus I²C:** La placa madre incorpora un módulo adaptador con **dos resistencias *pull-up* externas de `1,8 kΩ` a `3,3 V`** sobre `SDA` (Pin 18) y `SCL` (Pin 19). Estas resistencias son indispensables para mantener flancos limpios a `400 kHz` bajo la interferencia electromagnética de los tres puentes trifásicos conmutando a `25 kHz`.

<p align="center">
  <img src="pictures/schematic_fr4.png" alt="Esquemático eléctrico completo del banco de pruebas Cubli 3-DOF" width="88%"/>
</p>

<p align="center">
  <img src="pictures/pcb_fr4_componentes.jpg" alt="Vista interior de la placa madre FR4 instalada en el cubo" width="52%"/>
</p>

### Tabla de Asignación de Pines (`Teensy 4.1`)

| Subsistema | Pin `IN1` / `SDA` | Pin `IN2` / `SCL` | Pin `IN3` | Pin `EN` | Pin Encoder PWM | Temporizador / Bus |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **Motor 1 (Eje X, Driver C14)** | `4` | `5` | `6` | `7` | `10` | `FlexPWM` sincronizado ($25\text{ kHz}$) |
| **Motor 2 (Eje Y, Driver C19)** | `2` | `22` | `23` | `3` | `9` | `FlexPWM` sincronizado ($25\text{ kHz}$) |
| **Motor 3 (Eje Z, Driver C24)** | `28` | `29` | `36` | `24` | `8` | `FlexPWM` sincronizado ($25\text{ kHz}$) |
| **IMU GY-BNO085** | `18` (`SDA0`) | `19` (`SCL0`) | — | — | — | `I2C0` @ $400\text{ kHz}$ + *pull-up* $1{,}8\text{ k}\Omega$ |

---

## Configuración del Entorno de Software

### 1. Arduino IDE 2.x + Teensyduino (para compilar y cargar el firmware)
1. Instalar **Arduino IDE 2.x**.
2. En **Archivo → Preferencias → URLs adicionales de gestor de tarjetas**, agregar el índice oficial de Teensy:
   ```text
   https://www.pjrc.com/teensy/package_teensy_index.json
   ```
3. Abrir **Gestor de Tarjetas** e instalar **`Teensy`** (por Paul Stoffregen).
4. Abrir **Gestor de Bibliotecas** e instalar exactamente estas dos librerías:
   - **`Simple FOC`** (`SimpleFOC.h`, versión 2.3.x o superior)
   - **`Adafruit BNO08x`** (`Adafruit_BNO08x.h`, aceptando sus dependencias `Adafruit BusIO` y `Adafruit Unified Sensor`)
5. Seleccionar en el menú **Herramientas**:
   - **Placa:** `Teensy 4.1`
   - **USB Type:** `Serial`
   - **CPU Speed:** `600 MHz`
   - **Optimize:** `Faster`
6. Abrir el Monitor Serie a **`115200 baud`** (el firmware lee carácter por carácter, por lo que funciona con *Sin ajuste de línea* o *Nueva línea*).

### 2. MATLAB (para simulación, diseño LQI/Kalman y postprocesamiento)
- Compatible con **MATLAB R2022b o superior** (verificado en **R2025b**) con **Control System Toolbox** (`lqr`, `idare`, `c2d`, `ctrb`, `obsv`).
- Para ejecutar cualquier script, fijar como carpeta actual (`Current Folder`) la carpeta `MATLAB_Simulacion_y_Diseno/`. Los scripts de graficado detectan automáticamente los archivos `.csv` ubicados en `../Datos_Experimentales/`.

---

## Protocolo Paso a Paso de Operación en Laboratorio

### Paso 1 — Encendido Seguro y Secuencia de Autochequeo (4 Etapas)
1. Confirmar que el ***jumper* `UBEC 5V` está DESCONECTADO**, conectar el cable USB entre la Teensy 4.1 y el PC, y encender la fuente DC regulada a **`13,86 V`** (límite $\ge 4{,}0\text{ A}$).
2. Abrir el Monitor Serie a `115200 baud`. El cubo permanece inicialmente **desarmado (`0 W`)** mientras ejecuta automáticamente 4 pasos en ~18 segundos (**NO tocar las ruedas durante este proceso**):
   - **Paso 1/4:** Inicializa la GY-BNO085 en `I2C0` a `400 kHz` con reportes SHTP $> 320\text{ Hz}$.
   - **Paso 2/4:** Mide por interrupción el período PWM real de los 3 codificadores AS5048A ($\approx 903\text{--}921\,\mu\text{s}$).
   - **Paso 3/4:** Sincroniza los submódulos `FlexPWM1..4` a `25 kHz`.
   - **Paso 4/4:** Calibra el cero eléctrico FOC de cada motor y carga la base ortonormal 3D desde `EEPROM`.
3. Verificar en pantalla la línea de confirmación:
   ```text
   >>> RESUMEN: M1=OK | M2=OK | M3=OK
       -> Calibracion 3D cargada desde EEPROM.
   [  18.7s] >>> [DESARMADO 0 W] Inicio seguro completo.
   ```
   Si algún motor reporta falla o se desea verificar el sentido de giro y roce libre, enviar **`t`** (ejecuta un test seguro de giro motor por motor) o cargar los *sketches* unitarios `Diagnostico_I2C_IMU`, `Motor_test` y `Encoder_test`.

### Paso 2 — Calibración Geométrica 3D y Centrado Fino del Centro de Masa (Solo si se desarma/modifica el hardware)
La calibración 3D ya queda persistida en la `EEPROM` del microcontrolador. Si se reemplaza la IMU, se modifica masa interna o se requiere recalibrar desde cero:
1. Enviar **`c`** en el Monitor Serie (el sistema se desarma automáticamente).
2. Apoyar el cubo plano sobre la mesa con la **Rueda 1 mirando horizontalmente hacia el techo** y enviar **`n`**.
3. Repetir colocando la **Rueda 2 mirando al techo** → enviar **`n`**, y luego la **Rueda 3 mirando al techo** → enviar **`n`**.
4. El microcontrolador ejecuta iterativamente la **ortogonalización polar simétrica** $\mathbf{E}_{k+1} = \frac{1}{2}(\mathbf{E}_k + \mathbf{E}_k^{-T})$, calcula las verticales nominales de las 3 aristas y del vértice $O$, y guarda todo automáticamente en `EEPROM`.
5. **Ajuste fino del centro de masa en vivo (recomendado al cambiar de mesa):** mientras el cubo está equilibrándose en calma sobre el vértice (`ACTIVO`), enviar **`z`** para fijar exactamente su centro de masa físico actual como `0,00°`; luego desarmar con **`0`** y enviar **`g`** para grabar el nuevo punto de equilibrio en `EEPROM`.

### Paso 3 — Operación en Banco 1-DOF, Arista y Vértice 3-DOF

<p align="center">
  <img src="pictures/banco_1dof.jpg" alt="Montaje experimental banco 1-DOF" width="46%"/>
  <img src="pictures/arista_equilibrio.jpg" alt="Cubo completo equilibrándose sobre la Arista 1" width="46%"/>
</p>

- **Equilibrio en Arista (1-DOF en el cubo completo):**
  1. Enviar **`1`**, **`2`** o **`3`** para elegir la Arista 1, 2 o 3 (los otros dos motores permanecen en `0 W`).
  2. Enviar **`a`** para **ARMAR** el controlador.
  3. Sostener suavemente el cubo sobre la arista elegida hasta quedar dentro de $\pm 2{,}0^\circ$ durante $0{,}25\text{ s}$. Al aparecer `[ENGANCHADO ARISTA k]`, soltar suavemente el cubo.
- **Equilibrio Tridimensional sobre el Vértice $O$ (3-DOF):**
  1. Apoyar el vértice inferior $O$ sobre la superficie de lija antideslizante.
  2. Enviar **`4`** (Modo Vértice $O$; inicia por defecto con el perfil Equilibrado **`'b'`** y cascada *Notch* `30 Hz` + doble polo).
  3. Enviar **`a`** para **ARMAR**, acercar el cubo suavemente a la vertical hasta ver `[ENGANCHADO VERTICE O]` y soltar.
  4. Una vez estable, se pueden aplicar pequeños golpes impulsivos con el dedo cerca del vértice superior, inclinar suavemente la tabla con lija hasta $\approx 19^\circ$ para observar la invariancia gravitacional, o alternar en vuelo al **Observador Dinámico de Kalman** enviando **`o`**.
- **Parada segura:** enviar **`0`** en cualquier momento (frena suavemente las ruedas y corta potencia a `0 W`). Si el cubo se inclina más de **`12°`**, el firmware corta y frena automáticamente por seguridad.

---

## Referencia Completa de Comandos por Monitor Serie (`115200 baud`)

### Comandos de `Balance_3DOF_Cubli.ino`

| Comando | Acción | Notas de uso en laboratorio |
| :---: | :--- | :--- |
| **`h`** o **`?`** | Imprime el menú de ayuda y estado actual | Muestra modo, estado `EEPROM`, signos y controlador activo (`IMU` / `OBS`). |
| **`t`** | Test de motores, encoders y roce libre | Ejecutar en reposo antes del primer ensayo si hubo cambios de cableado. |
| **`c`** / **`n`** | Calibración geométrica 3D (3 caras con `n` ×3) | Desarma el sistema y guarda la base ortonormal en `EEPROM`. |
| **`1` / `2` / `3`** | Selecciona Modo **Arista 1 / 2 / 3** | Activa solo el motor del eje seleccionado. |
| **`4`** | Selecciona Modo **Vértice $O$ (3-DOF)** | Activa el lazo multivariable acoplado de los 3 motores. |
| **`a`** | **ARMAR** el sistema | Habilita enganche automático cuando $|\theta| < 2{,}0^\circ$ y $|\omega| < 0{,}30\text{ rad/s}$ por $250\text{ ms}$. |
| **`0`** | **DESARMAR / PARADA SEGURA (`0 W`)** | Frena las ruedas y apaga inmediatamente las etapas de potencia. |
| **`z`** | Tarar `0,00°` (en reposo **o en vivo equilibrando**) | En vuelo alinea `0,00°` con el centro de masa real sin cortar el equilibrio. |
| **`g`** | Guardar calibración/tara actual en `EEPROM` | Desarmar primero con `0` antes de enviar `g`. |
| **`s` / `b` / `r`** | Perfil **Suave** / **Equilibrado** / **Rígido** | En Vértice: `'b'` ($K_1=8{,}90$, $K_2=28{,}5$) es el perfil nominal recomendado. |
| **`p` / `P`** | Aumentar / disminuir ganancia proporcional $K_1$ | Paso de $\pm 0{,}30\text{ V/}^\circ$ en tiempo real. |
| **`d` / `D`** | Aumentar / disminuir ganancia derivativa $K_2$ | Paso de $\pm 2{,}0\text{ V/(rad/s)}$ en tiempo real. |
| **`w` / `W`** | Aumentar / disminuir amortiguamiento de rueda $K_3$ | Paso de $\pm 0{,}010\text{ V/(rad/s)}$ en tiempo real. |
| **`q`** | Activar / desactivar acción integral $K_4$ | Permite demostrar en clase el efecto del embalamiento de ruedas sin $K_4$. |
| **`i` / `x` `y` `k`** | Invertir signo de actuación | `i` en Arista activa; `x` (M1), `y` (M2), `k` (M3) en Vértice. |
| **`o`** | Alternar realimentación **IMU nativa ↔ Observador Kalman** | Transferencia sin saltos (*bumpless*) utilizable incluso en pleno equilibrio. |
| **`e`** | Imprimir y reiniciar estadísticas `RMSE` del Observador | Acumula a tasa nativa de la IMU ($324\text{--}335\text{ Hz}$) y reporta tiempo de CPU ($\mu\text{s}$). |
| **`m`** | Alternar consola legible (`10 Hz`) ↔ **CSV dual (`50 Hz`)** | Al salir de `m` imprime automáticamente el resumen `OE3` del intervalo capturado. |

### Formato de Telemetría CSV (`50 Hz`, 19 Columnas — Comando `'m'`)

```text
t_ms,modo,ang_deg,ang_x_deg,ang_y_deg,rpm1,rpm2,rpm3,uq1,uq2,uq3,obs_deg,obs_x_deg,obs_y_deg,omega_imu,omega_obs,hz_imu,obs_us,ctrl_obs
```

- `t_ms`: tiempo del sistema `[ms]` · `modo`: `1–3` (Arista) o `4` (Vértice).
- `ang_deg`, `ang_x_deg`, `ang_y_deg`: inclinación cenital total $|\theta|$ y proyecciones $(\theta_x, \theta_y)$ medidas por la IMU `[°]`.
- `rpm1..3`: velocidad angular filtrada de las 3 ruedas `[RPM]` · `uq1..3`: tensión comandada en eje de cuadratura `[V]`.
- `obs_deg`, `obs_x_deg`, `obs_y_deg`: actitud reconstruida a `1 kHz` por el Observador Dinámico de Kalman `[°]`.
- `omega_imu`, `omega_obs`: magnitud de velocidad angular filtrada por IMU y por observador `[rad/s]`.
- `hz_imu`: frecuencia efectiva medida de la IMU `[Hz]` · `obs_us`: tiempo de ejecución CPU del observador `[µs]` · `ctrl_obs`: `0` (controla IMU nativa) o `1` (controla Observador).

---

## Guía de Prácticas de Laboratorio y Modificación de Algoritmos (Docencia UdeC)

El banco está preparado para desarrollar **cuatro experiencias docentes progresivas** integrando MATLAB con el hardware real:

### Práctica 1 — Modelado No Lineal, Linealización y Propiedades Estructurales (`OE1`)
1. Abrir `MATLAB_Simulacion_y_Diseno/` y revisar los parámetros físicos reales en `parametros_cubo.m` ($M = 0{,}920\text{ kg}$, $L = 0{,}150\text{ m}$).
2. Ejecutar `linealizacion_modelo.m` para verificar la concordancia entre los jacobianos analíticos (`linealizacion_cubo.m`) y diferencias finitas, los dos modos inestables ($\lambda = \pm 7{,}913\text{ s}^{-1}$, $\tau_{\text{div}} = 0{,}126\text{ s}$) y el rango dual de controlabilidad/observabilidad ($7/9$).
3. Ejecutar `simulacion_lazo_abierto.m`, `simulacion_lazo_cerrado.m` y `barrido_angulo_critico.m` para evaluar la caída libre ($0{,}68\text{ s}$) y la envolvente máxima de recuperación bajo saturación de torque ($\pm 78{,}45\text{ mNm}$).

### Práctica 2 — Síntesis LQR/LQI y Compromiso entre Desempeño y Esfuerzo de Control (`Q` vs. `R`)
1. Modificar los pesos de ponderación `Q` y `R` en `diseno_LQR_1DOF.m` (para el banco de una cara) o `diseno_LQR_3DOF.m` (para el vértice 3-DOF) y observar la migración de polos y el margen de saturación.
2. En el cubo real, ensayar los perfiles **`'s'`**, **`'b'`** y **`'r'`** y desactivar/activar el integrador **`'q'`** para visualizar experimentalmente cómo $K_4$ autocentra el centro de masa real y evita el embalamiento de las ruedas.
3. Para cargar nuevas ganancias personalizadas desde MATLAB, editar la función `aplicarGananciasPerfil()` en `Firmware_Teensy41/Balance_3DOF_Cubli/Balance_3DOF_Cubli.ino`, compilar y comparar los CSV registrados con `generar_figuras_informe_v3.m`.

### Práctica 3 — Vibraciones Estructurales, *Chattering* y Filtrado Selectivo (*Notch* + Doble Polo)
1. Ejecutar `diseno_LQR_3DOF.m` para contrastar el *chattering* en riel de un filtro derivativo de primer orden ($\alpha = 0{,}65$) frente a la cascada implementada en el prototipo: filtro biquad *Notch* amortiguado a $f_0 = 30\text{ Hz}$ ($\zeta_z = 0{,}20$, $\zeta_p = 0{,}90$) + doble polo exponencial ($\alpha_v = 0{,}24$).
2. Inspeccionar las constantes `NOTCH_B0..A2` y la función `filtrarNotch30Hz()` en la Sección 2–3 de `Balance_3DOF_Cubli.ino`.

### Práctica 4 — Observador Dinámico Discreto (Filtro de Kalman a `1 kHz`, `OE3`)
1. Ejecutar `diseno_observador_3DOF.m` para estudiar el modelo discreto de 4 estados por canal (`[theta, omega, Omega_w, theta_CoM]`), la compensación de aceleración tangencial fuera del pivote ($r_{\text{imu}} = 125\text{ mm}$) y el cálculo DARE (`idare`) de las matrices de ganancia `OBS_LV` y `OBS_LE`.
2. En el cubo equilibrado sobre el vértice (`'4'` + `'a'`), capturar un ensayo en modo sombra (IMU controlando), enviar **`'o'`** en vuelo para transferir *bumpless* el control al **Observador Dinámico**, aplicar impactos suaves y enviar **`'e'`** / **`'m'`** para contrastar el `RMSE` y el tiempo de CPU en la Teensy 4.1.

<p align="center">
  <img src="pictures/resultados_vertice_kalman.png" alt="Validación experimental en lazo cerrado 3-DOF gobernado por el observador dinámico de Kalman" width="90%"/>
</p>

---

## Solución de Problemas Frecuentes (*Troubleshooting*)

| Síntoma observado | Causa probable | Acción correctiva |
| :--- | :--- | :--- |
| `ERROR CRITICO: No se detecto BNO085` | Cable `SDA/SCL` suelto o falta de alimentación `3,3 V` | Apagar fuente, revisar conector de la IMU en pines 18/19 y ejecutar `Diagnostico_I2C_IMU.ino`. |
| Un motor falla en `initFOC` (`M#=FALLO`) | Fuente DC apagada, límite de corriente bajo o alguien tocó la rueda al encender | Encender fuente en `13,86 V` ($\ge 4\text{ A}$), reiniciar Teensy sin tocar las ruedas y ejecutar `'t'`. |
| El cubo empuja hacia el lado contrario al caer | Signo de un eje invertido respecto a la calibración | En Arista enviar `'i'`; en Vértice usar `'x'` (M1), `'y'` (M2) o `'k'` (M3), luego desarmar (`'0'`) y guardar con `'g'`. |
| Las ruedas aceleran constantemente hacia un lado | Tara `0,00°` alejada del CoM o integrador `K4` apagado (`'q'`) | Verificar `K4 ACTIVO` (`'q'`), equilibrar el cubo y enviar `'z'` en vivo → `'0'` → `'g'`. |
| El cubo se resbala sobre la mesa al inclinar | Superficie demasiado lisa sin roce estático suficiente | Apoyar siempre el vértice sobre la tabla con lija antideslizante. |
| Vibración o zumbido fuerte en motores | Ganancia $K_2$ subida manualmente (`'d'`) o perno flojo en una rueda | Restablecer perfil equilibrado con `'b'` y revisar apriete de tornillos M4 en los volantes. |

---

## Créditos, Referencias y Licencia

- La arquitectura geométrica del péndulo cúbico se inspira en el trabajo seminal **The Cubli** (Gajamohan et al., ETH Zürich, 2012; Muehlebach & D'Andrea, *IEEE TCST*, 2017) y en la difusión de bancos educativos abiertos de [remrc/Self-Balancing-Cube](https://github.com/remrc/Self-Balancing-Cube), rediseñándose integralmente en este proyecto con electrónica FR4 dedicada, motores *gimbal* con codificadores absolutos de 14 bits, control FOC/SVPWM a `25 kHz`, filtrado estructural *Notch* y observador dinámico de Kalman a `1 kHz`.
- Si utilizas este hardware, firmware o scripts MATLAB en docencia o investigación, por favor cita la memoria de título:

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

Distribuido bajo licencia **MIT** (ver archivo [`LICENSE`](LICENSE)).
