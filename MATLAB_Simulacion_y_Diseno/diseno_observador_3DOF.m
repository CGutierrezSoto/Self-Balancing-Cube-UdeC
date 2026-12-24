%% Diseño y Simulación del Observador Dinámico de Actitud 3-DOF (OE3 > 200 Hz)
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional
%
% Objetivo Específico 3 (OE3):
%   Diseñar, verificar observabilidad y sintonizar un observador dinámico de
%   estados (Filtro de Kalman Estacionario Discreto / Luenberger) basado en el
%   modelo físico linealizado (A, B) del Cubli real (M = 0.920 kg), operando a
%   1000 Hz con mediciones primarias del GY-BNO085 (> 200 Hz, ~330 Hz reales):
%     - Acelerómetro triaxial (SH2_ACCELEROMETER) con compensación física de
%       aceleración lineal tangencial y centrípeta respecto al pivote O (r_imu = 125 mm)
%     - Giróscopo triaxial calibrado (SH2_GYROSCOPE_CALIBRATED, entrada directa en e_w)
%     - Codificadores magnéticos de las ruedas (AS5048A, emparejados con filtro 200 Hz)
%     - Entradas conocidas de tensión en cuadratura u_q (SVPWM, g_tau = 0.0155 N m/V)
%
%   Contrastado en simulación no lineal frente a un estimador cinemático sin
%   modelo de torque y validado en lazo cerrado gobernado directamente por el
%   observador (con Notch 30 Hz + 2 polos aplicado únicamente en la rama derivativa).
%
% Exporta:
%   - Constantes exactas de modelo y ganancias L_v / L_e en formato C++ para
%     Balance_3DOF_Cubli.ino
%   - Figuras en Figuras_Informe_v3/Fig_OE3_diseno_observador_sim.{png,pdf}

clearvars; clc; close all;

%% 1. CARGA DEL MODELO FÍSICO REAL (M = 0.920 kg) Y OBSERVABILIDAD 3D (9 ESTADOS)
p = parametros_cubo();
[A9, B9] = linealizacion_cubo(p);

% Descomposición canónica de controlabilidad (subespacio controlable de dim 7)
[Abar, ~, ~, T_ctrl, k_vec] = ctrbf(A9, B9, eye(9));
n_c  = sum(k_vec);      % 7 estados controlables
n_uc = 9 - n_c;         % 2 estados incontrolables (||g_B|| = g y guiñada yaw)
A_c  = Abar(n_uc+1:end, n_uc+1:end);

% Matriz de salida física: sensores miden [g_B (acel.); w_h (gyro); w_w (enc.)]
C9_full    = eye(9);
C_bar_full = C9_full * T_ctrl';
C_c_full   = C_bar_full(:, n_uc+1:end);

% Verificación adicional usando solo gravedad + encoders (sin giróscopo)
C9_gw    = [eye(3), zeros(3,6); zeros(3,6), eye(3)];
C_bar_gw = C9_gw * T_ctrl';
C_c_gw   = C_bar_gw(:, n_uc+1:end);

fprintf('=========================================================================\n');
fprintf('  DISEÑO DEL OBSERVADOR DINÁMICO OE3 (M = %.3f kg | Ts = 1 ms / 1 kHz)\n', p.M);
fprintf('=========================================================================\n');
fprintf('  Observabilidad subespacio 7D [acc+gyro+enc]: rango = %d / %d\n', rank(obsv(A_c, C_c_full)), n_c);
fprintf('  Observabilidad subespacio 7D [solo acc+enc]: rango = %d / %d\n\n', rank(obsv(A_c, C_c_gw)), n_c);

%% 2. MODELOS ELECTROMECÁNICOS DE CANAL (VÉRTICE Y ARISTA) IDENTIFICADOS EN HARDWARE
g      = p.g;                % 9.81 m/s^2
M      = p.M;                % 0.920 kg
Jw_eff = 1.95e-4;            % [kg m^2] inercia polar efectiva rotor GM3506 + rueda radiada PETG
Kt     = 0.07845;            % [N m/A] constante de par nominal GM3506
R_ef   = 8.0;                % [Ohm] resistencia efectiva nominal (referencia amortiguamiento)
Ke_ef  = 0.07845;            % [V/(rad/s)] constante back-EMF nominal
b_w    = 1.5e-4;             % [N m s/rad] roce viscoso en desaceleración libre
g_tau  = 0.015500;           % [N m/V] ganancia par/voltaje SimpleFOC u_q identificada en hardware
c_m    = (Kt / R_ef) * Ke_ef + b_w; % 9.193e-4 [N m s/rad] amortiguamiento electromecánico efectivo
r_imu  = 0.1250;             % [m] distancia pivote O -> GY-BNO085 bajo bandeja central

% Inercias y brazos de palanca respecto al vértice O y arista (Tabla 3.1)
v_h = [1; -0.5; -0.5] / norm([1; -0.5; -0.5]);
J_v = v_h' * p.Theta_0 * v_h;                 % 1.872e-2 kg m^2 (Vértice O)
l_v = norm(p.r_cm);                           % 0.1299 m

J_e = [1 0 0] * p.Theta_0 * [1; 0; 0];        % 1.355e-2 kg m^2 (Arista)
l_e = norm(p.r_cm - [p.r_cm(1); 0; 0]);       % 0.1061 m

Ts     = 0.001;                               % 1000 Hz (lazo de tiempo real en Teensy 4.1)
Ts_imu = 0.003;                               % ~333 Hz (tasa real medida GRV/Gyro en BNO085)

% Modelos discretos de 4 estados: x = [theta; omega; Omega_w; theta_off]
% Salida física:                  y = [theta_acc_raw; omega_gyro; Omega_enc]
[Ad_v, Bd_v, C_v, ~, ~, ~] = construir_modelo_obs(M, g, l_v, J_v, Jw_eff, g_tau, c_m, r_imu, Ts);
[Ad_e, Bd_e, C_e, ~, ~, ~] = construir_modelo_obs(M, g, l_e, J_e, Jw_eff, g_tau, c_m, r_imu, Ts);

fprintf('--- OBSERVABILIDAD DE CANAL AUMENTADO [theta, omega, Omega_w, theta_off] ---\n');
fprintf('  Vértice O (J_v = %.4e kg m^2, l_v = %.1f mm): rango(O) = %d / 4\n', J_v, 1000*l_v, rank(obsv(Ad_v, C_v)));
fprintf('  Arista    (J_e = %.4e kg m^2, l_e = %.1f mm): rango(O) = %d / 4\n', J_e, 1000*l_e, rank(obsv(Ad_e, C_e)));
fprintf('  Inercia efectiva rueda Jw_eff = %.2e kg m^2 | g_tau = %.4f N m/V | r_imu = %.1f mm\n', ...
        Jw_eff, g_tau, 1000*r_imu);
fprintf('  Acoplamiento tangencial acelerómetro (r_imu*M*l/J): Vértice = %.3f | Arista = %.3f\n\n', ...
        r_imu*M*l_v/J_v, r_imu*M*l_e/J_e);

%% 3. SÍNTESIS DEL FILTRO DE KALMAN ESTACIONARIO DISCRETO (DARE / idare)
% Covarianzas sintonizadas y validadas en hardware real (Balance_3DOF_Cubli.ino):
%   - Q_kal: alta confianza cinemática en integración de actitud, seguimiento ágil
%     de impactos en omega (~123 Hz) y convergencia lenta sin rectificación en theta_off.
%   - R_kal: refleja dispersión real del acelerómetro bajo vibración de 3 rotores
%     (0.35 rad en vértice / 0.25 rad en arista), giróscopo (0.12 / 0.095 rad/s)
%     y encoder AS5048A filtrado a 200 Hz (0.80 rad/s).

Q_kal_v = diag([2.0e-9,  ...  % theta [rad^2]
                9.0e-3,  ...  % omega [rad^2/s^2]
                2.5e-1,  ...  % Omega_w [rad^2/s^2]
                1.5e-8]);     % theta_off [rad^2]

R_kal_v = diag([0.350^2, ...  % y1: theta_acc [rad^2]
                0.120^2, ...  % y2: omega_gyro [rad^2/s^2]
                0.800^2]);    % y3: Omega_enc [rad^2/s^2]

Q_kal_e = diag([2.0e-9, 9.0e-3, 2.5e-1, 1.5e-8]);
R_kal_e = diag([0.250^2, 0.095^2, 0.800^2]);

% Solución de la Ecuación Algebraica de Riccati Discreta (forma predictor-corrector):
%   x_hat[k|k] = x_hat[k|k-1] + L_filt * (y[k] - y_hat[k|k-1])
[P_v, ~, ~] = idare(Ad_v', C_v', Q_kal_v, R_kal_v, [], []);
L_v   = (P_v * C_v') / (C_v * P_v * C_v' + R_kal_v);
eig_v = eig((eye(4) - L_v * C_v) * Ad_v);

[P_e, ~, ~] = idare(Ad_e', C_e', Q_kal_e, R_kal_e, [], []);
L_e   = (P_e * C_e') / (C_e * P_e * C_e' + R_kal_e);
eig_e = eig((eye(4) - L_e * C_e) * Ad_e);

fprintf('--- AUTOVALORES DISCRETOS DEL OBSERVADOR (|z| < 1) Y ANCHO DE BANDA ---\n');
imprimir_polos_obs('Vértice 3-DOF', eig_v, Ts);
imprimir_polos_obs('Arista  1-DOF', eig_e, Ts);

fprintf('\n--- MATRIZ DE GANANCIAS KALMAN L_v (4x3, VÉRTICE 3-DOF, Ts = 1 ms) ---\n');
disp(L_v);
fprintf('--- MATRIZ DE GANANCIAS KALMAN L_e (4x3, ARISTA 1-DOF, Ts = 1 ms) ---\n');
disp(L_e);

%% 4. SIMULACIÓN NO LINEAL DE CONTRASTE (12 s, 1 kHz CONTROL / ~333 Hz IMU, 3 IMPACTOS)
% Evalúa el observador dinámico en Vértice O con sesgo CoM = +0.35°, 3 impactos
% impulsivos, vibración estructural de 3 rotores (30/45/80 Hz), filtro Notch 30 Hz +
% 2 polos (alpha = 0.24) y compensación de aceleración tangencial (r_imu = 125 mm).
rng(42);
T_fin = 12.0;
N     = round(T_fin / Ts);
t     = (0:N-1)' * Ts;

% Parámetros del lazo LQI definitivo en vértice (Perfil 'b' de Balance_3DOF_Cubli.ino)
K1_deg  = 8.90;  K2 = 28.5;  K3 = 0.2050;  K4 = 0.0200;
V_max   = 8.00;
ALPHA_V = 0.24;             % Filtro 2 polos en cascada tras Notch 30 Hz
th_CoM  = deg2rad(0.35);    % Sesgo físico real del centro de masa (+0.35°)

% Impactos externos equivalentes a ensayos experimentales en vértice (~500-600 RPM)
golpes = [3.0, +0.26;
          6.5, -0.28;
          9.5, +0.24];      % [tiempo s, impulso rad/s]

% Estados planta real (Modo Sombra: control gobernado por IMU cinemática)
th = deg2rad(0.40);  om = 0.0;  Om = 0.0;
int_Om = -rad2deg(th) * K1_deg / K4;   % Precarga bumpless
st_n_imu = zeros(4, 1);                % Memoria biquad Notch 30 Hz (IMU)
g1 = 0.0; g2 = 0.0; Om_f = 0.0;

% Referencia cinemática simulada tipo BNO085 (~333 Hz, sin modelo de torque)
th_kin = th;

% Estados Observador Dinámico (4 estados, Ts = 1 ms)
x_obs     = [th; 0.0; 0.0; 0.0];
wdot_f    = 0.0;
Om_pred_f = 0.0;

% Mediciones retenidas
y_acc_m  = th;
y_gyro_m = 0.0;
y_enc_m  = 0.0;
u_prev   = 0.0;

% Historiales
h_th_real = zeros(N, 1);
h_om_real = zeros(N, 1);
h_th_acc  = zeros(N, 1);
h_th_kin  = zeros(N, 1);
h_th_obs  = zeros(N, 1);
h_om_obs  = zeros(N, 1);
h_off_obs = zeros(N, 1);
h_u       = zeros(N, 1);
h_rpm     = zeros(N, 1);

for k = 1:N
    for ig = 1:size(golpes, 1)
        if k == round(golpes(ig, 1) / Ts)
            om = om + golpes(ig, 2);
        end
    end

    tau_m_real  = g_tau * u_prev - c_m * Om;
    om_dot_real = (M * g * l_v / J_v) * sin(th - th_CoM) - tau_m_real / J_v;

    % Muestreo IMU ~333 Hz (cada 3 ms > 200 Hz) y encoder filtrado a 200 Hz (cada 5 ms)
    if mod(k - 1, round(Ts_imu / Ts)) == 0
        vib_g = (0.12*sin(2*pi*30*t(k)) + 0.14*sin(2*pi*45*t(k)) + 0.10*sin(2*pi*80*t(k))) ...
                * (0.25 + 0.75*min(1, abs(Om)/30));
        vib_a = 0.35*sin(2*pi*45*t(k) + 0.7) + 0.25*sin(2*pi*80*t(k) + 1.4);

        a_tan   = r_imu * om_dot_real;
        f_horiz = g * sin(th) - a_tan + vib_a + 0.08 * randn;
        f_vert  = g * cos(th) - r_imu * om^2 + 0.08 * randn;
        y_acc_m = atan2(f_horiz, f_vert);

        y_gyro_m = om + vib_g + 0.015 * randn;

        % Estimador cinemático clásico de referencia (fusión 6 ejes sin modelo de torque)
        % El BNO085 usa ganancia acelerométrica baja (~0.1 Hz) y atenúa bajo movimiento angular
        th_kin_pred = th_kin + y_gyro_m * Ts_imu;
        norm_err    = abs(hypot(f_horiz, f_vert) - g);
        alpha_kin   = 0.0025 / (1 + (norm_err / 0.30)^2 + 12.0 * abs(y_gyro_m));
        th_kin      = (1 - alpha_kin) * th_kin_pred + alpha_kin * y_acc_m;
    end
    if mod(k - 1, 5) == 0
        Om_f    = 0.75 * Om_f + 0.25 * (Om + 0.30 * randn);
        y_enc_m = Om_f;
    end

    % --- OBSERVADOR DINÁMICO A 1000 Hz (PREDICCIÓN + CORRECCIÓN KALMAN) ---
    tau_pred  = g_tau * u_prev - c_m * x_obs(3);
    wdot_pred = (M * g * l_v / J_v) * (x_obs(1) - x_obs(4)) - tau_pred / J_v;
    x_pred    = Ad_v * x_obs + Bd_v * u_prev;
    Om_pred_f = 0.95 * Om_pred_f + 0.05 * x_pred(3);

    % Compensación tangencial emparejada al retardo del acelerómetro (alpha = 0.15)
    wdot_f = 0.15 * wdot_pred + 0.85 * wdot_f;
    y_pred = [x_pred(1) - (r_imu / g) * wdot_f;
              x_pred(2);
              Om_pred_f];

    % Innovaciones: giróscopo directo (0 ms retardo Notch en u_obs) y compuerta dinámica en acc
    innov = [y_acc_m; y_gyro_m; y_enc_m] - y_pred;
    w_acc = 1.0 / (1.0 + 0.50 * (wdot_f^2));
    if abs(innov(1)) > 0.25
        w_acc = w_acc * 0.15;
    end
    innov(1) = w_acc * innov(1);

    x_obs_new = x_pred + L_v * innov;
    % Compuerta estricta de quietud para theta_off (evita rectificación DC en transitorios)
    if ~(abs(rad2deg(x_obs(1))) < 2.0 && abs(x_obs(2)) < 0.12 && abs(u_prev) < 2.0)
        x_obs_new(4) = x_obs(4);
    end
    x_obs    = x_obs_new;
    x_obs(4) = max(min(x_obs(4), deg2rad(5.0)), -deg2rad(5.0));

    % --- LAZO DE CONTROL LQI REAL A 1 kHz (Notch 30 Hz + 2 polos ALPHA = 0.24) ---
    [gn_imu, st_n_imu] = aplicar_notch30(y_gyro_m, st_n_imu);
    g1 = ALPHA_V * gn_imu + (1 - ALPHA_V) * g1;
    g2 = ALPHA_V * g1     + (1 - ALPHA_V) * g2;

    u_pre = K1_deg * rad2deg(th_kin) + K2 * g2 + K3 * Om_f + K4 * int_Om;
    if abs(rad2deg(th_kin)) < 7.0 && abs(g2) < 0.55 && abs(u_pre) < 0.95 * V_max
        clamp_w = ternario(Om_f * u_pre > 0, 65.0, 20.0);
        Om_step = max(min(Om_f, clamp_w), -clamp_w);
        int_Om  = int_Om + Om_step * Ts;
    end
    u_now = max(min(K1_deg * rad2deg(th_kin) + K2 * g2 + K3 * Om_f + K4 * int_Om, V_max), -V_max);

    h_th_real(k) = rad2deg(th);
    h_om_real(k) = om;
    h_th_acc(k)  = rad2deg(y_acc_m);
    h_th_kin(k)  = rad2deg(th_kin);
    h_th_obs(k)  = rad2deg(x_obs(1));
    h_om_obs(k)  = x_obs(2);
    h_off_obs(k) = rad2deg(x_obs(4));
    h_u(k)       = u_now;
    h_rpm(k)     = Om * 60 / (2*pi);

    % Integración no lineal (RK2 / Heun a 1 ms)
    [th, om, Om] = integrar_planta_rk2(th, om, Om, u_now, th_CoM, M, g, l_v, J_v, Jw_eff, g_tau, c_m, Ts);
    u_prev = u_now;
end

%% 4b. SEGUNDA CORRIDA: LAZO CERRADO GOBERNADO DIRECTAMENTE POR EL OBSERVADOR ('o')
rng(42);
th_c      = deg2rad(0.40); om_c = 0.0; Om_c = 0.0;
int_Om_c  = -rad2deg(th_c) * K1_deg / K4;
Om_fc     = 0.0; Om_pred_fc = 0.0; wdot_fc = 0.0;
st_n_obs  = zeros(4, 1); wf1 = 0.0; wf2 = 0.0;
x_obs_c   = [th_c; 0.0; 0.0; th_c];    % Precarga bumpless (idéntica a 'o' en firmware)
y_acc_c   = th_c; y_gyro_c = 0.0; y_enc_c = 0.0; u_prev_c = 0.0;

cl_th_real = zeros(N, 1);
cl_th_obs  = zeros(N, 1);
cl_u       = zeros(N, 1);

for k = 1:N
    for ig = 1:size(golpes, 1)
        if k == round(golpes(ig, 1) / Ts)
            om_c = om_c + golpes(ig, 2);
        end
    end

    tau_m_r = g_tau * u_prev_c - c_m * Om_c;
    om_d_r  = (M * g * l_v / J_v) * sin(th_c - th_CoM) - tau_m_r / J_v;

    if mod(k - 1, round(Ts_imu / Ts)) == 0
        vib_g = (0.12*sin(2*pi*30*t(k)) + 0.14*sin(2*pi*45*t(k)) + 0.10*sin(2*pi*80*t(k))) ...
                * (0.25 + 0.75*min(1, abs(Om_c)/30));
        vib_a = 0.35*sin(2*pi*45*t(k) + 0.7) + 0.25*sin(2*pi*80*t(k) + 1.4);
        f_h   = g * sin(th_c) - r_imu * om_d_r + vib_a + 0.08 * randn;
        f_v   = g * cos(th_c) - r_imu * om_c^2 + 0.08 * randn;
        y_acc_c  = atan2(f_h, f_v);
        y_gyro_c = om_c + vib_g + 0.015 * randn;
    end
    if mod(k - 1, 5) == 0
        Om_fc   = 0.75 * Om_fc + 0.25 * (Om_c + 0.30 * randn);
        y_enc_c = Om_fc;
    end

    tau_p      = g_tau * u_prev_c - c_m * x_obs_c(3);
    wdot_p     = (M * g * l_v / J_v) * (x_obs_c(1) - x_obs_c(4)) - tau_p / J_v;
    xp         = Ad_v * x_obs_c + Bd_v * u_prev_c;
    Om_pred_fc = 0.95 * Om_pred_fc + 0.05 * xp(3);
    wdot_fc    = 0.15 * wdot_p + 0.85 * wdot_fc;
    yp         = [xp(1) - (r_imu / g) * wdot_fc; xp(2); Om_pred_fc];
    inn        = [y_acc_c; y_gyro_c; y_enc_c] - yp;
    w_acc_c    = 1.0 / (1.0 + 0.50 * (wdot_fc^2));
    if abs(inn(1)) > 0.25, w_acc_c = w_acc_c * 0.15; end
    inn(1)     = w_acc_c * inn(1);

    x_new = xp + L_v * inn;
    if ~(abs(rad2deg(x_obs_c(1))) < 2.0 && abs(x_obs_c(2)) < 0.12 && abs(u_prev_c) < 2.0)
        x_new(4) = x_obs_c(4);
    end
    x_obs_c    = x_new;
    x_obs_c(4) = max(min(x_obs_c(4), deg2rad(5.0)), -deg2rad(5.0));

    % Notch 30 Hz + 2 polos (ALPHA_V = 0.24) EXCLUSIVO sobre la rama derivativa w_obs
    [wn_obs, st_n_obs] = aplicar_notch30(x_obs_c(2), st_n_obs);
    wf1 = ALPHA_V * wn_obs + (1 - ALPHA_V) * wf1;
    wf2 = ALPHA_V * wf1    + (1 - ALPHA_V) * wf2;

    th_ctrl_deg = rad2deg(x_obs_c(1));
    u_pre_c = K1_deg * th_ctrl_deg + K2 * wf2 + K3 * Om_fc + K4 * int_Om_c;
    if abs(th_ctrl_deg) < 7.0 && abs(wf2) < 0.55 && abs(u_pre_c) < 0.95 * V_max
        clamp_wc  = ternario(Om_fc * u_pre_c > 0, 65.0, 20.0);
        Om_step_c = max(min(Om_fc, clamp_wc), -clamp_wc);
        int_Om_c  = int_Om_c + Om_step_c * Ts;
    end
    u_now_c = max(min(K1_deg * th_ctrl_deg + K2 * wf2 + K3 * Om_fc + K4 * int_Om_c, V_max), -V_max);

    cl_th_real(k) = rad2deg(th_c);
    cl_th_obs(k)  = th_ctrl_deg;
    cl_u(k)       = u_now_c;

    [th_c, om_c, Om_c] = integrar_planta_rk2(th_c, om_c, Om_c, u_now_c, th_CoM, M, g, l_v, J_v, Jw_eff, g_tau, c_m, Ts);
    u_prev_c = u_now_c;
end

%% 5. MÉTRICAS DE DESEMPEÑO (MODO SOMBRA + LAZO CERRADO OBSERVADOR)
idx            = t >= 1.0;
err_acc        = h_th_acc(idx) - h_th_real(idx);
err_kin        = h_th_kin(idx) - h_th_real(idx);
err_obs        = h_th_obs(idx) - h_th_real(idx);
err_obs_vs_kin = h_th_obs(idx) - h_th_kin(idx);
err_om_obs     = h_om_obs(idx) - h_om_real(idx);

mask_imp = false(size(t));
for ig = 1:size(golpes, 1)
    mask_imp = mask_imp | (abs(t - golpes(ig, 1)) <= 0.5);
end

fprintf('\n=========================================================================\n');
fprintf('  RESULTADOS DE SIMULACIÓN NO LINEAL (VÉRTICE 3-DOF, 3 IMPACTOS, ~333 Hz)\n');
fprintf('=========================================================================\n');
fprintf('  Estimador                     | RMSE Global | RMSE Impactos | Error Pico\n');
fprintf('  ------------------------------+-------------+---------------+-----------\n');
fprintf('  Acelerómetro crudo (atan2)    |   %6.3f°   |    %6.3f°    |  %6.3f°\n', ...
        rms(err_acc), rms(h_th_acc(mask_imp) - h_th_real(mask_imp)), max(abs(err_acc)));
fprintf('  Filtro cinemático (sin mod.)  |   %6.3f°   |    %6.3f°    |  %6.3f°\n', ...
        rms(err_kin), rms(h_th_kin(mask_imp) - h_th_real(mask_imp)), max(abs(err_kin)));
fprintf('  Observador Dinámico (A,B)+u_q |   %6.3f°   |    %6.3f°    |  %6.3f°\n', ...
        rms(err_obs), rms(h_th_obs(mask_imp) - h_th_real(mask_imp)), max(abs(err_obs)));
fprintf('  -----------------------------------------------------------------------\n');
fprintf('  Contraste Observador vs. Cinemático : RMSE = %.3f° | Pico = %.3f°\n', ...
        rms(err_obs_vs_kin), max(abs(err_obs_vs_kin)));
fprintf('  Velocidad angular (Observador)      : RMSE = %.4f rad/s\n', rms(err_om_obs));
fprintf('  Sesgo CoM estimado final (sombra)   : %.3f° (real = %.3f°)\n', ...
        mean(h_off_obs(t > 10.0)), rad2deg(th_CoM));

[lag_ms_sombra, r_sombra] = calcular_retardo_ms(h_th_real(t >= 2.5 & t <= 11.5), h_th_obs(t >= 2.5 & t <= 11.5));
[lag_ms_cl, r_cl]         = calcular_retardo_ms(cl_th_real(t >= 2.5 & t <= 11.5), cl_th_obs(t >= 2.5 & t <= 11.5));
q_mask                    = (t >= 11.0);
cl_err_obs                = cl_th_obs(idx) - cl_th_real(idx);

fprintf('  Retardo de fase (Modo Sombra)       : %+d ms (r = %.4f)\n', lag_ms_sombra, r_sombra);
fprintf('\n--- VERIFICACIÓN LAZO CERRADO GOBERNADO POR OBSERVADOR DINÁMICO (''o'') ---\n');
fprintf('  Pico |theta - CoM| (3 impactos)     : %.3f°\n', max(abs(cl_th_real - rad2deg(th_CoM))));
fprintf('  Std inclinación en reposo (t>11 s)  : %.4f° | u_rms reposo = %.3f V\n', std(cl_th_real(q_mask)), std(cl_u(q_mask)));
fprintf('  Saturación tensión (|u| >= 7.95 V)  : %.2f%%\n', mean(abs(cl_u) >= 7.95) * 100);
fprintf('  RMSE Observador en lazo cerrado     : %.3f° | Retardo = %+d ms (r = %.4f)\n', ...
        rms(cl_err_obs), lag_ms_cl, r_cl);

%% 6. EXPORTACIÓN DE CONSTANTES C++ PARA Balance_3DOF_Cubli.ino
fprintf('\n================ BLOQUE C++ PARA Balance_3DOF_Cubli.ino ================\n');
fprintf('// Constantes fisicas (M=%.3f kg, Jw_eff=%.2e, g_tau=%.6f, c_m=%.6f, r_imu=%.3f m)\n', ...
        M, Jw_eff, g_tau, c_m, r_imu);
fprintf('const float OBS_M_GL_JV  = %.6ff; // M*g*l_v / J_v [1/s^2]\n', M*g*l_v/J_v);
fprintf('const float OBS_M_GL_JE  = %.6ff; // M*g*l_e / J_e [1/s^2]\n', M*g*l_e/J_e);
fprintf('const float OBS_INV_JV   = %.6ff; // 1/J_v [1/(kg*m^2)]\n', 1/J_v);
fprintf('const float OBS_INV_JE   = %.6ff; // 1/J_e [1/(kg*m^2)]\n', 1/J_e);
fprintf('const float OBS_INV_JYAW = %.6ff; // 1/J_yaw aprox [1/(kg*m^2)]\n', 1/J_e);
fprintf('const float OBS_INV_JW   = %.6ff; // 1/J_w_eff [1/(kg*m^2)]\n', 1/Jw_eff);
fprintf('const float OBS_G_TAU    = %.6ff; // [N*m/V]\n', g_tau);
fprintf('const float OBS_CM       = %.6ff; // [N*m*s/rad]\n', c_m);
fprintf('const float OBS_R_IMU    = %.4ff; // [m] distancia pivote O -> IMU\n', r_imu);
fprintf('// Ganancias Kalman discretas L_v (4x3, Vertice O, Ts = 1 ms, idare):\n');
fprintf('const float OBS_LV[4][3] = {\n');
for r = 1:4
    fprintf('  { %+.6ff, %+.6ff, %+.6ff }%s\n', L_v(r,1), L_v(r,2), L_v(r,3), ternario(r<4, ',', ''));
end
fprintf('};\n');
fprintf('// Ganancias Kalman discretas L_e (4x3, Arista, Ts = 1 ms, idare):\n');
fprintf('const float OBS_LE[4][3] = {\n');
for r = 1:4
    fprintf('  { %+.6ff, %+.6ff, %+.6ff }%s\n', L_e(r,1), L_e(r,2), L_e(r,3), ternario(r<4, ',', ''));
end
fprintf('};\n');
fprintf('========================================================================\n');

%% 7. GRÁFICA DE VERIFICACIÓN Y EXPORTACIÓN (PNG @ 300 DPI + PDF VECTORIAL)
out_dir = fullfile(fileparts(mfilename('fullpath')), 'Figuras_Informe_v3');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

fig = figure('Color', 'w', 'Position', [80 60 1060 780], 'Visible', 'off');
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on; box on;
plot(t, h_th_acc,  'Color', [0.80 0.80 0.80], 'LineWidth', 0.8, ...
     'DisplayName', sprintf('Acelerómetro crudo (RMSE %.2f°)', rms(err_acc)));
plot(t, h_th_kin,  'Color', [0.85 0.33 0.10], 'LineWidth', 1.2, 'LineStyle', '--', ...
     'DisplayName', sprintf('Filtro cinemático (RMSE %.3f°)', rms(err_kin)));
plot(t, h_th_real, 'Color', [0.10 0.10 0.10], 'LineWidth', 1.6, ...
     'DisplayName', 'Actitud real (planta no lineal)');
plot(t, h_th_obs,  'Color', [0.00 0.45 0.74], 'LineWidth', 1.4, ...
     'DisplayName', sprintf('Observador dinámico 1 kHz (RMSE %.3f°)', rms(err_obs)));
ylabel('Inclinación \theta [°]');
title('(a) Diseño del Observador Dinámico OE3 (Vértice 3-DOF, IMU > 200 Hz + Lazo 1 kHz, 3 Impactos)', 'FontWeight', 'bold');
legend('Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.5);
ylim([-2.5 3.2]); xlim([0 T_fin]);

nexttile; hold on; grid on; box on;
plot(t, h_th_kin - h_th_real, 'Color', [0.85 0.33 0.10], 'LineWidth', 1.1, 'DisplayName', 'Error filtro cinemático');
plot(t, h_th_obs - h_th_real, 'Color', [0.00 0.45 0.74], 'LineWidth', 1.3, 'DisplayName', 'Error observador dinámico (A,B)+u_q');
yline(0, 'k:', 'HandleVisibility', 'off');
ylabel('Error de actitud [°]');
title('(b) Error Instantáneo de Estimación frente a la Actitud Real de la Planta', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8.8);
ylim([-0.45 0.45]); xlim([0 T_fin]);

nexttile; hold on; grid on; box on;
plot(t, h_om_real, 'Color', [0.10 0.10 0.10], 'LineWidth', 1.4, 'DisplayName', '\omega real [rad/s]');
plot(t, h_om_obs,  'Color', [0.00 0.45 0.74], 'LineWidth', 1.2, 'DisplayName', '\omega observador [rad/s]');
plot(t, cl_th_real - rad2deg(th_CoM), 'Color', [0.10 0.60 0.28], 'LineWidth', 1.2, 'LineStyle', '--', ...
     'DisplayName', '\theta - \theta_{CoM} en lazo cerrado ''o'' [°]');
ylabel('\omega [rad/s] / \theta [°]');
xlabel('Tiempo [s]');
title('(c) Seguimiento de Velocidad Angular y Respuesta en Lazo Cerrado Gobernado por el Observador (''o'')', 'FontWeight', 'bold');
legend('Location', 'northeast', 'NumColumns', 3, 'FontSize', 8.5);
xlim([0 T_fin]);

png_path = fullfile(out_dir, 'Fig_OE3_diseno_observador_sim.png');
pdf_path = fullfile(out_dir, 'Fig_OE3_diseno_observador_sim.pdf');
exportgraphics(fig, png_path, 'Resolution', 300);
exportgraphics(fig, pdf_path, 'ContentType', 'vector');
close(fig);
fprintf('\nFiguras guardadas:\n  %s\n  %s\n', png_path, pdf_path);

%% ================= FUNCIONES LOCALES =================
function [Ad, Bd, C, D, Ac, Bc] = construir_modelo_obs(M, g, l, J, Jw, g_tau, c_m, r_imu, Ts)
    % Vector de estados: x = [theta; omega; Omega_w; theta_off]
    % Entrada:           u = u_q [V]
    % Salidas:           y = [theta_acc_raw; omega_gyro; Omega_enc]
    alpha   = M * g * l / J;
    inv_sum = (1 / Jw) + (1 / J);

    Ac = [  0,      1,  0,               0;
          alpha,    0,  c_m / J,        -alpha;
         -alpha,    0, -c_m * inv_sum,   alpha;
            0,      0,  0,               0];

    Bc = [  0;
           -g_tau / J;
            g_tau * inv_sum;
            0];

    k_tan = r_imu / g;
    C = [ 1 - k_tan * alpha,   0,  -k_tan * (c_m / J),  +k_tan * alpha;
          0,                   1,   0,                   0;
          0,                   0,   1,                   0];

    D = [ +k_tan * (g_tau / J);
           0;
           0];

    % Discretización exacta ZOH a Ts = 1 ms
    M_aug = expm([Ac, Bc; zeros(1, 5)] * Ts);
    Ad = M_aug(1:4, 1:4);
    Bd = M_aug(1:4, 5);
end

function [y, st] = aplicar_notch30(x, st)
    % Filtro Biquad Notch amortiguado (f0 = 30 Hz, zz = 0.20, zp = 0.90 a fs = 1 kHz)
    % Idéntico a Balance_3DOF_Cubli.ino
    b0 =  0.8877614; b1 = -1.6810730; b2 = 0.8236250;
    a1 = -1.6810730; a2 =  0.7113864;
    y  = b0 * x + b1 * st(1) + b2 * st(2) - a1 * st(3) - a2 * st(4);
    st = [x; st(1); y; st(3)];
end

function [th, om, Om] = integrar_planta_rk2(th, om, Om, u, th_CoM, M, g, l, J, Jw, g_tau, c_m, Ts)
    tm1 = g_tau * u - c_m * Om;
    od1 = (M * g * l / J) * sin(th - th_CoM) - tm1 / J;
    Od1 = tm1 / Jw - od1;
    thm = th + om * Ts;
    omm = om + od1 * Ts;
    Omm = Om + Od1 * Ts;
    tm2 = g_tau * u - c_m * Omm;
    od2 = (M * g * l / J) * sin(thm - th_CoM) - tm2 / J;
    Od2 = tm2 / Jw - od2;
    th  = th + 0.5 * (om + omm) * Ts;
    om  = om + 0.5 * (od1 + od2) * Ts;
    Om  = Om + 0.5 * (Od1 + Od2) * Ts;
end

function [lag_ms, r_max] = calcular_retardo_ms(sig_ref, sig_est)
    a = sig_ref - mean(sig_ref);
    b = sig_est - mean(sig_est);
    lags = -15:15;
    c = zeros(size(lags));
    for i = 1:numel(lags)
        L_s = lags(i);
        u_s = a(16:end-15);
        v_s = b(16+L_s:end-15+L_s);
        c(i) = (u_s' * v_s) / (norm(u_s) * norm(v_s));
    end
    [r_max, imax] = max(c);
    lag_ms = lags(imax);
end

function imprimir_polos_obs(nombre, ev, Ts)
    fprintf('  %s:\n', nombre);
    for i = 1:length(ev)
        mag = abs(ev(i));
        fc  = abs(log(ev(i))) / (2 * pi * Ts);
        fprintf('    z_%d = %+.5f %+.5fj  (|z| = %.5f, f_eq = %5.1f Hz)\n', ...
                i, real(ev(i)), imag(ev(i)), mag, fc);
    end
end

function out = ternario(cond, a, b)
    if cond, out = a; else, out = b; end
end
