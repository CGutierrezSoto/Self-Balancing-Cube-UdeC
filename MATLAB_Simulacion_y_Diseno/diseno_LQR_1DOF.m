%% Diseño LQR / LQI y Simulación No Lineal Realista para Péndulo 1-DOF (GM3506 + BNO085 + Teensy 4.1)
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional
%
% Modela el banco intermedio 1-DOF de una sola cara:
%   - Planta no lineal con centro de masa desfasado (theta_offset) y saturación SVPWM (±7.0 V)
%   - Dinámica eléctrica completa del motor BLDC GM3506 en tensión u_q [V] (incluyendo Back-EMF Ke)
%   - Roce mecánico real de la rueda identificado experimentalmente con el comando 't'
%   - Muestreo realista de Teensy 4.1: LQI a 1 kHz, GY-BNO085 a 200 Hz, encoder AS5048A a 200 Hz
%   - Conversión directa de ganancias LQI a las variables y unidades de Balance_1DOF_LQR.ino:
%         u_q = -1 * (K1_ang * theta_deg + K2_gyro * omega_filt_rads) + K3_rueda * vel_rueda_rads + K4_trim * int_vel_rueda
%
% Autocalibración opcional con prueba del péndulo colgando:
%   Si mides el periodo T [s] oscilando boca abajo (con pivote ya lubricado), asigna T_pendulo_exp
%   (por ejemplo: T_pendulo_exp = 0.65;) y el script recalculará J_p automáticamente.

clearvars; clc; close all;

%% 1. PARÁMETROS FÍSICOS REALES DEL BANCO 1-DOF (EDITABLES)
p.g = 9.81;                     % Gravedad [m/s^2]

% Geometría e inercia de la cara armada (medida real + STL_Adaptados_GM3506)
p.m_tot = 0.218;                % Masa total móvil medida [kg] (218 +- 2 g)
p.l_cm  = 0.0936;               % Distancia del pivote M3 al centro del motor/rueda [m] (93.6 mm en cara_rueda_cubo.stl)
p.I_w   = 1.92e-4;              % Inercia polar de la rueda + rotor + 16 pernos/tuercas M4 [kg*m^2]
p.J_p   = 2.16e-3;              % Inercia del conjunto respecto al pivote (sin giro propio de rueda) [kg*m^2]

% Opcional: si mides el periodo oscilando boca abajo (t_10_oscilaciones / 10), colócalo aquí [s]
T_pendulo_exp = NaN;            % [s] (dejar en NaN para usar J_p calculado desde los STL)
if ~isnan(T_pendulo_exp) && T_pendulo_exp > 0
    p.J_p = p.m_tot * p.g * p.l_cm * (T_pendulo_exp / (2*pi))^2;
    fprintf('[CALIBRACIÓN] Periodo experimental T = %.4f s -> J_p actualizado = %.4e kg*m^2\n', ...
            T_pendulo_exp, p.J_p);
end

% Parámetros eléctricos del iFlight iPower GM3506 + fricción medida en test 't'
p.R_fase = 5.6;                 % Resistencia fase-fase [Ohm]
p.Kt     = 0.07845;             % Constante de par [N*m/A]
p.Ke     = 0.07845;             % Constante Back-EMF [V/(rad/s)]
p.b_w    = 1.5e-4;              % Roce viscoso de rueda [N*m*s/rad] (identificado de test 't': 532 RPM -> 0 en 2.50 s)
p.b_p    = 5.0e-4;              % Roce viscoso del pivote lubricado [N*m*s/rad]

% Amortiguamiento electromecánico combinado y Ke efectivo
p.c_m    = (p.Kt * p.Ke) / p.R_fase + p.b_w; % [N*m*s/rad]
Ke_eff   = p.c_m * p.R_fase / p.Kt;          % [V/(rad/s)] (~0.0892 V/(rad/s))

% Saturación lineal real del driver SimpleFOCMini alimentado a 12 V con SpaceVectorPWM
% (12 / sqrt(3) = 6.93 V -> redondeado a 7.0 V igual que en Balance_1DOF_LQR.ino)
V_max_lin = 7.0;                % [V]

fprintf('=========================================================================\n');
fprintf('  DISEÑO LQR / LQI 1-DOF EN VOLTAJE (u_q) - MAQUETA REAL (218 g)\n');
fprintf('=========================================================================\n');
fprintf('  Masa móvil m_tot : %.1f g   | Brazo pivote-CoM l_cm : %.1f mm\n', p.m_tot*1000, p.l_cm*1000);
fprintf('  Inercia J_p      : %.3e kg*m^2 | Inercia rueda I_w : %.3e kg*m^2\n', p.J_p, p.I_w);
fprintf('  Ke eléctrico     : %.4f V/(rad/s) | Ke efectivo (+roce): %.4f V/(rad/s)\n', p.Ke, Ke_eff);
fprintf('  Límite lineal u_q: +-%.2f V (SpaceVectorPWM @ 12V)\n\n', V_max_lin);

%% 2. MODELO LINEALIZADO EN ESPACIO DE ESTADOS (ENTRADA u_q [V])
% Convención coherente con Balance_1DOF_LQR.ino (signo_control = -1.0f):
%   torque_neto = (Kt/R_fase)*u_q - c_m*Omega_w
%   theta_ddot  = (m_tot*g*l_cm/J_p)*theta - (b_p/J_p)*theta_dot + (1/J_p)*torque_neto
%   Omega_dot   = (m_tot*g*l_cm/J_p)*theta - (b_p/J_p)*theta_dot + (1/I_w + 1/J_p)*torque_neto

a21 = (p.m_tot * p.g * p.l_cm) / p.J_p;
a22 = -p.b_p / p.J_p;
a23 = -p.c_m / p.J_p;
b2  = (p.Kt / p.R_fase) / p.J_p;

a31 = a21;
a32 = a22;
a33 = -p.c_m * (1/p.I_w + 1/p.J_p);
b3  = (p.Kt / p.R_fase) * (1/p.I_w + 1/p.J_p);

% Modelo 3 estados: x = [theta (rad); theta_dot (rad/s); Omega_w (rad/s)]
A = [0,   1,   0;
     a21, a22, a23;
     a31, a32, a33];
B = [0; b2; b3];

% Modelo aumentado 4 estados (LQI con integrador de rueda):
%   x_aug = [theta (rad); theta_dot (rad/s); Omega_w (rad/s); int(Omega_w dt) (rad)]
A4 = [A,       zeros(3, 1);
      0, 0, 1, 0];
B4 = [B; 0];

polos_la = eig(A4);
rango_ctrb = rank(ctrb(A4, B4));
fprintf('--- Análisis en Lazo Abierto ---\n');
fprintf('  Polos lazo abierto (4 estados): %s\n', strjoin(arrayfun(@(z) sprintf('%+.3f%+.3fj', real(z), imag(z)), polos_la, 'UniformOutput', false), ', '));
fprintf('  Controlabilidad rank(ctrb(A4, B4)) = %d / %d\n\n', rango_ctrb, size(A4, 1));
if rango_ctrb < size(A4, 1)
    error('El sistema aumentado no es completamente controlable.');
end

% Matriz aumentada con dinámica real del filtro de velocidad del encoder en el Teensy:
% En el .ino, vel_rueda_rads se actualiza a 200 Hz (dt=5 ms) con alpha = 0.25:
%   polo continuo equivalente: p_w = -ln(1 - 0.25) / 0.005 = 57.54 rad/s
p_w_filt = -log(1 - 0.25) / 0.005;
A_filt = [A,        zeros(3, 2);
          0, 0, 0,  0,        1;          % d(int_Omega_filt)/dt = Omega_filt
          0, 0, p_w_filt, 0, -p_w_filt];  % d(Omega_filt)/dt = p_w*(Omega_w - Omega_filt)
B_filt = [B; 0; 0];

%% 3. SINTONIZACIÓN LQI (3 PERFILES CON Q FIJA Y BARRIDO EN R) + DIAGNÓSTICO
% Metodología de control óptimo: se fija Q y se varía únicamente la penalización
% escalar de esfuerzo de control R en 3 niveles (Suave, Equilibrado y Rígido):
perfiles = struct( ...
    'nombre', {}, ...
    'Q',      {}, ...
    'R',      {}, ...
    'K1_ang', {}, ...
    'K2_gyro',{}, ...
    'K3_rueda',{},...
    'K4_trim',{}, ...
    'color',  {}, ...
    'estilo', {}  ...
);

Q_base = diag([600, 25, 0.004, 0.0005]);
defs = {
    'LQI Suave (R=2.50)',       Q_base, 2.50, [0.15, 0.55, 0.85], '-';
    'LQI Equilibrado (R=0.50)', Q_base, 0.50, [0.10, 0.65, 0.25], '-';
    'LQI Rigido (R=0.25)',      Q_base, 0.25, [0.55, 0.20, 0.75], '-';
};

fprintf('--- Perfiles LQI Calculados (lqr(A4, B4, Q, R)) ---\n');
fprintf('  %-17s | %6s | %7s | %8s | %8s | %s\n', ...
        'Perfil', 'K1_ang', 'K2_gyro', 'K3_rueda', 'K4_trim', 'Polos LC (c/ filtro PWM)');
fprintf('  %s\n', repmat('-', 1, 96));

for i = 1:size(defs, 1)
    nom = defs{i, 1};
    Q_i = defs{i, 2};
    R_i = defs{i, 3};

    % Cálculo LQR óptimo (o Riccati Hamiltoniana si hiciera falta fallback)
    K_si = lqr(A4, B4, Q_i, R_i);

    % Conversión exacta a ley de control del .ino:
    %   u_q = -(K1_ang*theta_deg + K2_gyro*theta_dot) + K3_rueda*Omega_w + K4_trim*int_Omega_w
    k1_deg =  K_si(1) * pi / 180;
    k2_rad =  K_si(2);
    k3_ino = -K_si(3);
    k4_ino = -K_si(4);

    % Verificación de polos en lazo cerrado ideal (4 estados) y con filtro PWM (5 estados)
    polos_ideal = eig(A4 - B4 * K_si);
    K_para_filt = [K_si(1), K_si(2), 0, K_si(4), K_si(3)];
    polos_filt  = eig(A_filt - B_filt * K_para_filt);

    if any(real(polos_ideal) >= 0) || any(real(polos_filt) >= 0)
        warning('El perfil %s presenta al menos un polo inestable.', nom);
    end

    perfiles(i).nombre   = nom;
    perfiles(i).Q        = Q_i;
    perfiles(i).R        = R_i;
    perfiles(i).K1_ang   = k1_deg;
    perfiles(i).K2_gyro  = k2_rad;
    perfiles(i).K3_rueda = k3_ino;
    perfiles(i).K4_trim  = k4_ino;
    perfiles(i).color    = defs{i, 4};
    perfiles(i).estilo   = defs{i, 5};

    polos_str = strjoin(arrayfun(@(z) formatear_polo(z), polos_filt, 'UniformOutput', false), ', ');
    fprintf('  %-17s | %6.2f | %7.2f | %+8.4f | %+8.4f | [%s]\n', ...
            nom, k1_deg, k2_rad, k3_ino, k4_ino, polos_str);
end

% Diagnóstico teórico: efecto de elegir K3_rueda < Ke_eff (sin condición de desaturación)
K_sin_desat = [5.20 * 180 / pi, 11.50, -0.040];
polos_sin_desat = eig(A - B * K_sin_desat);
polos_sin_str = strjoin(arrayfun(@(z) formatear_polo(z), polos_sin_desat, 'UniformOutput', false), ', ');
fprintf('\n[CONTRASTE TEÓRICO: CASO SIN CONDICIÓN DE DESATURACIÓN (K1=5.20, K2=11.50, K3=+0.040)]\n');
fprintf('  Polos 3 estados (sin integrador): [%s]\n', polos_sin_str);
fprintf('  -> Polo real POSITIVO porque K3_rueda (0.040) < Ke_eff (%.4f): la rueda tiende a embalarse.\n\n', Ke_eff);

% Agregar caso sin desaturación para contrastarlo en la simulación no lineal
idx_old = numel(perfiles) + 1;
perfiles(idx_old).nombre   = 'Sin desat. (K3 < Ke)';
perfiles(idx_old).Q        = [];
perfiles(idx_old).R        = [];
perfiles(idx_old).K1_ang   = 5.20;
perfiles(idx_old).K2_gyro  = 11.50;
perfiles(idx_old).K3_rueda = 0.040;
perfiles(idx_old).K4_trim  = 0.015;
perfiles(idx_old).color    = [0.85, 0.15, 0.15];
perfiles(idx_old).estilo   = '--';

% Imprimir bloque listo para copiar y pegar en Balance_1DOF_LQR.ino
rec = perfiles(2); % LQI Equilibrado
fprintf('--- BLOQUE LISTO PARA PEGAR EN Balance_1DOF_LQR.ino (Perfil: %s) ---\n', rec.nombre);
fprintf('float K1_ang   = %.2ff;   // [V / deg]\n', rec.K1_ang);
fprintf('float K2_gyro  = %.2ff;  // [V / (rad/s)]\n', rec.K2_gyro);
fprintf('float K3_rueda = %.4ff; // [V / (rad/s)] (> Ke_eff = %.4f)\n', rec.K3_rueda, Ke_eff);
fprintf('float K4_trim  = %.4ff; // [V / rad]\n', rec.K4_trim);
fprintf('// Otras opciones calculadas -> Suave: (%.2f, %.2f, %.4f, %.4f) | Rigido: (%.2f, %.2f, %.4f, %.4f)\n\n', ...
        perfiles(1).K1_ang, perfiles(1).K2_gyro, perfiles(1).K3_rueda, perfiles(1).K4_trim, ...
        perfiles(3).K1_ang, perfiles(3).K2_gyro, perfiles(3).K3_rueda, perfiles(3).K4_trim);

%% 4. SIMULACIÓN NO LINEAL REALISTA DEL LAZO DEL TEENSY (RK4 a 1 kHz, 12 s)
% Escenario de prueba:
%   - Enganche inicial a +3.0 deg con rueda detenida (0 RPM)
%   - Desfase real desconocido del CoM: +0.5 deg respecto a la tara 'z'
%   - Perturbación tipo "toque con el dedo" en t = 4.0 s: impulso +1.2 rad/s
%   - IMU BNO085 muestreada a 200 Hz + ruido, encoder PWM a 100 Hz + filtro alpha=0.20 + ruido

sim_cfg.t_fin        = 12.0;        % Duración total [s]
sim_cfg.dt           = 0.001;       % Paso del lazo LQR del Teensy: 1 ms (1 kHz)
sim_cfg.theta0_deg   = 3.0;         % Inclinación inicial al enganchar [deg]
sim_cfg.offset_deg   = 0.5;         % Error real del CoM tras hacer tara 'z' [deg]
sim_cfg.t_golpe      = 4.0;         % Instante del golpe de dedo [s]
sim_cfg.impulso_rads = 1.2;         % Impulso en velocidad angular de la cara [rad/s]
sim_cfg.V_max        = V_max_lin;   % Saturación lineal real del driver [V]
sim_cfg.corte_deg    = 15.0;        % Corte de seguridad [deg]

resultados = cell(1, numel(perfiles));
fprintf('--- Resultados Simulación No Lineal Realista (12 s, +3.0 deg -> golpe +1.2 rad/s @ 4s) ---\n');
fprintf('  %-17s | %-10s | %9s | %9s | %10s | %9s\n', ...
        'Perfil', 'Estado', 'Ang final', 'RPM final', 'Pico golpe', 'RPM pico');
fprintf('  %s\n', repmat('-', 1, 82));

for i = 1:numel(perfiles)
    res = simular_lazo_teensy(perfiles(i), p, sim_cfg);
    resultados{i} = res;

    if res.cayo
        estado_str = sprintf('CAYÓ %.2fs', res.t_caida);
        ang_fin_str = '  >15.00°';
        rpm_fin_str = '      ---';
        pico_str    = '       ---';
    else
        estado_str = 'ESTABLE';
        ang_fin_str = sprintf('%+8.2f°', res.theta_deg(end));
        rpm_fin_str = sprintf('%+9.1f', res.rpm(end));
        pico_str    = sprintf('%8.2f°', res.pico_golpe_deg);
    end
    fprintf('  %-17s | %-10s | %s | %s | %s | %9.0f\n', ...
            perfiles(i).nombre, estado_str, ang_fin_str, rpm_fin_str, pico_str, res.rpm_pico);
end
fprintf('\n');

%% 5. GRÁFICOS COMPARATIVOS (4 SUBPLOTS)
fig = figure('Name', 'Diseño LQR/LQI 1-DOF: Perfiles LQI vs. Caso sin Desaturación', ...
             'Color', 'w', 'Position', [70, 50, 1180, 860]);

% --- Subplot 1: Ángulo del péndulo ---
ax1 = subplot(4, 1, 1); hold on; grid on;
for i = 1:numel(perfiles)
    plot(resultados{i}.t, resultados{i}.theta_deg, ...
         'Color', perfiles(i).color, 'LineStyle', perfiles(i).estilo, ...
         'LineWidth', 1.7, 'DisplayName', perfiles(i).nombre);
end
yline(sim_cfg.offset_deg, 'k:', 'LineWidth', 1.1, 'DisplayName', sprintf('Equilibrio real CoM (+%.1f°)', sim_cfg.offset_deg));
xline(sim_cfg.t_golpe, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
ylabel('Ángulo \theta [°]');
title(sprintf('Respuesta No Lineal Realista (BNO085 200Hz + Filtro Rueda 100Hz + Golpe %.1f rad/s en t=%.1fs)', ...
      sim_cfg.impulso_rads, sim_cfg.t_golpe), 'FontWeight', 'bold');
legend('Location', 'NorthEast');
xlim([0, sim_cfg.t_fin]); ylim([-6, 16]);

% --- Subplot 2: Velocidad angular del péndulo ---
ax2 = subplot(4, 1, 2); hold on; grid on;
for i = 1:numel(perfiles)
    plot(resultados{i}.t, resultados{i}.theta_dot, ...
         'Color', perfiles(i).color, 'LineStyle', perfiles(i).estilo, ...
         'LineWidth', 1.5, 'DisplayName', perfiles(i).nombre);
end
xline(sim_cfg.t_golpe, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
ylabel('\theta_{dot} [rad/s]');
title('Velocidad Angular del Péndulo (Cara 1-DOF)', 'FontWeight', 'bold');
xlim([0, sim_cfg.t_fin]);

% --- Subplot 3: Velocidad de la rueda de reacción ---
ax3 = subplot(4, 1, 3); hold on; grid on;
for i = 1:numel(perfiles)
    plot(resultados{i}.t, resultados{i}.rpm, ...
         'Color', perfiles(i).color, 'LineStyle', perfiles(i).estilo, ...
         'LineWidth', 1.6, 'DisplayName', perfiles(i).nombre);
end
yline(0, 'k:', 'HandleVisibility', 'off');
xline(sim_cfg.t_golpe, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
ylabel('Rueda [RPM]');
title('Desaturación y Retorno de Rueda a 0 RPM', 'FontWeight', 'bold');
xlim([0, sim_cfg.t_fin]);

% --- Subplot 4: Voltaje comandado u_q ---
ax4 = subplot(4, 1, 4); hold on; grid on;
for i = 1:numel(perfiles)
    plot(resultados{i}.t, resultados{i}.u_q, ...
         'Color', perfiles(i).color, 'LineStyle', perfiles(i).estilo, ...
         'LineWidth', 1.4, 'DisplayName', perfiles(i).nombre);
end
yline( sim_cfg.V_max, 'k--', sprintf('+%.1f V (Límite lineal)', sim_cfg.V_max), 'LabelVerticalAlignment', 'bottom');
yline(-sim_cfg.V_max, 'k--', sprintf('-%.1f V', sim_cfg.V_max), 'HandleVisibility', 'off');
xline(sim_cfg.t_golpe, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
ylabel('Voltaje u_q [V]'); xlabel('Tiempo [s]');
title('Esfuerzo de Control u_q(t) con Saturación Real del Driver', 'FontWeight', 'bold');
xlim([0, sim_cfg.t_fin]); ylim([-sim_cfg.V_max*1.2, sim_cfg.V_max*1.2]);

linkaxes([ax1, ax2, ax3, ax4], 'x');

%% ================= FUNCIONES LOCALES =================

function res = simular_lazo_teensy(perfil, p, cfg)
    % Simula paso a paso a 1 kHz replicando la estructura exacta de Balance_1DOF_LQR.ino
    rng(42); % Semilla fija para comparar exactamente bajo el mismo ruido de sensores

    dt = cfg.dt;
    t  = (0:dt:cfg.t_fin)';
    N  = numel(t);
    idx_golpe = round(cfg.t_golpe / dt) + 1;

    theta     = deg2rad(cfg.theta0_deg);
    theta_dot = 0.0;
    omega_w   = 0.0;
    offset    = deg2rad(cfg.offset_deg);

    % Variables internas discretas del Teensy
    theta_med    = theta;
    gyro_med     = theta_dot;
    omega_filt   = 0.0;
    vel_w_filt   = 0.0;
    int_vel_w    = 0.0;

    theta_hist   = nan(N, 1);
    tdot_hist    = nan(N, 1);
    rpm_hist     = nan(N, 1);
    uq_hist      = nan(N, 1);

    cayo         = false;
    t_caida      = NaN;
    pico_golpe   = 0.0;
    rpm_pico     = 0.0;

    for k = 1:N
        % Perturbación de toque con el dedo en t = t_golpe
        if k == idx_golpe
            theta_dot = theta_dot + cfg.impulso_rads;
        end

        % Lectura IMU BNO085 a 200 Hz (cada 5 ms) con ruido realista
        if mod(k - 1, 5) == 0
            theta_med = theta     + deg2rad(0.03) * randn();
            gyro_med  = theta_dot + 0.015 * randn();
        end

        % Filtro pasa-bajos giroscopio a 1 kHz (igual al .ino)
        omega_filt = 0.65 * gyro_med + 0.35 * omega_filt;

        % Estimador filtrado de velocidad de rueda PWM a 200 Hz (cada 5 ms, igual al .ino)
        if mod(k - 1, 5) == 0
            omega_raw  = omega_w + 0.30 * randn();
            vel_w_filt = 0.75 * vel_w_filt + 0.25 * omega_raw;
            if abs(vel_w_filt) < 0.35
                vel_w_filt = 0.0;
            end
        end

        theta_med_deg = rad2deg(theta_med);

        % Integrador anti-windup (hasta +-8.0 deg y |omega| < 0.8 rad/s, igual al .ino)
        if abs(theta_med_deg) < 8.0 && abs(omega_filt) < 0.8 && perfil.K4_trim ~= 0
            max_int   = (perfil.K1_ang * 6.0) / max(perfil.K4_trim, 0.001);
            int_vel_w = min(max(int_vel_w + vel_w_filt * dt, -max_int), max_int);
        end

        % Ley de control idéntica a Balance_1DOF_LQR.ino (signo_control = -1.0f)
        u_q = -(perfil.K1_ang * theta_med_deg + perfil.K2_gyro * omega_filt) ...
              + perfil.K3_rueda * vel_w_filt ...
              + perfil.K4_trim  * int_vel_w;
        u_q = min(max(u_q, -cfg.V_max), cfg.V_max);

        % Registrar historial actual
        theta_deg_real = rad2deg(theta);
        rpm_actual     = omega_w * 60 / (2 * pi);

        theta_hist(k) = theta_deg_real;
        tdot_hist(k)  = theta_dot;
        rpm_hist(k)   = rpm_actual;
        uq_hist(k)    = u_q;

        rpm_pico = max(rpm_pico, abs(rpm_actual));
        if k >= idx_golpe
            pico_golpe = max(pico_golpe, abs(theta_deg_real));
        end

        % Corte de seguridad a +-15 deg
        if abs(theta_deg_real) > cfg.corte_deg
            cayo    = true;
            t_caida = t(k);
            break;
        end

        % Integración RK4 de la planta no lineal sobre [t(k), t(k)+dt]
        if k < N
            s  = [theta; theta_dot; omega_w];
            k1 = planta_nolineal(s,              u_q, offset, p);
            k2 = planta_nolineal(s + 0.5*dt*k1,  u_q, offset, p);
            k3 = planta_nolineal(s + 0.5*dt*k2,  u_q, offset, p);
            k4 = planta_nolineal(s + dt*k3,      u_q, offset, p);
            s_next = s + (dt / 6) * (k1 + 2*k2 + 2*k3 + k4);

            theta     = s_next(1);
            theta_dot = s_next(2);
            omega_w   = s_next(3);
        end
    end

    res.t              = t;
    res.theta_deg      = theta_hist;
    res.theta_dot      = tdot_hist;
    res.rpm            = rpm_hist;
    res.u_q            = uq_hist;
    res.cayo           = cayo;
    res.t_caida        = t_caida;
    res.pico_golpe_deg = pico_golpe;
    res.rpm_pico       = rpm_pico;
end

function ds = planta_nolineal(s, u_q, offset_rad, p)
    % Dinámica no lineal exacta del péndulo de rueda de reacción 1-DOF
    th  = s(1);
    thd = s(2);
    om  = s(3);

    tau_neto = (p.Kt / p.R_fase) * u_q - p.c_m * om;
    termino_grav = (p.m_tot * p.g * p.l_cm / p.J_p) * sin(th - offset_rad) - (p.b_p / p.J_p) * thd;

    th_dd = termino_grav + (1 / p.J_p) * tau_neto;
    om_d  = termino_grav + (1 / p.I_w + 1 / p.J_p) * tau_neto;

    ds = [thd; th_dd; om_d];
end

function txt = formatear_polo(z)
    if abs(imag(z)) < 1e-4
        txt = sprintf('%+.2f', real(z));
    else
        txt = sprintf('%+.2f%+.2fj', real(z), imag(z));
    end
end
