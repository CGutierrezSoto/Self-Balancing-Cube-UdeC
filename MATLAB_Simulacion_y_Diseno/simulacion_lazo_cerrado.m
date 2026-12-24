%% Simulación Dinámica en Lazo Cerrado 3-DOF con LQR (Ideal vs. Ruido de Sensores)
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional
%
% Descripción:
%   Sintetiza el controlador LQR sobre el subespacio controlable de dimensión 7
%   (descomposición de Kalman vía ctrbf) y evalúa el lazo cerrado no lineal
%   (ode45 paso a paso a 1 kHz) ante perturbación inicial de 5.0° con saturación
%   de torque continuo GM3506 (78.45 mNm) y error estocástico de estimación.

clearvars; clc; close all;
rng(42); % Semilla fija para reproducibilidad de ruido estocástico

%% 1. PARÁMETROS DEL MODELO Y DESCOMPOSICIÓN DE CONTROLABILIDAD
p = parametros_cubo();
[A, B] = linealizacion_cubo(p);

[Abar, Bbar, ~, T_ctrl, k_vec] = ctrbf(A, B, eye(9));
n_c  = sum(k_vec);   % 7 estados controlables
n_uc = 9 - n_c;      % 2 estados incontrolables (||g_B|| = g y guiñada yaw)

fprintf('\n--- Descomposición de Controlabilidad ---\n');
fprintf('  Estados controlables:   %d\n', n_c);
fprintf('  Estados incontrolables: %d\n', n_uc);

A_c = Abar(n_uc+1:end, n_uc+1:end);
B_c = Bbar(n_uc+1:end, :);

%% 2. SÍNTESIS DEL REGULADOR CUADRÁTICO LINEAL (LQR)
Q_original = diag([500, 500, 500, ...      % Vector gravedad g_B (inclinación)
                    30,  30,  30, ...      % Velocidad angular chasis omega_h
                  0.01, 0.01, 0.01]);      % Velocidad angular ruedas omega_w
R          = diag([25, 25, 25]);           % Penalización de torque [N*m]

Q_bar = T_ctrl * Q_original * T_ctrl';
Q_c   = (Q_bar(n_uc+1:end, n_uc+1:end) + Q_bar(n_uc+1:end, n_uc+1:end)') / 2;
K_c   = lqr(A_c, B_c, Q_c, R);

K_full = zeros(3, 9);
K_full(:, n_uc+1:end) = K_c;
K = K_full * T_ctrl;

polos_lc = eig(A - B * K);
fprintf('\nPolos en lazo cerrado:\n');
for i = 1:length(polos_lc)
    re_p = real(polos_lc(i));
    im_p = imag(polos_lc(i));
    if abs(im_p) < 1e-6
        estado = 'ESTABLE';
        if re_p > 1e-6; estado = 'INESTABLE'; end
        if abs(re_p) < 1e-6; estado = 'MARGINAL (incontrolable)'; end
        fprintf('  lambda_%d = %+8.4f  [%s]\n', i, re_p, estado);
    else
        fprintf('  lambda_%d = %+8.4f %+8.4fj\n', i, re_p, im_p);
    end
end

%% 3. CONFIGURACIÓN DE SIMULACIÓN Y ERROR ESTOCÁSTICO DE ESTIMACIÓN
t_span     = [0, 3];
torque_max = 0.07845;        % [N*m] límite continuo GM3506 (78.45 mNm)
theta_pert = deg2rad(5.0);
eje_pert   = [-1; 2; -1] / norm([-1; 2; -1]);
K_eje      = [  0,           -eje_pert(3),  eje_pert(2);
                eje_pert(3),  0,           -eje_pert(1);
               -eje_pert(2),  eje_pert(1),  0];
R_pert     = eye(3) + sin(theta_pert)*K_eje + (1 - cos(theta_pert))*(K_eje^2);
x0         = [R_pert * p.g_eq; p.w_h_eq; p.w_w_eq];

fprintf('\nPerturbación inicial: %.1f grados | Torque máximo por motor: %.2f mNm\n', ...
        rad2deg(theta_pert), torque_max * 1000);

% Desviaciones estándar del error de estimación e_est ~ N(0, sigma_e)
sigma_g     = 0.0002;  % [m/s^2] vector gravedad estimado
sigma_w     = 0.0001;  % [rad/s] velocidad angular chasis
sigma_Omega = 0.0001;  % [rad/s] velocidad angular ruedas
sigma_vec   = [sigma_g; sigma_g; sigma_g; sigma_w; sigma_w; sigma_w; sigma_Omega; sigma_Omega; sigma_Omega];

%% 4. SIMULACIÓN DUAL: IDEAL vs. CON RUIDO DE SENSORES (ode45 a 1 kHz)
dt       = 0.001;
t        = (0:dt:t_span(2))';
N        = length(t);
opts_ode = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);

x_id = zeros(N, 9); u_id = zeros(N, 3);
x_real = zeros(N, 9); x_medido = zeros(N, 9); e_est = zeros(N, 9); u_ru = zeros(N, 3);
x_id(1,:) = x0'; x_real(1,:) = x0'; x_medido(1,:) = x0';

fprintf('\nEjecutando simulación ideal (sin ruido)...\n');
for k = 1:N-1
    xk = x_id(k, :)';
    uk = max(min(-K * (xk - p.x_eq), torque_max), -torque_max);
    u_id(k, :) = uk';
    [~, X_sol] = ode45(@(t_ode, x_ode) modelo_nolineal_cubo(t_ode, x_ode, uk, p), [t(k), t(k+1)], xk, opts_ode);
    x_id(k+1, :) = X_sol(end, :);
end
u_id(N, :) = u_id(N-1, :);

fprintf('Ejecutando simulación realista (con error de estimación)...\n');
for k = 1:N-1
    xk_real   = x_real(k, :)';
    xk_medido = x_medido(k, :)';
    uk        = max(min(-K * (xk_medido - p.x_eq), torque_max), -torque_max);
    u_ru(k, :) = uk';
    [~, X_sol] = ode45(@(t_ode, x_ode) modelo_nolineal_cubo(t_ode, x_ode, uk, p), [t(k), t(k+1)], xk_real, opts_ode);
    x_real(k+1, :)   = X_sol(end, :);
    v                = sigma_vec .* randn(9, 1);
    x_medido(k+1, :) = (x_real(k+1, :)' + v)';
    e_est(k+1, :)    = (x_real(k+1, :)' - x_medido(k+1, :)')';
end
u_ru(N, :) = u_ru(N-1, :);

%% 5. MÉTRICAS DE DESEMPEÑO Y GRÁFICOS COMPARATIVOS
ang_id = zeros(N, 1);
ang_ru = zeros(N, 1);
for i = 1:N
    ang_id(i) = rad2deg(acos(max(min(dot(x_id(i, 1:3),   p.g_eq) / (p.g^2), 1), -1)));
    ang_ru(i) = rad2deg(acos(max(min(dot(x_real(i, 1:3), p.g_eq) / (p.g^2), 1), -1)));
end

rpm_max_id = max(abs(x_id(:, 7:9))) * 60 / (2*pi);
rpm_max_ru = max(abs(x_real(:, 7:9))) * 60 / (2*pi);
e_rms      = rms(e_est);

fprintf('\n--- Métricas de Desempeño ---\n');
fprintf('  [IDEAL]     Torque pico: %.2f mNm | RPM max: [%.0f, %.0f, %.0f] RPM\n', max(abs(u_id(:)))*1000, rpm_max_id);
fprintf('  [CON RUIDO] Torque pico: %.2f mNm | RPM max: [%.0f, %.0f, %.0f] RPM\n', max(abs(u_ru(:)))*1000, rpm_max_ru);
fprintf('  [ERROR RMS] e_g=[%.4f, %.4f, %.4f] | e_wh=[%.5f, %.5f, %.5f] | e_ww=[%.5f, %.5f, %.5f]\n', ...
        e_rms(1:3), e_rms(4:6), e_rms(7:9));

figure('Name', 'Validación LQR: Ideal vs. Ruido de Sensores (ode45)', 'Color', 'w', 'Position', [50, 30, 1180, 880]);

subplot(4, 1, 1); hold on; grid on;
plot(t, ang_id, 'b-',  'LineWidth', 2.0, 'DisplayName', 'Ideal (Sin Ruido)');
plot(t, ang_ru, 'r--', 'LineWidth', 1.2, 'DisplayName', 'Con Error de Estimación');
ylabel('Inclinación [°]'); xlim([0, t_span(2)]); ylim([-0.2, max(ang_id)*1.15 + 0.3]);
title(sprintf('Recuperación del Equilibrio sobre el Vértice (Perturbación %.1f°)', rad2deg(theta_pert)), 'FontWeight', 'bold');
legend('Location', 'northeast');

subplot(4, 1, 2); hold on; grid on;
plot(t, u_id(:, 1)*1000, 'b-',  'LineWidth', 1.6, 'DisplayName', 'Motor 1 (Ideal)');
plot(t, u_ru(:, 1)*1000, 'r--', 'LineWidth', 0.9, 'DisplayName', 'Motor 1 (Ruido)');
plot(t, u_id(:, 2)*1000, 'Color', [0, 0.5, 0],     'LineWidth', 1.6, 'DisplayName', 'Motor 2 (Ideal)');
plot(t, u_ru(:, 2)*1000, 'Color', [0.2, 0.9, 0.2], 'LineStyle', '--', 'LineWidth', 0.9, 'DisplayName', 'Motor 2 (Ruido)');
plot(t, u_id(:, 3)*1000, 'Color', [0, 0.6, 0.8],   'LineWidth', 1.6, 'DisplayName', 'Motor 3 (Ideal)');
plot(t, u_ru(:, 3)*1000, 'Color', [1.0, 0.5, 0],   'LineStyle', '--', 'LineWidth', 0.9, 'DisplayName', 'Motor 3 (Ruido)');
yline( torque_max*1000, 'k--', sprintf('+%.2f mNm', torque_max*1000));
yline(-torque_max*1000, 'k--', 'HandleVisibility', 'off');
ylabel('Torque [mNm]'); xlim([0, t_span(2)]); ylim([-torque_max*1000*1.15, torque_max*1000*1.15]);
title('Torque Comandado a los 3 Motores GM3506', 'FontWeight', 'bold');
legend('Location', 'eastoutside');

subplot(4, 1, 3); hold on; grid on;
plot(t, x_id(:, 7)*60/(2*pi),   'b-',  'LineWidth', 1.6, 'DisplayName', 'Rueda 1 (Ideal)');
plot(t, x_real(:, 7)*60/(2*pi), 'r--', 'LineWidth', 0.9, 'DisplayName', 'Rueda 1 (Ruido)');
plot(t, x_id(:, 8)*60/(2*pi),   'Color', [0, 0.5, 0],     'LineWidth', 1.6, 'DisplayName', 'Rueda 2 (Ideal)');
plot(t, x_real(:, 8)*60/(2*pi), 'Color', [0.2, 0.9, 0.2], 'LineStyle', '--', 'LineWidth', 0.9, 'DisplayName', 'Rueda 2 (Ruido)');
plot(t, x_id(:, 9)*60/(2*pi),   'Color', [0, 0.6, 0.8],   'LineWidth', 1.6, 'DisplayName', 'Rueda 3 (Ideal)');
plot(t, x_real(:, 9)*60/(2*pi), 'Color', [1.0, 0.5, 0],   'LineStyle', '--', 'LineWidth', 0.9, 'DisplayName', 'Rueda 3 (Ruido)');
ylabel('Velocidad [RPM]'); xlim([0, t_span(2)]);
title('Velocidad Angular de las 3 Ruedas de Reacción', 'FontWeight', 'bold');
legend('Location', 'eastoutside');

subplot(4, 1, 4); hold on; grid on;
plot(t, e_est(:, 1), 'r-',  'LineWidth', 1.0, 'DisplayName', 'e_{g1}');
plot(t, e_est(:, 2), 'g-',  'LineWidth', 1.0, 'DisplayName', 'e_{g2}');
plot(t, e_est(:, 3), 'b-',  'LineWidth', 1.0, 'DisplayName', 'e_{g3}');
plot(t, e_est(:, 4), 'r--', 'LineWidth', 0.8, 'DisplayName', 'e_{\omega_{h1}}');
plot(t, e_est(:, 5), 'g--', 'LineWidth', 0.8, 'DisplayName', 'e_{\omega_{h2}}');
plot(t, e_est(:, 6), 'b--', 'LineWidth', 0.8, 'DisplayName', 'e_{\omega_{h3}}');
plot(t, e_est(:, 7), 'r:',  'LineWidth', 0.8, 'DisplayName', 'e_{\Omega_1}');
plot(t, e_est(:, 8), 'g:',  'LineWidth', 0.8, 'DisplayName', 'e_{\Omega_2}');
plot(t, e_est(:, 9), 'b:',  'LineWidth', 0.8, 'DisplayName', 'e_{\Omega_3}');
ylabel('Error'); xlabel('Tiempo [s]'); xlim([0, t_span(2)]);
title('Error de Estimación: e(t) = x_{real}(t) - x_{medido}(t)', 'FontWeight', 'bold');
legend('Location', 'eastoutside', 'NumColumns', 2);

fprintf('\nSimulación finalizada exitosamente.\n');
