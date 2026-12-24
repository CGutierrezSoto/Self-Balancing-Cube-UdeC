%% Barrido Automático del Ángulo Crítico de Recuperación (Región de Atracción LQR)
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional
%
% Descripción:
%   Evalúa el ángulo máximo de perturbación inicial desde el cual el LQR de
%   simulacion_lazo_cerrado.m logra estabilizar el cubo real (M = 0.920 kg) bajo
%   el límite continuo de torque del GM3506 (78.45 mNm), refinando el umbral por
%   bisección con precisión ~0.01°.

clearvars; clc; close all;

%% 1. CARGAR MODELO Y SINTETIZAR LQR (IDÉNTICO A simulacion_lazo_cerrado.m)
p = parametros_cubo();
[A, B] = linealizacion_cubo(p);

[Abar, Bbar, ~, T_ctrl, k_vec] = ctrbf(A, B, eye(9));
n_c  = sum(k_vec);
n_uc = 9 - n_c;

A_c = Abar(n_uc+1:end, n_uc+1:end);
B_c = Bbar(n_uc+1:end, :);

Q_original = diag([500, 500, 500, 30, 30, 30, 0.01, 0.01, 0.01]);
R          = diag([25, 25, 25]);
Q_bar      = T_ctrl * Q_original * T_ctrl';
Q_c        = (Q_bar(n_uc+1:end, n_uc+1:end) + Q_bar(n_uc+1:end, n_uc+1:end)') / 2;

K_c    = lqr(A_c, B_c, Q_c, R);
K_full = zeros(3, 9);
K_full(:, n_uc+1:end) = K_c;
K = K_full * T_ctrl;

torque_max     = 0.07845; % [N*m] límite continuo GM3506 (78.45 mNm)
ley_de_control = @(x) max(min(-K * (x - p.x_eq), torque_max), -torque_max);
opciones       = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);

%% 2. BARRIDO DE ÁNGULOS DE PERTURBACIÓN INICIAL
angulos_test = [1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 6.0, 7.0, 8.0, 10.0];
t_span       = [0, 3];
resultados   = zeros(length(angulos_test), 5); % [ang, ok, t_settle, ang_max, T_pico_mNm]

fprintf('\n==============================================================\n');
fprintf('  BARRIDO DEL ÁNGULO CRÍTICO DE RECUPERACIÓN (M = %.3f kg)\n', p.M);
fprintf('  Torque máximo por motor: %.2f mNm\n', torque_max * 1000);
fprintf('==============================================================\n');
fprintf('  Pert [°] | Estabiliza | t_settle [s] | Ang max [°] | T_pico [mNm]\n');
fprintf('  ---------|------------|--------------|-------------|-------------\n');

for k = 1:length(angulos_test)
    [estabilizo, t_settle, ang_max, u_max] = evaluar_perturbacion(angulos_test(k), p, ley_de_control, t_span, opciones);
    resultados(k, :) = [angulos_test(k), estabilizo, t_settle, ang_max, u_max * 1000];
    if estabilizo
        fprintf('  %5.1f    |     SI     |    %.3f     |   %5.2f     |   %.2f\n', ...
                angulos_test(k), t_settle, ang_max, u_max * 1000);
    else
        fprintf('  %5.1f    |     NO     |     ---      |   %6.1f    |   %.2f\n', ...
                angulos_test(k), ang_max, u_max * 1000);
    end
end

%% 3. REFINAMIENTO DEL ÁNGULO CRÍTICO POR BISECCIÓN (~0.01°)
idx_last_ok    = find(resultados(:, 2) == 1, 1, 'last');
idx_first_fail = find(resultados(:, 2) == 0, 1, 'first');
ang_critico    = NaN;

if ~isempty(idx_last_ok) && ~isempty(idx_first_fail)
    ang_lo = resultados(idx_last_ok, 1);
    ang_hi = resultados(idx_first_fail, 1);
    fprintf('\n--- Refinando ángulo crítico entre %.1f° y %.1f° (bisección) ---\n', ang_lo, ang_hi);

    for iter = 1:10
        ang_mid = 0.5 * (ang_lo + ang_hi);
        [est_mid, ~, ~, ~] = evaluar_perturbacion(ang_mid, p, ley_de_control, t_span, opciones);
        if est_mid
            ang_lo = ang_mid;
        else
            ang_hi = ang_mid;
        end
    end

    ang_critico = 0.5 * (ang_lo + ang_hi);
    fprintf('\n==============================================================\n');
    fprintf('  ÁNGULO CRÍTICO DE RECUPERACIÓN: %.2f grados\n', ang_critico);
    fprintf('  (Con límite continuo de %.2f mNm por motor GM3506)\n', torque_max * 1000);
    fprintf('==============================================================\n');
else
    fprintf('\nNo se encontró transición estable/inestable dentro del rango evaluado.\n');
end

%% 4. GRÁFICO RESUMEN (CON LEYENDA CORRECTA POR CATEGORÍA)
figure('Name', 'Barrido Ángulo Crítico de Recuperación', 'Color', 'w', 'Position', [100, 100, 900, 500]);
hold on; grid on; box on;

mask_ok   = resultados(:, 2) == 1;
mask_fail = ~mask_ok;
y_fail    = max([500; resultados(mask_ok, 3) * 1000]) * 1.15;

h_leg = gobjects(0);
lbl   = {};
if any(mask_ok)
    h_leg(end+1) = bar(resultados(mask_ok, 1), resultados(mask_ok, 3) * 1000, 0.45, ...
                       'FaceColor', [0.18, 0.68, 0.30], 'EdgeColor', 'none');
    lbl{end+1}   = 'Estabilizado (t_{settle})';
end
if any(mask_fail)
    h_leg(end+1) = bar(resultados(mask_fail, 1), repmat(y_fail, sum(mask_fail), 1), 0.45, ...
                       'FaceColor', [0.85, 0.22, 0.18], 'EdgeColor', 'none');
    lbl{end+1}   = 'Caída (saturación de torque)';
end
if ~isnan(ang_critico)
    h_leg(end+1) = xline(ang_critico, 'k--', 'LineWidth', 1.6);
    lbl{end+1}   = sprintf('Ángulo crítico = %.2f°', ang_critico);
end

xlabel('Perturbación Inicial [°]', 'FontSize', 11);
ylabel('Tiempo de Asentamiento [ms]', 'FontSize', 11);
title(sprintf('Región de Atracción del LQR (T_{max} = %.2f mNm) — Ángulo Crítico = %.2f°', ...
      torque_max * 1000, ang_critico), 'FontSize', 12, 'FontWeight', 'bold');
legend(h_leg, lbl, 'Location', 'northwest');
fprintf('\nBarrido completado.\n');

%% ================= FUNCIÓN LOCAL =================
function [estabilizo, t_settle, ang_max, u_max] = evaluar_perturbacion(ang_deg, p, ley_de_control, t_span, opciones)
    theta  = deg2rad(ang_deg);
    R_pert = [cos(theta), 0, sin(theta);
              0,          1, 0;
             -sin(theta), 0, cos(theta)];
    x0 = [R_pert * p.g_eq; p.w_h_eq; p.w_w_eq];

    [t, x] = ode45(@(t_o, x_o) modelo_nolineal_cubo(t_o, x_o, ley_de_control(x_o), p), t_span, x0, opciones);

    ang = zeros(length(t), 1);
    u_max = 0;
    for i = 1:length(t)
        cos_th = max(min(dot(x(i, 1:3), p.g_eq) / (p.g^2), 1), -1);
        ang(i) = rad2deg(acos(cos_th));
        u_max  = max(u_max, max(abs(ley_de_control(x(i, :)'))));
    end
    ang_max = max(ang);

    idx_s = find(ang < 0.5, 1, 'first');
    if ~isempty(idx_s) && all(ang(idx_s:end) < 1.0)
        estabilizo = 1;
        t_settle   = t(idx_s);
    else
        estabilizo = 0;
        t_settle   = NaN;
    end
end
