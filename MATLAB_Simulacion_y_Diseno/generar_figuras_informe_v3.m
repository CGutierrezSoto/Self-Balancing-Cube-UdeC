%% Generador Maestro de Figuras para Informe v3 (Memoria de Título Cubli 3-DOF)
% Exporta figuras en alta resolución (.png @ 300 DPI y .pdf vectorial)
% dentro de la carpeta 'Figuras_Informe_v3' sin modificar archivos originales.

clearvars; clc; close all;

out_dir = fullfile(pwd, 'Figuras_Informe_v3');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

% Estilo tipográfico uniforme para el informe
set(0, 'DefaultFigureColor', 'w');
set(0, 'DefaultAxesFontName', 'Helvetica');
set(0, 'DefaultAxesFontSize', 10);
set(0, 'DefaultTextFontName', 'Helvetica');

fprintf('=========================================================================\n');
fprintf('  GENERACION DE FIGURAS INFORME v3 (M = 0.920 kg + DATOS EXPERIMENTALES)\n');
fprintf('=========================================================================\n\n');

%% ========================================================================
%  PARTE A: FIGURAS DEL CAPITULO 3 ACTUALIZADAS A M = 0.920 kg
%  ========================================================================
p = parametros_cubo();
[A, B] = linealizacion_cubo(p);

fprintf('--- [CAP. 3] PARÁMETROS ACTUALIZADOS (M = %.3f kg) ---\n', p.M);
fprintf('  m_h (chasis + elec) = %.4f kg | m_motor = %.4f kg | m_wheel = %.4f kg\n', ...
        p.m_h, p.m_motor, p.m_wheel);
fprintf('  J_w (rueda)         = %.4e kg*m^2\n', p.J_w);
fprintf('  Theta_0 diag        = %.4e kg*m^2 | off-diag = %.4e kg*m^2\n', ...
        p.Theta_0(1,1), p.Theta_0(1,2));
fprintf('  m0 = M*L/2          = %.5f kg*m\n', p.m0);

polos_la = eig(A);
fprintf('  Polos lazo abierto (A):\n');
for i = 1:length(polos_la)
    fprintf('    lambda_%d = %+8.4f %+8.4fj\n', i, real(polos_la(i)), imag(polos_la(i)));
end
fprintf('  Rango de controlabilidad = %d / 9\n\n', rank(ctrb(A, B)));

% --- A.1: Simulación en Lazo Abierto (Fig 3.1 y Fig 3.1b) ---
u_cero = [0; 0; 0];
eje_pert_la = [1; 2; -3] / norm([1; 2; -3]);
theta_pert_la = deg2rad(0.5);
K_eje_la = [  0,             -eje_pert_la(3),  eje_pert_la(2);
              eje_pert_la(3), 0,              -eje_pert_la(1);
             -eje_pert_la(2), eje_pert_la(1),  0 ];
R_pert_la = eye(3) + sin(theta_pert_la)*K_eje_la + (1 - cos(theta_pert_la))*(K_eje_la^2);
g_inicial_la = R_pert_la * p.g_eq;
x0_nl_la = [g_inicial_la; p.w_h_eq; p.w_w_eq];
dx0_la   = x0_nl_la - p.x_eq;

opciones = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);
t_span_caida = [0, 0.75];
[t_nl, x_nl]   = ode45(@(t, x) modelo_nolineal_cubo(t, x, u_cero, p), t_span_caida, x0_nl_la, opciones);
[t_lin, dx_lin] = ode45(@(t, dx) A * dx + B * u_cero, t_span_caida, dx0_la, opciones);
x_lin = dx_lin + repmat(p.x_eq', length(t_lin), 1);

ang_nl = zeros(length(t_nl), 1);
for i = 1:length(t_nl)
    c = max(min(dot(x_nl(i, 1:3), p.g_eq) / (p.g^2), 1), -1);
    ang_nl(i) = rad2deg(acos(c));
end
ang_lin = zeros(length(t_lin), 1);
for i = 1:length(t_lin)
    gv = x_lin(i, 1:3)';
    c = max(min(dot(gv, p.g_eq) / (norm(gv) * p.g), 1), -1);
    ang_lin(i) = rad2deg(acos(c));
end

idx_imp = find(ang_nl >= 54.7356, 1, 'first');
if ~isempty(idx_imp) && idx_imp > 1
    t_impacto = interp1(ang_nl(idx_imp-1:idx_imp), t_nl(idx_imp-1:idx_imp), 54.7356);
else
    t_impacto = NaN;
end
fprintf('  [Lazo Abierto] Impacto geométrico (54.74°) en t = %.4f s\n', t_impacto);

f31 = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 920, 620]);
tl31 = tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on; box on;
plot(t_nl, ang_nl, '-', 'Color', [0.00, 0.35, 0.78], 'LineWidth', 2.2, 'DisplayName', 'Modelo no lineal (Newton-Euler)');
plot(t_lin, ang_lin, '--', 'Color', [0.85, 0.18, 0.12], 'LineWidth', 1.8, 'DisplayName', 'Modelo linealizado (A, B)');
yline(54.74, 'k:', 'LineWidth', 1.3, 'DisplayName', 'Impacto geométrico con la mesa (54.7°)');
if ~isnan(t_impacto)
    plot(t_impacto, 54.74, 'ko', 'MarkerFaceColor', [0.95, 0.70, 0.10], 'MarkerSize', 6, ...
         'DisplayName', sprintf('Colapso t = %.2f s', t_impacto));
end
title('(a) Evolución temporal de la inclinación del cubo \theta(t) ante perturbación de 0.5°', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Inclinación \theta [°]', 'FontSize', 10.5);
legend('Location', 'northwest', 'FontSize', 9.5);
ylim([0, 75]); xlim(t_span_caida);

nexttile; hold on; grid on; box on;
plot(t_nl,  x_nl(:, 4),   '-',  'Color', [0.85, 0.18, 0.12], 'LineWidth', 1.8, 'DisplayName', '\omega_1 (No lineal)');
plot(t_lin, dx_lin(:, 4), '--', 'Color', [0.85, 0.18, 0.12], 'LineWidth', 1.2, 'DisplayName', '\omega_1 (Linealizado)');
plot(t_nl,  x_nl(:, 5),   '-',  'Color', [0.10, 0.60, 0.25], 'LineWidth', 1.8, 'DisplayName', '\omega_2 (No lineal)');
plot(t_lin, dx_lin(:, 5), '--', 'Color', [0.10, 0.60, 0.25], 'LineWidth', 1.2, 'DisplayName', '\omega_2 (Linealizado)');
plot(t_nl,  x_nl(:, 6),   '-',  'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.8, 'DisplayName', '\omega_3 (No lineal)');
plot(t_lin, dx_lin(:, 6), '--', 'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.2, 'DisplayName', '\omega_3 (Linealizado)');
title('(b) Velocidades angulares del cubo \omega_h en el marco del cuerpo', 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Tiempo [s]', 'FontSize', 10.5);
ylabel('Velocidad angular [rad/s]', 'FontSize', 10.5);
legend('Location', 'southwest', 'NumColumns', 3, 'FontSize', 9);
xlim(t_span_caida);

exportar_figura(f31, fullfile(out_dir, 'Fig3_1_lazo_abierto_caida'));
close(f31);

% --- A.2: Oscilación libre 10 s (Fig 3.1b) ---
[t_10, x_10] = ode45(@(t, x) modelo_nolineal_cubo(t, x, u_cero, p), [0, 10], x0_nl_la, opciones);
ang_10 = zeros(length(t_10), 1);
for i = 1:length(t_10)
    c = max(min(dot(x_10(i, 1:3), p.g_eq) / (p.g^2), 1), -1);
    ang_10(i) = rad2deg(acos(c));
end

f31b = figure('Visible', 'off', 'Color', 'w', 'Position', [50, 50, 920, 580]);
tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on; box on;
plot(t_10, ang_10, '-', 'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.8, 'DisplayName', '\theta(t) modelo no lineal');
yline(180, 'k--', 'LineWidth', 1.1, 'DisplayName', 'Equilibrio inferior colgante (180°)');
yline(54.74, 'r:', 'LineWidth', 1.3, 'DisplayName', 'Ángulo de impacto geométrico (54.7°)');
title('(a) Oscilación pendular 3D libre sin restricción de mesa (10 s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Inclinación \theta [°]', 'FontSize', 10.5);
ylim([0, 195]); xlim([0, 10]);
legend('Location', 'southeast', 'FontSize', 9.5);

nexttile; hold on; grid on; box on;
plot(t_10, x_10(:, 4), '-', 'Color', [0.85, 0.18, 0.12], 'LineWidth', 1.5, 'DisplayName', '\omega_1');
plot(t_10, x_10(:, 5), '-', 'Color', [0.10, 0.60, 0.25], 'LineWidth', 1.5, 'DisplayName', '\omega_2');
plot(t_10, x_10(:, 6), '-', 'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.5, 'DisplayName', '\omega_3');
title('(b) Velocidades angulares del cuerpo \omega_h durante la oscilación libre', 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Tiempo [s]', 'FontSize', 10.5);
ylabel('Velocidad angular [rad/s]', 'FontSize', 10.5);
legend('Location', 'northeast', 'NumColumns', 3, 'FontSize', 9.5);
xlim([0, 10]);

exportar_figura(f31b, fullfile(out_dir, 'Fig3_1b_lazo_abierto_10s'));
close(f31b);

% --- A.3: Simulación en Lazo Cerrado LQR (Fig 3.2) ---
rng(42); % Semilla reproducible
[Abar, Bbar, ~, T_ctrl, k_vec] = ctrbf(A, B, eye(9));
n_c  = sum(k_vec);
n_uc = 9 - n_c;
A_c = Abar(n_uc+1:end, n_uc+1:end);
B_c = Bbar(n_uc+1:end, :);

Q_original = diag([500, 500, 500, 30, 30, 30, 0.01, 0.01, 0.01]);
R_lqr      = diag([25, 25, 25]);
Q_bar      = T_ctrl * Q_original * T_ctrl';
Q_c        = (Q_bar(n_uc+1:end, n_uc+1:end) + Q_bar(n_uc+1:end, n_uc+1:end)') / 2;
K_c        = lqr(A_c, B_c, Q_c, R_lqr);
K_full     = zeros(3, 9);
K_full(:, n_uc+1:end) = K_c;
K_lqr      = K_full * T_ctrl;

polos_lc = eig(A - B * K_lqr);
fprintf('  Polos lazo cerrado (A - B*K):\n');
for i = 1:length(polos_lc)
    fprintf('    lambda_%d = %+8.4f %+8.4fj\n', i, real(polos_lc(i)), imag(polos_lc(i)));
end

t_span_lc  = [0, 3];
torque_max = 0.07845;
theta_pert_lc = deg2rad(5.0);
eje_pert_lc = [-1; 2; -1] / norm([-1; 2; -1]);
K_eje_lc = [  0,             -eje_pert_lc(3),  eje_pert_lc(2);
              eje_pert_lc(3), 0,              -eje_pert_lc(1);
             -eje_pert_lc(2), eje_pert_lc(1),  0 ];
R_pert_lc = eye(3) + sin(theta_pert_lc)*K_eje_lc + (1 - cos(theta_pert_lc))*(K_eje_lc^2);
x0_lc = [R_pert_lc * p.g_eq; p.w_h_eq; p.w_w_eq];

sigma_vec = [0.0002; 0.0002; 0.0002; 0.0001; 0.0001; 0.0001; 0.0001; 0.0001; 0.0001];
dt_lc = 0.001;
t_lc  = (0:dt_lc:t_span_lc(2))';
N_lc  = length(t_lc);

x_id     = zeros(N_lc, 9); u_id = zeros(N_lc, 3);
x_real   = zeros(N_lc, 9); x_med = zeros(N_lc, 9);
e_est    = zeros(N_lc, 9); u_ru  = zeros(N_lc, 3);
x_id(1,:)   = x0_lc';
x_real(1,:) = x0_lc';
x_med(1,:)  = x0_lc';

for k = 1:N_lc-1
    xk = x_id(k,:)';
    uk = max(min(-K_lqr * (xk - p.x_eq), torque_max), -torque_max);
    u_id(k,:) = uk';
    [~, X_sol] = ode45(@(t_ode, x_ode) modelo_nolineal_cubo(t_ode, x_ode, uk, p), [t_lc(k), t_lc(k+1)], xk, opciones);
    x_id(k+1,:) = X_sol(end,:);
end
u_id(N_lc,:) = u_id(N_lc-1,:);

for k = 1:N_lc-1
    xk_r = x_real(k,:)';
    xk_m = x_med(k,:)';
    uk   = max(min(-K_lqr * (xk_m - p.x_eq), torque_max), -torque_max);
    u_ru(k,:) = uk';
    [~, X_sol] = ode45(@(t_ode, x_ode) modelo_nolineal_cubo(t_ode, x_ode, uk, p), [t_lc(k), t_lc(k+1)], xk_r, opciones);
    x_real(k+1,:) = X_sol(end,:);
    v = sigma_vec .* randn(9, 1);
    x_med(k+1,:)  = (x_real(k+1,:)' + v)';
    e_est(k+1,:)  = (x_real(k+1,:)' - x_med(k+1,:)')';
end
u_ru(N_lc,:) = u_ru(N_lc-1,:);

ang_id = zeros(N_lc, 1);
ang_ru = zeros(N_lc, 1);
for i = 1:N_lc
    ang_id(i) = rad2deg(acos(max(min(dot(x_id(i,1:3), p.g_eq)/(p.g^2), 1), -1)));
    ang_ru(i) = rad2deg(acos(max(min(dot(x_real(i,1:3), p.g_eq)/(p.g^2), 1), -1)));
end

idx_ts = find(ang_id > 0.1, 1, 'last'); % 2% de 5.0 deg = 0.1 deg
t_settle_id = t_lc(min(idx_ts + 1, N_lc));
fprintf('  [Lazo Cerrado 5.0°] Ideal:  Torque pico = %.2f mNm | RPM max = [%.0f, %.0f, %.0f] | t_s(2%%) = %.2f s\n', ...
        max(abs(u_id(:)))*1000, max(abs(x_id(:,7:9)))*60/(2*pi), t_settle_id);
fprintf('  [Lazo Cerrado 5.0°] Ruido:  Torque pico = %.2f mNm | RPM max = [%.0f, %.0f, %.0f]\n\n', ...
        max(abs(u_ru(:)))*1000, max(abs(x_real(:,7:9)))*60/(2*pi));

f32 = figure('Visible', 'off', 'Color', 'w', 'Position', [40, 20, 1080, 860]);
tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on; box on;
plot(t_lc, ang_id, '-',  'Color', [0.00, 0.35, 0.78], 'LineWidth', 2.0, 'DisplayName', 'Ideal (sin ruido)');
plot(t_lc, ang_ru, '--', 'Color', [0.85, 0.18, 0.12], 'LineWidth', 1.3, 'DisplayName', 'Con error de estimación');
ylabel('Inclinación \theta [°]');
title('(a) Recuperación del equilibrio sobre el vértice ante perturbación inicial de 5.0°', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 9);
xlim([0, 3]); ylim([-0.2, max(ang_id)*1.15 + 0.3]);

nexttile; hold on; grid on; box on;
plot(t_lc, u_id(:,1)*1000, '-',  'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.7, 'DisplayName', 'M1 (Ideal)');
plot(t_lc, u_ru(:,1)*1000, '--', 'Color', [0.85, 0.18, 0.12], 'LineWidth', 1.0, 'DisplayName', 'M1 (Ruido)');
plot(t_lc, u_id(:,2)*1000, '-',  'Color', [0.05, 0.55, 0.22], 'LineWidth', 1.7, 'DisplayName', 'M2 (Ideal)');
plot(t_lc, u_ru(:,2)*1000, '--', 'Color', [0.30, 0.80, 0.35], 'LineWidth', 1.0, 'DisplayName', 'M2 (Ruido)');
plot(t_lc, u_id(:,3)*1000, '-',  'Color', [0.00, 0.62, 0.78], 'LineWidth', 1.7, 'DisplayName', 'M3 (Ideal)');
plot(t_lc, u_ru(:,3)*1000, '--', 'Color', [0.95, 0.50, 0.05], 'LineWidth', 1.0, 'DisplayName', 'M3 (Ruido)');
yline( torque_max*1000, 'k--', sprintf('+%.2f mNm', torque_max*1000), 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5, 'HandleVisibility', 'off');
yline(-torque_max*1000, 'k--', sprintf('-%.2f mNm', torque_max*1000), 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5, 'HandleVisibility', 'off');
ylabel('Torque [mNm]');
title('(b) Torque comandado a los tres actuadores (límite continuo \pm78.45 mNm)', 'FontWeight', 'bold');
legend('Location', 'eastoutside', 'FontSize', 8.5);
xlim([0, 3]); ylim([-92, 92]);

nexttile; hold on; grid on; box on;
plot(t_lc, x_id(:,7)*60/(2*pi),   '-',  'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.7, 'DisplayName', 'R1 (Ideal)');
plot(t_lc, x_real(:,7)*60/(2*pi), '--', 'Color', [0.85, 0.18, 0.12], 'LineWidth', 1.0, 'DisplayName', 'R1 (Ruido)');
plot(t_lc, x_id(:,8)*60/(2*pi),   '-',  'Color', [0.05, 0.55, 0.22], 'LineWidth', 1.7, 'DisplayName', 'R2 (Ideal)');
plot(t_lc, x_real(:,8)*60/(2*pi), '--', 'Color', [0.30, 0.80, 0.35], 'LineWidth', 1.0, 'DisplayName', 'R2 (Ruido)');
plot(t_lc, x_id(:,9)*60/(2*pi),   '-',  'Color', [0.00, 0.62, 0.78], 'LineWidth', 1.7, 'DisplayName', 'R3 (Ideal)');
plot(t_lc, x_real(:,9)*60/(2*pi), '--', 'Color', [0.95, 0.50, 0.05], 'LineWidth', 1.0, 'DisplayName', 'R3 (Ruido)');
ylabel('Velocidad [RPM]');
title('(c) Velocidad angular de las 3 ruedas de reacción', 'FontWeight', 'bold');
legend('Location', 'eastoutside', 'FontSize', 8.5);
xlim([0, 3]);

nexttile; hold on; grid on; box on;
plot(t_lc, e_est(:,1), 'r-',  'LineWidth', 0.9, 'DisplayName', 'e_{g1}');
plot(t_lc, e_est(:,2), 'g-',  'LineWidth', 0.9, 'DisplayName', 'e_{g2}');
plot(t_lc, e_est(:,3), 'b-',  'LineWidth', 0.9, 'DisplayName', 'e_{g3}');
plot(t_lc, e_est(:,4), 'r--', 'LineWidth', 0.8, 'DisplayName', 'e_{\omega 1}');
plot(t_lc, e_est(:,5), 'g--', 'LineWidth', 0.8, 'DisplayName', 'e_{\omega 2}');
plot(t_lc, e_est(:,6), 'b--', 'LineWidth', 0.8, 'DisplayName', 'e_{\omega 3}');
plot(t_lc, e_est(:,7), 'r:',  'LineWidth', 0.8, 'DisplayName', 'e_{\Omega 1}');
plot(t_lc, e_est(:,8), 'g:',  'LineWidth', 0.8, 'DisplayName', 'e_{\Omega 2}');
plot(t_lc, e_est(:,9), 'b:',  'LineWidth', 0.8, 'DisplayName', 'e_{\Omega 3}');
ylabel('Error e_{est}'); xlabel('Tiempo [s]');
title('(d) Error de estimación estocástico e_{est}(t) = x_{real}(t) - x_{medido}(t)', 'FontWeight', 'bold');
legend('Location', 'eastoutside', 'NumColumns', 2, 'FontSize', 8);
xlim([0, 3]);

exportar_figura(f32, fullfile(out_dir, 'Fig3_2_lazo_cerrado_LQR'));
close(f32);

%% ========================================================================
%  PARTE B: FIGURAS EXPERIMENTALES DEL CAPITULO 5 (1-DOF, ARISTA, VERTICE)
%  ========================================================================

% --- B.1: 1-DOF Comparación de 3 perfiles (s, b, r) ---
arch_1dof = {'datos_1DOF_s.csv', 'datos_1DOF_b.csv', 'datos_1DOF_r.csv'};
etiq_1dof = {'(a) Suave (R = 2.50)', '(b) Equilibrado (R = 0.50)', '(c) Rígido (R = 0.25)'};
col_1dof  = {[0.12, 0.47, 0.78], [0.10, 0.58, 0.30], [0.80, 0.22, 0.14]};

D1 = cell(1, 3);
max_w_all   = 0;
max_rpm_all = 0;
fprintf('--- [CAP. 5] MÉTRICAS EXPERIMENTALES 1-DOF ---\n');
for j = 1:3
    M = leer_csv_numerico(arch_1dof{j}, 6);
    s.t   = (M(:,1) - M(1,1)) / 1000.0;
    s.th  = M(:,2);
    s.com = mean(s.th);
    s.thd = s.th - s.com;
    s.w   = M(:,3);
    s.rpm = M(:,4);
    s.uq  = M(:,5);
    s.tau = M(:,6);
    s.rms_din  = sqrt(mean(s.thd.^2));
    s.pico_din = max(abs(s.thd));
    s.pico_rpm = max(abs(s.rpm));
    s.pico_uq  = max(abs(s.uq));
    D1{j} = s;
    max_w_all   = max(max_w_all, max(abs(s.w)));
    max_rpm_all = max(max_rpm_all, s.pico_rpm);
    fprintf('  %-18s | N=%3d | Dur=%.2fs | CoM=%+.2f° | RMS_din=%.2f° | Pico=%.2f° | RPM_pico=%.1f | Uq_pico=%.2fV\n', ...
            arch_1dof{j}, size(M,1), s.t(end), s.com, s.rms_din, s.pico_din, s.pico_rpm, s.pico_uq);
end
fprintf('\n');

f51 = figure('Visible', 'off', 'Color', 'w', 'Position', [30, 30, 1280, 820]);
tl51 = tiledlayout(4, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

w_lim   = ceil(max_w_all * 1.15 * 2) / 2;
rpm_lim = ceil(max_rpm_all * 1.15 / 50) * 50;

for j = 1:3
    s = D1{j};
    c = col_1dof{j};

    % Fila 1: Angulo respecto a CoM
    nexttile(j); hold on; grid on; box on;
    patch([0, s.t(end), s.t(end), 0], [-1, -1, 1, 1], [0.85, 0.95, 0.85], 'EdgeColor', 'none', 'FaceAlpha', 0.55);
    plot(s.t, s.thd, '-', 'Color', c, 'LineWidth', 1.45);
    yline(0, 'k--', 'LineWidth', 0.9);
    ylim([-5.8, 5.8]); xlim([0, s.t(end)]);
    title(sprintf('%s\nPico: %.2f° | RMS: %.2f°', etiq_1dof{j}, s.pico_din, s.rms_din), 'FontSize', 10, 'FontWeight', 'bold');
    if j == 1; ylabel('\theta - \theta_{CoM} [°]', 'FontWeight', 'bold'); end

    % Fila 2: Velocidad angular del pendulo
    nexttile(3 + j); hold on; grid on; box on;
    plot(s.t, s.w, '-', 'Color', [0.10, 0.55, 0.30], 'LineWidth', 1.3);
    yline(0, 'k:', 'LineWidth', 0.8);
    ylim([-w_lim, w_lim]); xlim([0, s.t(end)]);
    if j == 1; ylabel('\omega [rad/s]', 'FontWeight', 'bold'); end

    % Fila 3: Velocidad de rueda
    nexttile(6 + j); hold on; grid on; box on;
    plot(s.t, s.rpm, '-', 'Color', [0.50, 0.20, 0.72], 'LineWidth', 1.35);
    yline(0, 'k:', 'LineWidth', 0.8);
    ylim([-rpm_lim, rpm_lim]); xlim([0, s.t(end)]);
    text(0.97, 0.88, sprintf('Pico: %.0f RPM', s.pico_rpm), 'Units', 'normalized', ...
         'HorizontalAlignment', 'right', 'FontSize', 8.5, 'BackgroundColor', [1 1 1 0.8], 'EdgeColor', [0.7 0.7 0.7]);
    if j == 1; ylabel('Rueda [RPM]', 'FontWeight', 'bold'); end

    % Fila 4: Voltaje de control u_q
    nexttile(9 + j); hold on; grid on; box on;
    plot(s.t, s.uq, '-', 'Color', [0.85, 0.25, 0.12], 'LineWidth', 1.25);
    yline( 7.0, 'k--', 'LineWidth', 0.9);
    yline(-7.0, 'k--', 'LineWidth', 0.9);
    ylim([-8.4, 8.4]); xlim([0, s.t(end)]);
    xlabel('Tiempo [s]');
    if j == 1; ylabel('Voltaje u_q [V]', 'FontWeight', 'bold'); end
end
sgtitle('Validación Experimental 1-DOF: Comparación de Perfiles LQI ante Perturbaciones Externas', ...
        'FontSize', 12, 'FontWeight', 'bold');

exportar_figura(f51, fullfile(out_dir, 'Fig5_1_exp_1DOF_comparacion'));
close(f51);

% --- B.1b: Vista detallada amplia del perfil Equilibrado ('b') ---
sb = D1{2};
f51b = figure('Visible', 'off', 'Color', 'w', 'Position', [40, 30, 1050, 820]);
tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on; box on;
patch([0, sb.t(end), sb.t(end), 0], [sb.com-1, sb.com-1, sb.com+1, sb.com+1], ...
      [0.86, 0.96, 0.86], 'EdgeColor', 'none', 'FaceAlpha', 0.55, ...
      'DisplayName', sprintf('Banda \\pm1° sobre CoM (%+.2f°)', sb.com));
plot(sb.t, sb.th, '-', 'Color', [0.08, 0.40, 0.78], 'LineWidth', 1.6, 'DisplayName', '\theta experimental');
yline(sb.com, '--', 'Color', [0.85, 0.33, 0.10], 'LineWidth', 1.4, 'DisplayName', sprintf('CoM real (%+.2f°)', sb.com));
yline(0, 'k:', 'LineWidth', 1.0, 'DisplayName', 'Tara manual ''z'' (0.00°)');
ylabel('\theta [°]'); xlim([0, sb.t(end)]);
title(sprintf('(a) Ángulo 1-DOF — Perfil Equilibrado (R = 0.50 | RMS_{din} = %.2f° | Pico = %.2f°)', sb.rms_din, sb.pico_din), 'FontWeight', 'bold');
legend('Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.5);

nexttile; hold on; grid on; box on;
plot(sb.t, sb.w, '-', 'Color', [0.10, 0.58, 0.28], 'LineWidth', 1.4);
yline(0, 'k:'); ylabel('\omega [rad/s]'); xlim([0, sb.t(end)]);
title('(b) Velocidad angular del péndulo (IMU GY-BNO085)', 'FontWeight', 'bold');

nexttile; hold on; grid on; box on;
plot(sb.t, sb.rpm, '-', 'Color', [0.50, 0.20, 0.72], 'LineWidth', 1.5);
yline(0, 'k:'); ylabel('Rueda [RPM]'); xlim([0, sb.t(end)]);
title(sprintf('(c) Velocidad de la rueda de reacción (Pico: %.1f RPM | Media: %+.1f RPM)', sb.pico_rpm, mean(sb.rpm)), 'FontWeight', 'bold');

nexttile; hold on; grid on; box on;
plot(sb.t, sb.uq, '-', 'Color', [0.85, 0.25, 0.12], 'LineWidth', 1.35);
yline( 7.0, 'k--', '+7.0 V (SVPWM)', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
yline(-7.0, 'k--', '-7.0 V', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
ylabel('Voltaje u_q [V]'); xlabel('Tiempo [s]'); xlim([0, sb.t(end)]); ylim([-8.4, 8.4]);
title(sprintf('(d) Esfuerzo de control en voltaje u_q(t) (Pico: %.2f V)', sb.pico_uq), 'FontWeight', 'bold');

exportar_figura(f51b, fullfile(out_dir, 'Fig5_1b_exp_1DOF_detalle_b'));
close(f51b);

% --- B.2: Arista 1 del cubo completo con perturbaciones (datos_Arista.csv) ---
MA = leer_csv_numerico('datos_Arista.csv', 11);
tA    = (MA(:,1) - MA(1,1)) / 1000.0;
thA   = MA(:,4); % ang_x_deg (con signo)
rpmA  = MA(:,6); % rpm1
uqA   = MA(:,9); % uq1
comA  = mean(thA);
rmsA  = sqrt(mean((thA - comA).^2));
picoA = max(abs(thA - comA));

fprintf('--- [CAP. 5] MÉTRICAS EXPERIMENTALES ARISTA 1 (CUBO 920 g) ---\n');
fprintf('  N=%d | Dur=%.2fs | CoM=%+.2f° | RMS_din=%.2f° | Rango=[%+.2f°, %+.2f°] | RPM_pico=%.1f (media %+.1f) | Uq_std=%.2fV\n\n', ...
        size(MA,1), tA(end), comA, rmsA, min(thA), max(thA), max(abs(rpmA)), mean(rpmA), std(uqA));

f52 = figure('Visible', 'off', 'Color', 'w', 'Position', [40, 40, 1040, 760]);
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on; box on;
patch([0, tA(end), tA(end), 0], [comA-1, comA-1, comA+1, comA+1], ...
      [0.86, 0.96, 0.86], 'EdgeColor', 'none', 'FaceAlpha', 0.55, ...
      'DisplayName', sprintf('Banda \\pm1° sobre CoM (%+.2f°)', comA));
plot(tA, thA, '-', 'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.65, 'DisplayName', '\theta_x experimental');
yline(comA, '--', 'Color', [0.85, 0.33, 0.10], 'LineWidth', 1.4, 'DisplayName', sprintf('CoM real (%+.2f°)', comA));
yline(0, 'k:', 'LineWidth', 1.0, 'DisplayName', 'Tara ''z'' (0.00°)');
ylabel('Ángulo \theta_x [°]'); xlim([0, tA(end)]); ylim([-2.1, 2.3]);
title(sprintf('(a) Equilibrio sobre Arista 1 con perturbaciones externas (RMS_{din} = %.2f° | Rango: [%+.2f°, %+.2f°])', ...
      rmsA, min(thA), max(thA)), 'FontWeight', 'bold');
legend('Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.8);

nexttile; hold on; grid on; box on;
plot(tA, rpmA, '-', 'Color', [0.50, 0.20, 0.72], 'LineWidth', 1.55, 'DisplayName', 'Rueda 1 (Eje X)');
yline(0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
ylabel('Velocidad [RPM]'); xlim([0, tA(end)]); ylim([-650, 720]);
title(sprintf('(b) Velocidad angular de la Rueda 1 (Pico: %.1f RPM | Media: %+.1f RPM por acción integral K_4)', ...
      max(abs(rpmA)), mean(rpmA)), 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 9);

nexttile; hold on; grid on; box on;
plot(tA, uqA, '-', 'Color', [0.85, 0.25, 0.12], 'LineWidth', 1.35, 'DisplayName', 'u_{q1} [V]');
yline( 7.5, 'k--', '+7.5 V (límite SVPWM)', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5, 'HandleVisibility', 'off');
yline(-7.5, 'k--', '-7.5 V', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5, 'HandleVisibility', 'off');
ylabel('Voltaje u_{q1} [V]'); xlabel('Tiempo [s]'); xlim([0, tA(end)]); ylim([-8.8, 8.8]);
title(sprintf('(c) Esfuerzo de control en voltaje u_{q1}(t) (Desv. estándar: %.2f V | Picos transitorios ante golpes)', std(uqA)), 'FontWeight', 'bold');

exportar_figura(f52, fullfile(out_dir, 'Fig5_2_exp_Arista'));
close(f52);

% --- B.3: Vértice O 3-DOF Series Temporales (datos_Esquina.csv) ---
ME = leer_csv_numerico('datos_Esquina.csv', 11);
tE    = (ME(:,1) - ME(1,1)) / 1000.0;
tiltE = ME(:,3); % ang_deg (>=0)
axE   = ME(:,4); % ang_x_deg
ayE   = ME(:,5); % ang_y_deg
rpmE  = ME(:,6:8);
uqE   = ME(:,9:11);

sat_pct = 100 * mean(abs(uqE(:)) >= 7.45);
fprintf('--- [CAP. 5] MÉTRICAS EXPERIMENTALES VÉRTICE O 3-DOF ---\n');
fprintf('  N=%d | Dur=%.2fs | Tilt: media=%.2f° +- %.2f° [%.2f°, %.2f°]\n', ...
        size(ME,1), tE(end), mean(tiltE), std(tiltE), min(tiltE), max(tiltE));
fprintf('  Centroide (ax, ay) = (%+.2f°, %+.2f°) | Rango ax=[%+.2f°, %+.2f°], ay=[%+.2f°, %+.2f°]\n', ...
        mean(axE), mean(ayE), min(axE), max(axE), min(ayE), max(ayE));
fprintf('  RPM picos = [%.1f, %.1f, %.1f] | RPM medias = [%+.1f, %+.1f, %+.1f] | Saturación |uq|>=7.45V: %.1f%%\n\n', ...
        max(abs(rpmE)), mean(rpmE), sat_pct);

f53 = figure('Visible', 'off', 'Color', 'w', 'Position', [40, 30, 1060, 820]);
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on; box on;
patch([0, tE(end), tE(end), 0], [-1.5, -1.5, 1.5, 1.5], [0.92, 0.96, 1.00], 'EdgeColor', 'none', 'FaceAlpha', 0.6, ...
      'DisplayName', 'Banda \pm1.5°');
plot(tE, axE,   '-', 'Color', [0.00, 0.45, 0.78], 'LineWidth', 1.35, 'DisplayName', '\theta_x [°]');
plot(tE, ayE,   '-', 'Color', [0.88, 0.36, 0.10], 'LineWidth', 1.35, 'DisplayName', '\theta_y [°]');
plot(tE, tiltE, '-', 'Color', [0.10, 0.12, 0.18], 'LineWidth', 2.0,  'DisplayName', 'Inclinación total |\theta| [°]');
yline( 1.5, 'k--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
yline(-1.5, 'k--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
yline( 0.0, 'k:',  'LineWidth', 0.8, 'HandleVisibility', 'off');
ylabel('Ángulo [°]'); xlim([0, tE(end)]); ylim([-1.85, 2.05]);
title(sprintf('(a) Inclinación 3-DOF sobre el Vértice O (|\\theta|_{media} = %.2f° \\pm %.2f° | Máx: %.2f°)', ...
      mean(tiltE), std(tiltE), max(tiltE)), 'FontWeight', 'bold');
legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 9);

nexttile; hold on; grid on; box on;
plot(tE, rpmE(:,1), '-', 'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.55, 'DisplayName', 'Rueda 1 (M1)');
plot(tE, rpmE(:,2), '-', 'Color', [0.08, 0.58, 0.25], 'LineWidth', 1.55, 'DisplayName', 'Rueda 2 (M2)');
plot(tE, rpmE(:,3), '-', 'Color', [0.65, 0.20, 0.75], 'LineWidth', 1.55, 'DisplayName', 'Rueda 3 (M3)');
yline(0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
ylabel('Velocidad [RPM]'); xlim([0, tE(end)]); ylim([-600, 760]);
title(sprintf('(b) Velocidades angulares cooperativas de las 3 ruedas (Picos: [%.0f, %.0f, %.0f] RPM)', ...
      max(abs(rpmE(:,1))), max(abs(rpmE(:,2))), max(abs(rpmE(:,3)))), 'FontWeight', 'bold');
legend('Location', 'northeast', 'Orientation', 'horizontal', 'FontSize', 9);

nexttile; hold on; grid on; box on;
plot(tE, uqE(:,1), '-', 'Color', [0.00, 0.35, 0.78, 0.75], 'LineWidth', 1.0, 'DisplayName', 'u_{q1}');
plot(tE, uqE(:,2), '-', 'Color', [0.08, 0.58, 0.25, 0.75], 'LineWidth', 1.0, 'DisplayName', 'u_{q2}');
plot(tE, uqE(:,3), '-', 'Color', [0.85, 0.22, 0.12, 0.75], 'LineWidth', 1.0, 'DisplayName', 'u_{q3}');
yline( 7.5, 'k--', '+7.5 V', 'LabelHorizontalAlignment', 'left', 'LabelVerticalAlignment', 'bottom', 'FontSize', 8.5, 'HandleVisibility', 'off');
yline(-7.5, 'k--', '-7.5 V', 'LabelHorizontalAlignment', 'left', 'LabelVerticalAlignment', 'top',    'FontSize', 8.5, 'HandleVisibility', 'off');
ylabel('Voltaje u_q [V]'); xlabel('Tiempo [s]'); xlim([0, tE(end)]); ylim([-9.6, 11.2]);
title(sprintf('(c) Esfuerzos de control u_{q1..3}(t) — Chattering derivativo preliminar (%.1f%% en riel \\pm7.5 V)', sat_pct), 'FontWeight', 'bold');
legend('Location', 'northeast', 'Orientation', 'horizontal', 'FontSize', 9);

exportar_figura(f53, fullfile(out_dir, 'Fig5_3_exp_Esquina_series'));
close(f53);

% --- B.4: Diagrama 2D del cono de apuntamiento (theta_x, theta_y) ---
f54 = figure('Visible', 'off', 'Color', 'w', 'Position', [60, 60, 740, 660]);
hold on; grid on; box on; axis equal;

ang_c = linspace(0, 2*pi, 360);
plot(1.5*cos(ang_c), 1.5*sin(ang_c), '--', 'Color', [0.75, 0.15, 0.12], 'LineWidth', 1.4, 'DisplayName', 'Cono 1.5° (cota máxima)');
plot(1.0*cos(ang_c), 1.0*sin(ang_c), ':',  'Color', [0.25, 0.45, 0.75], 'LineWidth', 1.3, 'DisplayName', 'Cono 1.0°');
plot(0.5*cos(ang_c), 0.5*sin(ang_c), ':',  'Color', [0.60, 0.60, 0.60], 'LineWidth', 0.9, 'HandleVisibility', 'off');
xline(0, 'k:', 'LineWidth', 0.8, 'HandleVisibility', 'off');
yline(0, 'k:', 'LineWidth', 0.8, 'HandleVisibility', 'off');

plot(axE, ayE, '-', 'Color', [0.65, 0.65, 0.65], 'LineWidth', 0.85, 'HandleVisibility', 'off');
scatter(axE, ayE, 26, tE, 'filled', 'MarkerFaceAlpha', 0.90, 'HandleVisibility', 'off');
colormap(f54, parula);
cb = colorbar;
cb.Label.String = 'Tiempo [s]';
cb.Label.FontSize = 10.5;

plot(0, 0, 'k+', 'MarkerSize', 12, 'LineWidth', 2.0, 'DisplayName', 'Vértice nominal O (0°, 0°)');
plot(mean(axE), mean(ayE), 'd', 'MarkerSize', 9, 'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.85, 0.15, 0.65], ...
     'DisplayName', sprintf('Centroide medio (%+.2f°, %+.2f°)', mean(axE), mean(ayE)));
plot(axE(1), ayE(1), 'o', 'MarkerSize', 9, 'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.15, 0.75, 0.25], ...
     'DisplayName', 'Inicio (t = 0.00 s)');
plot(axE(end), ayE(end), 's', 'MarkerSize', 9, 'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.90, 0.20, 0.15], ...
     'DisplayName', sprintf('Fin (t = %.2f s)', tE(end)));

text(1.5*cos(deg2rad(42)), 1.5*sin(deg2rad(42))+0.08, '1.5°', 'Color', [0.75, 0.15, 0.12], 'FontSize', 9, 'FontWeight', 'bold');
text(1.0*cos(deg2rad(42)), 1.0*sin(deg2rad(42))+0.07, '1.0°', 'Color', [0.25, 0.45, 0.75], 'FontSize', 9, 'FontWeight', 'bold');

xlabel('Inclinación eje X, \theta_x [°]', 'FontSize', 11);
ylabel('Inclinación eje Y, \theta_y [°]', 'FontSize', 11);
title('Trayectoria Experimental 2D en el Plano de Inclinación sobre el Vértice O', 'FontSize', 11.5, 'FontWeight', 'bold');
xlim([-1.85, 1.85]); ylim([-1.85, 1.85]);
legend('Location', 'southoutside', 'NumColumns', 2, 'FontSize', 9);

exportar_figura(f54, fullfile(out_dir, 'Fig5_4_exp_Esquina_plano2D'));
close(f54);

% --- B.5: Vértice O 3-DOF Definitivo sin Chattering (Notch 30 Hz + 2 polos) ---
if isfile('datos_Esquina_nuevo.csv') || isfile(fullfile('..', 'Datos_Experimentales', 'datos_Esquina_nuevo.csv'))
    MEn   = leer_csv_numerico('datos_Esquina_nuevo.csv', 11);
    tEn   = (MEn(:,1) - MEn(1,1)) / 1000.0;
    tltEn = MEn(:,3); rpmEn = MEn(:,6:8); uqEn = MEn(:,9:11);
    fprintf('--- [CAP. 5.4] MÉTRICAS INTERMEDIAS VÉRTICE 2-POLOS (datos_Esquina_nuevo.csv) ---\n');
    fprintf('  N=%d | Dur=%.2fs | Tilt: media=%.2f° +- %.2f° (máx %.2f°) | RPM picos=[%.0f, %.0f, %.0f] | Sat(|u|>=7.95V)=%.2f%%\n\n', ...
            size(MEn,1), tEn(end), mean(tltEn), std(tltEn), max(tltEn), max(abs(rpmEn)), 100*mean(abs(uqEn(:)) >= 7.95));
end

MV     = leer_csv_numerico('datos_OE3_vertice.csv', 19);
tV     = (MV(:,1) - MV(1,1)) / 1000.0;
tiltV  = MV(:,3);
axV    = MV(:,4);
ayV    = MV(:,5);
rpmV   = MV(:,6:8);
uqV    = MV(:,9:11);
obsV   = MV(:,12);
obsxV  = MV(:,13);
obsyV  = MV(:,14);
hzV    = MV(:,17);
usV    = MV(:,18);

qmaskV   = max(abs(rpmV), [], 2) < 40.0 & max(abs(uqV), [], 2) < 1.2;
satV_pct = 100 * mean(abs(uqV(:)) >= 7.95);
fprintf('--- [CAP. 5.4] MÉTRICAS DEFINITIVAS VÉRTICE O SIN CHATTERING (datos_OE3_vertice.csv) ---\n');
fprintf('  N=%d | Dur=%.2fs | IMU=%.1f Hz | Tilt total: %.3f° +- %.3f° (máx %.2f°)\n', ...
        size(MV,1), tV(end), mean(hzV), mean(tiltV), std(tiltV), max(tiltV));
fprintf('  Reposo estacionario: Tilt=%.3f° +- %.3f° | U_std=[%.2f, %.2f, %.2f] V\n', ...
        mean(tiltV(qmaskV)), std(tiltV(qmaskV)), std(uqV(qmaskV,1)), std(uqV(qmaskV,2)), std(uqV(qmaskV,3)));
fprintf('  RPM picos=[%.0f, %.0f, %.0f] | RPM medias=[%+.1f, %+.1f, %+.1f] | Saturación |uq|>=7.95V: %.2f%%\n\n', ...
        max(abs(rpmV)), mean(rpmV), satV_pct);

f53b = figure('Visible', 'off', 'Color', 'w', 'Position', [40, 30, 1080, 820]);
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile; hold on; grid on; box on;
patch([0, tV(end), tV(end), 0], [-1.5, -1.5, 1.5, 1.5], [0.90, 0.96, 1.00], 'EdgeColor', 'none', 'FaceAlpha', 0.55, ...
      'DisplayName', 'Banda \pm1.5°');
plot(tV, axV,   '-', 'Color', [0.00, 0.45, 0.78], 'LineWidth', 1.25, 'DisplayName', '\theta_x [°]');
plot(tV, ayV,   '-', 'Color', [0.88, 0.36, 0.10], 'LineWidth', 1.25, 'DisplayName', '\theta_y [°]');
plot(tV, tiltV, '-', 'Color', [0.10, 0.12, 0.18], 'LineWidth', 1.85, 'DisplayName', 'Inclinación total |\theta| [°]');
yline(0, 'k:', 'LineWidth', 0.8, 'HandleVisibility', 'off');
ylabel('Ángulo [°]'); xlim([0, tV(end)]);
ylim_v = max(1.8, ceil(max(abs([axV; ayV; tiltV])) * 1.15 * 2) / 2);
ylim([-ylim_v, ylim_v]);
title(sprintf('(a) Equilibrio 3-DOF en Vértice O con Impactos Externos (Reposo: %.2f° \\pm %.2f° | Pico: %.2f°)', ...
      mean(tiltV(qmaskV)), std(tiltV(qmaskV)), max(tiltV)), 'FontWeight', 'bold');
legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 9);

nexttile; hold on; grid on; box on;
plot(tV, rpmV(:,1), '-', 'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.45, 'DisplayName', 'Rueda 1 (M1)');
plot(tV, rpmV(:,2), '-', 'Color', [0.08, 0.58, 0.25], 'LineWidth', 1.45, 'DisplayName', 'Rueda 2 (M2)');
plot(tV, rpmV(:,3), '-', 'Color', [0.65, 0.20, 0.75], 'LineWidth', 1.45, 'DisplayName', 'Rueda 3 (M3)');
yline(0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
ylabel('Velocidad [RPM]'); xlim([0, tV(end)]);
rpm_v_lim = ceil(max(abs(rpmV(:))) * 1.18 / 50) * 50;
ylim([-rpm_v_lim, rpm_v_lim]);
title(sprintf('(b) Velocidades Cooperativas de las 3 Ruedas (Picos: [%.0f, %.0f, %.0f] RPM | Retorno integral a 0 RPM)', ...
      max(abs(rpmV(:,1))), max(abs(rpmV(:,2))), max(abs(rpmV(:,3)))), 'FontWeight', 'bold');
legend('Location', 'northeast', 'Orientation', 'horizontal', 'FontSize', 9);

nexttile; hold on; grid on; box on;
plot(tV, uqV(:,1), '-', 'Color', [0.00, 0.35, 0.78, 0.85], 'LineWidth', 1.1, 'DisplayName', 'u_{q1}');
plot(tV, uqV(:,2), '-', 'Color', [0.08, 0.58, 0.25, 0.85], 'LineWidth', 1.1, 'DisplayName', 'u_{q2}');
plot(tV, uqV(:,3), '-', 'Color', [0.85, 0.22, 0.12, 0.85], 'LineWidth', 1.1, 'DisplayName', 'u_{q3}');
yline( 8.0, 'k--', '+8.0 V (límite SVPWM)', 'LabelHorizontalAlignment', 'left', 'LabelVerticalAlignment', 'bottom', 'FontSize', 8.5, 'HandleVisibility', 'off');
yline(-8.0, 'k--', '-8.0 V', 'LabelHorizontalAlignment', 'left', 'LabelVerticalAlignment', 'top',    'FontSize', 8.5, 'HandleVisibility', 'off');
ylabel('Voltaje u_q [V]'); xlabel('Tiempo [s]'); xlim([0, tV(end)]); ylim([-9.6, 10.6]);
title(sprintf('(c) Esfuerzos de Control u_{q1..3}(t) — Sin Chattering (Notch 30 Hz + 2 polos | Reposo: %.2f V RMS | Sat: %.2f%%)', ...
      mean([std(uqV(qmaskV,1)), std(uqV(qmaskV,2)), std(uqV(qmaskV,3))]), satV_pct), 'FontWeight', 'bold');
legend('Location', 'northeast', 'Orientation', 'horizontal', 'FontSize', 9);

exportar_figura(f53b, fullfile(out_dir, 'Fig5_3b_exp_Vertice_sin_chattering'));
close(f53b);

% Diagrama 2D del cono de apuntamiento definitivo (Notch 30 Hz + 2 polos)
f54b = figure('Visible', 'off', 'Color', 'w', 'Position', [60, 60, 740, 670]);
hold on; grid on; box on; axis equal;
ang_c = linspace(0, 2*pi, 360);
plot(1.5*cos(ang_c),  1.5*sin(ang_c),  '--', 'Color', [0.75, 0.15, 0.12], 'LineWidth', 1.3, 'DisplayName', 'Cono 1.5°');
plot(1.0*cos(ang_c),  1.0*sin(ang_c),  ':',  'Color', [0.25, 0.45, 0.75], 'LineWidth', 1.2, 'DisplayName', 'Cono 1.0°');
plot(0.25*cos(ang_c), 0.25*sin(ang_c), '-',  'Color', [0.10, 0.62, 0.28], 'LineWidth', 1.2, 'DisplayName', 'Cono reposo 0.25°');
xline(0, 'k:', 'LineWidth', 0.8, 'HandleVisibility', 'off');
yline(0, 'k:', 'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(axV, ayV, '-', 'Color', [0.72, 0.72, 0.72], 'LineWidth', 0.75, 'HandleVisibility', 'off');
scatter(axV, ayV, 18, tV, 'filled', 'MarkerFaceAlpha', 0.85, 'HandleVisibility', 'off');
colormap(f54b, parula);
cb = colorbar; cb.Label.String = 'Tiempo [s]'; cb.Label.FontSize = 10.5;
plot(0, 0, 'k+', 'MarkerSize', 12, 'LineWidth', 2.0, 'DisplayName', 'Vértice nominal O (0°, 0°)');
plot(mean(axV), mean(ayV), 'd', 'MarkerSize', 8.5, 'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.85, 0.15, 0.65], ...
     'DisplayName', sprintf('Centroide medio (%+.2f°, %+.2f°)', mean(axV), mean(ayV)));
lim2d = max(1.65, ceil(max(abs([axV; ayV])) * 1.15 * 4) / 4);
xlim([-lim2d, lim2d]); ylim([-lim2d, lim2d]);
xlabel('Inclinación eje X, \theta_x [°]', 'FontSize', 11);
ylabel('Inclinación eje Y, \theta_y [°]', 'FontSize', 11);
title('Cono de Apuntamiento 2D Definitivo sobre el Vértice O (Notch 30 Hz + 2 Polos)', 'FontSize', 11.2, 'FontWeight', 'bold');
legend('Location', 'southoutside', 'NumColumns', 2, 'FontSize', 9);
exportar_figura(f54b, fullfile(out_dir, 'Fig5_4b_exp_Vertice_plano2D_final'));
close(f54b);

%% ========================================================================
%  PARTE C: VALIDACIÓN EXPERIMENTAL OBSERVADOR DINÁMICO OE3 (> 200 Hz)
%  ========================================================================
MR  = leer_csv_numerico('datos_OE3_reposo.csv', 19);
MA3 = leer_csv_numerico('datos_OE3_arista.csv', 19);
MO  = leer_csv_numerico('datos_OE3_vertice_lazo_obs.csv', 19);

% Extraer estructuras uniformes para los 4 ensayos oficiales OE3
E_rep = extraer_oe3(MR,  'Reposo mesa (IMU)');
E_ari = extraer_oe3(MA3, 'Arista 1 (IMU)');
E_ver = extraer_oe3(MV,  'Vértice O (IMU)');
E_obs = extraer_oe3(MO,  'Vértice O (Obs ''o'')');
lista_oe3 = {E_rep, E_ari, E_ver, E_obs};

fprintf('================================================================================================================\n');
fprintf('  [CAP. 5.5] RESUMEN CUANTITATIVO OE3 — OBSERVADOR DINÁMICO (1 kHz) vs. IMU GY-BNO085 (> 200 Hz)\n');
fprintf('================================================================================================================\n');
fprintf('  %-22s | %5s | %6s | %7s | %6s | %8s | %8s | %8s | %6s\n', ...
        'Ensayo', 'N_CSV', 'Dur[s]', 'IMU[Hz]', 'CPU[us]', 'RMSE_CSV', 'RMSE_AC', 'Pico_CSV', 'Ctrl');
fprintf('  %s\n', repmat('-', 1, 106));
for k = 1:numel(lista_oe3)
    e = lista_oe3{k};
    fprintf('  %-22s | %5d | %6.2f | %7.1f | %6.2f | %7.3f° | %7.3f° | %7.3f° | %s\n', ...
            e.nombre, e.N, e.t(end), e.hz_med, e.us_med, e.rmse_tot, e.rmse_ac, e.pico_err, ...
            ternario_str(e.ctrl_obs > 0.5, 'OBS', 'IMU'));
end
fprintf('  Nota: El acumulador interno en Teensy a tasa nativa (~324-335 Hz, comando ''e'') registró:\n');
fprintf('        Reposo = 0.123° (N=4694) | Arista = 0.188° (N=6031) | Vértice IMU = 0.172° (N=6273) | Vértice OBS = 0.104° (N=6274).\n');
fprintf('================================================================================================================\n\n');

% --- C.1: Fig5_6 — Contraste Multi-Régimen en Modo Sombra (Reposo, Arista 1, Vértice O) ---
f56 = figure('Visible', 'off', 'Color', 'w', 'Position', [30, 20, 1240, 860]);
tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Fila 1: Reposo en mesa
nexttile; hold on; grid on; box on;
plot(E_rep.t, E_rep.ang, '-',  'Color', [0.10, 0.12, 0.18], 'LineWidth', 1.6, 'DisplayName', 'IMU BNO085 (324 Hz)');
plot(E_rep.t, E_rep.obs, '--', 'Color', [0.00, 0.45, 0.78], 'LineWidth', 1.35, 'DisplayName', 'Observador Kalman (1 kHz)');
ylabel('Inclinación |\theta| [°]'); xlim([0, E_rep.t(end)]);
ylim([mean(E_rep.ang) - 0.5, mean(E_rep.ang) + 0.5]);
title('(a) Reposo sobre Mesa — Seguimiento de Actitud', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8.5);

nexttile; hold on; grid on; box on;
plot(E_rep.t, E_rep.ex,   '-', 'Color', [0.00, 0.45, 0.78], 'LineWidth', 1.0, 'DisplayName', 'e_x');
plot(E_rep.t, E_rep.ey,   '-', 'Color', [0.85, 0.35, 0.10], 'LineWidth', 1.0, 'DisplayName', 'e_y');
plot(E_rep.t, E_rep.etot, '-', 'Color', [0.15, 0.15, 0.15], 'LineWidth', 1.3, 'DisplayName', '||e||');
yline(0, 'k:', 'HandleVisibility', 'off');
ylabel('Error \theta_{obs} - \theta_{IMU} [°]'); xlim([0, E_rep.t(end)]); ylim([-0.35, 0.45]);
title(sprintf('(b) Residual en Reposo (RMSE_{HW} = 0.123° | CPU = %.1f \\mus)', E_rep.us_med), 'FontWeight', 'bold');
legend('Location', 'northeast', 'Orientation', 'horizontal', 'FontSize', 8.5);

% Fila 2: Arista 1 con perturbaciones
nexttile; hold on; grid on; box on;
plot(E_ari.t, E_ari.ax,   '-',  'Color', [0.10, 0.12, 0.18], 'LineWidth', 1.55, 'DisplayName', 'IMU \theta_x (332 Hz)');
plot(E_ari.t, E_ari.obsx, '--', 'Color', [0.00, 0.45, 0.78], 'LineWidth', 1.35, 'DisplayName', 'Observador \theta_{x,obs} (1 kHz)');
yline(0, 'k:', 'HandleVisibility', 'off');
ylabel('Ángulo \theta_x [°]'); xlim([0, E_ari.t(end)]);
title('(c) Equilibrio en Arista 1 con Perturbaciones — Seguimiento 1-DOF', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8.5);

nexttile; hold on; grid on; box on;
plot(E_ari.t, E_ari.ex, '-', 'Color', [0.00, 0.45, 0.78], 'LineWidth', 1.25, 'DisplayName', 'e_x = \theta_{x,obs} - \theta_{x,IMU}');
yline(0, 'k:', 'HandleVisibility', 'off');
ylabel('Error e_x [°]'); xlim([0, E_ari.t(end)]); ylim([-0.45, 0.45]);
title(sprintf('(d) Residual en Arista 1 (RMSE_{HW} = 0.188° | RMSE_{AC} = %.3f°)', E_ari.rmse_ac), 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8.5);

% Fila 3: Vértice O 3-DOF en modo sombra
nexttile; hold on; grid on; box on;
plot(E_ver.t, E_ver.ang, '-',  'Color', [0.10, 0.12, 0.18], 'LineWidth', 1.55, 'DisplayName', 'IMU |\theta| (335 Hz)');
plot(E_ver.t, E_ver.obs, '--', 'Color', [0.00, 0.45, 0.78], 'LineWidth', 1.35, 'DisplayName', 'Observador |\theta_{obs}| (1 kHz)');
ylabel('Inclinación |\theta| [°]'); xlabel('Tiempo [s]'); xlim([0, E_ver.t(end)]);
title('(e) Equilibrio 3-DOF en Vértice O con Impactos (Modo Sombra)', 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 8.5);

nexttile; hold on; grid on; box on;
plot(E_ver.t, E_ver.ex,   '-', 'Color', [0.00, 0.45, 0.78], 'LineWidth', 1.0, 'DisplayName', 'e_x');
plot(E_ver.t, E_ver.ey,   '-', 'Color', [0.85, 0.35, 0.10], 'LineWidth', 1.0, 'DisplayName', 'e_y');
plot(E_ver.t, E_ver.etot, '-', 'Color', [0.15, 0.15, 0.15], 'LineWidth', 1.3, 'DisplayName', '||e||');
yline(0, 'k:', 'HandleVisibility', 'off');
ylabel('Error [°]'); xlabel('Tiempo [s]'); xlim([0, E_ver.t(end)]); ylim([-0.40, 0.45]);
title(sprintf('(f) Residual en Vértice O (RMSE_{HW} = 0.172° | RMSE_{AC} = %.3f° | Pico = 0.244°)', E_ver.rmse_ac), 'FontWeight', 'bold');
legend('Location', 'northeast', 'Orientation', 'horizontal', 'FontSize', 8.5);

sgtitle('Validación Experimental OE3: Observador Dinámico Discreto (1 kHz) frente a Referencia Cinemática GY-BNO085 (>320 Hz)', ...
        'FontSize', 11.8, 'FontWeight', 'bold');
exportar_figura(f56, fullfile(out_dir, 'Fig5_6_OE3_contraste_modos'));
close(f56);

% --- C.2: Fig5_7 — Lazo Cerrado 3-DOF Gobernado por Observador Dinámico ('o') vs. IMU ---
qmaskO   = max(abs(E_obs.rpm), [], 2) < 40.0 & max(abs(E_obs.uq), [], 2) < 1.2;
satO_pct = 100 * mean(abs(E_obs.uq(:)) >= 7.95);
fprintf('--- [CAP. 5.5] MÉTRICAS LAZO CERRADO GOBERNADO POR OBSERVADOR (''o'') ---\n');
fprintf('  N=%d | Dur=%.2fs | IMU=%.1f Hz | CPU=%.2f us | Tilt reposo=%.3f° +- %.3f° | Pico=%.2f°\n', ...
        E_obs.N, E_obs.t(end), E_obs.hz_med, E_obs.us_med, mean(E_obs.ang(qmaskO)), std(E_obs.ang(qmaskO)), max(E_obs.ang));
fprintf('  RPM picos=[%.0f, %.0f, %.0f] | U_std reposo=[%.2f, %.2f, %.2f] V | Saturación |u|>=7.95V: %.2f%%\n\n', ...
        max(abs(E_obs.rpm)), std(E_obs.uq(qmaskO,1)), std(E_obs.uq(qmaskO,2)), std(E_obs.uq(qmaskO,3)), satO_pct);

f57 = figure('Visible', 'off', 'Color', 'w', 'Position', [30, 15, 1140, 990]);
tiledlayout(4, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Fila 1: Actitud 3D en lazo cerrado gobernado por el observador
nexttile([1, 2]); hold on; grid on; box on;
plot(E_obs.t, E_obs.obsx, '-',  'Color', [0.00, 0.45, 0.78], 'LineWidth', 1.15, 'DisplayName', '\theta_{x,obs} (Obs)');
plot(E_obs.t, E_obs.obsy, '-',  'Color', [0.88, 0.36, 0.10], 'LineWidth', 1.15, 'DisplayName', '\theta_{y,obs} (Obs)');
plot(E_obs.t, E_obs.ang,  '-',  'Color', [0.10, 0.12, 0.18], 'LineWidth', 1.65, 'DisplayName', '|\theta| IMU (Ref.)');
plot(E_obs.t, E_obs.obs,  '--', 'Color', [0.10, 0.62, 0.28], 'LineWidth', 1.45, 'DisplayName', '|\theta_{obs}| Observador (Ctrl)');
yline(0, 'k:', 'HandleVisibility', 'off');
ylabel('Ángulo [°]'); xlim([0, E_obs.t(end)]);
title(sprintf('(a) Lazo Cerrado 3-DOF Gobernado por Observador Dinámico (''o'') — RMSE_{HW} = 0.104° | Err Pico = 0.156° | Reposo = %.2f° \\pm %.2f°', ...
      mean(E_obs.ang(qmaskO)), std(E_obs.ang(qmaskO))), 'FontWeight', 'bold');
legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8.8);

% Fila 2: Velocidades de las 3 ruedas
nexttile([1, 2]); hold on; grid on; box on;
plot(E_obs.t, E_obs.rpm(:,1), '-', 'Color', [0.00, 0.35, 0.78], 'LineWidth', 1.4, 'DisplayName', 'Rueda 1 (M1)');
plot(E_obs.t, E_obs.rpm(:,2), '-', 'Color', [0.08, 0.58, 0.25], 'LineWidth', 1.4, 'DisplayName', 'Rueda 2 (M2)');
plot(E_obs.t, E_obs.rpm(:,3), '-', 'Color', [0.65, 0.20, 0.75], 'LineWidth', 1.4, 'DisplayName', 'Rueda 3 (M3)');
yline(0, 'k:', 'HandleVisibility', 'off');
ylabel('Velocidad [RPM]'); xlim([0, E_obs.t(end)]);
rpm_o_lim = ceil(max(abs(E_obs.rpm(:))) * 1.18 / 50) * 50;
ylim([-rpm_o_lim, rpm_o_lim]);
title(sprintf('(b) Rechazo de Impactos 3D bajo Observador: Velocidades Cooperativas (Picos: [%.0f, %.0f, %.0f] RPM)', ...
      max(abs(E_obs.rpm(:,1))), max(abs(E_obs.rpm(:,2))), max(abs(E_obs.rpm(:,3)))), 'FontWeight', 'bold');
legend('Location', 'northeast', 'Orientation', 'horizontal', 'FontSize', 8.8);

% Fila 3: Voltajes de control u_q
nexttile([1, 2]); hold on; grid on; box on;
plot(E_obs.t, E_obs.uq(:,1), '-', 'Color', [0.00, 0.35, 0.78, 0.85], 'LineWidth', 1.05, 'DisplayName', 'u_{q1}');
plot(E_obs.t, E_obs.uq(:,2), '-', 'Color', [0.08, 0.58, 0.25, 0.85], 'LineWidth', 1.05, 'DisplayName', 'u_{q2}');
plot(E_obs.t, E_obs.uq(:,3), '-', 'Color', [0.85, 0.22, 0.12, 0.85], 'LineWidth', 1.05, 'DisplayName', 'u_{q3}');
yline( 8.0, 'k--', '+8.0 V', 'LabelHorizontalAlignment', 'left', 'LabelVerticalAlignment', 'bottom', 'FontSize', 8.3, 'HandleVisibility', 'off');
yline(-8.0, 'k--', '-8.0 V', 'LabelHorizontalAlignment', 'left', 'LabelVerticalAlignment', 'top',    'FontSize', 8.3, 'HandleVisibility', 'off');
ylabel('Voltaje u_q [V]'); xlabel('Tiempo [s]'); xlim([0, E_obs.t(end)]); ylim([-9.6, 10.6]);
title(sprintf('(c) Esfuerzos de Control u_{q1..3}(t) en Lazo Cerrado con Observador (Reposo: %.2f V RMS | Saturación: %.2f%%)', ...
      mean([std(E_obs.uq(qmaskO,1)), std(E_obs.uq(qmaskO,2)), std(E_obs.uq(qmaskO,3))]), satO_pct), 'FontWeight', 'bold');
legend('Location', 'northeast', 'Orientation', 'horizontal', 'FontSize', 8.8);

% Fila 4: Conos de apuntamiento 2D lado a lado (IMU Nativa vs. Observador Dinámico)
lim_cmp = max(1.65, ceil(max(abs([E_ver.ax; E_ver.ay; E_obs.ax; E_obs.ay])) * 1.15 * 4) / 4);

nexttile; hold on; grid on; box on; axis equal;
plot(1.5*cos(ang_c),  1.5*sin(ang_c),  '--', 'Color', [0.75, 0.15, 0.12], 'LineWidth', 1.1, 'DisplayName', 'Cono 1.5°');
plot(0.5*cos(ang_c),  0.5*sin(ang_c),  ':',  'Color', [0.40, 0.55, 0.78], 'LineWidth', 1.0, 'HandleVisibility', 'off');
plot(0.25*cos(ang_c), 0.25*sin(ang_c), '-',  'Color', [0.10, 0.62, 0.28], 'LineWidth', 1.1, 'DisplayName', 'Cono 0.25°');
plot(E_ver.ax, E_ver.ay, '-', 'Color', [0.75, 0.75, 0.75], 'LineWidth', 0.7, 'HandleVisibility', 'off');
scatter(E_ver.ax, E_ver.ay, 14, E_ver.t, 'filled', 'MarkerFaceAlpha', 0.85, 'HandleVisibility', 'off');
plot(0, 0, 'k+', 'MarkerSize', 10, 'LineWidth', 1.8, 'DisplayName', 'Vértice O');
xlim([-lim_cmp, lim_cmp]); ylim([-lim_cmp, lim_cmp]);
xlabel('\theta_x [°]'); ylabel('\theta_y [°]');
title(sprintf('(d) Cono 2D: Control IMU Nativa (Reposo %.2f° \\pm %.2f°)', mean(E_ver.ang(qmaskV)), std(E_ver.ang(qmaskV))), 'FontWeight', 'bold');
legend('Location', 'eastoutside', 'FontSize', 8.2);

nexttile; hold on; grid on; box on; axis equal;
plot(1.5*cos(ang_c),  1.5*sin(ang_c),  '--', 'Color', [0.75, 0.15, 0.12], 'LineWidth', 1.1, 'DisplayName', 'Cono 1.5°');
plot(0.5*cos(ang_c),  0.5*sin(ang_c),  ':',  'Color', [0.40, 0.55, 0.78], 'LineWidth', 1.0, 'HandleVisibility', 'off');
plot(0.25*cos(ang_c), 0.25*sin(ang_c), '-',  'Color', [0.10, 0.62, 0.28], 'LineWidth', 1.1, 'DisplayName', 'Cono 0.25°');
plot(E_obs.ax, E_obs.ay, '-', 'Color', [0.75, 0.75, 0.75], 'LineWidth', 0.7, 'HandleVisibility', 'off');
scatter(E_obs.ax, E_obs.ay, 14, E_obs.t, 'filled', 'MarkerFaceAlpha', 0.85, 'HandleVisibility', 'off');
plot(0, 0, 'k+', 'MarkerSize', 10, 'LineWidth', 1.8, 'DisplayName', 'Vértice O');
xlim([-lim_cmp, lim_cmp]); ylim([-lim_cmp, lim_cmp]);
xlabel('\theta_x [°]'); ylabel('\theta_y [°]');
title(sprintf('(e) Cono 2D: Control Observador ''o'' (Reposo %.2f° \\pm %.2f°)', mean(E_obs.ang(qmaskO)), std(E_obs.ang(qmaskO))), 'FontWeight', 'bold');
legend('Location', 'eastoutside', 'FontSize', 8.2);

exportar_figura(f57, fullfile(out_dir, 'Fig5_7_OE3_lazo_cerrado_obs'));
close(f57);

fprintf('\n>>> TODAS LAS FIGURAS MATLAB EXPORTADAS EXITOSAMENTE EN: %s\n', out_dir);

%% ================= FUNCIONES AUXILIARES =================
function e = extraer_oe3(M, nombre)
    e.nombre   = nombre;
    e.N        = size(M, 1);
    e.t        = (M(:,1) - M(1,1)) / 1000.0;
    e.modo     = M(:,2);
    e.ang      = M(:,3);
    e.ax       = M(:,4);
    e.ay       = M(:,5);
    e.rpm      = M(:,6:8);
    e.uq       = M(:,9:11);
    e.obs      = M(:,12);
    e.obsx     = M(:,13);
    e.obsy     = M(:,14);
    e.w_imu    = M(:,15);
    e.w_obs    = M(:,16);
    e.hz_med   = mean(M(:,17));
    e.us_med   = mean(M(:,18));
    e.ctrl_obs = mean(M(:,19));
    e.ex       = e.obsx - e.ax;
    e.ey       = e.obsy - e.ay;
    e.etot     = hypot(e.ex, e.ey);
    e.rmse_tot = sqrt(mean(e.etot.^2));
    e.rmse_ac  = sqrt(mean((e.ex - mean(e.ex)).^2 + (e.ey - mean(e.ey)).^2));
    e.pico_err = max(e.etot);
end

function s = ternario_str(cond, a, b)
    if cond, s = a; else, s = b; end
end
function exportar_figura(fig_handle, base_path)
    exportgraphics(fig_handle, [base_path '.png'], 'Resolution', 300);
    exportgraphics(fig_handle, [base_path '.pdf'], 'ContentType', 'vector');
    [~, name] = fileparts(base_path);
    fprintf('Exportada: %s (.png @ 300 DPI + .pdf vectorial)\n', name);
end

function M = leer_csv_numerico(archivo, n_cols)
    if ~isfile(archivo)
        alt = fullfile('..', 'Datos_Experimentales', archivo);
        if isfile(alt)
            archivo = alt;
        end
    end
    fid = fopen(archivo, 'r');
    if fid == -1
        error('No se pudo abrir el archivo CSV: %s', archivo);
    end
    fmt = strjoin(repmat({'%f'}, 1, n_cols), ',');
    datos = [];
    while ~feof(fid)
        linea = fgetl(fid);
        if ~ischar(linea); continue; end
        vals = sscanf(strtrim(linea), fmt);
        if numel(vals) == n_cols
            datos(end+1, :) = vals'; %#ok<SAGROW>
        end
    end
    fclose(fid);
    if isempty(datos)
        error('No se encontraron filas numéricas válidas (%d columnas) en %s', n_cols, archivo);
    end
    M = datos;
end
