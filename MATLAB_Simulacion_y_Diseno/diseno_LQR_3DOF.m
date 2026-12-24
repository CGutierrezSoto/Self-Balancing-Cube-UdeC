%% Diseño LQI 3-DOF (Vértice O) y Análisis de Robustez para el Cubli Real (M = 0.920 kg)
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional
%
% Descripción:
%   1) Carga parametros_cubo.m (M = 0.920 kg) y los parámetros electromecánicos
%      efectivos identificados en hardware (Jw_eff = 1.95e-4 kg m^2, g_tau = 0.0155 N m/V).
%   2) Por simetría cúbica respecto a la diagonal [1;1;1], la dinámica de inclinación
%      sobre el vértice se desacopla en dos canales idénticos ortogonales a la vertical
%      (ejes p1 y p2 en Balance_3DOF_Cubli.ino).
%   3) Calcula la referencia LQI ideal mediante lqr() y evalúa la robustez de los
%      perfiles definitivos del firmware ('s', 'b', 'r') incorporando:
%        - Retardo efectivo de la IMU GY-BNO085 (polo de 125 rad/s)
%        - Filtro de velocidad de rueda del encoder AS5048A (200 Hz, alpha = 0.25)
%        - Comparación entre filtro derivativo preliminar de 1 polo (alpha = 0.65)
%          vs. arquitectura definitiva: Notch amortiguado 30 Hz + 2 polos (alpha = 0.24)
%   4) Ejecuta simulación no lineal con vibración estructural de 3 rotores (30-80 Hz)
%      y exporta Figuras_Informe_v3/Fig5_5_sim_LQI_3DOF_filtro.{png,pdf}.
%
% Conversión al firmware (Balance_3DOF_Cubli.ino, modo VERTICE):
%   u_vec = K1*theta_vec[deg] + K2*w_perp + K3*ww_perp + K4*int(ww_perp); u_i = u_vec . a_i

clearvars; clc; close all;

%% 1. PARÁMETROS FÍSICOS E IDENTIFICACIÓN ELECTROMECÁNICA
p = parametros_cubo();
g         = p.g;
Jw_eff    = 1.95e-4;                    % [kg m^2] inercia polar efectiva rotor GM3506 + rueda PETG
g_tau_nom = 0.0155;                     % [N m/V] ganancia par/voltaje SimpleFOC u_q identificada
g_tau_rng = [0.0098, 0.0125, 0.0155];   % Rango de robustez ante variación de tensión/carga
c_m_eff   = 9.193e-4;                   % [N m s/rad] amortiguamiento electromecánico efectivo
Ke_ef     = c_m_eff / g_tau_nom;        % [V/(rad/s)] constante equivalente para modelo_canal
V_max     = 8.00;                       % [V] límite lineal SVPWM a 13.86 V (13.86/sqrt(3))

% Canal de inclinación en el VÉRTICE O (v horizontal perpendicular a [1;1;1])
v_h = [1; -0.5; -0.5] / norm([1; -0.5; -0.5]);
J_v = v_h' * p.Theta_0 * v_h;                 % 1.872e-2 kg m^2
l_v = norm(p.r_cm);                           % 0.1299 m

% Canal de inclinación en ARISTA (referencia comparativa)
J_e = [1 0 0] * p.Theta_0 * [1; 0; 0];        % 1.355e-2 kg m^2
l_e = norm(p.r_cm - [p.r_cm(1); 0; 0]);       % 0.1061 m

fprintf('=========================================================================\n');
fprintf('  DISEÑO LQI 3-DOF (VÉRTICE O) — CUBLI REAL (M = %.3f kg | V_max = %.2f V)\n', p.M, V_max);
fprintf('=========================================================================\n');
fprintf('  J_tilt vértice = %.4e kg m^2 | l_cm = %.1f mm | polo inestable = %.2f rad/s\n', ...
        J_v, 1000*l_v, sqrt(p.M*g*l_v/J_v));
fprintf('  J_tilt arista  = %.4e kg m^2 | l_cm = %.1f mm | polo inestable = %.2f rad/s\n', ...
        J_e, 1000*l_e, sqrt(p.M*g*l_e/J_e));
fprintf('  Aumento de inercia vértice/arista = %.0f %% | torque gravitatorio = %.0f %%\n\n', ...
        100*(J_v/J_e - 1), 100*(l_v/l_e - 1));

%% 2. MODELO LINEAL POR CANAL (ENTRADA u_q [V]) Y REFERENCIA LQI IDEAL
[A4, B4] = modelo_canal(p.M, g, l_v, J_v, Jw_eff, g_tau_nom, Ke_ef);
fprintf('Rango de controlabilidad (canal 4 estados): %d / 4\n\n', rank(ctrb(A4, B4)));

Q          = diag([1500, 4, 0.0018, 0.0005]);
R_perfiles = [3.0, 1.0, 0.4];
nombres    = {'Suave', 'Equilibrado', 'Rígido'};
fprintf('--- LQI IDEAL DE REFERENCIA (lqr, sensores sin vibración ni retardo) ---\n');
for i = 1:3
    K = lqr(A4, B4, Q, R_perfiles(i));
    fprintf('  %-12s R=%.1f -> K1=%5.2f V/deg | K2=%5.2f V/(rad/s) | K3=%.4f | K4=%.4f\n', ...
            nombres{i}, R_perfiles(i), K(1)*pi/180, K(2), -K(3), -K(4));
end
fprintf(['  Nota: en hardware real, la vibración estructural de 3 rotores (30-80 Hz)\n' ...
         '  en el giróscopo exige la cascada Notch 30 Hz + 2 polos (alpha = 0.24)\n' ...
         '  para suprimir el chattering en +-8.0 V sin perder rigidez estacionaria.\n\n']);

%% 3. COMPARACIÓN DE ARQUITECTURA PRELIMINAR vs. PERFILES DEFINITIVOS DEL FIRMWARE
G = struct( ...
    'nombre', {'Preliminar 1-polo (8.10/31.0)', 'Suave ''s'' (8.20/25.0)', ...
               'Equilibrado ''b'' (8.90/28.5)', 'Rígido ''r'' (9.50/31.0)'}, ...
    'K',      {[8.10, 31.0, 0.2300, 0.0316], [8.20, 25.0, 0.1750, 0.0160], ...
               [8.90, 28.5, 0.2050, 0.0200], [9.50, 31.0, 0.2350, 0.0240]}, ...
    'filt2',  {false, true, true, true});

fprintf('--- ANÁLISIS DE ROBUSTEZ (retardo IMU + filtros derivativos), zeta_min / max Re ---\n');
fprintf('  %-30s', 'Perfil');
fprintf('| g_tau=%.4f        ', g_tau_rng); fprintf('\n');
for j = 1:numel(G)
    fprintf('  %-30s', G(j).nombre);
    for gt = g_tau_rng
        ev  = polos_extendidos(G(j).K, G(j).filt2, p.M, g, l_v, J_v, Jw_eff, gt, c_m_eff/gt);
        osc = ev(imag(ev) > 0.3);
        if isempty(osc), zmin = 1; else, zmin = min(-real(osc) ./ abs(osc)); end
        fprintf('| z=%.2f Re=%+6.2f  ', zmin, max(real(ev)));
    end
    fprintf('\n');
end
fprintf('\n');

%% 4. SIMULACIÓN NO LINEAL DEL CANAL CON VIBRACIÓN DE 3 RUEDAS (30-80 Hz)
cfg.t_fin   = 10.0;
cfg.dt      = 0.001;
cfg.th0     = 1.2;
cfg.offset  = 0.7;
cfg.t_golpe = 5.0;
cfg.golpe   = 0.35;
cfg.V_max   = V_max;
cfg.gt      = g_tau_nom;

res = cell(1, numel(G));
fprintf('--- SIMULACIÓN NO LINEAL (10 s, impacto 0.35 rad/s en t = 5.0 s, vibración 30-80 Hz) ---\n');
for j = 1:numel(G)
    res{j} = sim_canal(G(j), p.M, g, l_v, J_v, Jw_eff, Ke_ef, cfg);
    fprintf('  %-30s | %-8s | |theta| med = %.2f° | |u| p95 = %.2f V | sat = %4.1f %%\n', ...
            G(j).nombre, ternario(res{j}.cayo, 'CAYÓ', 'ESTABLE'), res{j}.th_med, res{j}.u95, res{j}.sat);
end

fprintf('\n--- BLOQUE VALIDADO EN Balance_3DOF_Cubli.ino (aplicarGananciasPerfil, VERTICE) ---\n');
for j = 2:4
    fprintf('  %-28s -> K1_ang=%.2ff; K2_gyro=%.1ff; K3_rueda=%.4ff; K4_trim=%.4ff;\n', ...
            G(j).nombre, G(j).K(1), G(j).K(2), G(j).K(3), G(j).K(4));
end

%% 5. EXPORTACIÓN DE FIGURA VECTORIAL Y ALTA RESOLUCIÓN
out_dir = fullfile(fileparts(mfilename('fullpath')), 'Figuras_Informe_v3');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

fig = figure('Name', 'LQI 3-DOF Vértice: Preliminar 1-polo vs. Notch 30 Hz + 2 polos', ...
             'Color', 'w', 'Position', [60, 40, 1080, 780], 'Visible', 'off');
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

colores = [0.85, 0.20, 0.15;   % Preliminar 1-polo (rojo)
           0.00, 0.45, 0.74;   % Suave 's' (azul)
           0.10, 0.58, 0.28;   % Equilibrado 'b' (verde)
           0.55, 0.22, 0.72];  % Rígido 'r' (morado)

nexttile; hold on; grid on; box on;
for j = 1:numel(G)
    lw = ternario(j == 3, 1.8, 1.25);
    plot(res{j}.t, res{j}.th, 'Color', colores(j,:), 'LineWidth', lw, 'DisplayName', G(j).nombre);
end
yline(cfg.offset, 'k:', 'LineWidth', 1.0, 'DisplayName', sprintf('CoM real (+%.1f°)', cfg.offset));
xline(cfg.t_golpe, 'k--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
ylabel('\theta canal [°]'); xlim([0, cfg.t_fin]);
title('(a) Inclinación sobre el Vértice O ante Perturbación Impulsiva (t = 5.0 s)', 'FontWeight', 'bold');
legend('Location', 'northeast', 'NumColumns', 2, 'FontSize', 8.5);

nexttile; hold on; grid on; box on;
for j = 1:numel(G)
    lw = ternario(j == 1, 0.85, 1.25);
    plot(res{j}.t, res{j}.u, 'Color', [colores(j,:), ternario(j == 1, 0.60, 0.95)], ...
         'LineWidth', lw, 'DisplayName', G(j).nombre);
end
yline( V_max, 'k--', '+8.0 V', 'LabelHorizontalAlignment', 'left', 'FontSize', 8.5, 'HandleVisibility', 'off');
yline(-V_max, 'k--', '-8.0 V', 'LabelHorizontalAlignment', 'left', 'FontSize', 8.5, 'HandleVisibility', 'off');
xline(cfg.t_golpe, 'k--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
ylabel('Voltaje u_q [V]'); xlim([0, cfg.t_fin]); ylim([-9.2, 9.2]);
title('(b) Esfuerzo de Control u_q(t): Supresión del Chattering Derivativo (Notch 30 Hz + 2 Polos)', 'FontWeight', 'bold');

nexttile; hold on; grid on; box on;
for j = 1:numel(G)
    lw = ternario(j == 3, 1.7, 1.25);
    plot(res{j}.t, res{j}.rpm, 'Color', colores(j,:), 'LineWidth', lw, 'DisplayName', G(j).nombre);
end
yline(0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
xline(cfg.t_golpe, 'k--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
ylabel('Rueda equiv. [RPM]'); xlabel('Tiempo [s]'); xlim([0, cfg.t_fin]);
title('(c) Velocidad de Rueda Equivalente y Desaturación Integral (K_4)', 'FontWeight', 'bold');

png_path = fullfile(out_dir, 'Fig5_5_sim_LQI_3DOF_filtro.png');
pdf_path = fullfile(out_dir, 'Fig5_5_sim_LQI_3DOF_filtro.pdf');
exportgraphics(fig, png_path, 'Resolution', 300);
exportgraphics(fig, pdf_path, 'ContentType', 'vector');
close(fig);
fprintf('\nFiguras exportadas:\n  %s\n  %s\n', png_path, pdf_path);

%% ================= FUNCIONES LOCALES =================
function [A, B] = modelo_canal(M, g, l, J, Jw, gt, Ke)
    % x = [theta; theta_dot; Omega_w; int(Omega_w)] ; convención de diseno_LQR_1DOF.m
    cm  = gt * Ke;
    a21 = M * g * l / J;
    A = [0,   1, 0,                 0;
         a21, 0, -cm/J,             0;
         a21, 0, -cm*(1/Jw + 1/J),  0;
         0,   0, 1,                 0];
    B = [0; gt/J; gt*(1/Jw + 1/J); 0];
end

function ev = polos_extendidos(Kf, filt2, M, g, l, J, Jw, gt, Ke)
    % Incluye dinámica de filtro de rueda (200 Hz), retardo IMU (125 rad/s)
    % y rama derivativa: 1 polo (alpha=0.65) vs. Notch 30 Hz + 2 polos (alpha=0.24)
    [A4, B4] = modelo_canal(M, g, l, J, Jw, gt, Ke);
    pw = -log(0.75) / 0.005;   % filtro velocidad rueda (200 Hz, alpha 0.25)
    pd = 125.0;                % retardo efectivo BNO085

    if ~filt2
        pg = -log(0.35) / 0.001;
        n  = 8;
        A  = zeros(n); B = zeros(n, 1);
        A(1:4,1:4) = A4; B(1:4) = B4;
        A(4,:) = 0; A(4,5) = 1;
        A(5,3) = pw; A(5,5) = -pw;
        A(6,1) = pd; A(6,6) = -pd;
        A(7,2) = pd; A(7,7) = -pd;
        A(8,7) = pg; A(8,8) = -pg;
        K = zeros(1, n);
        K(6) = Kf(1) * 180 / pi; K(5) = -Kf(3); K(4) = -Kf(4); K(8) = Kf(2);
    else
        % Cascada continua equivalente: Notch 30 Hz (zz=0.20, zp=0.90) + 2 polos (alpha=0.24)
        % H_notch(s) = 1 + 2*(zz - zp)*w0*s / (s^2 + 2*zp*w0*s + w0^2)
        w0 = 2 * pi * 30.0;
        zz = 0.20;
        zp = 0.90;
        pg = -log(1.0 - 0.24) / 0.001;
        % Estados: [th thd Om intOm Om_f th_m g_d n1 n2 g1 g2] (n = 11)
        n = 11;
        A = zeros(n); B = zeros(n, 1);
        A(1:4,1:4) = A4; B(1:4) = B4;
        A(4,:) = 0; A(4,5) = 1;
        A(5,3) = pw; A(5,5) = -pw;
        A(6,1) = pd; A(6,6) = -pd;
        A(7,2) = pd; A(7,7) = -pd;
        % Estado Notch: n1_dot = n2; n2_dot = -w0^2*n1 - 2*zp*w0*n2 + g_d
        % Salida Notch: y_n = g_d + 2*(zz - zp)*w0*n2
        A(8,9)  = 1;
        A(9,8)  = -w0^2;
        A(9,9)  = -2 * zp * w0;
        A(9,7)  = 1;
        % 2 polos en cascada alimentados por y_n
        A(10,7)  = pg;
        A(10,9)  = pg * 2 * (zz - zp) * w0;
        A(10,10) = -pg;
        A(11,10) = pg;
        A(11,11) = -pg;

        K = zeros(1, n);
        K(6)  = Kf(1) * 180 / pi;
        K(5)  = -Kf(3);
        K(4)  = -Kf(4);
        K(11) = Kf(2);
    end
    ev = eig(A - B * K);
end

function r = sim_canal(Gj, M, g, l, J, Jw, Ke, cfg)
    rng(3);
    dt  = cfg.dt; N = round(cfg.t_fin / dt); t = (0:N-1)' * dt;
    cm  = cfg.gt * Ke; off = deg2rad(cfg.offset);
    th  = deg2rad(cfg.th0); thd = 0; Om = 0;
    buf_th = th * ones(6, 1); buf_w = zeros(6, 1);
    st_n   = zeros(4, 1);
    g1 = 0; g2 = 0; Omf = 0; intOm = 0; th_m = th; w_m = 0;
    if Gj.filt2, a = 0.24; else, a = 0.65; end

    b0 =  0.8877614; b1 = -1.6810730; b2 = 0.8236250;
    a1 = -1.6810730; a2 =  0.7113864;

    th_h = nan(N, 1); u_h = nan(N, 1); rpm_h = nan(N, 1); r.cayo = false;
    for k = 1:N
        if k == round(cfg.t_golpe / dt), thd = thd + cfg.golpe; end
        if mod(k - 1, 3) == 0
            vib  = 0.14*sin(2*pi*30*k*dt) + 0.16*sin(2*pi*50*k*dt) + 0.12*sin(2*pi*80*k*dt);
            th_m = buf_th(1) + deg2rad(0.02) * randn;
            w_m  = buf_w(1) + vib + 0.02 * randn;
        end
        if mod(k - 1, 5) == 0
            Omf = 0.75 * Omf + 0.25 * (Om + 0.25 * randn);
        end

        if Gj.filt2
            wn   = b0*w_m + b1*st_n(1) + b2*st_n(2) - a1*st_n(3) - a2*st_n(4);
            st_n = [w_m; st_n(1); wn; st_n(3)];
            g1   = a * wn + (1 - a) * g1;
            g2   = a * g1 + (1 - a) * g2;
            wf   = g2;
        else
            g1 = a * w_m + (1 - a) * g1;
            wf = g1;
        end

        thd_deg = rad2deg(th_m);
        if abs(thd_deg) < 7 && abs(wf) < 0.55
            intOm = intOm + max(min(Omf, 20.0), -20.0) * dt;
        end
        u = -(Gj.K(1) * thd_deg + Gj.K(2) * wf) + Gj.K(3) * Omf + Gj.K(4) * intOm;
        u = max(min(u, cfg.V_max), -cfg.V_max);

        th_h(k) = rad2deg(th); u_h(k) = u; rpm_h(k) = Om * 60 / (2*pi);
        if abs(rad2deg(th)) > 12, r.cayo = true; break; end

        tau  = cfg.gt * u - cm * Om;
        grav = M * g * l * sin(th - off) / J;
        thdd = grav + tau / J;
        Omd  = tau / Jw + thdd;
        thd  = thd + thdd * dt; th = th + thd * dt; Om = Om + Omd * dt;
        buf_th = [buf_th(2:end); th]; buf_w = [buf_w(2:end); thd];
    end
    r.t = t; r.th = th_h; r.u = u_h; r.rpm = rpm_h;
    v = ~isnan(u_h) & t > 1.5;
    if ~any(v), r.th_med = NaN; r.u95 = NaN; r.sat = NaN; return; end
    r.th_med = mean(abs(th_h(v) - cfg.offset));
    ua       = sort(abs(u_h(v)));
    r.u95    = ua(max(1, round(0.95 * numel(ua))));
    r.sat    = 100 * mean(abs(u_h(v)) >= cfg.V_max - 0.05);
end

function s = ternario(c, a, b), if c, s = a; else, s = b; end, end
