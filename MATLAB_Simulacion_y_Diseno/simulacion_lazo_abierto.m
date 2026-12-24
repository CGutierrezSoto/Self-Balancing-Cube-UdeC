%% Simulación Dinámica en Lazo Abierto: Modelo No Lineal vs. Linealizado (ode45)
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional

clearvars; clc; close all;

p = parametros_cubo();
[A, B] = linealizacion_cubo(p);

u_cero = [0; 0; 0]; % Sin acción de control (T = 0)

% Perturbación inicial exacta de 0.5 deg alrededor de un eje horizontal perpendicular a [1;1;1]
eje_pert   = [1; 2; -3] / norm([1; 2; -3]);
theta_pert = deg2rad(0.5);
K_eje      = [  0,           -eje_pert(3),  eje_pert(2);
                eje_pert(3),  0,           -eje_pert(1);
               -eje_pert(2),  eje_pert(1),  0];
R_pert     = eye(3) + sin(theta_pert)*K_eje + (1 - cos(theta_pert))*(K_eje^2);

g_inicial   = R_pert * p.g_eq;
x0_nolineal = [g_inicial; p.w_h_eq; p.w_w_eq];
delta_x0    = x0_nolineal - p.x_eq;
opciones    = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);

%% 1. SIMULACIÓN DE CAÍDA Y COMPARACIÓN LINEAL vs. NO LINEAL (0 a 0.75 s)
t_span_caida = [0, 0.75];
[t_nl,  x_nl]        = ode45(@(t, x)  modelo_nolineal_cubo(t, x, u_cero, p), t_span_caida, x0_nolineal, opciones);
[t_lin, delta_x_lin] = ode45(@(t, dx) A * dx + B * u_cero,                  t_span_caida, delta_x0,    opciones);
x_lin = delta_x_lin + repmat(p.x_eq', length(t_lin), 1);

ang_nl  = zeros(length(t_nl), 1);
for i = 1:length(t_nl)
    ang_nl(i) = rad2deg(acos(max(min(dot(x_nl(i, 1:3), p.g_eq) / (p.g^2), 1), -1)));
end

ang_lin = zeros(length(t_lin), 1);
for i = 1:length(t_lin)
    gv = x_lin(i, 1:3)';
    ang_lin(i) = rad2deg(acos(max(min(dot(gv, p.g_eq) / (norm(gv) * p.g), 1), -1)));
end

figure('Name', 'Comparación Lazo Abierto: No Lineal vs. Linealizado', 'Color', 'w', 'Position', [80, 80, 900, 650]);
subplot(2, 1, 1); hold on; grid on;
plot(t_nl,  ang_nl,  'b-',  'LineWidth', 2.2, 'DisplayName', 'Modelo no lineal (Newton-Euler)');
plot(t_lin, ang_lin, 'r--', 'LineWidth', 1.8, 'DisplayName', 'Modelo linealizado (A, B)');
yline(54.74, 'k:', 'LineWidth', 1.2, 'DisplayName', 'Impacto geométrico con la mesa (54.7°)');
title('Evolución temporal de la inclinación del cubo \theta(t)', 'FontSize', 12, 'FontWeight', 'bold');
xlabel('Tiempo [s]'); ylabel('Inclinación respecto a la vertical [°]');
legend('Location', 'northwest'); ylim([0, 75]); xlim(t_span_caida);

subplot(2, 1, 2); hold on; grid on;
plot(t_nl,  x_nl(:, 4),        'r-',  'LineWidth', 1.8, 'DisplayName', '\omega_1 (No lineal)');
plot(t_lin, delta_x_lin(:, 4), 'r--', 'LineWidth', 1.3, 'DisplayName', '\omega_1 (Linealizado)');
plot(t_nl,  x_nl(:, 5),        'g-',  'LineWidth', 1.8, 'DisplayName', '\omega_2 (No lineal)');
plot(t_lin, delta_x_lin(:, 5), 'g--', 'LineWidth', 1.3, 'DisplayName', '\omega_2 (Linealizado)');
plot(t_nl,  x_nl(:, 6),        'b-',  'LineWidth', 1.8, 'DisplayName', '\omega_3 (No lineal)');
plot(t_lin, delta_x_lin(:, 6), 'b--', 'LineWidth', 1.3, 'DisplayName', '\omega_3 (Linealizado)');
title('Velocidades angulares del cubo \omega_h en el marco del cuerpo', 'FontSize', 12, 'FontWeight', 'bold');
xlabel('Tiempo [s]'); ylabel('Velocidad angular [rad/s]');
legend('Location', 'southwest', 'NumColumns', 3); xlim(t_span_caida);

%% 2. OSCILACIÓN PENDULAR LIBRE (10 s SIN RESTRICCIÓN DE MESA)
[t_10, x_10] = ode45(@(t, x) modelo_nolineal_cubo(t, x, u_cero, p), [0, 10], x0_nolineal, opciones);
ang_10 = zeros(length(t_10), 1);
for i = 1:length(t_10)
    ang_10(i) = rad2deg(acos(max(min(dot(x_10(i, 1:3), p.g_eq) / (p.g^2), 1), -1)));
end

figure('Name', 'Oscilación Pendular Libre en Lazo Abierto (10 s)', 'Color', 'w', 'Position', [150, 100, 900, 600]);
subplot(2, 1, 1); hold on; grid on;
plot(t_10, ang_10, 'b-', 'LineWidth', 1.8);
yline(180,   'k--', 'Equilibrio inferior colgante (180°)');
yline(54.74, 'r:',  'Ángulo de choque con la mesa (54.7°)');
title('Oscilación pendular 3D del modelo no lineal sin restricción de mesa (10 s)', 'FontWeight', 'bold');
xlabel('Tiempo [s]'); ylabel('Inclinación \theta(t) [°]'); ylim([0, 190]);

subplot(2, 1, 2); hold on; grid on;
plot(t_10, x_10(:, 4), 'r-', 'LineWidth', 1.5, 'DisplayName', '\omega_1');
plot(t_10, x_10(:, 5), 'g-', 'LineWidth', 1.5, 'DisplayName', '\omega_2');
plot(t_10, x_10(:, 6), 'b-', 'LineWidth', 1.5, 'DisplayName', '\omega_3');
title('Velocidades angulares del cuerpo \omega_h durante la oscilación libre (10 s)', 'FontWeight', 'bold');
xlabel('Tiempo [s]'); ylabel('Velocidad angular [rad/s]');
legend('Location', 'northeast');
