%% Verificación Numérica de la Linealización (Diferencias Finitas vs. Jacobianos Analíticos)
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional

clearvars; clc;

p = parametros_cubo();

% 1. Jacobianos analíticos obtenidos de la derivación Newton-Euler
[A_analitica, B_analitica] = linealizacion_cubo(p);

% 2. Jacobianos numéricos por diferencias finitas centrales sobre modelo_nolineal_cubo.m
n        = 9;
m        = 3;
A_taylor = zeros(n, n);
B_taylor = zeros(n, m);
h        = 1e-7;

for j = 1:n
    dx = zeros(n, 1);
    dx(j) = h;
    f_mas   = modelo_nolineal_cubo(0, p.x_eq + dx, p.T_eq, p);
    f_menos = modelo_nolineal_cubo(0, p.x_eq - dx, p.T_eq, p);
    A_taylor(:, j) = (f_mas - f_menos) / (2 * h);
end

for k = 1:m
    du = zeros(m, 1);
    du(k) = h;
    f_mas   = modelo_nolineal_cubo(0, p.x_eq, p.T_eq + du, p);
    f_menos = modelo_nolineal_cubo(0, p.x_eq, p.T_eq - du, p);
    B_taylor(:, k) = (f_mas - f_menos) / (2 * h);
end

% 3. Contraste cuantitativo del error máximo absoluto
error_A = max(abs(A_analitica(:) - A_taylor(:)));
error_B = max(abs(B_analitica(:) - B_taylor(:)));

fprintf('\n========================================================\n');
fprintf('  VALIDACIÓN DE LA LINEALIZACIÓN ANALÍTICA (TAYLOR)\n');
fprintf('========================================================\n');
fprintf('  Diferencia máxima en Matriz A: %.2e\n', error_A);
fprintf('  Diferencia máxima en Matriz B: %.2e\n', error_B);

if error_A < 1e-4 && error_B < 1e-4
    fprintf('  >> RESULTADO: Modelo analítico validado con precisión numérica <<\n');
else
    fprintf('  >> ALERTA: Existen discrepancias entre el modelo analítico y Taylor.\n');
end
