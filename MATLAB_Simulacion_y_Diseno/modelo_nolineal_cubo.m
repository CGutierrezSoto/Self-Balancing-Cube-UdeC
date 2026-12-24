%% Ecuaciones Diferenciales No Lineales de Newton-Euler (9 Estados, Libre de Singularidades)
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional
%
% Entradas:
%   t : Tiempo de simulación [s]
%   x : Vector de estado [9x1] = [g_B (3x1); omega_h (3x1); omega_w (3x1)]
%   u : Vector de torques electromagnéticos comandados [3x1] = [T1; T2; T3] [N*m]
%   p : Estructura de parámetros físicos generada por parametros_cubo()
%
% Salida:
%   dxdt : Derivada temporal del vector de estado [9x1]

function dxdt = modelo_nolineal_cubo(~, x, u, p)
    g_vec = x(1:3);  % Vector de gravedad proyectado en el marco del cuerpo F_B [m/s^2]
    w_h   = x(4:6);  % Velocidad angular del chasis respecto a F_I en F_B [rad/s]
    w_w   = x(7:9);  % Velocidad angular relativa de las tres ruedas [rad/s]
    T     = u;       % Vector de torques de reacción aplicados [N*m]

    % Momentos angulares (ruedas y sistema total respecto al vértice de apoyo O)
    p_ww = p.Theta_w * (w_h + w_w);
    p_wh = p.Theta_0 * w_h + p_ww;

    % Cinemática del vector de gravedad en F_B (libre de singularidades de Euler)
    dg_dt = -cross(w_h, g_vec);

    % Balance de torques sobre el pivote O (giroscópico + gravitatorio - control)
    torque_giroscopico = -cross(w_h, p_wh);
    torque_gravedad    =  cross(p.m_vec, g_vec);

    % Aceleraciones angulares acopladas del chasis y las tres ruedas de reacción
    dw_h_dt = p.inv_Theta_0 * (torque_giroscopico + torque_gravedad - T);
    dw_w_dt = p.inv_Theta_w * T - dw_h_dt;

    dxdt = [dg_dt; dw_h_dt; dw_w_dt];
end
