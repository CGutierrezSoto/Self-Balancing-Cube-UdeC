%% Parámetros Físicos e Inerciales del Banco de Pruebas Cubli 3-DOF
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional
%
% Salida:
%   p : Estructura con constantes geométricas, másicas, tensores de inercia
%       respecto al vértice de apoyo O y vector de estado en equilibrio vertical.

function p = parametros_cubo()
    % Constantes físicas y geométricas
    p.g = 9.81;                                 % Aceleración de gravedad [m/s^2]
    p.L = 0.15;                                 % Longitud de la arista del cubo [m]

    % Masas medidas del prototipo ensamblado (M = 0.920 kg)
    p.M_medida = 0.920;                         % Masa total medida en balanza [kg]
    p.m_motor  = 0.064;                         % Masa de cada motor BLDC GM3506 [kg]
    p.m_wheel  = 0.070;                         % Masa de cada rueda (PETG + tuercas M4) [kg]
    p.m_h      = p.M_medida - 3*p.m_motor - 3*p.m_wheel; % Chasis + electrónica = 0.518 kg
    p.M        = p.m_h + 3*p.m_motor + 3*p.m_wheel;      % Masa total del sistema [kg]

    % Centro de masa y momento estático respecto al vértice de apoyo O
    p.r_cm  = (p.L / 2) * [1; 1; 1];            % Posición del CoM en marco cuerpo F_B [m]
    p.m_vec = p.M * p.r_cm;                     % Vector de momento estático másico [kg*m]
    p.m0    = p.M * (p.L / 2);                  % Componente escalar del momento estático [kg*m]

    % Tensor de inercia polar de las tres ruedas de reacción
    R_ext         = 0.060;                      % Radio exterior de la rueda [m]
    p.J_w         = p.m_wheel * (R_ext^2);      % Inercia polar axial por rueda [kg*m^2]
    p.Theta_w     = p.J_w * eye(3);             % Tensor de inercia de las ruedas [kg*m^2]
    p.inv_Theta_w = inv(p.Theta_w);

    % Tensor de inercia efectivo del chasis respecto al pivote O (Teorema de Steiner)
    % Se descuenta Theta_w pues el giro axial relativo de las ruedas se modela explícitamente
    I_cm_diag     = (1/6) * p.M * p.L^2;
    I_steiner     = p.M * (norm(p.r_cm)^2 * eye(3) - (p.r_cm * p.r_cm'));
    I_total       = I_cm_diag * eye(3) + I_steiner;
    p.Theta_0     = I_total - p.Theta_w;
    p.inv_Theta_0 = inv(p.Theta_0);

    % Punto de equilibrio inestable sobre el vértice O
    p.g0     = -p.g / sqrt(3);
    p.g_eq   = p.g0 * [1; 1; 1];                % Gravedad proyectada en F_B [m/s^2]
    p.w_h_eq = [0; 0; 0];                       % Velocidad angular del chasis [rad/s]
    p.w_w_eq = [0; 0; 0];                       % Velocidad angular relativa ruedas [rad/s]
    p.T_eq   = [0; 0; 0];                       % Torques de control nominales [N*m]
    p.x_eq   = [p.g_eq; p.w_h_eq; p.w_w_eq];   % Vector de estado de equilibrio [9x1]
end
