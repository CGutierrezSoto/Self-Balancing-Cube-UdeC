%% Linealización Analítica en el Vértice O: Matrices Jacobianas (A, B), Polos y Controlabilidad
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional
%
% Entradas:
%   p            : Estructura de parámetros físicos (opcional; usa parametros_cubo())
%   mostrar_info : Bandera booleana para imprimir polos y rango de Kalman (default: true)
%
% Salidas:
%   A : Matriz de estados linealizada [9x9]
%   B : Matriz de entradas linealizada [9x3]

function [A, B] = linealizacion_cubo(p, mostrar_info)
    if nargin < 1 || isempty(p)
        p = parametros_cubo();
    end
    if nargin < 2
        mostrar_info = true;
    end

    % Matrices antisimétricas del producto cruz evaluadas en el equilibrio x_eq
    g1 = p.g_eq(1); g2 = p.g_eq(2); g3 = p.g_eq(3);
    g_skew = [  0, -g3,  g2;
               g3,   0, -g1;
              -g2,  g1,   0];

    m1 = p.m_vec(1); m2 = p.m_vec(2); m3 = p.m_vec(3);
    m_skew = [  0, -m3,  m2;
               m3,   0, -m1;
              -m2,  m1,   0];

    % Matriz de estados A (9x9)
    A = zeros(9, 9);
    A(1:3, 4:6) =  g_skew;
    A(4:6, 1:3) =  p.inv_Theta_0 * m_skew;
    A(7:9, 1:3) = -p.inv_Theta_0 * m_skew;

    % Matriz de entradas B (9x3)
    B = zeros(9, 3);
    B(4:6, 1:3) = -p.inv_Theta_0;
    B(7:9, 1:3) =  p.inv_Theta_w + p.inv_Theta_0;

    if mostrar_info
        polos = eig(A);
        fprintf('Polos del sistema en lazo abierto:\n');
        for i = 1:length(polos)
            if abs(imag(polos(i))) < 1e-6
                fprintf('  lambda_%d = %+8.4f\n', i, real(polos(i)));
            else
                fprintf('  lambda_%d = %+8.4f %+8.4fj\n', i, real(polos(i)), imag(polos(i)));
            end
        end

        rango_Co = rank(ctrb(A, B));
        fprintf('  Dimensión del espacio de estado: 9\n');
        fprintf('  Rango de la matriz de controlabilidad rank(Co): %d\n', rango_Co);
    end
end
