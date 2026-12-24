%% Post-Procesamiento y Gráfica Experimental 1-DOF desde CSV (Teensy 4.1, Comando 'm')
%
% Memoria de Título — Ingeniería Civil Aeroespacial, Universidad de Concepción
% Banco de Pruebas Físico ADCS basado en un Péndulo Invertido Tridimensional
%
% Modos de uso automático:
%   A) Comparación de los 3 perfiles ('s', 'b', 'r'):
%      Si existen en esta carpeta 'datos_1DOF_s.csv', 'datos_1DOF_b.csv' y/o
%      'datos_1DOF_r.csv', abre una ventana idéntica de 4 subplots para cada modo
%      disponible e imprime una tabla comparativa lista para el informe.
%   B) Prueba individual:
%      Si no existen los archivos '_s/_b/_r', grafica 'datos_1DOF.csv'.

clearvars -except archivo_csv_override;
clc; close all;

%% 1. DETECCIÓN AUTOMÁTICA DE ARCHIVOS CSV A GRAFICAR
lista_ensayos = {}; % Cada fila: {archivo_csv, etiqueta_titulo}

if exist('archivo_csv_override', 'var') && ~isempty(archivo_csv_override)
    lista_ensayos = {archivo_csv_override, sprintf('Ensayo Experimental 1-DOF (%s)', archivo_csv_override)};
else
    candidatos_modos = {
        'datos_1DOF_s.csv', 'Ensayo 1-DOF — Modo Suave (''s'')';
        'datos_1DOF_b.csv', 'Ensayo 1-DOF — Modo Equilibrado (''b'')';
        'datos_1DOF_r.csv', 'Ensayo 1-DOF — Modo Rígido (''r'')';
    };
    for idx_c = 1:size(candidatos_modos, 1)
        ruta_local = candidatos_modos{idx_c, 1};
        ruta_datos = fullfile('..', 'Datos_Experimentales', ruta_local);
        if isfile(ruta_local)
            lista_ensayos(end + 1, :) = {ruta_local, candidatos_modos{idx_c, 2}}; %#ok<SAGROW>
        elseif isfile(ruta_datos)
            lista_ensayos(end + 1, :) = {ruta_datos, candidatos_modos{idx_c, 2}}; %#ok<SAGROW>
        end
    end

    if isempty(lista_ensayos)
        archivo_default = 'datos_1DOF.csv';
        if ~isfile(archivo_default)
            fprintf('\n[AVISO] No se encontró "%s" ni archivos por modo ("datos_1DOF_s/b/r.csv").\n', archivo_default);
            fprintf('Para generar tus gráficas experimentales:\n');
            fprintf('  1. En el Monitor Serie de Arduino IDE, envía el comando ''m'' (modo CSV 50 Hz).\n');
            fprintf('  2. Realiza tu prueba y guarda los datos en "datos_1DOF.csv" (o _s, _b, _r).\n');
            fprintf('  3. Presiona "Run" en MATLAB.\n\n');
            return;
        end
        lista_ensayos = {archivo_default, 'Ensayo Experimental 1-DOF'};
    end
end

%% 2. PROCESAMIENTO Y GENERACIÓN DE VENTANAS (1 VENTANA POR ENSAYO)
resumen = struct('archivo', {}, 'etiqueta', {}, 'N', {}, 'dur_s', {}, 'fs_hz', {}, ...
                 'theta_com', {}, 'rms_din', {}, 'rms_bruto', {}, 'pico_din', {}, ...
                 'pico_bruto', {}, 'pico_rpm', {}, 'media_rpm', {}, 'pico_uq', {}, 'pico_tau', {});

for k = 1:size(lista_ensayos, 1)
    archivo_k  = lista_ensayos{k, 1};
    etiqueta_k = lista_ensayos{k, 2};
    resumen(k) = graficar_un_ensayo(archivo_k, etiqueta_k, k);
end

%% 3. TABLA COMPARATIVA EN CONSOLA (CUANDO HAY 2 O MÁS MODOS)
if numel(resumen) >= 2
    fprintf('=========================================================================================================\n');
    fprintf('  TABLA COMPARATIVA DE MODOS EXPERIMENTALES 1-DOF\n');
    fprintf('=========================================================================================================\n');
    fprintf('  %-20s | %7s | %9s | %9s | %9s | %9s | %8s | %8s\n', ...
            'Archivo', 'CoM [°]', 'RMS din.', 'RMS bruto', 'Pico CoM', 'RPM pico', 'Uq pico', 'Tau pico');
    fprintf('  %s\n', repmat('-', 1, 99));
    for k = 1:numel(resumen)
        r = resumen(k);
        fprintf('  %-20s | %+6.2f° | %8.2f° | %8.2f° | %8.2f° | %8.1f | %6.2f V | %5.1f mNm\n', ...
                r.archivo, r.theta_com, r.rms_din, r.rms_bruto, r.pico_din, r.pico_rpm, r.pico_uq, r.pico_tau);
    end
    fprintf('=========================================================================================================\n\n');
end

%% ================= FUNCIÓN LOCAL DE LECTURA Y GRÁFICA =================
function info = graficar_un_ensayo(archivo_csv, etiqueta, idx_ventana)
    fid = fopen(archivo_csv, 'r');
    if fid == -1
        error('No se pudo abrir el archivo: %s', archivo_csv);
    end

    datos = [];
    lineas_ignoradas = 0;

    while ~feof(fid)
        linea = fgetl(fid);
        if ~ischar(linea)
            continue;
        end
        linea_trim = strtrim(linea);
        if isempty(linea_trim)
            continue;
        end

        vals = sscanf(linea_trim, '%f,%f,%f,%f,%f,%f');
        if numel(vals) == 6
            datos(end + 1, :) = vals'; %#ok<SAGROW>
        else
            lineas_ignoradas = lineas_ignoradas + 1;
        end
    end
    fclose(fid);

    if isempty(datos)
        error('El archivo "%s" no contiene filas CSV válidas con 6 columnas numéricas.', archivo_csv);
    end

    % Columnas impresas por Balance_1DOF_LQR.ino:
    %   t_ms, theta_deg, omega_rads, vel_rueda_rpm, u_q_V, tau_est_mNm
    t_ms          = datos(:, 1);
    theta_deg     = datos(:, 2);
    omega_rads    = datos(:, 3);
    vel_rueda_rpm = datos(:, 4);
    u_q_V         = datos(:, 5);
    tau_est_mNm   = datos(:, 6);

    t_s = (t_ms - t_ms(1)) / 1000.0;
    dt_vec = diff(t_s);
    dt_validos = dt_vec(dt_vec > 0);
    if isempty(dt_validos)
        fs_hz = NaN;
    else
        fs_hz = 1.0 / mean(dt_validos);
    end

    % Métricas separando el sesgo fijo de tara manual ('z') vs. oscilación real (CoM)
    theta_com  = mean(theta_deg);
    rms_din    = sqrt(mean((theta_deg - theta_com) .^ 2));
    rms_bruto  = sqrt(mean(theta_deg .^ 2));
    pico_din   = max(abs(theta_deg - theta_com));
    pico_bruto = max(abs(theta_deg));
    pico_rpm   = max(abs(vel_rueda_rpm));
    media_rpm  = mean(vel_rueda_rpm);
    pico_uq    = max(abs(u_q_V));
    pico_tau   = max(abs(tau_est_mNm));

    fprintf('=====================================================================\n');
    fprintf('  RESULTADOS EXPERIMENTALES 1-DOF: %s\n', archivo_csv);
    fprintf('=====================================================================\n');
    fprintf('  Muestras CSV válidas : %d (líneas ignoradas: %d)\n', size(datos, 1), lineas_ignoradas);
    fprintf('  Duración registrada  : %.2f s (frecuencia media: %.1f Hz)\n', t_s(end), fs_hz);
    fprintf('  CoM real (0° físico) : %+.2f° (offset fijo de la tara manual ''z'')\n', theta_com);
    fprintf('  Ángulo RMS dinámico  : %.2f° RMS (oscilación respecto al CoM real)\n', rms_din);
    fprintf('  Ángulo RMS bruto     : %.2f° RMS (medido respecto a 0.00° manual)\n', rms_bruto);
    fprintf('  Ángulo Pico          : %.2f° desde CoM real  |  %.2f° bruto absoluto\n', pico_din, pico_bruto);
    fprintf('  Velocidad rueda      : %.1f RPM pico  (media: %+.1f RPM)\n', pico_rpm, media_rpm);
    fprintf('  Control pico         : %.2f V  (torque estimado: %.1f mNm)\n', pico_uq, pico_tau);
    fprintf('=====================================================================\n\n');

    % Gráficos sincronizados (4 subplots)
    V_sat = 7.0; % Límite lineal SpaceVectorPWM @ 12V en Balance_1DOF_LQR.ino
    offset_px = 35 * (idx_ventana - 1);

    figure('Name', sprintf('%s (%s)', etiqueta, archivo_csv), ...
           'Color', 'w', 'Position', [60 + offset_px, max(20, 60 - offset_px), 1180, 860]);

    % --- Subplot 1: Ángulo del péndulo + CoM real + Tara manual ---
    ax1 = subplot(4, 1, 1); hold on; grid on;
    if t_s(end) > 0
        patch([0, t_s(end), t_s(end), 0], ...
              [theta_com - 1, theta_com - 1, theta_com + 1, theta_com + 1], ...
              [0.88, 0.96, 0.88], 'EdgeColor', 'none', 'FaceAlpha', 0.50, ...
              'DisplayName', sprintf('Banda \\pm1° sobre CoM (%+.2f°)', theta_com));
    end
    plot(t_s, theta_deg, 'Color', [0.08, 0.40, 0.78], 'LineWidth', 1.7, ...
         'DisplayName', '\theta experimental');
    yline(theta_com, '--', 'Color', [0.85, 0.33, 0.10], 'LineWidth', 1.5, ...
          'DisplayName', sprintf('CoM real / 0° físico (%+.2f°)', theta_com));
    yline(0, 'k:', 'LineWidth', 1.1, 'DisplayName', 'Tara manual ''z'' (0.00°)');
    ylabel('Ángulo \theta [°]');
    title(sprintf('%s (%d muestras @ %.1f Hz | CoM = %+.2f° | \\theta_{RMS,din} = %.2f° | \\theta_{RMS,bruto} = %.2f°)', ...
          etiqueta, size(datos, 1), fs_hz, theta_com, rms_din, rms_bruto), 'FontWeight', 'bold');
    legend('Location', 'NorthEast');

    % --- Subplot 2: Velocidad angular del péndulo ---
    ax2 = subplot(4, 1, 2); hold on; grid on;
    plot(t_s, omega_rads, 'Color', [0.10, 0.60, 0.28], 'LineWidth', 1.5, 'DisplayName', '\omega_{filt}');
    yline(0, 'k:', 'HandleVisibility', 'off');
    ylabel('\omega [rad/s]');
    title('Velocidad Angular Proyectada del Péndulo (IMU BNO085)', 'FontWeight', 'bold');

    % --- Subplot 3: Velocidad de la rueda de reacción ---
    ax3 = subplot(4, 1, 3); hold on; grid on;
    plot(t_s, vel_rueda_rpm, 'Color', [0.55, 0.20, 0.75], 'LineWidth', 1.6, 'DisplayName', 'Rueda [RPM]');
    yline(0, 'k:', 'HandleVisibility', 'off');
    ylabel('Rueda [RPM]');
    title('Velocidad de la Rueda de Reacción (AS5048A PWM)', 'FontWeight', 'bold');

    % --- Subplot 4: Voltaje de control u_q ---
    ax4 = subplot(4, 1, 4); hold on; grid on;
    plot(t_s, u_q_V, 'Color', [0.85, 0.25, 0.12], 'LineWidth', 1.4, 'DisplayName', 'u_q [V]');
    yline( V_sat, 'k--', sprintf('+%.1f V (SpaceVectorPWM)', V_sat), 'LabelVerticalAlignment', 'bottom');
    yline(-V_sat, 'k--', sprintf('-%.1f V', V_sat), 'HandleVisibility', 'off');
    ylabel('Voltaje u_q [V]'); xlabel('Tiempo [s]');
    title(sprintf('Esfuerzo de Control u_q(t) (Pico torque estimado: %.1f mNm)', pico_tau), 'FontWeight', 'bold');
    ylim([-V_sat * 1.18, V_sat * 1.18]);

    linkaxes([ax1, ax2, ax3, ax4], 'x');
    if t_s(end) > 0
        xlim([0, t_s(end)]);
    end

    info.archivo    = archivo_csv;
    info.etiqueta   = etiqueta;
    info.N          = size(datos, 1);
    info.dur_s      = t_s(end);
    info.fs_hz      = fs_hz;
    info.theta_com  = theta_com;
    info.rms_din    = rms_din;
    info.rms_bruto  = rms_bruto;
    info.pico_din   = pico_din;
    info.pico_bruto = pico_bruto;
    info.pico_rpm   = pico_rpm;
    info.media_rpm  = media_rpm;
    info.pico_uq    = pico_uq;
    info.pico_tau   = pico_tau;
end
