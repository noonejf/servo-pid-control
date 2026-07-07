%% =========================================================================
%  SIMULACIÓN DEL CONTROLADOR DE POSICIÓN EN ESPACIO DE ESTADOS
%  Motor DC del XSpaceV2
%% =========================================================================
close all
clear all
clc

%% CARGAR PARÁMETROS DEL DISEÑO
% ¡¡¡IMPORTANTE!!! Debes ejecutar primero el script: diseno_control_posicion_EE.m
% O copiar aquí los valores que obtuviste

% PARÁMETROS DEL MOTOR
Km = 1515;      % Ganancia del motor
b = 11.28;      % Coeficiente de fricción

% SISTEMA EN TIEMPO CONTINUO
A_cont = [0    1;
          0   -b];
B_cont = [0; Km];
C_cont = [1  0];

% PARÁMETROS DE DISCRETIZACIÓN
T = 0.05;  % ¡¡¡MODIFICAR CON TU VALOR!!!

% SISTEMA DISCRETO (calcular con c2d)
sys_cont = ss(A_cont, B_cont, C_cont, 0);
sys_disc = c2d(sys_cont, T, 'zoh');
G = sys_disc.A;
H = sys_disc.B;
C_disc = sys_disc.C;

% GANANCIAS DEL CONTROLADOR
% ¡¡¡MODIFICAR CON TUS VALORES!!!
K1 = 0.005;  % Ganancia de posición (CAMBIAR)
K2 = 0.05;   % Ganancia de velocidad (CAMBIAR)
Kr = 1.0;    % Ganancia de referencia (CAMBIAR)
K = [K1, K2];

fprintf('========== SIMULACIÓN DEL SISTEMA ==========\n');
fprintf('Periodo de muestreo T = %.4f seg\n', T);
fprintf('Ganancias: K = [%.6f, %.6f]\n', K(1), K(2));
fprintf('Ganancia de referencia: Kr = %.6f\n\n', Kr);

%% CONFIGURACIÓN DE LA SIMULACIÓN
t_sim = 5;  % Tiempo de simulación [seg]
t = 0:T:t_sim;  % Vector de tiempo
N = length(t);  % Número de muestras

% Referencia (setpoint)
r = 100 * ones(1, N);  % Setpoint de 100 grados

% Inicialización de variables
x = zeros(2, N);  % Estados: [posición; velocidad]
u = zeros(1, N);  % Señal de control (voltaje)
y = zeros(1, N);  % Salida (posición medida)

% Condiciones iniciales
x(:, 1) = [0; 0];  % Empieza en reposo en 0 grados
y(1) = C_disc * x(:, 1);

%% SIMULACIÓN DEL SISTEMA EN LAZO CERRADO
fprintf('Simulando...\n');
for k = 1:N-1
    % Ley de control: u(k) = -K*x(k) + Kr*r(k)
    u(k) = -K * x(:, k) + Kr * r(k);
    
    % SATURACIÓN DE VOLTAJE (±3V)
    if u(k) > 3
        u(k) = 3;
    elseif u(k) < -3
        u(k) = -3;
    end
    
    % Ecuación de estado discreto: x(k+1) = G*x(k) + H*u(k)
    x(:, k+1) = G * x(:, k) + H * u(k);
    
    % Ecuación de salida: y(k) = C*x(k)
    y(k+1) = C_disc * x(:, k+1);
end

% Último valor de control
u(N) = -K * x(:, N) + Kr * r(N);
if u(N) > 3
    u(N) = 3;
elseif u(N) < -3
    u(N) = -3;
end

fprintf('Simulación completada.\n\n');

%% ANÁLISIS DE RESULTADOS
% Calcular métricas de desempeño
y_final = y(end);
error_ss = r(end) - y_final;

% Tiempo de establecimiento (criterio del 2%)
tol = 0.02 * r(end);
idx_settled = find(abs(y - r(1)) <= tol, 1, 'first');
if ~isempty(idx_settled)
    t_settled = t(idx_settled);
else
    t_settled = NaN;
end

% Sobreimpulso
y_max = max(y);
overshoot = (y_max - r(end)) / r(end) * 100;

% Voltaje máximo
u_max = max(abs(u));

fprintf('========== MÉTRICAS DE DESEMPEÑO ==========\n');
fprintf('Valor final de posición: %.2f grados\n', y_final);
fprintf('Error en estado estacionario: %.4f grados (%.2f%%)\n', error_ss, abs(error_ss)/r(end)*100);
fprintf('Sobreimpulso: %.2f%%\n', overshoot);
fprintf('Tiempo de establecimiento (2%%): %.3f seg\n', t_settled);
fprintf('Voltaje máximo aplicado: %.3f V\n', u_max);
fprintf('\n');

% Verificar requisitos
fprintf('========== VERIFICACIÓN DE REQUISITOS ==========\n');
if abs(overshoot) <= 10
    fprintf('✓ Sobreimpulso <= 10%% (%.2f%%)\n', overshoot);
else
    fprintf('✗ Sobreimpulso > 10%% (%.2f%%)\n', overshoot);
end

if u_max <= 3
    fprintf('✓ Voltaje <= 3V (%.3f V)\n', u_max);
else
    fprintf('✗ Voltaje > 3V (%.3f V)\n', u_max);
end

if abs(error_ss) <= 1
    fprintf('✓ Error en estado estacionario < 1 grado\n');
else
    fprintf('✗ Error en estado estacionario > 1 grado\n');
end
fprintf('\n');

%% GRÁFICAS
figure('Name', 'Resultados de la Simulación', 'Position', [100 100 1200 800]);

% Subplot 1: Posición vs Referencia
subplot(3,1,1);
plot(t, y, 'b-', 'LineWidth', 2);
hold on;
plot(t, r, 'r--', 'LineWidth', 1.5);
grid on;
xlabel('Tiempo [seg]');
ylabel('Posición [grados]');
title('Respuesta de Posición del Motor');
legend('Posición medida \theta(t)', 'Referencia r(t)', 'Location', 'southeast');
ylim([0 max(y)*1.1]);

% Subplot 2: Voltaje de control
subplot(3,1,2);
plot(t, u, 'g-', 'LineWidth', 2);
hold on;
plot([t(1) t(end)], [3 3], 'r--', 'LineWidth', 1);
plot([t(1) t(end)], [-3 -3], 'r--', 'LineWidth', 1);
grid on;
xlabel('Tiempo [seg]');
ylabel('Voltaje [V]');
title('Señal de Control (Voltaje al Motor)');
legend('Voltaje u(t)', 'Límites ±3V', 'Location', 'northeast');
ylim([-4 4]);

% Subplot 3: Error de seguimiento
subplot(3,1,3);
error = r - y;
plot(t, error, 'm-', 'LineWidth', 2);
grid on;
xlabel('Tiempo [seg]');
ylabel('Error [grados]');
title('Error de Seguimiento');
ylim([min(error)-5 max(error)+5]);

% Ajustar espaciado
set(gcf, 'Color', 'w');

fprintf('✓ Gráficas generadas exitosamente\n');
fprintf('\nSi los resultados no cumplen los requisitos:\n');
fprintf('1. Ajusta el tiempo de establecimiento deseado en el diseño\n');
fprintf('2. Reduce el sobreimpulso máximo permitido\n');
fprintf('3. Vuelve a ejecutar el script de diseño\n');
fprintf('4. Copia los nuevos valores de K y Kr aquí\n');