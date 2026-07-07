close all; clear all; clc;

%% ===== USAR MODELO DE 1ER ORDEN (MÁS REALISTA) =====
G = tf([522.1], [1  11.26]);

fprintf('=== MODELO DE LA PLANTA ===\n');
G

%% ===== ANÁLISIS DE LA PLANTA =====
K_planta = dcgain(G);
tau = 1/11.26;
fprintf('Ganancia K = %.2f (deg/s)/V\n', K_planta);
fprintf('Constante de tiempo τ = %.4f seg\n', tau);
fprintf('Tiempo de establecimiento ≈ %.4f seg\n', 3*tau);

%% ===== DISEÑO PID POR ZIEGLER-NICHOLS (Método del Relay) =====
% Para sistema de 1er orden: G(s) = K/(τs + 1)
% Fórmulas de Ziegler-Nichols para PI:

Tes_deseado = 0.2; % Tiempo de establecimiento deseado

% Método simplificado para 1er orden
Kp = 0.9 * tau / (K_planta * Tes_deseado);
Ki = Kp / (3 * tau);
Kd = 0; % Comenzar sin derivativo

fprintf('\n=== GANANCIAS PID (Ziegler-Nichols) ===\n');
fprintf('Kp = %.4f\n', Kp);
fprintf('Ki = %.4f\n', Ki);
fprintf('Kd = %.4f\n', Kd);

%% ===== CREAR CONTROLADOR Y SIMULAR =====
C = pid(Kp, Ki, Kd);
T = feedback(C * G, 1);

% Respuesta al escalón
figure(1);
step(T, 2);
grid on;
title('Respuesta del Sistema con PID (Ziegler-Nichols)');
ylabel('Velocidad (deg/s)');
xlabel('Tiempo (s)');

% Información de la respuesta
info = stepinfo(T);
fprintf('\n=== ANÁLISIS DEL LAZO CERRADO ===\n');
fprintf('Tiempo de establecimiento: %.4f seg\n', info.SettlingTime);
fprintf('Sobrepaso: %.2f%%\n', info.Overshoot);
fprintf('Tiempo de subida: %.4f seg\n', info.RiseTime);

%% ===== AJUSTE FINO (OPCIONAL) =====
% Si hay mucho sobrepaso, reducir Kp
% Si es muy lento, aumentar Kp
% Si hay error en estado estacionario, aumentar Ki

fprintf('\n=== COPIAR ESTAS GANANCIAS AL ARDUINO ===\n');
fprintf('const double Kp = %.4f;\n', Kp);
fprintf('const double Ki = %.4f;\n', Ki);
fprintf('const double Kd = %.4f;\n', Kd);

%% ===== PROBAR CON SETPOINT DE 200 deg/s =====
figure(2);
step(T * 200, 2);
grid on;
title('Respuesta con Setpoint = 200 deg/s');
ylabel('Velocidad (deg/s)');
xlabel('Tiempo (s)');
yline(200, 'r--', 'Setpoint');