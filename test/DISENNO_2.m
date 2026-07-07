close all
clear all

% 1. Definir la Planta
G = tf([43160114.2478], [1  68670.8032  779703.7156]);

% 2. Definir Requisitos y Polos de la Planta
polos_planta = roots([1  68670.8032  779703.7156]);
z1 = abs(polos_planta(1)); % 24.5934
z2 = abs(polos_planta(2)); % 8.0166
Tes_deseado = 0.2; % Tiempo de estabilización deseado

% 3. Calcular Ganancias PID por Cancelación de Polos
Kd = 4 / (Tes_deseado * 11310);
Kp = Kd * (z1 + z2);
Ki = Kd * (z1 * z2);

fprintf('Ganancias PID calculadas manualmente:\n');
fprintf('Kp = %.4f\n', Kp);
fprintf('Ki = %.4f\n', Ki);
fprintf('Kd = %.4f\n', Kd);

% 4. Crear el controlador PID
C = pid(Kp, Ki, Kd);

% 5. Simular el Lazo Cerrado
T = feedback(C * G, 1);

% 6. Analizar la respuesta
figure;
step(T);
title('Respuesta del Lazo Cerrado (Diseño Manual por Cancelación)');
grid on;

info = stepinfo(T);
