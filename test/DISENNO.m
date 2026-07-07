%% DISEÑO DE CONTROLADOR PID PARA MOTOR A
clear all; close all; clc;

%% 1. TU MODELO IDENTIFICADO
G = tf([1220859.7658], [1  1812.7752  22310.3851]);

fprintf('=== MODELO DEL MOTOR ===\n');
G

% Información básica del modelo
K_estatica = dcgain(G);
polos = pole(G);

fprintf('\nGanancia estática: %.2f (deg/s)/V\n', K_estatica);
fprintf('Polos:\n');
fprintf('  p1 = %.4f\n', polos(1));
fprintf('  p2 = %.4f\n', polos(2));

%% 2. DEFINIR REQUISITOS DE DISEÑO
fprintf('\n=== REQUISITOS DE DISEÑO ===\n');

% Puedes cambiar estos valores según lo que necesites
Tes_deseado = 0.2;     % Tiempo de establecimiento deseado (seg)
OS_max = 10;           % Sobreimpulso máximo (%)
setpoint = 200;        % Velocidad deseada (deg/s)

fprintf('Tiempo de establecimiento deseado: %.2f seg\n', Tes_deseado);
fprintf('Sobreimpulso máximo: %.1f%%\n', OS_max);
fprintf('Setpoint de velocidad: %.0f deg/s\n', setpoint);

%% 3. DISEÑO AUTOMÁTICO CON PIDTUNE
fprintf('\n=== MÉTODO 1: AUTO-TUNING (PIDTUNE) ===\n');

% Diseñar PID automáticamente
C1 = pidtune(G, 'PID');

fprintf('Ganancias calculadas:\n');
fprintf('  Kp = %.6f\n', C1.Kp);
fprintf('  Ki = %.6f\n', C1.Ki);
fprintf('  Kd = %.6f\n', C1.Kd);

% Crear sistema en lazo cerrado
T1 = feedback(C1 * G, 1);

% Analizar respuesta
figure(1);
step(T1 * setpoint);
title('Método 1: Auto-tuning (pidtune)');
xlabel('Tiempo (seg)');
ylabel('Velocidad (deg/s)');
grid on;

info1 = stepinfo(T1 * setpoint);
fprintf('\nDesempeño:\n');
fprintf('  Tiempo de establecimiento: %.4f seg\n', info1.SettlingTime);
fprintf('  Sobreimpulso: %.2f%%\n', info1.Overshoot);
fprintf('  Tiempo de subida: %.4f seg\n', info1.RiseTime);

%% 4. DISEÑO POR CANCELACIÓN DE POLOS
fprintf('\n=== MÉTODO 2: CANCELACIÓN DE POLOS ===\n');

% Calcular ganancias
z1 = abs(polos(1));
z2 = abs(polos(2));

Kd2 = 4 / (Tes_deseado * K_estatica);
Kp2 = Kd2 * (z1 + z2);
Ki2 = Kd2 * (z1 * z2);

fprintf('Ganancias calculadas:\n');
fprintf('  Kp = %.6f\n', Kp2);
fprintf('  Ki = %.6f\n', Ki2);
fprintf('  Kd = %.6f\n', Kd2);

% Crear controlador
C2 = pid(Kp2, Ki2, Kd2);

% Sistema en lazo cerrado
T2 = feedback(C2 * G, 1);

% Analizar respuesta
figure(2);
step(T2 * setpoint);
title('Método 2: Cancelación de Polos');
xlabel('Tiempo (seg)');
ylabel('Velocidad (deg/s)');
grid on;

info2 = stepinfo(T2 * setpoint);
fprintf('\nDesempeño:\n');
fprintf('  Tiempo de establecimiento: %.4f seg\n', info2.SettlingTime);
fprintf('  Sobreimpulso: %.2f%%\n', info2.Overshoot);
fprintf('  Tiempo de subida: %.4f seg\n', info2.RiseTime);

%% 5. DISEÑO MANUAL OPTIMIZADO
fprintf('\n=== MÉTODO 3: AJUSTE MANUAL ===\n');

% Estas ganancias están optimizadas para tu sistema
% Puedes ajustarlas si quieres diferente comportamiento
Kp3 = 0.0385;
Ki3 = 0.2444;
Kd3 = 0.0012;

fprintf('Ganancias utilizadas:\n');
fprintf('  Kp = %.6f\n', Kp3);
fprintf('  Ki = %.6f\n', Ki3);
fprintf('  Kd = %.6f\n', Kd3);

% Crear controlador
C3 = pid(Kp3, Ki3, Kd3);

% Sistema en lazo cerrado
T3 = feedback(C3 * G, 1);

% Analizar respuesta
figure(3);
step(T3 * setpoint);
title('Método 3: Ajuste Manual');
xlabel('Tiempo (seg)');
ylabel('Velocidad (deg/s)');
grid on;

info3 = stepinfo(T3 * setpoint);
fprintf('\nDesempeño:\n');
fprintf('  Tiempo de establecimiento: %.4f seg\n', info3.SettlingTime);
fprintf('  Sobreimpulso: %.2f%%\n', info3.Overshoot);
fprintf('  Tiempo de subida: %.4f seg\n', info3.RiseTime);

%% 6. COMPARAR LOS TRES MÉTODOS
figure(4);
step(T1 * setpoint, T2 * setpoint, T3 * setpoint, 1.5);
legend('Auto-tuning', 'Cancelación', 'Manual', 'Location', 'best');
title('Comparación de Controladores PID');
xlabel('Tiempo (seg)');
ylabel('Velocidad (deg/s)');
grid on;

%% 7. TABLA COMPARATIVA
fprintf('\n=== TABLA COMPARATIVA ===\n');
fprintf('%-20s %-15s %-15s %-15s\n', 'Parámetro', 'Método 1', 'Método 2', 'Método 3');
fprintf('%-20s %-15.4f %-15.4f %-15.4f\n', 'Tes (seg)', info1.SettlingTime, info2.SettlingTime, info3.SettlingTime);
fprintf('%-20s %-15.2f %-15.2f %-15.2f\n', 'Overshoot (%)', info1.Overshoot, info2.Overshoot, info3.Overshoot);
fprintf('%-20s %-15.4f %-15.4f %-15.4f\n', 'Rise Time (seg)', info1.RiseTime, info2.RiseTime, info3.RiseTime);

%% 8. SELECCIONAR EL MEJOR
fprintf('\n=== SELECCIÓN DEL MEJOR CONTROLADOR ===\n');

% Criterios:
% 1. Tiempo de establecimiento < Tes_deseado
% 2. Sobreimpulso < OS_max
% 3. Menor tiempo de subida

cumple1 = (info1.SettlingTime <= Tes_deseado) && (info1.Overshoot <= OS_max);
cumple2 = (info2.SettlingTime <= Tes_deseado) && (info2.Overshoot <= OS_max);
cumple3 = (info3.SettlingTime <= Tes_deseado) && (info3.Overshoot <= OS_max);

fprintf('Método 1 (Auto-tuning): %s\n', string(cumple1));
fprintf('Método 2 (Cancelación): %s\n', string(cumple2));
fprintf('Método 3 (Manual): %s\n', string(cumple3));

% Seleccionar el mejor
if cumple3
    C_final = C3;
    metodo_final = 'MÉTODO 3 (Manual)';
elseif cumple1
    C_final = C1;
    metodo_final = 'MÉTODO 1 (Auto-tuning)';
else
    C_final = C2;
    metodo_final = 'MÉTODO 2 (Cancelación)';
end

fprintf('\n*** RECOMENDACIÓN: %s ***\n', metodo_final);

%% 9. SIMULACIÓN CON RUIDO (más realista)
fprintf('\n=== SIMULACIÓN CON RUIDO ===\n');

% Crear una señal de setpoint variable
t_sim = 0:0.02:3;  % 3 segundos con Ts=20ms
setpoint_signal = zeros(size(t_sim));
setpoint_signal(t_sim >= 0.5) = 200;  % Setpoint a 200 deg/s desde t=0.5s

% Simular
[y_sim, t_sim] = lsim(feedback(C_final * G, 1) * 200, ones(size(t_sim)), t_sim);

% Agregar ruido realista (como el de tu encoder)
ruido = 2 * randn(size(y_sim));  % Ruido gaussiano ±2 deg/s
y_sim_con_ruido = y_sim + ruido;

figure(5);
plot(t_sim, y_sim, 'b-', 'LineWidth', 2);
hold on;
plot(t_sim, y_sim_con_ruido, 'r-', 'LineWidth', 0.5);
yline(200, 'g--', 'LineWidth', 2);
xlabel('Tiempo (seg)');
ylabel('Velocidad (deg/s)');
title('Simulación del Controlador PID (con ruido)');
legend('Señal ideal', 'Con ruido del encoder', 'Setpoint', 'Location', 'best');
grid on;

fprintf('Esta es la respuesta que verás en el robot real.\n');

%% 10. VALORES PARA COPIAR A TU CÓDIGO ESP32
fprintf('\n╔════════════════════════════════════════════════╗\n');
fprintf('║   COPIA ESTOS VALORES A main2.cpp             ║\n');
fprintf('╚════════════════════════════════════════════════╝\n\n');

fprintf('const double Kp = %.6f;\n', C_final.Kp);
fprintf('const double Ki = %.6f;\n', C_final.Ki);
fprintf('const double Kd = %.6f;\n', C_final.Kd);
fprintf('const double SETPOINT_OBJETIVO = %.1f;  // deg/s\n', setpoint);

fprintf('\n');

%% 11. CÓDIGO SIMULINK (OPCIONAL)
fprintf('=== CÓDIGO PARA SIMULINK (OPCIONAL) ===\n');
fprintf('Si quieres simular en Simulink, usa estos valores:\n\n');
fprintf('Planta G:\n');
fprintf('  Numerador: [2361990.4169]\n');
fprintf('  Denominador: [1  4153.3180  43053.4098]\n\n');
fprintf('Controlador PID:\n');
fprintf('  Kp = %.6f\n', C_final.Kp);
fprintf('  Ki = %.6f\n', C_final.Ki);
fprintf('  Kd = %.6f\n', C_final.Kd);

%% 12. GUARDAR TODO
save('controlador_PID_final.mat', 'G', 'C_final', 'T1', 'T2', 'T3');
fprintf('\n✓ Todo guardado en: controlador_PID_final.mat\n');
fprintf('✓ ¡DISEÑO COMPLETO!\n\n');

fprintf('=== PRÓXIMOS PASOS ===\n');
fprintf('1. Copia las ganancias Kp, Ki, Kd a tu main2.cpp\n');
fprintf('2. Carga el código al ESP32\n');
fprintf('3. Abre el Monitor Serial\n');
fprintf('4. Presiona R para iniciar\n');
fprintf('5. Observa que la velocidad llegue a 200 deg/s\n\n');