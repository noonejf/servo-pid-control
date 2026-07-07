
close all; clear all; clc;

%% ============= DATOS DEL MOTOR (del Laboratorio 1) =============
% Función de transferencia: G(s) = K/(s + a)
% IMPORTANTE: Reemplaza estos valores con TUS resultados del Lab 1
K_motor = 195;        % Ganancia [rad/s/V]
a_motor = 3.515;         % Polo [1/s]

G_motor = tf(K_motor, [1, a_motor]);

fprintf('========== DISEÑO DE CONTROL EN CASCADA ==========\n');
fprintf('Modelo del motor: G(s) = %.1f / (s + %.2f)\n\n', K_motor, a_motor);

%% ============= ESPECIFICACIONES GLOBALES =============
Tes_global = 3;         % Tiempo de establecimiento ≤ 3 seg
Mp_global = 0.10;       % Sobreimpulso ≤ 10%

fprintf('Especificaciones globales:\n');
fprintf('  Tes ≤ %.1f s\n', Tes_global);
fprintf('  Mp  ≤ %.0f%%\n\n', Mp_global*100);

%% ============= DISEÑO DEL LAZO INTERNO (Velocidad) =============
fprintf('--- PASO 1: DISEÑO DEL CONTROLADOR INTERNO ---\n');

% Especificaciones del lazo interno (más rápido que el global)
% Regla: 3-5 veces más rápido que el lazo externo
Tes_int = 0.7;          % Tiempo de establecimiento interno
Mp_int = 0.10;          % Sobreimpulso interno

% Cálculo de polos deseados
zeta_int = sqrt((log(Mp_int))^2 / (pi^2 + (log(Mp_int))^2));
wn_int = 4 / (zeta_int * Tes_int);
sigma_int = zeta_int * wn_int;
wd_int = wn_int * sqrt(1 - zeta_int^2);

s_int_1 = -sigma_int + wd_int*1i;
s_int_2 = -sigma_int - wd_int*1i;

fprintf('Polos deseados:\n');
fprintf('  s1 = %.4f + %.4fj\n', real(s_int_1), imag(s_int_1));
fprintf('  s2 = %.4f - %.4fj\n\n', real(s_int_1), imag(s_int_1));

% Ubicación del cero del PI (cancelación parcial)
s_zero_int = -1.5 * sigma_int;
Ti_int = -1 / s_zero_int;

fprintf('Cero del PI interno: %.4f\n', s_zero_int);
fprintf('Ti_int = %.4f s\n\n', Ti_int);

% Controlador PI interno
Gc_int = tf([Ti_int, 1], [Ti_int, 0]);

% Lazo abierto interno
Gol_int = Gc_int * G_motor;

% Gráfica del lugar geométrico de raíces
figure(1);
rlocus(Gol_int);
hold on;
plot([-sigma_int, -sigma_int], [wd_int, -wd_int], 'r*', 'MarkerSize', 15, 'LineWidth', 2);
grid on;
title('Lugar Geométrico de Raíces - Lazo Interno');
xlabel('Parte Real'); ylabel('Parte Imaginaria');
xlim([-35, 1]); ylim([-9, 9]);
legend('LGR', 'Polos Deseados');

% Encontrar Kp usando rlocfind o manualmente
fprintf('Buscando Kp_int óptimo...\n');
% Opción 1: Buscar manualmente
[Kp_int, polos_int] = rlocfind(Gol_int, s_int_1);

% Opción 2: Valor específico si ya lo calculaste
% Kp_int = 0.0113;  % Descomentar si ya tienes el valor

fprintf('Kp_int seleccionado = %.6f\n\n', Kp_int);

% Sistema en lazo cerrado interno
Glc_int = feedback(Kp_int * Gol_int, 1);

% Verificar especificaciones
info_int = stepinfo(Glc_int);

fprintf('Resultados del lazo interno:\n');
fprintf('  Tes = %.4f s (objetivo: ≤ %.2f s) ', info_int.SettlingTime, Tes_int);
if info_int.SettlingTime <= Tes_int
    fprintf('✅\n');
else
    fprintf('❌\n');
end

fprintf('  Mp  = %.2f%% (objetivo: ≤ %.0f%%) ', info_int.Overshoot, Mp_int*100);
if info_int.Overshoot <= Mp_int*100
    fprintf('✅\n\n');
else
    fprintf('❌\n\n');
end

% Gráfica de respuesta al escalón
figure(2);
step(Glc_int);
grid on;
title('Respuesta al Escalón - Lazo Interno (Velocidad)');
xlabel('Tiempo [s]'); ylabel('Velocidad [rad/s]');

% Cálculo del periodo de muestreo interno
Tr_int = info_int.RiseTime;
T_int = Tr_int / 10;  % 10 muestras durante el tiempo de subida
T_int = round(T_int, 3);  % Redondear a milisegundos

fprintf('Periodo de muestreo interno:\n');
fprintf('  T_int = %.3f s = %.0f ms\n\n', T_int, T_int*1000);

%% ============= DISEÑO DEL LAZO EXTERNO (Posición) =============
fprintf('--- PASO 2: DISEÑO DEL CONTROLADOR EXTERNO ---\n');

% El lazo externo ve: [Lazo interno cerrado] + [Integrador]
Integrador = tf(1, [1, 0]);
G_pos = Glc_int * Integrador;

% Especificaciones del lazo externo
Tes_ext = 2.0;          % Tiempo de establecimiento externo
Mp_ext = 0.05;          % Sobreimpulso externo (más conservador)

% Cálculo de polos deseados
zeta_ext = sqrt((log(Mp_ext))^2 / (pi^2 + (log(Mp_ext))^2));
wn_ext = 4 / (zeta_ext * Tes_ext);
sigma_ext = zeta_ext * wn_ext;
wd_ext = wn_ext * sqrt(1 - zeta_ext^2);

s_ext_1 = -sigma_ext + wd_ext*1i;
s_ext_2 = -sigma_ext - wd_ext*1i;

fprintf('Polos deseados:\n');
fprintf('  s1 = %.4f + %.4fj\n', real(s_ext_1), imag(s_ext_1));
fprintf('  s2 = %.4f - %.4fj\n\n', real(s_ext_1), imag(s_ext_1));

% PI externo (solo proporcional, porque G_pos ya tiene integrador)
% Controlador: Kp_ext (sin parte integral adicional)

% Lazo abierto externo
Gol_ext = G_pos;

% Gráfica del lugar geométrico de raíces
figure(3);
rlocus(Gol_ext);
hold on;
plot([-sigma_ext, -sigma_ext], [wd_ext, -wd_ext], 'r*', 'MarkerSize', 15, 'LineWidth', 2);
grid on;
title('Lugar Geométrico de Raíces - Lazo Externo');
xlabel('Parte Real'); ylabel('Parte Imaginaria');
legend('LGR', 'Polos Deseados');

% Encontrar Kp_ext
fprintf('Buscando Kp_ext óptimo...\n');
[Kp_ext, polos_ext] = rlocfind(Gol_ext, s_ext_1);

% O usar valor específico
% Kp_ext = 1.6763;  % Descomentar si ya lo tienes

fprintf('Kp_ext seleccionado = %.6f\n\n', Kp_ext);

% Sistema completo en lazo cerrado
Glc_completo = feedback(Kp_ext * Gol_ext, 1);

% Verificar especificaciones GLOBALES
info_completo = stepinfo(Glc_completo);

fprintf('Resultados del sistema completo:\n');
fprintf('  Tes = %.4f s (objetivo: ≤ %.1f s) ', info_completo.SettlingTime, Tes_global);
if info_completo.SettlingTime <= Tes_global
    fprintf('✅\n');
else
    fprintf('❌\n');
end

fprintf('  Mp  = %.2f%% (objetivo: ≤ %.0f%%) ', info_completo.Overshoot, Mp_global*100);
if info_completo.Overshoot <= Mp_global*100
    fprintf('✅\n\n');
else
    fprintf('❌\n\n');
end

% Gráfica de respuesta al escalón
figure(4);
step(Glc_completo);
grid on;
title('Respuesta al Escalón - Sistema Completo en Cascada');
xlabel('Tiempo [s]'); ylabel('Posición [rad]');

% Cálculo del periodo de muestreo externo
Tr_ext = info_completo.RiseTime;
T_ext = Tr_ext / 10;
T_ext = round(T_ext, 3);

fprintf('Periodo de muestreo externo:\n');
fprintf('  T_ext = %.3f s = %.0f ms\n\n', T_ext, T_ext*1000);

%% ============= RESUMEN FINAL =============
fprintf('\n========== PARÁMETROS PARA IMPLEMENTACIÓN ==========\n\n');

fprintf('LAZO INTERNO (Control de Velocidad):\n');
fprintf('  Kp_int = %.6f\n', Kp_int);
fprintf('  Ti_int = %.6f s\n', Ti_int);
fprintf('  Ki_int = %.6f (Kp/Ti)\n', Kp_int/Ti_int);
fprintf('  T_int  = %.3f s = %.0f ms\n\n', T_int, T_int*1000);

fprintf('LAZO EXTERNO (Control de Posición):\n');
fprintf('  Kp_ext = %.6f\n', Kp_ext);
fprintf('  T_ext  = %.3f s = %.0f ms\n\n', T_ext, T_ext*1000);

% Guardar parámetros
save('parametros_cascada.mat', 'Kp_int', 'Ti_int', 'T_int', 'Kp_ext', 'T_ext');
fprintf('✅ Parámetros guardados en: parametros_cascada.mat\n');