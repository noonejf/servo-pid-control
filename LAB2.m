%% ===== DISEÑO PID CORREGIDO CON LÍMITE DE VOLTAJE =====
close all; clear all;

%% MODELO DEL SISTEMA Y ESPECIFICACIONES
K_motor = 195;
tau_motor = 3.515;
G_motor = tf(K_motor, [1, tau_motor, 0]);

Tes_max = 4;
Mp_max = 0.40;
VOLTAJE_LIMITE = 3.0;  

%% CÁLCULO DE POLOS DESEADOS
zeta_deseado = sqrt((log(Mp_max))^2 / (pi^2 + (log(Mp_max))^2));
wn_deseado = 4 / (zeta_deseado * Tes_max);

sigma_d = zeta_deseado * wn_deseado;
wd_d = wn_deseado * sqrt(1 - zeta_deseado^2);

fprintf('=== POLOS DOMINANTES DESEADOS ===\n');
fprintf('s1,s2 = %.3f ± %.3fj\n', -sigma_d, wd_d);

%% DISEÑO DEL PID (Igual que antes)
s_zero_D = -8 * sigma_d;
Td = -1 / s_zero_D;

s_zero_I = -sigma_d / 1;
Ti = -1 / s_zero_I;

num_pid = [Ti*Td, Ti, 1];
den_pid = [Ti, 0];
Gc_pid = tf(num_pid, den_pid);
G_lazo_abierto = G_motor * Gc_pid;

%% BÚSQUEDA ITERATIVA DE Kp PARA CUMPLIR VOLTAJE
fprintf('\n=== BUSCANDO Kp ÓPTIMO ===\n');

Kp_valores = 0.01:0.005:0.15;  % Rango de búsqueda
resultados = [];

for i = 1:length(Kp_valores)
    Kp_test = Kp_valores(i);
    G_lc_test = feedback(Kp_test * G_lazo_abierto, 1);
    
    % Verificar estabilidad
    if any(real(pole(G_lc_test)) >= 0)
        continue;  % Sistema inestable, siguiente Kp
    end
    
    % Calcular métricas
    info_test = stepinfo(G_lc_test);
    
    % Calcular voltaje máximo
    t_sim = 0:0.001:8;
    u_step = ones(size(t_sim));
    try
        [u_control, ~] = lsim(Kp_test * Gc_pid / tf([1, 0], 1), u_step, t_sim);
        voltaje_max = max(abs(u_control));
    catch
        voltaje_max = inf;
    end
    
    % Guardar resultados si cumple voltaje
    if voltaje_max <= VOLTAJE_LIMITE
        resultados = [resultados; Kp_test, info_test.SettlingTime, info_test.Overshoot, voltaje_max];
    end
end

if isempty(resultados)
    fprintf('No se encontró Kp que cumpla límite de voltaje\n');
    fprintf('Usando Kp reducido manualmente...\n');
    Kp_final = 0.03;  % Valor conservador
else
    % Encontrar el Kp más alto que cumple especificaciones
    indices_validos = (resultados(:,2) <= Tes_max) & (resultados(:,3) <= Mp_max*100);
    
    if any(indices_validos)
        resultados_validos = resultados(indices_validos, :);
        [~, idx_mejor] = max(resultados_validos(:,1));  % Kp más alto
        Kp_final = resultados_validos(idx_mejor, 1);
        fprintf('Kp óptimo encontrado: %.4f\n', Kp_final);
    else
        % Relajar especificaciones si es necesario
        [~, idx_mejor] = min(resultados(:,4));  % Menor voltaje
        Kp_final = resultados(idx_mejor, 1);
        fprintf('Kp con menor voltaje: %.4f\n', Kp_final);
    end
end

%% ANÁLISIS FINAL CON Kp CORREGIDO
G_lazo_cerrado = feedback(Kp_final * G_lazo_abierto, 1);

% Métricas finales
info_final = stepinfo(G_lazo_cerrado);
polos_finales = pole(G_lazo_cerrado);

% Voltaje máximo final
t_final = 0:0.001:8;
u_step_final = ones(size(t_final));
[u_control_final, ~] = lsim(Kp_final * Gc_pid / tf([1, 0], 1), u_step_final, t_final);
voltaje_max_final = max(abs(u_control_final));

fprintf('\n=== RESULTADOS FINALES ===\n');
fprintf('Kp final = %.6f\n', Kp_final);
fprintf('Ti = %.4f [s]\n', Ti);
fprintf('Td = %.4f [s]\n', Td);
fprintf('Tiempo de establecimiento: %.2f s (≤%.1f s)\n', info_final.SettlingTime, Tes_max);
fprintf('Sobreimpulso: %.1f%% (≤%.1f%%)\n', info_final.Overshoot, Mp_max*100);
fprintf('Voltaje máximo: %.2f V (≤%.1f V)\n', voltaje_max_final, VOLTAJE_LIMITE);

% Verificación final
cumple_tiempo = info_final.SettlingTime <= Tes_max;
cumple_sobrepaso = info_final.Overshoot <= Mp_max*100;
cumple_voltaje = voltaje_max_final <= VOLTAJE_LIMITE;

if cumple_tiempo && cumple_sobrepaso && cumple_voltaje
    fprintf('TODAS LAS ESPECIFICACIONES CUMPLIDAS\n');
else
    fprintf('Algunas especificaciones no se cumplen:\n');
    if ~cumple_tiempo, fprintf('   - Tiempo excedido\n'); end
    if ~cumple_sobrepaso, fprintf('   - Sobreimpulso excedido\n'); end
    if ~cumple_voltaje, fprintf('   - Voltaje excedido\n'); end
end

%% GRÁFICAS
% Respuesta del sistema
figure(1);
step(G_lazo_cerrado);
grid on;
title('Respuesta al Escalón - PID Corregido');
xlabel('Tiempo [s]'); ylabel('Posición [grados]');

% Esfuerzo de control
figure(2);
plot(t_final, u_control_final, 'b-', 'LineWidth', 2);
hold on;
yline(VOLTAJE_LIMITE, 'r--', 'LineWidth', 2, 'DisplayName', '+3V');
yline(-VOLTAJE_LIMITE, 'r--', 'LineWidth', 2, 'DisplayName', '-3V');
grid on;
title('Esfuerzo de Control Corregido');
xlabel('Tiempo [s]'); ylabel('Voltaje [V]');
legend('Voltaje Control', 'Límites', 'Location', 'best');
ylim([-4, 4]);

%% PARÁMETROS PARA ARDUINO
T_muestreo = 0.020;  % 20ms (50Hz)

Ki_final = Kp_final / Ti;
Kd_final = Kp_final * Td;

fprintf('\n=== PARÁMETROS PARA ARDUINO ===\n');
fprintf('Kp = %.6f\n', Kp_final);
fprintf('Ki = %.6f [1/s]\n', Ki_final);
fprintf('Kd = %.6f [s]\n', Kd_final);
fprintf('Ti = %.4f [s]\n', Ti);
fprintf('Td = %.4f [s]\n', Td);
fprintf('T_muestreo = %.3f [s] = %.0f [ms]\n', T_muestreo, T_muestreo*1000);

% Guardar
save('parametros_pid_corregido.mat', 'Kp_final', 'Ki_final', 'Kd_final', 'Ti', 'Td', 'T_muestreo');