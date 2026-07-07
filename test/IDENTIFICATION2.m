%% IDENTIFICACIÓN DEL MOTOR - VERSIÓN FINAL CORREGIDA
clear all; close all; clc;

%% 1. TUS DATOS
TT = 0.020;  % Periodo de muestreo original (20 ms)
DD = [
19.00  0.00  2.0
39.00  0.09  2.0
59.00  36.53  2.0
79.00  44.92  2.0
99.00  49.96  2.0
119.00  57.06  2.0
139.00  64.23  2.0
159.00  69.12  2.0
179.00  75.46  2.0
199.00  78.39  2.0
219.00  82.70  2.0
239.00  83.28  2.0
259.00  87.54  2.0
279.00  88.08  2.0
299.00  92.00  2.0
319.00  92.12  2.0
339.00  92.49  2.0
359.00  96.38  2.0
379.00  94.16  2.0
399.00  96.62  2.0
419.00  95.63  2.0
439.00  94.60  2.0
459.00  97.12  2.0
479.00  95.18  2.0
499.00  96.25  2.0
519.00  98.24  2.0
539.00  95.76  2.0
559.00  98.03  2.0
579.00  97.49  2.0
599.00  96.98  2.0
619.00  99.70  2.0
639.00  97.18  2.0
659.00  96.62  2.0
679.00  98.24  2.0
699.00  96.38  2.0
719.00  98.03  2.0
739.00  97.02  2.0
759.00  95.34  2.0
779.00  96.25  2.0
799.00  92.70  2.0
819.00  91.97  2.0
839.00  91.85  2.0
859.00  90.96  2.0
879.00  91.94  2.0
899.00  90.96  2.0
919.00  91.64  2.0
939.00  91.05  2.0
959.00  88.44  2.0
979.00  89.77  2.0
999.00  85.98  2.0
1019.00  89.26  2.0
1039.00  87.32  2.0
1059.00  88.22  2.0
1079.00  86.78  2.0
1099.00  86.99  2.0
1119.00  89.09  2.0
1139.00  87.13  2.0
1159.00  89.54  2.0
1179.00  88.75  2.0
1199.00  91.37  2.0
1219.00  92.03  2.0
1239.00  91.49  2.0
1259.00  93.81  2.0
1279.00  93.47  2.0
1299.00  95.89  2.0
1319.00  95.44  2.0
1339.00  95.44  2.0
1359.00  98.00  2.0
1379.00  95.73  2.0
1399.00  96.29  2.0
1419.00  97.86  2.0
1439.00  95.18  2.0
1459.00  97.55  2.0
1479.00  95.83  2.0
1499.00  95.24  2.0
1519.00  98.13  2.0
1539.00  95.79  2.0
1559.00  96.19  2.0
1579.00  97.08  2.0
1599.00  95.24  2.0
1619.00  98.17  2.0
1639.00  97.05  2.0
1659.00  95.70  2.0
1679.00  98.06  2.0
1699.00  96.35  2.0
1719.00  96.29  2.0
1739.00  96.78  2.0
1759.00  93.81  2.0
1779.00  94.98  2.0
1799.00  91.31  2.0
1819.00  91.02  2.0
1839.00  92.09  2.0
1859.00  91.02  2.0
1879.00  91.20  2.0
1899.00  89.66  2.0
1919.00  89.31  2.0
1939.00  88.98  2.0
1959.00  86.30  2.0
1979.00  87.62  2.0
1999.00  84.48  2.0
2019.00  86.91  2.0
2039.00  84.01  2.0
2059.00  86.19  2.0
2079.00  85.20  2.0
2099.00  85.80  2.0
2119.00  86.11  2.0
2139.00  84.64  2.0
2159.00  87.16  2.0
2179.00  86.27  2.0
2199.00  88.50  2.0
2219.00  87.73  2.0
2239.00  90.73  2.0
2259.00  91.05  2.0
2279.00  91.49  2.0
2299.00  95.02  2.0
2319.00  92.39  2.0
2339.00  95.34  2.0
2359.00  95.34  2.0
2379.00  94.03  2.0
2399.00  96.35  2.0
2419.00  94.63  2.0
2439.00  95.11  2.0
2459.00  95.79  2.0
2479.00  94.89  2.0
2499.00  96.98  2.0
2519.00  95.24  2.0
2539.00  94.86  2.0
2559.00  96.52  2.0
2579.00  94.35  2.0
2599.00  96.09  2.0
2619.00  96.25  2.0
2639.00  95.53  2.0
2659.00  97.96  2.0
2679.00  95.76  2.0
2699.00  96.78  2.0
2719.00  97.08  2.0
2739.00  94.76  2.0
2759.00  95.57  2.0
2779.00  94.73  2.0
2799.00  93.47  2.0
2819.00  93.88  2.0
2839.00  89.94  2.0
2859.00  92.12  2.0
2879.00  89.48  2.0
2899.00  89.12  2.0
2919.00  90.23  2.0
2939.00  88.14  2.0
2959.00  90.09  2.0
2979.00  87.10  2.0
2999.00  87.37  2.0
3019.00  85.75  2.0
3039.00  86.17  2.0
3059.00  87.16  2.0
3079.00  86.09  2.0
3099.00  87.62  2.0
3119.00  85.46  2.0
3139.00  88.22  2.0
3159.00  86.14  2.0
3179.00  87.89  2.0
3199.00  88.22  2.0
3219.00  89.00  2.0
3239.00  92.21  2.0
3259.00  90.87  2.0
3279.00  93.66  2.0
3299.00  93.16  2.0
3319.00  92.94  2.0
3339.00  96.25  2.0
3359.00  93.91  2.0
3379.00  96.72  2.0
3399.00  96.15  2.0
3419.00  94.86  2.0
3439.00  96.82  2.0
3459.00  94.73  2.0
3479.00  95.44  2.0
3499.00  97.08  2.0
3519.00  94.70  2.0
3539.00  97.79  2.0
3559.00  94.95  2.0
3579.00  94.60  2.0
3599.00  97.05  2.0
3619.00  95.99  2.0
3639.00  96.98  2.0
3659.00  98.48  2.0
3679.00  95.53  2.0
3699.00  98.79  2.0
3719.00  96.19  2.0
3739.00  95.37  2.0
3759.00  96.52  2.0
3779.00  94.44  2.0
3799.00  95.02  2.0
3819.00  92.46  2.0
3839.00  90.58  2.0
3859.00  92.18  2.0
3879.00  89.46  2.0
3899.00  90.61  2.0
3919.00  88.17  2.0
3939.00  88.17  2.0
3959.00  89.68  2.0
3979.00  86.94  2.0
3999.00  87.78  2.0
4019.00  84.01  2.0
4039.00  87.95  2.0
4059.00  86.17  2.0
4079.00  86.25  2.0
4099.00  86.51  2.0
4119.00  85.41  2.0
4139.00  87.32  2.0
4159.00  85.54  2.0
4179.00  87.67  2.0
4199.00  86.01  2.0
4219.00  90.06  2.0
4239.00  90.35  2.0
4259.00  90.70  2.0
4279.00  93.91  2.0
4299.00  92.61  2.0
4319.00  95.50  2.0
4339.00  94.44  2.0
4359.00  93.97  2.0
4379.00  97.22  2.0
4399.00  95.37  2.0
4419.00  95.21  2.0
4439.00  95.57  2.0
4459.00  94.89  2.0
4479.00  97.02  2.0
4499.00  94.54  2.0
4519.00  95.47  2.0
4539.00  97.12  2.0
4559.00  94.44  2.0
4579.00  96.48  2.0
4599.00  96.09  2.0
4619.00  94.89  2.0];

% Extraer datos
tiempo = DD(:,1) / 1000;  % Convertir ms a segundos
velocidad = DD(:,2);      % Velocidad angular (deg/s)
voltaje = DD(:,3);        % Voltaje aplicado (V)

%% 2. AGREGAR PUNTO EN CERO AL INICIO (para tener escalón desde 0)
tiempo = [0; tiempo];
velocidad = [0; velocidad];  
voltaje = [0; voltaje];

%% 3. NORMALIZAR LA RESPUESTA
Vel_inicial = velocidad(1);
Vel_final = mean(velocidad(end-10:end));  % Promedio de los últimos puntos

vel_normalizada = (velocidad - Vel_inicial) / (Vel_final - Vel_inicial);

%% 4. ENCONTRAR TIEMPOS AL 10% Y 90%
idx_10 = find(vel_normalizada >= 0.10, 1, 'first');
t_10 = tiempo(idx_10);

idx_90 = find(vel_normalizada >= 0.90, 1, 'first');
t_90 = tiempo(idx_90);

% Calcular Tiempo de Subida
Tr = t_90 - t_10;

fprintf('=== ANÁLISIS DE LA RESPUESTA ===\n');
fprintf('Velocidad inicial: %.2f deg/s\n', Vel_inicial);
fprintf('Velocidad final: %.2f deg/s\n', Vel_final);
fprintf('Tiempo al 10%%: %.4f seg\n', t_10);
fprintf('Tiempo al 90%%: %.4f seg\n', t_90);
fprintf('Tiempo de subida Tr: %.4f seg\n', Tr);

%% 5. CALCULAR PERIODO DE MUESTREO
N_muestras = 8;
Ts = Tr / N_muestras;
fprintf('Periodo de muestreo recomendado: %.4f seg (%.1f ms)\n', Ts, Ts*1000);

%% 6. GRAFICAR RESPUESTA NORMALIZADA
figure(1);
plot(tiempo, vel_normalizada, 'b-', 'LineWidth', 2);
hold on;
plot(t_10, 0.10, 'ro', 'MarkerSize', 10, 'LineWidth', 2);
plot(t_90, 0.90, 'go', 'MarkerSize', 10, 'LineWidth', 2);
yline(0.10, 'r--', '10%');
yline(0.90, 'g--', '90%');
grid on;
xlabel('Tiempo (seg)');
ylabel('Respuesta normalizada');
title('Determinación del Tiempo de Subida - Motor B');
legend('Respuesta', 't_{10%}', 't_{90%}', 'Location', 'best');

%% 7. REMUESTREAR DATOS - MÉTODO CORRECTO
% Calcular el número de muestras
N_samples = floor(tiempo(end) / Ts) + 1;

% Crear vector de tiempo PERFECTAMENTE ESPACIADO
t_muestreado = (0:N_samples-1)' * Ts;

% Interpolar la velocidad y voltaje
vel_muestreada = interp1(tiempo, velocidad, t_muestreado, 'linear');
voltaje_muestreado = interp1(tiempo, voltaje, t_muestreado, 'linear');

% Si hay algún NaN al final, eliminar
valid_idx = ~isnan(vel_muestreada) & ~isnan(voltaje_muestreado);
t_muestreado = t_muestreado(valid_idx);
vel_muestreada = vel_muestreada(valid_idx);
voltaje_muestreado = voltaje_muestreado(valid_idx);

fprintf('\nNúmero de muestras originales: %d\n', length(tiempo));
fprintf('Número de muestras después del remuestreo: %d\n', length(t_muestreado));

%% 8. IDENTIFICACIÓN CON SYSTEM IDENTIFICATION TOOLBOX
fprintf('\n=== IDENTIFICACIÓN CON SYSTEM IDENTIFICATION ===\n');

% Crear objeto iddata
datos = iddata(vel_muestreada, voltaje_muestreado, Ts);
datos.Name = 'Motor DC';
datos.TimeUnit = 's';
datos.InputName = 'Voltaje (V)';
datos.OutputName = 'Velocidad (deg/s)';

% Estimar modelo de primer orden (1 polo, 0 ceros)
sys1 = tfest(datos, 1, 0);

% Estimar modelo de segundo orden (2 polos, 0 ceros)
sys2 = tfest(datos, 2, 0);

% Mostrar funciones de transferencia
fprintf('\n=== MODELO DE PRIMER ORDEN ===\n');
sys1_tf = tf(sys1);
sys1_tf

fprintf('\n=== MODELO DE SEGUNDO ORDEN ===\n');
sys2_tf = tf(sys2);
sys2_tf

%% 9. COMPARAR MODELOS
figure(2);
compare(datos, sys1, sys2);
title('Comparación de modelos identificados - Motor B');
legend('Datos reales', 'Modelo 1er orden', 'Modelo 2do orden');
grid on;

%% 10. CALCULAR PORCENTAJE DE AJUSTE
% Simular respuestas (usando el vector de tiempo correcto)
y1_sim = lsim(sys1_tf, voltaje_muestreado, t_muestreado);
y2_sim = lsim(sys2_tf, voltaje_muestreado, t_muestreado);

% Calcular FIT
fit1 = goodnessOfFit(vel_muestreada, y1_sim, 'NRMSE') * 100;
fit2 = goodnessOfFit(vel_muestreada, y2_sim, 'NRMSE') * 100;

fprintf('\n=== VALIDACIÓN ===\n');
fprintf('FIT Modelo 1er orden: %.2f%%\n', fit1);
fprintf('FIT Modelo 2do orden: %.2f%%\n', fit2);

%% 11. SELECCIONAR EL MEJOR MODELO
if fit2 > fit1
    G_final = sys2_tf;
    fprintf('\n*** USAR MODELO: 2do ORDEN ***\n');
    modelo_usado = '2do orden';
else
    G_final = sys1_tf;
    fprintf('\n*** USAR MODELO: 1er ORDEN ***\n');
    modelo_usado = '1er orden';
end

% Mostrar modelo final
fprintf('\n=== MODELO FINAL IDENTIFICADO ===\n');
G_final

% Extraer parámetros
[num_final, den_final] = tfdata(G_final, 'v');

% Normalizar denominador para que el primer coeficiente sea 1
den_normalized = den_final / den_final(1);
num_normalized = num_final / den_final(1);

fprintf('\n=== COPIA ESTO PARA TU DISEÑO PID ===\n');
if length(den_normalized) == 2
    % Primer orden
    fprintf('G = tf([%.4f], [1  %.4f]);\n', num_normalized(end), den_normalized(2));
else
    % Segundo orden
    fprintf('G = tf([%.4f], [1  %.4f  %.4f]);\n', num_normalized(end), den_normalized(2), den_normalized(3));
end

% Mostrar polos
polos = pole(G_final);
fprintf('\nPolos del sistema:\n');
for i = 1:length(polos)
    fprintf('  p%d = %.4f\n', i, polos(i));
end

%% 12. GRAFICAR RESPUESTA AL ESCALÓN DEL MODELO VS DATOS REALES
figure(3);
step(G_final * 2, 4);  % Escalón de 2V durante 4 segundos
hold on;
plot(tiempo, velocidad, 'r--', 'LineWidth', 1.5);
legend('Modelo Identificado (2V)', 'Datos Reales');
xlabel('Tiempo (s)');
ylabel('Velocidad (deg/s)');
title('Validación: Respuesta al Escalón - Motor B');
grid on;

%% 13. ANÁLISIS DETALLADO
fprintf('\n=== ANÁLISIS DEL SISTEMA ===\n');
fprintf('Ganancia estática K = %.2f (deg/s)/V\n', dcgain(G_final));
fprintf('Modelo utilizado: %s\n', modelo_usado);

if length(polos) == 1
    % Sistema de primer orden
    tau = -1/polos(1);
    fprintf('Constante de tiempo τ = %.4f seg\n', tau);
    fprintf('Tiempo de establecimiento (95%%) = %.4f seg\n', 3*tau);
else
    % Sistema de segundo orden
    wn = sqrt(den_normalized(3));
    zeta = den_normalized(2) / (2*wn);
    fprintf('Frecuencia natural ωn = %.4f rad/s\n', wn);
    fprintf('Factor de amortiguamiento ζ = %.4f\n', zeta);
    if zeta < 1
        fprintf('Sistema SUBAMORTIGUADO\n');
    elseif zeta == 1
        fprintf('Sistema CRÍTICAMENTE AMORTIGUADO\n');
    else
        fprintf('Sistema SOBREAMORTIGUADO\n');
    end
end

%% 14. GUARDAR DATOS
save('datos_motor_B.mat', 'datos', 'Ts', 't_muestreado', 'voltaje_muestreado', 'vel_muestreada', 'G_final');
fprintf('\n✓ Datos guardados en: datos_motor_A.mat\n');
fprintf('✓ ¡IDENTIFICACIÓN COMPLETA!\n\n');