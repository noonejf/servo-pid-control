%% IDENTIFICACIÓN DEL MOTOR - VERSIÓN FINAL CORREGIDA
clear all; close all; clc;

%% 1. TUS DATOS
TT = 0.020;  % Periodo de muestreo original (20 ms)
DD = [
9.00  0.00  2.0
29.00  0.18  2.0
49.00  26.01  2.0
69.00  34.79  2.0
89.00  47.48  2.0
109.00  56.84  2.0
129.00  62.17  2.0
149.00  66.52  2.0
169.00  70.95  2.0
189.00  74.48  2.0
209.00  78.58  2.0
229.00  80.84  2.0
249.00  82.48  2.0
269.00  82.62  2.0
289.00  85.88  2.0
309.00  84.51  2.0
329.00  85.43  2.0
349.00  88.17  2.0
369.00  86.91  2.0
389.00  89.68  2.0
409.00  87.70  2.0
429.00  90.17  2.0
449.00  88.61  2.0
469.00  89.09  2.0
489.00  91.40  2.0
509.00  88.81  2.0
529.00  90.55  2.0
549.00  88.14  2.0
569.00  90.20  2.0
589.00  88.22  2.0
609.00  87.05  2.0
629.00  89.12  2.0
649.00  87.24  2.0
669.00  89.00  2.0
689.00  87.67  2.0
709.00  90.32  2.0
729.00  88.86  2.0
749.00  88.98  2.0
769.00  90.32  2.0
789.00  88.81  2.0
809.00  90.41  2.0
829.00  88.55  2.0
849.00  87.97  2.0
869.00  88.86  2.0
889.00  88.17  2.0
909.00  90.67  2.0
929.00  88.06  2.0
949.00  89.80  2.0
969.00  88.42  2.0
989.00  88.33  2.0
1009.00  89.29  2.0
1029.00  88.98  2.0
1049.00  91.23  2.0
1069.00  89.20  2.0
1089.00  90.81  2.0
1109.00  87.97  2.0
1129.00  88.14  2.0
1149.00  90.09  2.0
1169.00  87.95  2.0
1189.00  89.86  2.0
1209.00  88.69  2.0
1229.00  90.70  2.0
1249.00  90.06  2.0
1269.00  89.74  2.0
1289.00  91.05  2.0
1309.00  88.95  2.0
1329.00  90.38  2.0
1349.00  88.17  2.0
1369.00  88.69  2.0
1389.00  89.48  2.0
1409.00  89.17  2.0
1429.00  91.31  2.0
1449.00  89.63  2.0
1469.00  91.37  2.0
1489.00  89.66  2.0
1509.00  89.77  2.0
1529.00  92.24  2.0
1549.00  89.51  2.0
1569.00  91.64  2.0
1589.00  88.89  2.0
1609.00  88.53  2.0
1629.00  88.98  2.0
1649.00  87.73  2.0
1669.00  90.38  2.0
1689.00  87.95  2.0
1709.00  90.32  2.0
1729.00  88.14  2.0
1749.00  88.61  2.0
1769.00  90.81  2.0
1789.00  89.57  2.0
1809.00  91.14  2.0
1829.00  88.92  2.0
1849.00  90.73  2.0
1869.00  88.44  2.0
1889.00  87.92  2.0
1909.00  89.68  2.0
1929.00  88.33  2.0
1949.00  90.09  2.0
1969.00  88.25  2.0
1989.00  90.49  2.0
2009.00  88.95  2.0
2029.00  88.17  2.0
2049.00  90.96  2.0
2069.00  89.03  2.0
2089.00  90.90  2.0
2109.00  89.06  2.0
2129.00  88.00  2.0
2149.00  88.06  2.0
2169.00  87.34  2.0
2189.00  90.03  2.0
2209.00  87.48  2.0
2229.00  89.17  2.0
2249.00  87.67  2.0
2269.00  87.43  2.0
2289.00  89.06  2.0
2309.00  88.98  2.0
2329.00  90.23  2.0
2349.00  88.28  2.0
2369.00  90.12  2.0
2389.00  87.43  2.0
2409.00  87.89  2.0
2429.00  90.23  2.0
2449.00  88.44  2.0
2469.00  90.73  2.0
2489.00  89.14  2.0
2509.00  90.96  2.0
2529.00  89.31  2.0
2549.00  89.37  2.0
2569.00  91.52  2.0
2589.00  88.69  2.0
2609.00  90.87  2.0
2629.00  88.72  2.0
2649.00  87.84  2.0
2669.00  88.30  2.0
2689.00  86.97  2.0
2709.00  88.89  2.0
2729.00  87.02  2.0
2749.00  88.69  2.0
2769.00  87.16  2.0
2789.00  89.68  2.0
2809.00  88.06  2.0
2829.00  88.47  2.0
2849.00  89.80  2.0
2869.00  88.06  2.0
2889.00  89.57  2.0
2909.00  87.84  2.0
2929.00  87.24  2.0
2949.00  88.36  2.0
2969.00  87.56  2.0
2989.00  89.31  2.0
3009.00  87.40  2.0
3029.00  89.09  2.0
3049.00  87.51  2.0
3069.00  87.10  2.0
3089.00  87.97  2.0
3109.00  87.73  2.0
3129.00  89.74  2.0
3149.00  87.56  2.0
3169.00  88.78  2.0
3189.00  86.19  2.0
3209.00  88.55  2.0
3229.00  87.13  2.0
3249.00  85.96  2.0
3269.00  87.78  2.0
3289.00  86.46  2.0
3309.00  89.03  2.0
3329.00  87.32  2.0
3349.00  89.46  2.0
3369.00  88.00  2.0
3389.00  87.67  2.0
3409.00  88.50  2.0
3429.00  86.38  2.0
3449.00  88.33  2.0
3469.00  86.73  2.0];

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