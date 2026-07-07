
close all
clear all
clc


Km = 195;      % Ganancia del motor [grados/seg/V]
b = 3.515;      % Coeficiente de fricción

A = [0      1;
     0     -b];

B = [0;
     Km];

C = [1  0];

n = size(A, 1);  % Orden del sistema (n=2)

fprintf('MATRICES DEL SISTEMA (tiempo continuo):\n');
fprintf('A = \n');
disp(A);
fprintf('B = \n');
disp(B);
fprintf('C = \n');
disp(C);
fprintf('Orden del sistema: n = %d\n\n', n);

Tes = 2;        % Tiempo de establecimiento [seg]
Mp = 0.05;      % Sobreimpulso máximo (5%)

fprintf('ESPECIFICACIONES DE DISEÑO:\n');
fprintf('Tiempo de establecimiento (Tes) = %.2f seg\n', Tes);
fprintf('Sobreimpulso máximo (Mp) = %.1f%%\n', Mp*100);

% Calcular factor de amortiguamiento
zeta = -log(Mp)/sqrt(pi^2 + log(Mp)^2);
fprintf('Factor de amortiguamiento (zeta) = %.4f\n', zeta);

% Calcular parámetros
sigma = 4/Tes;
wn = sigma/zeta;
wd = wn * sqrt(1 - zeta^2);

fprintf('sigma = %.4f [1/seg]\n', sigma);
fprintf('wn = %.4f [rad/seg]\n', wn);
fprintf('wd = %.4f [rad/seg]\n\n', wd);

phi = acos(zeta);
Tr = exp(phi/tan(phi))/wn;

fprintf('PERIODO DE MUESTREO:\n');
fprintf('Tiempo de subida teórico (Tr) = %.4f seg\n', Tr);

% Periodo de muestreo sugerido (similar al ejemplo)
T = 0.075;  % [seg] = 75 ms

% Verificar frecuencia de Nyquist
WN = pi/T;
fprintf('Periodo de muestreo (T) = %.4f seg (%.1f ms)\n', T, T*1000);
fprintf('Frecuencia de Nyquist (WN) = %.4f rad/seg\n', WN);
fprintf('Frecuencia de muestreo = %.2f Hz\n\n', 1/T);


sys_c = ss(A, B, C, 0);
sys_d = c2d(sys_c, T, 'zoh');

G = sys_d.A;
H = sys_d.B;

fprintf('MATRICES DEL SISTEMA DISCRETIZADO (periodo T = %.4f):\n', T);
fprintf('G = \n');
disp(G);
fprintf('H = \n');
disp(H);
fprintf('\n');


% Sistema aumentado de orden n+1 = 3
GN = [G,        zeros(n, 1);
      -C,       1          ];

HN = [H;
      0];

fprintf('SISTEMA AUMENTADO (con integrador):\n');
fprintf('Orden del sistema aumentado: n+1 = %d\n', n+1);
fprintf('GN = \n');
disp(GN);
fprintf('HN = \n');
disp(HN);
fprintf('\n');

n_aug = n + 1;  % Orden aumentado (3)
CoN = [HN];
for i = 1:n_aug-1
    CoN = [CoN, (GN^i)*HN];
end

det_CoN = det(CoN);
fprintf('VERIFICACIÓN DE CONTROLABILIDAD:\n');
fprintf('Matriz de controlabilidad CoN:\n');
disp(CoN);
fprintf('Determinante de CoN: %e\n', det_CoN);

if abs(det_CoN) > 1e-10
    fprintf('✓ El sistema aumentado ES CONTROLABLE\n\n');
else
    fprintf('✗ El sistema aumentado NO es controlable\n');
    fprintf('  No se puede diseñar el controlador.\n\n');
    return;
end

s1 = -sigma + wd*1j;
s2 = -sigma - wd*1j;

% Un polo más rápido para el integrador (5 veces más rápido)
s3 = -5*sigma;

fprintf('POLOS DESEADOS (tiempo continuo):\n');
fprintf('s1 = %.4f + j%.4f\n', real(s1), imag(s1));
fprintf('s2 = %.4f - j%.4f\n', real(s2), imag(s2));
fprintf('s3 = %.4f (polo del integrador, 5x más rápido)\n\n', s3);

z1 = exp(T*s1);
z2 = exp(T*s2);
z3 = exp(T*s3);

fprintf('POLOS DESEADOS (tiempo discreto):\n');
fprintf('z1 = %.4f + j%.4f  (|z1| = %.4f)\n', real(z1), imag(z1), abs(z1));
fprintf('z2 = %.4f - j%.4f  (|z2| = %.4f)\n', real(z2), imag(z2), abs(z2));
fprintf('z3 = %.4f          (|z3| = %.4f)\n\n', real(z3), abs(z3));

% Verificar estabilidad (todos los polos deben estar dentro del círculo unitario)
max_polo = max(abs([z1, z2, z3]));
if max_polo < 1.0
    fprintf('✓ Todos los polos están DENTRO del círculo unitario\n');
    fprintf('  Margen de estabilidad: %.4f\n\n', 1.0 - max_polo);
else
    fprintf('✗ ADVERTENCIA: Polos fuera del círculo unitario\n');
    fprintf('  El sistema será INESTABLE\n\n');
end

% Usar acker() para calcular las ganancias
KN = acker(GN, HN, [z1 z2 z3]);

fprintf('========================================\n');
fprintf('   GANANCIAS DEL CONTROLADOR\n');
fprintf('========================================\n\n');
fprintf('Vector de ganancias completo KN:\n');
fprintf('KN = [%.6f  %.6f  %.6f]\n\n', KN(1), KN(2), KN(3));

% Separar las ganancias según la estructura del sistema aumentado
K2 = KN(1:2);   % Ganancias de los estados [posición, velocidad]
K1 = -KN(3);    % Ganancia del integrador (con signo cambiado)

fprintf('Ganancias de estados K2 = [K2_pos  K2_vel]:\n');
fprintf('K2 = [%.6f  %.6f]\n', K2(1), K2(2));
fprintf('  K2_pos = %.6f  (ganancia de posición)\n', K2(1));
fprintf('  K2_vel = %.6f  (ganancia de velocidad)\n', K2(2));
fprintf('\n');
fprintf('Ganancia del integrador K1:\n');
fprintf('K1 = %.6f\n\n', K1);

% VERIFICACIÓN CRÍTICA
if K2(2) < 0
    fprintf('⚠ ADVERTENCIA: K2_vel es negativa!\n');
    fprintf('  Esto puede causar oscilaciones.\n');
    fprintf('  Considera aumentar Tes o cambiar T.\n\n');
else
    fprintf('✓ K2_vel es positiva (amortiguamiento correcto)\n\n');
end

if K1 < 0
    fprintf('⚠ ADVERTENCIA: K1 es negativa!\n');
    fprintf('  Verifica la ley de control.\n\n');
else
    fprintf('✓ K1 es positiva (acción integral correcta)\n\n');
end

polos_cl = eig(GN - HN*KN);

fprintf('ANÁLISIS DE ESTABILIDAD EN LAZO CERRADO:\n');
fprintf('Polos del sistema en lazo cerrado:\n');
for i = 1:length(polos_cl)
    fprintf('z%d = %.4f + j%.4f  (|z| = %.4f)\n', ...
        i, real(polos_cl(i)), imag(polos_cl(i)), abs(polos_cl(i)));
end
fprintf('\n');

% Verificar que los polos coincidan con los deseados
polos_deseados_sorted = sort([z1; z2; z3]);
polos_cl_sorted = sort(polos_cl);
error_polos = norm(polos_deseados_sorted - polos_cl_sorted);

if error_polos < 1e-6
    fprintf('✓ Los polos en lazo cerrado COINCIDEN con los deseados\n\n');
else
    fprintf('⚠ Error en la ubicación de polos: %.6e\n\n', error_polos);
end


fprintf('   VERIFICACIÓN DE VOLTAJE\n');


% Simular respuesta al escalón
t_sim = 5;  % Tiempo de simulación [seg]
t = 0:T:t_sim;
N = length(t);

% Referencia
r = 100 * ones(1, N);  % Setpoint de 100 grados

% Inicialización
x_aug = zeros(n_aug, N);  % Estados aumentados [posición; velocidad; integral_error]
u = zeros(1, N);

for k = 1:N-1
    % Ley de control del servosistema
    u(k) = -KN * x_aug(:, k);
    
    % Saturación de voltaje
    if u(k) > 3
        u(k) = 3;
    elseif u(k) < -3
        u(k) = -3;
    end
    
    % Actualizar estados
    x_aug(:, k+1) = GN * x_aug(:, k) + HN * u(k);
    
    % CAMBIAR ESTO: ❌
    % error_pos = r(k) - x_aug(1, k);
    % x_aug(3, k+1) = x_aug(3, k+1) + error_pos;
    
    % POR ESTO: ✅
    x_aug(3, k+1) = x_aug(3, k+1) + r(k);
end

% Último voltaje
u(N) = -KN * x_aug(:, N);
if u(N) > 3
    u(N) = 3;
elseif u(N) < -3
    u(N) = -3;
end

% Salida (posición)
y = x_aug(1, :);

% Métricas
u_max = max(abs(u));
u_ss = u(end);
y_ss = y(end);
error_ss = r(end) - y_ss;

fprintf('Para setpoint de 100 grados:\n');
fprintf('Voltaje máximo: %.4f V\n', u_max);
fprintf('Voltaje en estado estacionario: %.4f V\n', u_ss);
fprintf('Posición final: %.2f grados\n', y_ss);
fprintf('Error en estado estacionario: %.4f grados\n\n', error_ss);

if u_max <= 3
    fprintf('✓ El voltaje está dentro del límite de ±3V\n\n');
else
    fprintf('✗ ADVERTENCIA: El voltaje excede ±3V\n');
    fprintf('  Reduce las ganancias o aumenta Tes\n\n');
end

fprintf('========================================\n');
fprintf('   PARÁMETROS PARA C++ (ESP32)\n');
fprintf('========================================\n\n');
fprintf('Copia estos valores a tu código main.cpp:\n\n');
fprintf('const double T = %.6f;        // Periodo de muestreo [seg]\n', T);
fprintf('const double K1 = %.6f;       // Ganancia del integrador\n', K1);
fprintf('const double K2_pos = %.6f;   // Ganancia de posición\n', K2(1));
fprintf('const double K2_vel = %.6f;   // Ganancia de velocidad\n\n', K2(2));

fprintf('Matrices del sistema discreto (para observador, si se necesita):\n');
fprintf('double G[2][2] = {{%.6f, %.6f}, {%.6f, %.6f}};\n', G(1,1), G(1,2), G(2,1), G(2,2));
fprintf('double H[2] = {%.6f, %.6f};\n\n', H(1), H(2));


%% PASO 15: GRÁFICAS DE LA SIMULACIÓN
fprintf('========================================\n');
fprintf('   GENERANDO GRÁFICAS\n');
fprintf('========================================\n\n');

figure('Position', [100 100 1200 800]);

% Subplot 1: Posición
subplot(3,1,1);
plot(t, y, 'b-', 'LineWidth', 2);
hold on;
plot(t, r, 'r--', 'LineWidth', 1.5);
grid on;
xlabel('Tiempo [seg]');
ylabel('Posición [grados]');
title('Respuesta del Servosistema - Posición');
legend('Posición medida', 'Referencia');

% Subplot 2: Voltaje
subplot(3,1,2);
plot(t, u, 'g-', 'LineWidth', 2);
hold on;
plot([t(1) t(end)], [3 3], 'r--', 'LineWidth', 1);
plot([t(1) t(end)], [-3 -3], 'r--', 'LineWidth', 1);
grid on;
xlabel('Tiempo [seg]');
ylabel('Voltaje [V]');
title('Señal de Control');
legend('Voltaje u(t)', 'Límites ±3V');
ylim([-4 4]);

% Subplot 3: Error
subplot(3,1,3);
error = r - y;
plot(t, error, 'm-', 'LineWidth', 2);
grid on;
xlabel('Tiempo [seg]');
ylabel('Error [grados]');
title('Error de Seguimiento');

fprintf('✓ Gráficas generadas\n\n');


assignin('base', 'G_disc', G);
assignin('base', 'H_disc', H);
assignin('base', 'C_disc', C);
assignin('base', 'K1', K1);
assignin('base', 'K2', K2);
assignin('base', 'KN', KN);
assignin('base', 'T_sample', T);
assignin('base', 'GN', GN);
assignin('base', 'HN', HN);


fprintf('PARÁMETROS\n');
fprintf('T  = %.6f seg (%.1f ms)\n', T, T*1000);
fprintf('K1 = %.6f\n', K1);
fprintf('K2_pos = %.6f\n', K2(1));
fprintf('K2_vel = %.6f\n', K2(2));
fprintf('Voltaje máximo: %.4f V (para r=100°)\n', u_max);
fprintf('Error estacionario: %.4f grados\n\n', error_ss);