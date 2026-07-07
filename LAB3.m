close all
clear all

G = tf(195,[1  3.515]);

%Polos de referencia del lazo interno
Tes = 0.7;
Mp = 0.10;

sigma = 4/Tes;
wd = -pi*sigma/log(Mp);
s1 = -sigma+wd*j
s2 = -sigma-wd*j

%%
so = -1.5*sigma
Ti = -1/so

Gc_p = tf([1  1/Ti],[1 0]);

Gol = Gc_p*G;

s_deseado = -6.26 - 3.48j;
[k, poles] = rlocfind(Gol, s_deseado);

figure(1)
rlocus(Gol)
grid on
hold on 
plot([-sigma  -sigma],[wd  -wd],'*')
set(gca, 'XLim', [-35 1], 'YLim', [-9 9]) 
%%

Kp=0.0113;
%En lazo cerrado
Glc = feedback(Kp*Gol,1);

figure(2)
step(Glc);
grid on

%%
%Tiempo de subida
Tr = 0.292-0.0176
% Tr =  0.2744
%Se elige
T=0.027

%%
%Diseño del lazo de control externo
Integrador = tf(1,[1 0]);

G2 = Glc*Integrador;

%Polos de referencia del lazo externo
Tes_e = 2;
Mpe = 0.05;

sigmae = 4/Tes_e;
wde = -pi*sigmae/log(Mpe);
se1 = -sigmae+wde*j
se2 = -sigmae-wde*j

s_deseadoe = -2.25;
[ke, polese] = rlocfind(G2, s_deseadoe);


figure(3)
rlocus(G2)
grid on
hold on 
plot([-sigmae  -sigmae],[wde  -wde],'*')
%set(gca, 'XLim', [-35 35], 'YLim', [-4 4]) 

%%
Kpe = 1.6763;

Glce = feedback(Kpe*G2,1);

figure(4)
step(Glce)
grid on

%%
Tre = 1.17 - 0.16

%Tre = 1.01
Te = 0.10