% CONTROL PI MEDIANTE ASIGNACION DE POLOS
% Modelo térmico de segundo orden


clear
close all
clc

%% MODELO DEL SISTEMA


num = 0.8;
den = [10000 250 1];

G = tf(num,den);

disp('Función de transferencia')
G

figure
step(G,2000)
grid on
title('Respuesta al escalón del sistema térmico')

%% ESPACIO DE ESTADOS

[A,B,C,D] = tf2ss(num,den);

disp('Matrices del sistema')

A
B
C
D

sys_ss = ss(A,B,C,D);

%% SISTEMA AUMENTADO CON ACCION INTEGRAL

Aa = [A zeros(size(A,1),1);
     -C          0];

Ba = [B;
      0];

Ca = [C 0];

disp('Sistema aumentado')

Aa
Ba

%%VERIFICACION DE CONTROLABILIDAD


Co = ctrb(Aa,Ba);

fprintf('\nRango de controlabilidad = %d\n',rank(Co));
fprintf('Numero de estados = %d\n\n',size(Aa,1));


% DISEÑO POR ASIGNACION DE POLOS

% Se seleccionan polos reales suficientemente rápidos
% respecto al proceso térmico.


polos = [-0.02 -0.03 -0.05];

K = place(Aa,Ba,polos);

disp('Ganancias obtenidas')

K

Kx = K(1:2)

Ki = K(3)

%% SISTEMA EN LAZO CERRADO

Acl = Aa-Ba*K;

Bcl = [0
       0
       1];

Ccl = Ca;

Dcl = 0;

sys_cl = ss(Acl,Bcl,Ccl,Dcl);

%%RESPUESTA AL ESCALON

t = 0:1:2000;

[y,t,x] = step(sys_cl,t);

figure
plot(t,y,'LineWidth',2)
grid on
xlabel('Tiempo (s)')
ylabel('Temperatura normalizada')
title('Respuesta con controlador PI por asignación de polos')

hold on
plot(t,ones(size(t)),'r--')
legend('Salida','Referencia')

%% SEÑAL DE CONTROL


u = zeros(length(t),1);

for i=1:length(t)

    xa = x(i,:)';

    u(i) = -K*xa;

end

figure
plot(t,u,'LineWidth',2)
grid on
xlabel('Tiempo (s)')
ylabel('Control')
title('Señal de control')

%%POLOS


disp('Polos del sistema en lazo cerrado')

eig(Acl)

figure
pzmap(sys_cl)
grid on
title('Polos del sistema en lazo cerrado')

%%INFORMACION DE LA RESPUESTA

info = stepinfo(sys_cl)

fprintf('\nTiempo de establecimiento : %.2f s\n',info.SettlingTime);
fprintf('Tiempo de subida         : %.2f s\n',info.RiseTime);
fprintf('Sobreimpulso             : %.2f %%\n',info.Overshoot);

%%RESPUESTA COMPARATIVA


figure

step(G,'b',sys_cl,'r',2000)

grid on

legend('Sistema sin controlar','Sistema con PI')

title('Comparación de respuestas')