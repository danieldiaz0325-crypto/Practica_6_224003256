%% Script Principal para Simular un Convertidor Buck (CORREGIDO)
% Asegúrate de que todo este código esté en un solo archivo .m

% Limpiar el espacio de trabajo y la consola
clear;
clc;
close all;

% 1. Parámetros del convertidor
L = 2e-3;      % Inductancia [H]
R = 10;        % Resistencia de carga [Ohm]
C = 10e-6;     % Capacitancia [F]
Uin = 32;      % Voltaje de entrada [V]
f = 100e3;     % Frecuencia de conmutación [Hz]
D = 0.4;       % Ciclo de trabajo

% 2. Condiciones de simulación
t_final = 1000 * (1/f); 
t_span = [0 t_final];
x0 = [0; 0];         

% Se crea una opción para limitar el paso máximo del solver
T_pwm = 1/f;
options = odeset('MaxStep', T_pwm / 10);

% 3. Resolver las EDOs llamando a la función local 'buck_ode'
[t, x] = ode45(@(t,x) buck_ode(t, x, Uin, L, C, R, f, D), t_span, x0, options);

% 4. Extraer y Graficar los resultados
IL = x(:,1); 
Vo = x(:,2); 

figure('Name', 'Respuesta del Convertidor Buck (Corregida)');

subplot(2,1,1);
plot(t * 1000, Vo, 'b-', 'LineWidth', 1.5);
title('Respuesta Corregida del Convertidor Buck');
ylabel('Voltaje V_o [V]');
grid on;
xlim([t_final*0*1000, t_final*0.1*1000]);

subplot(2,1,2);
plot(t * 1000, IL, 'r-', 'LineWidth', 1.5);
ylabel('Corriente I_L [A]');
xlabel('Tiempo [ms]');
grid on;
xlim([t_final*0*1000, t_final*0.1*1000]);


%% DEFINICIÓN DE LA FUNCIÓN
% Esta función DEBE estar al final del mismo archivo de script.
function dxdt = buck_ode(t, x, Uin, L, C, R, f, D)
    % El vector de estados x contiene:
    % x(1) = IL (Corriente en el inductor)
    % x(2) = VC (Voltaje en el capacitor)

    % Generación de la señal de control PWM d(t)
    T = 1/f; % Periodo de la señal PWM
    if mod(t, T) < D*T
        d = 1; % MOSFET encendido
    else
        d = 0; % MOSFET apagado
    end
    
    % Se crea un vector columna para las derivadas
    dxdt = zeros(2,1);
    
    % Ecuaciones de estado del convertidor Buck
    dxdt(1) = (1/L) * Uin * d - (1/L) * x(2);
    dxdt(2) = (1/C) * x(1) - (1/(R*C)) * x(2);
end