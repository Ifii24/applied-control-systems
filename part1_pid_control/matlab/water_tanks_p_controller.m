% Aristotle University of Thessaloniki
% School of Mechanical Engineering
% Automatic Control Laboratory
%
% Proportional controller simulation on three water tanks
% Trapezoidal integration, piecewise and sinusoidal references.
%
% Part of coursework simulations for the Automatic Control course.
%
% Run this file directly. All dependencies must be in the same folder.

% =========================================================================
% Water Tanks - Proportional Controller
% Converted from Python by: calculus_sim_waterTanks_Kp_controller.py
% =========================================================================
close all; clear all; clc;

% --- Parameters ---
radius      = 5;       % Radius of the tank
bottom      = 0;       % Min volume
final_volume= 100;     % Max volume [m^3]
dVol        = 10;      % Y-axis tick spacing
width_ratio = 1;
dt          = 0.04;    % Time step [s]
t0          = 0;
t_end       = 50;
t           = t0:dt:t_end;
density_water = 1000;  % [kg/m^3]

% tried Kp=500 first - convergence too slow for tank 1
Kp1 = 1000;
Kp2 = 1000;
Kp3 = 5000;  % higher gain needed for sinusoidal reference tracking

% Initial volumes
vol_o1_i = 30; vol_r1_i = 70;
vol_o2_i = 40; vol_r2_i = 10;
vol_o3_i = 50; vol_r3_i = 20;

N = length(t);

% Preallocate vectors
vol_r1      = zeros(1,N); vol_r1(1) = vol_r1_i;
volume_Tank1= zeros(1,N); volume_Tank1(1) = vol_o1_i;
error1      = zeros(1,N);
m_dot1      = zeros(1,N);

vol_r2      = zeros(1,N); vol_r2(1) = vol_r2_i;
volume_Tank2= zeros(1,N); volume_Tank2(1) = vol_o2_i;
error2      = zeros(1,N);
m_dot2      = zeros(1,N);

% Tank 3 has a time-varying sinusoidal reference
vol_r3      = vol_o3_i + 1*t.*sin(2*pi*(0.005*t).*t);
volume_Tank3= zeros(1,N);
error3      = zeros(1,N);
m_dot3      = zeros(1,N);

% Temporary variables for tank 2 piecewise reference
time_temp2 = 0;
temp2      = 0;

% --- Simulation loop ---
for i = 2:N
    % Piecewise reference for tanks 1 and 2
    if i < 300
        vol_r1(i) = vol_r1_i;
        vol_r2(i) = vol_r2_i + 3*t(i);
    elseif i < 600
        vol_r1(i) = 20;
        vol_r2(i) = vol_r2_i + 3*t(i);
        time_temp2 = t(i);
        temp2      = vol_r2(i);
    elseif i < 900
        vol_r1(i) = 90;
        vol_r2(i) = temp2 - 1*(t(i) - time_temp2);
    else
        vol_r1(i) = 50;
        vol_r2(i) = temp2 - 1*(t(i) - time_temp2);
    end

    % Errors
    error1(i-1) = vol_r1(i-1) - volume_Tank1(i-1);
    error2(i-1) = vol_r2(i-1) - volume_Tank2(i-1);
    error3(i-1) = vol_r3(i-1) - volume_Tank3(i-1);

    % Control inputs
    m_dot1(i) = Kp1 * error1(i-1);
    m_dot2(i) = Kp2 * error2(i-1);
    m_dot3(i) = Kp3 * error3(i-1);

    % Numerical integration - trapezoidal rule
    volume_Tank1(i) = volume_Tank1(i-1) + (m_dot1(i-1)+m_dot1(i))/(2*density_water)*dt;
    volume_Tank2(i) = volume_Tank2(i-1) + (m_dot2(i-1)+m_dot2(i))/(2*density_water)*dt;
    volume_Tank3(i) = volume_Tank3(i-1) + (m_dot3(i-1)+m_dot3(i))/(2*density_water)*dt;
end

% --- Plots ---
figure('Color',[0.8 0.8 0.8],'Position',[100 100 1200 675]);

% Tank 1
subplot(2,3,1);
set(gca,'Color',[0.9 0.9 0.9]);
hold on;
area(t, volume_Tank1, 'FaceColor','royalblue','EdgeColor','none');
plot(t, vol_r1, 'r', 'LineWidth', 2);
ylim([bottom final_volume]);
ylabel('tank volume [m^3]');
title('Tank 1');
grid on;

% Tank 2
subplot(2,3,2);
set(gca,'Color',[0.9 0.9 0.9]);
hold on;
area(t, volume_Tank2, 'FaceColor','royalblue','EdgeColor','none');
plot(t, vol_r2, 'r', 'LineWidth', 2);
ylim([bottom final_volume]);
title('Tank 2');
grid on;

% Tank 3
subplot(2,3,3);
set(gca,'Color',[0.9 0.9 0.9]);
hold on;
area(t, volume_Tank3, 'FaceColor','royalblue','EdgeColor','none');
plot(t, vol_r3, 'r', 'LineWidth', 2);
ylim([bottom final_volume]);
title('Tank 3');
grid on;

% Bottom panel - all tanks over time
subplot(2,3,4:6);
set(gca,'Color',[0.9 0.9 0.9]);
hold on;
plot(t, volume_Tank1, 'blue',  'LineWidth', 3, 'DisplayName', 'Tank 1');
plot(t, volume_Tank2, 'green', 'LineWidth', 3, 'DisplayName', 'Tank 2');
plot(t, volume_Tank3, 'red',   'LineWidth', 3, 'DisplayName', 'Tank 3');
plot(t, vol_r1, 'r--', 'LineWidth', 1, 'HandleVisibility','off');
plot(t, vol_r2, 'r--', 'LineWidth', 1, 'HandleVisibility','off');
plot(t, vol_r3, 'r--', 'LineWidth', 1, 'HandleVisibility','off');
xlim([0 t_end]);
ylim([0 final_volume]);
ylabel('tank volume [m^3]');
xlabel('time [s]');
legend('Location','northeast');
grid on;
