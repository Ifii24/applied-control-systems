% Aristotle University of Thessaloniki
% School of Mechanical Engineering
% Automatic Control Laboratory
%
% PID controller for magnetic train catching falling cubes on inclined rail.
%
% Part of coursework simulations for the Automatic Control course.
%
% Run this file directly. All dependencies must be in the same folder.

% =========================================================================
% PID Controller - Magnetic Train Catching Falling Cubes
% Converted from Python by: python_pid_train.py
% =========================================================================
close all; clear all; clc;

% --- ONLY CHANGE THESE INPUTS ---
trials      = 3;
incl_angle  = pi/6 * 1;   % Keep between 0 and +pi/6 radians
g           = 10;
mass_cart   = 100;         % [kg]

% tuned by trial and error:
K_p = 300;
K_d = 300;  % derivative damps the oscillations well
K_i = 10;   % keep integral small to avoid windup on the incline
% ---------------------------------

trials_global = trials;
dt   = 0.02;
t0   = 0;
t_end = 5;
t    = t0:dt:t_end;
N    = length(t);

F_g  = -mass_cart * g;
F_ga_t = F_g * sin(incl_angle); % Tangential component of gravity

init_pos_x      = 120;
init_pos_y      = 120*tan(incl_angle) + 6.5;
init_displ_rail = sqrt(init_pos_x^2 + init_pos_y^2);
init_vel_rail   = 0;
init_a_rail     = 0;
init_pos_x_global = init_pos_x;

% Preallocate - rows = trials, cols = time
displ_rail   = zeros(trials, N);
v_rail       = zeros(trials, N);
a_rail       = zeros(trials, N);
pos_x_train  = zeros(trials, N);
pos_y_train  = zeros(trials, N);
e            = zeros(trials, N);
e_dot        = zeros(trials, N);
e_int        = zeros(trials, N);
pos_x_cube   = zeros(trials, N);
pos_y_cube   = zeros(trials, N);

history = ones(1, trials);
trials_left = trials;

while trials_left > 0
    % Random cube drop position
    rand_h = rand * 120;
    rand_v = 20 + 120*tan(incl_angle) + 6.5 + rand*20;
    pos_x_cube_ref = rand_h;
    pos_y_cube_ref = rand_v;

    times = trials_global - trials_left + 1; % 1-indexed
    pos_x_cube(times,:) = pos_x_cube_ref;
    pos_y_cube(times,:) = pos_y_cube_ref - g/2 * t.^2;

    win   = false;
    delta = 1;
    change = 0;

    % PID simulation loop
    for i = 2:N
        if i == 2
            displ_rail(times,1)  = init_displ_rail;
            pos_x_train(times,1) = init_pos_x;
            pos_y_train(times,1) = init_pos_y;
            v_rail(times,1)      = init_vel_rail;
            a_rail(times,1)      = init_a_rail;
        end

        % Horizontal error
        e(times, i-1) = pos_x_cube_ref - pos_x_train(times, i-1);

        if i > 2
            e_dot(times, i-1) = (e(times,i-1) - e(times,i-2)) / dt;
            e_int(times, i-1) = e_int(times,i-2) + (e(times,i-2) + e(times,i-1))/2 * dt;
        end
        if i == N
            e(times, N)     = e(times, N-1);
            e_dot(times, N) = e_dot(times, N-1);
            e_int(times, N) = e_int(times, N-1);
        end

        % PID control force
        F_a   = K_p*e(times,i-1) + K_d*e_dot(times,i-1) + K_i*e_int(times,i-1);
        F_net = F_a + F_ga_t;

        a_rail(times,i)   = F_net / mass_cart;
        v_rail(times,i)   = v_rail(times,i-1) + (a_rail(times,i-1)+a_rail(times,i))/2 * dt;
        displ_rail(times,i) = displ_rail(times,i-1) + (v_rail(times,i-1)+v_rail(times,i))/2 * dt;
        pos_x_train(times,i) = displ_rail(times,i) * cos(incl_angle);
        pos_y_train(times,i) = displ_rail(times,i) * sin(incl_angle) + 6.5;

        % Try to catch
        caught_x = (pos_x_train(times,i)-5 < pos_x_cube(times,i)+3) && ...
                   (pos_x_train(times,i)+5 > pos_x_cube(times,i)-3);
        caught_y = (pos_y_train(times,i)+3 < pos_y_cube(times,i)-2) && ...
                   (pos_y_train(times,i)+8 > pos_y_cube(times,i)+2);

        if caught_x && caught_y || win
            win = true;
            if delta == 1
                change = pos_x_train(times,i) - pos_x_cube(times,i);
                delta  = 0;
            end
            pos_x_cube(times,i) = pos_x_train(times,i) - change;
            pos_y_cube(times,i) = pos_y_train(times,i) + 5;
        end
    end

    init_displ_rail = displ_rail(times,end);
    init_pos_x      = pos_x_train(times,end) + v_rail(times,end)*cos(incl_angle)*dt;
    init_pos_y      = pos_y_train(times,end) + v_rail(times,end)*sin(incl_angle)*dt;
    init_vel_rail   = v_rail(times,end);
    init_a_rail     = a_rail(times,end);
    history(times)  = delta;
    trials_left     = trials_left - 1;
end

% --- Plots ---
figure('Color',[0.8 0.8 0.8],'Position',[50 50 1400 800]);

for tr = 1:trials_global
    % Main animation window (static final frame)
    subplot(4,3,[1 2 4 5 7 8]);
    set(gca,'Color',[0.9 0.9 0.9]); hold on;
    rail_x = [0, init_pos_x_global];
    rail_y = [5, init_pos_x_global*tan(incl_angle)+5];
    plot(rail_x, rail_y, 'k', 'LineWidth', 6);
    plot(pos_x_train(tr,:), pos_y_train(tr,:), 'b', 'LineWidth', 2);
    plot(pos_x_cube(tr,:),  pos_y_cube(tr,:),  'k', 'LineWidth', 1);
    xlim([0 init_pos_x_global]);
    ylim([0 init_pos_x_global]);
    grid on;

    % Displacement
    subplot(4,3,3);
    set(gca,'Color',[0.9 0.9 0.9]); hold on;
    plot(t, displ_rail(tr,:), '-b', 'LineWidth', 2);
    xlabel('time [s]'); ylabel('displacement on rails [m]');
    grid on;

    % Velocity
    subplot(4,3,6);
    set(gca,'Color',[0.9 0.9 0.9]); hold on;
    plot(t, v_rail(tr,:), '-b', 'LineWidth', 2);
    xlabel('time [s]'); ylabel('velocity on rails [m/s]');
    grid on;

    % Acceleration
    subplot(4,3,9);
    set(gca,'Color',[0.9 0.9 0.9]); hold on;
    plot(t, a_rail(tr,:), '-b', 'LineWidth', 2);
    xlabel('time [s]'); ylabel('accel. [m/s^2]');
    grid on;

    % Error
    subplot(4,3,10);
    set(gca,'Color',[0.9 0.9 0.9]); hold on;
    plot(t, e(tr,:), '-b', 'LineWidth', 2);
    xlabel('time [s]'); ylabel('horiz. error [m]');
    grid on;

    % Error derivative
    subplot(4,3,11);
    set(gca,'Color',[0.9 0.9 0.9]); hold on;
    plot(t, e_dot(tr,:), '-b', 'LineWidth', 2);
    xlabel('time [s]'); ylabel('d(error)/dt [m/s]');
    grid on;

    % Error integral
    subplot(4,3,12);
    set(gca,'Color',[0.9 0.9 0.9]); hold on;
    plot(t, e_int(tr,:), '-b', 'LineWidth', 2);
    xlabel('time [s]'); ylabel('int(error) [m*s]');
    grid on;
end

if sum(history) == 0
    annotation('textbox',[0.35 0.45 0.3 0.1],'String','CONGRATS! YOU DID IT!',...
        'Color','g','FontSize',16,'EdgeColor','g','BackgroundColor',[0.9 0.9 0.9]);
else
    annotation('textbox',[0.3 0.45 0.4 0.1],'String','DON''T GIVE UP! YOU CAN DO IT!',...
        'Color','r','FontSize',16,'EdgeColor','r','BackgroundColor',[0.9 0.9 0.9]);
end
