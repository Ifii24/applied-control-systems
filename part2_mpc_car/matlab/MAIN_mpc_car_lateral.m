% Aristotle University of Thessaloniki
% School of Mechanical Engineering
% Automatic Control Laboratory
%
% Main: MPC for autonomous car lateral control only (simpler version)
% Fixed longitudinal speed, one input (steering angle), unconstrained.
%
% Part of coursework simulations for the Automatic Control course.
%
% Run this file directly. All dependencies must be in the same folder.

% =========================================================================
% MAIN - MPC Car Lateral Control
% Converted from Python by: MAIN_MPC_car_lateral.py
%
% Requires: support_files_car.m in the same folder
% =========================================================================
close all; clear all; clc;

% --- Load constants ---
constants   = support_files_car();
Ts          = constants.Ts;
outputs     = constants.outputs;   % 2: psi and Y
hz          = constants.hz;        % Horizon period
hz_original = hz;
x_dot       = constants.x_dot;
time_length = constants.time_length;
PID_switch  = constants.PID_switch;

% --- Generate reference trajectory ---
t = 0:Ts:time_length;
[psi_ref, X_ref, Y_ref] = trajectory_generator(t, constants);
sim_length = length(t);

% Build reference signal vector: [psi_ref_0, Y_ref_0, psi_ref_1, Y_ref_1, ...]
refSignals = zeros(1, length(X_ref)*outputs);
k = 1;
for i = 1:outputs:length(refSignals)
    refSignals(i)   = psi_ref(k);
    refSignals(i+1) = Y_ref(k);
    k = k + 1;
end

% --- Initial states ---
y_dot   = 0;
psi     = 0;
psi_dot = 0;
Y       = Y_ref(1) + 10;  % Start 10m off the reference
states  = [y_dot; psi; psi_dot; Y];

statesTotal    = zeros(sim_length, 4);
statesTotal(1,:) = states';
psi_opt_total  = zeros(sim_length, hz_original);
Y_opt_total    = zeros(sim_length, hz_original);

% --- Initial input ---
U1     = 0;
UTotal = zeros(1, sim_length);
UTotal(1) = U1;

% Extraction matrices for predicted psi and Y
n_states = 4;
C_psi_opt = zeros(hz_original, (n_states+1)*hz_original);
for i = 1:hz_original
    C_psi_opt(i, i+1 + (n_states+1)*(i-1)) = 1;
end
C_Y_opt = zeros(hz_original, (n_states+1)*hz_original);
for i = 1:hz_original
    C_Y_opt(i, i+3 + (n_states+1)*(i-1)) = 1;
end

% --- Discrete state space matrices (constant throughout simulation) ---
[Ad, Bd, Cd, Dd] = state_space(constants);

% --- MPC matrices (regenerated only when hz shrinks at end) ---
[Hdb, Fdbt, Cdb, Adc] = mpc_simplification(Ad, Bd, Cd, Dd, hz, constants);

% --- PID init ---
if PID_switch == 1
    e_int_pid_yaw = 0;
    e_int_pid_Y   = 0;
    old_states    = states;
end

% =========================================================================
% MAIN SIMULATION LOOP
% =========================================================================
k = 0;
for i = 1:sim_length-1

    % Augmented state: [states; U1]
    x_aug_t = [states; U1];

    % Extract reference window from NOW to NOW+hz
    k = k + outputs;
    if k + outputs*hz <= length(refSignals)
        r_vec = refSignals(k : k + outputs*hz - 1)';
    else
        r_vec = refSignals(k : end)';
        hz    = hz - 1;
    end

    % Regenerate MPC matrices if horizon is shrinking
    if hz < hz_original
        [Hdb, Fdbt, Cdb, Adc] = mpc_simplification(Ad, Bd, Cd, Dd, hz, constants);
        % Trim extraction matrices
        C_psi_opt_hz = C_psi_opt(1:hz, 1:(n_states+1)*hz);
        C_Y_opt_hz   = C_Y_opt(1:hz,   1:(n_states+1)*hz);
    else
        C_psi_opt_hz = C_psi_opt;
        C_Y_opt_hz   = C_Y_opt;
    end

    % Solve MPC: du = -H^{-1} * F^T
    ft   = [x_aug_t; r_vec]' * Fdbt;
    du   = -Hdb \ ft';
    x_aug_opt = Cdb*du + Adc*x_aug_t;

    % Extract predicted trajectories
    psi_opt = C_psi_opt_hz(1:hz, 1:(n_states+1)*hz) * x_aug_opt;
    Y_opt   = C_Y_opt_hz(1:hz,   1:(n_states+1)*hz) * x_aug_opt;
    psi_opt_total(i+1, 1:hz) = psi_opt';
    Y_opt_total(i+1,   1:hz) = Y_opt';

    % Update input
    U1 = U1 + du(1);

    % --- Optional PID override ---
    if PID_switch == 1 && i > 1
        e_pid_yaw_im1 = psi_ref(i-1) - old_states(2);
        e_pid_yaw_i   = psi_ref(i)   - states(2);
        e_dot_pid_yaw = (e_pid_yaw_i - e_pid_yaw_im1) / Ts;
        e_int_pid_yaw = e_int_pid_yaw + (e_pid_yaw_im1 + e_pid_yaw_i)/2 * Ts;
        U1_yaw = constants.Kp_yaw*e_pid_yaw_i + constants.Kd_yaw*e_dot_pid_yaw + constants.Ki_yaw*e_int_pid_yaw;

        e_pid_Y_im1 = Y_ref(i-1) - old_states(4);
        e_pid_Y_i   = Y_ref(i)   - states(4);
        e_dot_pid_Y = (e_pid_Y_i - e_pid_Y_im1) / Ts;
        e_int_pid_Y = e_int_pid_Y + (e_pid_Y_im1 + e_pid_Y_i)/2 * Ts;
        U1_Y = constants.Kp_Y*e_pid_Y_i + constants.Kd_Y*e_dot_pid_Y + constants.Ki_Y*e_int_pid_Y;

        U1 = U1_yaw + U1_Y;
        old_states = states;
    end

    % Clamp steering angle
    U1 = max(-pi/6, min(pi/6, U1));

    UTotal(i+1) = U1;

    % Integrate nonlinear model
    states = open_loop_new_states(states, U1, constants);
    statesTotal(i+1,:) = states';
end

% =========================================================================
% PLOTS
% =========================================================================
lf_car = constants.lf;
lr_car = constants.lr;
lane_width = constants.lane_width;

% --- Figure 1: Car path ---
figure('Color',[0.8 0.8 0.8],'Position',[50 50 1200 700]);

subplot(3,1,1);
set(gca,'Color',[0.9 0.9 0.9]); hold on;
plot(X_ref, Y_ref, 'b', 'LineWidth', 1, 'DisplayName', 'Reference trajectory');
plot(X_ref, statesTotal(:,4), '--r', 'LineWidth', 2, 'DisplayName', 'Car position');
for lane = [-2 -1 0 1 2]
    yline(lane*lane_width + lane_width/2, 'k', 'LineWidth', 0.5, 'HandleVisibility','off');
end
ylabel('Y-distance [m]', 'FontSize', 12);
legend('Location','best');
grid on;
title('Car Lateral MPC - Path');

% --- Figure 2: Steering, yaw, Y over time ---
subplot(3,1,2);
set(gca,'Color',[0.9 0.9 0.9]); hold on;
plot(t, UTotal, 'r', 'LineWidth', 2, 'DisplayName', 'Steering angle [rad]');
xlabel('time [s]'); ylabel('steering [rad]', 'FontSize', 12);
legend; grid on;

subplot(3,1,3);
set(gca,'Color',[0.9 0.9 0.9]); hold on;
plot(t, psi_ref,         'b',   'LineWidth', 2, 'DisplayName', 'Yaw ref [rad]');
plot(t, statesTotal(:,2),'--r', 'LineWidth', 2, 'DisplayName', 'Yaw angle [rad]');
xlabel('time [s]'); ylabel('psi [rad]', 'FontSize', 12);
legend; grid on;

figure('Color',[0.8 0.8 0.8]);
set(gca,'Color',[0.9 0.9 0.9]); hold on;
plot(t, Y_ref,           'b',   'LineWidth', 2, 'DisplayName', 'Y ref [m]');
plot(t, statesTotal(:,4),'--r', 'LineWidth', 2, 'DisplayName', 'Y position [m]');
xlabel('time [s]'); ylabel('Y position [m]', 'FontSize', 12);
legend; grid on;
title('Car Lateral Position Tracking');
