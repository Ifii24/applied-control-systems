% Aristotle University of Thessaloniki
% School of Mechanical Engineering
% Automatic Control Laboratory
%
% Support functions for the lateral-only MPC car simulation.
%
% Part of coursework simulations for the Automatic Control course.
%
% Run this file directly. All dependencies must be in the same folder.

function constants = support_files_car()
% =========================================================================
% Support file for MPC Car Lateral Control
% Converted from Python by: support_files_car.py
% =========================================================================

% --- Vehicle constants ---
m   = 1500;
Iz  = 3000;
Caf = 19000;
Car = 33000;
lf  = 2;
lr  = 3;
Ts  = 0.02;

% --- MPC weights (diagonal matrices) ---
Q = eye(2);   % Weights for outputs (all samples except last)
S = eye(2);   % Weights for final horizon outputs
R = 1;        % Weight for input

% --- MPC and simulation settings ---
outputs     = 2;   % psi and Y
hz          = 20;  % Horizon period
x_dot       = 20;  % Longitudinal velocity [m/s]
lane_width  = 7;   % [m]
nr_lanes    = 5;
r           = 4;   % Trajectory amplitude
f           = 0.01;% Trajectory frequency
time_length = 10;  % [s]
trajectory  = 3;   % Choose 1, 2, or 3

% --- PID settings (optional, PID_switch=0 means MPC only) ---
PID_switch = 0;
Kp_yaw = 7; Kd_yaw = 3; Ki_yaw = 5;
Kp_Y   = 7; Kd_Y   = 3; Ki_Y   = 5;

constants = struct('m',m,'Iz',Iz,'Caf',Caf,'Car',Car,'lf',lf,'lr',lr,...
    'Ts',Ts,'Q',Q,'S',S,'R',R,'outputs',outputs,'hz',hz,'x_dot',x_dot,...
    'r',r,'f',f,'time_length',time_length,'lane_width',lane_width,...
    'PID_switch',PID_switch,'Kp_yaw',Kp_yaw,'Kd_yaw',Kd_yaw,'Ki_yaw',Ki_yaw,...
    'Kp_Y',Kp_Y,'Kd_Y',Kd_Y,'Ki_Y',Ki_Y,'trajectory',trajectory);
end

% =========================================================================
function [psiInt, x, y] = trajectory_generator(t, constants)
% Generates the reference trajectory for the car
% =========================================================================
x_dot      = constants.x_dot;
trajectory = constants.trajectory;
r          = constants.r;
f          = constants.f;
lane_width = constants.lane_width;

x = linspace(0, x_dot*t(end), length(t));

if trajectory == 1
    y = -9 * ones(1, length(t));
elseif trajectory == 2
    y = 9 * tanh(t - t(end)/2);
elseif trajectory == 3
    aaa = -28/100^2;
    aaa = aaa / 1.1;
    if aaa < 0
        bbb = 14;
    else
        bbb = -14;
    end
    y_1 = aaa*(x + lane_width - 100).^2 + bbb;
    y_2 = 2*r*sin(2*pi*f*x);
    y   = (y_1 + y_2) / 2;
else
    error('For trajectory, only choose 1, 2, or 3.');
end

dx = diff(x);
dy = diff(y);

psi    = zeros(1, length(x));
psiInt = psi;
psi(1) = atan2(dy(1), dx(1));
psi(2:end) = atan2(dy, dx);

dpsi      = diff(psi);
psiInt(1) = psi(1);
for i = 2:length(psiInt)
    if dpsi(i-1) < -pi
        psiInt(i) = psiInt(i-1) + (dpsi(i-1) + 2*pi);
    elseif dpsi(i-1) > pi
        psiInt(i) = psiInt(i-1) + (dpsi(i-1) - 2*pi);
    else
        psiInt(i) = psiInt(i-1) + dpsi(i-1);
    end
end
end

% =========================================================================
function [Ad, Bd, Cd, Dd] = state_space(constants)
% Forms the discrete state-space matrices for the bicycle model
% =========================================================================
m   = constants.m;
Iz  = constants.Iz;
Caf = constants.Caf;
Car = constants.Car;
lf  = constants.lf;
lr  = constants.lr;
Ts  = constants.Ts;
x_dot = constants.x_dot;

A1 = -(2*Caf+2*Car)/(m*x_dot);
A2 = -x_dot - (2*Caf*lf - 2*Car*lr)/(m*x_dot);
A3 = -(2*lf*Caf - 2*lr*Car)/(Iz*x_dot);
A4 = -(2*lf^2*Caf + 2*lr^2*Car)/(Iz*x_dot);

A = [A1, 0, A2, 0;
      0, 0,  1, 0;
     A3, 0, A4, 0;
      1, x_dot, 0, 0];

B = [2*Caf/m; 0; 2*lf*Caf/Iz; 0];
C = [0 1 0 0; 0 0 0 1];
D = 0;

% Discretise - forward Euler
Ad = eye(size(A,1)) + Ts*A;
Bd = Ts*B;
Cd = C;
Dd = D;
end

% =========================================================================
function [Hdb, Fdbt, Cdb, Adc] = mpc_simplification(Ad, Bd, Cd, Dd, hz, constants)
% Builds the compact MPC cost function matrices
% =========================================================================
Q = constants.Q;
S = constants.S;
R = constants.R;

nb = size(Bd,2);
na = size(Ad,1);
nc = size(Cd,1);

A_aug = [Ad, Bd; zeros(nb,na), eye(nb)];
B_aug = [Bd; eye(nb)];
C_aug = [Cd, zeros(nc,nb)];

CQC = C_aug' * Q * C_aug;
CSC = C_aug' * S * C_aug;
QC  = Q * C_aug;
SC  = S * C_aug;

nCQC = size(CQC,1);
nQC  = size(QC,1);
nR   = size(R,1);
nB   = size(B_aug,1);
nA   = size(A_aug,1);

Qdb = zeros(nCQC*hz, nCQC*hz);
Tdb = zeros(nQC*hz,  size(QC,2)*hz);
Rdb = zeros(nR*hz,   nR*hz);
Cdb = zeros(nB*hz,   nb*hz);
Adc = zeros(nA*hz,   nA);

for i = 1:hz
    if i == hz
        Qdb((i-1)*nCQC+1:i*nCQC, (i-1)*nCQC+1:i*nCQC) = CSC;
        Tdb((i-1)*nQC+1:i*nQC,   (i-1)*size(SC,2)+1:i*size(SC,2)) = SC;
    else
        Qdb((i-1)*nCQC+1:i*nCQC, (i-1)*nCQC+1:i*nCQC) = CQC;
        Tdb((i-1)*nQC+1:i*nQC,   (i-1)*size(QC,2)+1:i*size(QC,2)) = QC;
    end
    Rdb((i-1)*nR+1:i*nR, (i-1)*nR+1:i*nR) = R;
    for j = 1:hz
        if j <= i
            Cdb((i-1)*nB+1:i*nB, (j-1)*nb+1:j*nb) = A_aug^((i)-(j)) * B_aug;
        end
    end
    Adc((i-1)*nA+1:i*nA, 1:nA) = A_aug^i;
end

Hdb  = Cdb' * Qdb * Cdb + Rdb;
temp = Adc' * Qdb * Cdb;
temp2= -Tdb * Cdb;
Fdbt = [temp; temp2];
end

% =========================================================================
function new_states = open_loop_new_states(states, U1, constants)
% Integrates the nonlinear car model one timestep forward
% =========================================================================
m   = constants.m;
Iz  = constants.Iz;
Caf = constants.Caf;
Car = constants.Car;
lf  = constants.lf;
lr  = constants.lr;
Ts  = constants.Ts;
x_dot = constants.x_dot;

y_dot   = states(1);
psi     = states(2);
psi_dot = states(3);
Y       = states(4);

sub_loop = 30;
for i = 1:sub_loop
    y_dot_dot   = -(2*Caf+2*Car)/(m*x_dot)*y_dot + (-x_dot-(2*Caf*lf-2*Car*lr)/(m*x_dot))*psi_dot + 2*Caf/m*U1;
    psi_dot_dot = -(2*lf*Caf-2*lr*Car)/(Iz*x_dot)*y_dot - (2*lf^2*Caf+2*lr^2*Car)/(Iz*x_dot)*psi_dot + 2*lf*Caf/Iz*U1;
    Y_dot       = sin(psi)*x_dot + cos(psi)*y_dot;

    y_dot   = y_dot   + y_dot_dot   * Ts/sub_loop;
    psi     = psi     + psi_dot     * Ts/sub_loop;
    psi_dot = psi_dot + psi_dot_dot * Ts/sub_loop;
    Y       = Y       + Y_dot       * Ts/sub_loop;
end

new_states = [y_dot; psi; psi_dot; Y];
end
