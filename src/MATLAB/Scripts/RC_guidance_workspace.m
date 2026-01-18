%% RC GUIDANCE WORKSPACE SCRIPT
% Martin K.
% This script simulates the guidance of a fixed wing aircraft whose
% dynamics are described in the RC_MODEL.m function. 
%
% Setting the desired waypoint segments in waypoints.xlsx and running this
% script will result in the simulation running for Tspan seconds. If the
% flight is completed in t < Tspan, the sim will terminate in t seconds and alert the user.
% Otherwise, the sim will last for the full Tspan seconds.
%
% After the sim is done, sim_animation_script is called and draws the
% plane's trajectory, orientation and position in the North, West, Up
% coordinate system.
clc
clear all
close all
linewidth = 2;
d2r = pi/180;
global segmentSelect segment threshold terminate integral_z Td u_prev v_prev loitThreshold
global g PID_debug_out
global integral_T integral_e_diff integral_phi_err theta_start dT_start
global q_err_prev p_err_prev theta_err_prev e_total_prev e_diff_prev phi_prev z_prev

% Setting misc global variables
loitThreshold = 20;
integral_T = 0;
integral_e_diff = 0;
integral_phi_err = 0;
q_err_prev = 0;
p_err_prev = 0;
theta_err_prev = 0;
e_total_prev = 0;
e_diff_prev = 0;

integral_z = 0;
g = 9.81;
terminate = false;

%% Sim and animation parameters
simstep = 1e-3; % simulation step [s]
animstep = 200; % animation step

Tspan = 100; % simulation time end
Td = 1/50;  % discretization time
T_NED2NWU = diag([1 -1 -1]);    % Transform from NED to NWU
T_NWU2NED = T_NED2NWU';         % Transform from NWU to NED

segmentSelect = 1;             % initializing segmentSelect
threshold = 5;                % initializing segment endpoint detection threshold [m]
%% Forming segments from xlsx file
filename = 'waypoints.xlsx';
segment = form_segments_from_xlsx(filename);


% Forming waypoint array for plotting
waypointsNWU = zeros(3,1);
for i = 1:length(segment)
    if strcmp(segment(i).mode, 'line')
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).startPoint; segment(i).startAlt]];
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).endPoint; segment(i).endAlt]];
    else
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).special.centerPoint; segment(i).startAlt]];
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).startPoint; segment(i).startAlt]];
        waypointsNWU = [waypointsNWU T_NED2NWU * [segment(i).endPoint; segment(i).endAlt]];
    end
end

waypointsNWU = waypointsNWU(:, 2:end);

% Processing segments (adding fillets where applicable)
segment = process_segments_w_loiter(segment);

%% Initial conditions
% set to trim conditions
delta_l = 0;
delta_m = -0.0945;
delta_n = 0;
delta_T = 0.3388;
dT_start = delta_T;

x0 = [10 30 -10 9.1019 0 1.1921 0 0 0 0 0.1302 0 delta_l delta_m delta_n delta_T]'; % initial conditions (trim)
u0 = [delta_l delta_m delta_n delta_T]'; % initial control input

n = length(x0);
m = length(u0);

%% Setting various initial values before sim
theta_start = x0(11);
phi_prev = x0(12);
v_prev = norm(x0(4:6), 2);
u_prev = x0(4);
z_prev = x0(3);

u = u0;
x = x0;
x_sampled = x0;
sample_timer = 0;

%% Simming with RK4
dt = simstep;
t_sim = zeros(Tspan/simstep + 1, 1);    % initializing sim time vector
t_current = 0;                          % initial time
X_out = zeros(n, length(t_sim));       % init output state vector for all steps
U_out = zeros(m, length(t_sim));        % init control state vector for all steps
Xdot_out = zeros(n, length(t_sim));
P_goal_out = zeros(3, length(t_sim));   % same thing but for p_goal
p_goal = zeros(3,1);
PID_debug = zeros(7, 1);
% PID_debug_out = zeros(7, length(t_sim));
debugout = zeros(7, 1);

wind = 0*ones(2,1);

% Going from t0 to Tspan
for i = 1:length(t_sim)+1

    t_sim(i) = t_current;   % storing sim time for plotting
    sample_timer = sample_timer + simstep;  % storing time to determine when to sample

    % if its time to sample, refresh get new updated reference and use it
    % to generate control signal
    if sample_timer >= Td
        Rot_phi = [1 0 0;
            0 cos(x_sampled(10)) sin(x_sampled(10));
            0 -sin(x_sampled(10)) cos(x_sampled(10))];

        Rot_theta = [cos(x_sampled(11)) 0 -sin(x_sampled(11));
            0 1 0;
            sin(x_sampled(11)) 0 cos(x_sampled(11))];

        Rot_psi = [ cos(x_sampled(12)) sin(x_sampled(12)) 0;
            -sin(x_sampled(12)) cos(x_sampled(12)) 0;
            0       0     1];

        R_NED2b = Rot_phi*Rot_theta*Rot_psi;  % rotacija iz NED u body
        R_b2NED = R_NED2b';

        V = R_b2NED * x_sampled(4:6);   % velocity in NED
        [out, p_goal] = L1_guidance_aug(x_sampled(1:3), V);   % running L1 guidance algorithm
        % u = MPC_Controller_w_actuator_dyn(x_sampled, u, p_ref, Td);    % calculating MPC control
        [u, debugout] = Cascade_Controller(out(1), out(2), out(3), x_sampled, V); % running cascade loops
        sample_timer = 0;   % resetting sample timer
    end

    % Integrating with RK4
    k1 = RC_MODEL(u, x, wind);
    k2 = RC_MODEL(u, x + 0.5*dt*k1, wind);
    k3 = RC_MODEL(u, x + 0.5*dt*k2, wind);
    k4 = RC_MODEL(u, x + dt*k3, wind);
    x = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    x_sampled = x;  % recording sample in case its time to do generate control

    X_out(:,i) = x; % storing states for plotting
    U_out(:,i) = u; % storing outputs for plotting
    Xdot_out(:, i) = k1; % storing xdot
    P_goal_out(:, i) = p_goal;  % storing p_goal for plotting
    %PID_debug_out(:, i) = debugout;


    t_current = t_current + simstep;    % updating current sim time
    fprintf("Current sim time: %f \n", t_current);  % displaying sim time

    if terminate        % check if its time to end sim or if fault has appeared (NaN in jacobian, MPC or PP)
        break
    end
end

%run('sim_animation_script.m');

