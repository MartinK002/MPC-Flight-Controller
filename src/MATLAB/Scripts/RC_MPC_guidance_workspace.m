clc
clear all
close all
linewidth = 2;
d2r = pi/180;
global segmentSelect segment threshold terminate integral_z Td R u_prev v_prev
global g PID_debug_out
global integral_T integral_e_diff integral_phi_err theta_start dT_start
global q_err_prev p_err_prev theta_err_prev e_total_prev e_diff_prev phi_prev z_prev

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

%% Sim and animation nonsense
simstep = 1e-3; % simulation step [s]
animstep = 100; % animation step

Tspan = 5; % simulation time end
Td = 1/50;  % discretization time
T_NED2NWU = diag([1 -1 -1]);    % Transform from NED to NWU
T_NWU2NED = T_NED2NWU';         % Transform from NWU to NED

segmentSelect = 1;             % initializing segmentSelect
threshold = 5;                % initializing segment endpoint detection threshold [m]

%% Defining waypoints in NWU
R = 20;
% Waypoints in NWU
p0 = [10; 0; 10];
p1 = [150; 0; 20];
p2 = [100; 100; 15];
p3 = [10; 100; 15];
p4 = [10; 0; 10];

waypointsNWU = [p0 p1 p2 p3 p4];
waypoint_speed = [10 10 9 9];   % desired speed on each segment

% transforming NWU waypoints to NED for use in PP guidance
for i = 1:size(waypointsNWU, 2)
    waypoints(:, i) = T_NWU2NED * waypointsNWU(:, i);
end

% creating segment struct with points and extra parameters
for i=1:size(waypoints, 2) - 1
    segment(i).mode = 'line';
    segment(i).startPoint = waypoints(1:2, i);
    segment(i).startAlt = waypoints(3, i);
    segment(i).endPoint = waypoints(1:2, i+1);
    segment(i).endAlt = waypoints(3, i+1);

    if isequal(segment(i).mode, 'line')
        segment(i).special.centerPoint = [0; 0];
    end

    segment(i).special.turnDir = 0;
    segment(i).special.speed = waypoint_speed(i);
    segment(i).special.radius = inf;
end

segment = process_segments(segment);

% initial control (trim)
delta_l = 0;
delta_m = -0.0945;
delta_n = 0;
delta_T = 0.3388;
dT_start = delta_T;

x0 = [10 30 -10 9.1019 0 1.1921 0 0 0 0 0.1302 0 delta_l delta_m delta_n delta_T]'; % initial conditions (trim)
u0 = [delta_l delta_m delta_n delta_T]'; % initial control input

n = length(x0);
m = length(u0);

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
P_goal_out = zeros(3, length(t_sim));   % same thing but for p_goal
p_goal = zeros(3,1);
PID_debug = zeros(7, 1);
PID_debug_out = zeros(7, length(t_sim));
debugout = zeros(7, 1);
% Going from t0 to Tspan
for i = 1:length(t_sim)+1

    t_sim(i) = t_current;   % storing sim time for plotting
    sample_timer = sample_timer + simstep;  % storing time to determine when to sample

    % if its time to sample, refresh get new updated reference and use it
    % to generate MPC control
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

        V = R_b2NED * x_sampled(4:6);
        [out, p_goal] = L1_TECS_guidance(x_sampled(1:3), V);   % reference + goal point for debugging
        % u = MPC_Controller_w_actuator_dyn(x_sampled, u, p_ref, Td);    % calculating MPC control
        [u, debugout] = IPD_Controller_alt_rates(out(1), out(2), out(3), x_sampled, V);
        sample_timer = 0;   % resetting sample timer
    end

    % Integrating with RK4
    k1 = RC_MODEL(u, x);
    k2 = RC_MODEL(u, x + 0.5*dt*k1);
    k3 = RC_MODEL(u, x + 0.5*dt*k2);
    k4 = RC_MODEL(u, x + dt*k3);
    x = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    x_sampled = x;  % recording sample in case its time to do generate control

    X_out(:,i) = x; % storing states for plotting
    U_out(:,i) = u; % storing outputs for plotting
    P_goal_out(:, i) = p_goal;  % storing p_goal for plotting
    PID_debug_out(:, i) = debugout;

    t_current = t_current + simstep;    % updating current sim time
    fprintf("Current sim time: %f \n", t_current);  % displaying sim time

    if terminate        % check if its time to end sim or if fault has appeared (NaN in jacobian, MPC or PP)
        break
    end
end

