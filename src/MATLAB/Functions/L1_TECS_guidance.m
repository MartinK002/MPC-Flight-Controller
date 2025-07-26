function out = L1_TECS_guidance(p, V)
%L1_GUIDANCE Summary of this function goes here
%   Detailed explanation goes here

% TODO: -implement case where path is circular arc
%       -implement fix for situation where plane is far off track when
%        guidance starts

global segment_select waypoints waypoint_speed threshold terminate integral_z Td
global theta_start

P_L = 10;
zeta_L = 0.707;

%% Getting current segment
segment = waypoints(:, segment_select:segment_select + 1);

%% Identifying current waypoint interval and speed
p_0 = segment(:,1);
p_1 = segment(:,2);
u = segment_vars(1, segment_select);
R = segment_vars(2, segment_select);
s_loit = segment_vars(3, segment_select);


d = p_1 - p_0;  % current segment
v = p - p_0;    % difference between real position and start of line segment
e = p_1 - p;    % difference between endpoint and real position

% Check to see if distance to endpoint of current segment is below
% threshold (squared)
if dot(e,e) < threshold
    segment_select = segment_select + 1;
    if segment_select >= size(waypoints, 2)
        terminate = true;
        fprintf("Guidance terminated. Final waypoint reached. \n")
    end
end

%% Calculating closest point on segment
t = dot(v,d) / dot(d,d);   % the idea is to project v onto d and using that to find closest point on the line segment to the plane

t_clamped = max(0, min(1,t));  % clamping t to prevent crazy shit

p_closest = p_0 + t_clamped * d;    % closest point is start point + scaling factor t * current segment

%% Calculating lookahead vector
V_G = V(1:2);

v_G = norm(V_G, 2);

q_L = P_L * zeta_L/pi;

k_L = 4 * zeta_L^2;

L1 = q_L * v_G;

L_vec_unit = d / norm(d,2);     % unit vector for looking ahead

L_vec = L1 * L_vec_unit;     % scaling lookahead unit vector by lookahead distance

%% Calculating goal point

p_goal = p_closest + L_vec;     % goal point on line segment which the plane will aim for

trackError = p - p_goal;

cos_eta = dot(trackError, V_G)/(norm(trackError,2) * norm(V_G,2));

sin_eta = (V_G(1) * trackError(2) - V_G(2) * trackError(1)) / ( norm(trackError,2) * norm(V_G) );

eta = max(-pi/2, min(atan2(sin_eta, cos_eta), pi/2));

% Calculating centripetal acceleration
a_ref = k_L * v_G/q_L * sin(eta);

% Calculating desired roll
phi_des = max(-phi_max, min(atan2(a_ref, g), phi_max));


%% TECS desired energies
e_k = u^2/2;        % kinetic energy
e_gp = - g * p_closest(3);  % gravitational-potential energy, closest point so we stay on the line while we fly

e_total_des = e_k + e_gp;   % sets throttle
e_diff_des = e_gp - e_k;    % sets pitch

out = [phi_des; e_total_des; e_diff_des];
end

