function s = PP_guidance(p, segment, psi_current)
%PP_guidance(p, segment, psi_current) - Function implementing the high level pure pursuit guidance
%layer
%   Input: current aircraft position vector, current line segment, current
%   heading
%   Output: desired aircraft orientation


L = 1; % lookahead distance [m]
Kp = 0.35;  % gain for setting roll
phi_max = 0.5236;   % max roll angle limit

%% Identifying current waypoint interval
p_0 = segment(:,1);
p_1 = segment(:,2);

d = p_1 - p_0;  % current segment
v = p - p_0;    % difference between real position and start of line segment

%% Calculating closest point on segment
t = dot(v,d) / dot(d,d);   % the idea is to project v onto d and using that to find closest point on the line segment to the plane

t_clamped = max(0, min(1,t));  % clamping t to prevent crazy shit

p_closest = p_0 + t_clamped * d;    % closest point is start point + scaling factor t * current segment

%% Calculating lookahead vector
L_vec_unit = d / norm(d,2);     % unit vector for looking ahead

L_vec = L * L_vec_unit;     % scaling lookahead unit vector by lookahead distance

%% Calculating goal point
p_goal = p_closest + L_vec;     % goal point on line segment which the plane will aim for

%% Euler angle calculation
delta_r = p_goal - p;   % difference between goal and current

delta_rx = delta_r(1);
delta_ry = delta_r(2);
delta_rz = delta_r(3);

theta_desired = asin(- delta_rz / norm(delta_r,2));   % desired pitch
psi_desired = atan2(delta_ry, delta_rx);    % desired heading
phi_desired = max(-phi_max, min(phi_max, Kp * wrapToPi(psi_desired - psi_current)));    % desired roll, for now implemented to scale with heading error
s = [phi_desired; theta_desired; psi_desired];

end

