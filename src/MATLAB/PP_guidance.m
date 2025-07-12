function out = PP_guidance(p, psi_current)
%PP_guidance(p, segment, psi_current) - Function implementing the high level pure pursuit guidance
%layer
%   Input: current aircraft position vector, current line segment, current
%   heading
%   Output: desired aircraft orientation

global segment_select waypoints waypoint_speed threshold

L = 1; % lookahead distance [m]
Kp = 0.35;  % gain for setting roll
phi_max = 0.5236;   % max roll angle limit

%% Getting current segment
segment = waypoints(:, segment_select:segment_select + 1);

%% Identifying current waypoint interval and speed
p_0 = segment(:,1);
p_1 = segment(:,2);
u = waypoint_speed(segment_select);


d = p_1 - p_0;  % current segment
v = p - p_0;    % difference between real position and start of line segment
e = p_1 - p;    % difference between endpoint and real position

% Check to see if distance to endpoint of current segment is below
% threshold (squared)
if dot(e,e) < threshold
    segment_select = segment_select + 1;
    if segment_select == size(waypoints, 2)
        assignin('base', 'terminate_flag', true);
    end
end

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

psi_desired = atan2(delta_ry, delta_rx);    % desired heading
phi_desired = max(-phi_max, min(phi_max, Kp * wrapToPi(psi_desired - psi_current)));    % desired roll, for now implemented to scale with heading error
z_desired = p_goal(3);  % desired altitude
out = [phi_desired; psi_desired; z_desired; u];

end

