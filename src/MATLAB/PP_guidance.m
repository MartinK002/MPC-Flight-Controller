function [out, debug] = PP_guidance(p, psi_current)
%PP_guidance(p, segment, psi_current) - Function implementing the high level pure pursuit guidance
%layer
%   Input: current aircraft position vector, current line segment, current
%   heading
%   Output: desired aircraft orientation

global segment_select waypoints waypoint_speed threshold terminate integral_z Td

L = 20; % lookahead distance [m]
Kp = 0.35;  % gain for setting roll
Ki_theta = 0.2;
Kp_theta = 0.2;
phi_max = 0.5236;   % max roll angle limit (15 deg)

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
L_vec_unit = d / norm(d,2);     % unit vector for looking ahead

L_vec = L * L_vec_unit;     % scaling lookahead unit vector by lookahead distance

%% Calculating goal point
p_goal = p_closest + L_vec;     % goal point on line segment which the plane will aim for

%% Euler angle calculation
delta_r = p_goal - p;   % difference between goal and current

delta_rx = delta_r(1);
delta_ry = delta_r(2);
delta_rz = delta_r(3);  % z error


psi_desired = atan2(delta_ry, delta_rx);    % desired heading
phi_desired = max(-phi_max, min(phi_max, Kp * wrapToPi(psi_desired - psi_current)));    % desired roll, for now implemented to scale with heading error
% theta_desired = atan2(-delta_rz, sqrt(delta_rx^2 + delta_ry^2));
% z_desired = p_goal(3);  % desired altitude

theta_desired = -Kp_theta * delta_rz - Ki_theta * integral_z;
integral_z = integral_z + delta_rz * Td;

% persistent z_filtered
% if isempty(z_filtered)
%     z_filtered = p(3);  % start with current altitude
% end
% alpha = 0.05;  % or start with 0.1, tune if needed
% z_filtered = alpha * p_goal(3) + (1 - alpha) * z_filtered;
% z_desired = z_filtered;

out = [phi_desired; theta_desired; psi_desired; u];
debug = p_goal;


if any(isnan(out(:)))
    error("NaN detected in guidance output.");
    terminate = true;
end

end