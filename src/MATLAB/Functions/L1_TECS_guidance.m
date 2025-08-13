function [out, debug] = L1_TECS_guidance(P, V)
%L1_GUIDANCE Summary of this function goes here
%   Detailed explanation goes here

% TODO: -implement case where path is circular arc ** done
%       -implement fix for situation where plane is far off track when
%        guidance starts ** will be handled in waypoint preparation phase
%                           where arc transitions are added and such

global segmentSelect threshold terminate segment g u_prev Td loitThreshold
persistent phi_span deltaP_c_prev turns
if isempty(phi_span)
    phi_span = 0;
end
if isempty(turns)
    turns = 0;
end

zeta_L = 0.707;
phi_max = deg2rad(45);

%% Getting current segment
currentSegment = segment(segmentSelect);

%% Identifying current waypoint interval and speed
p_0 = currentSegment.startPoint;
z_0 = currentSegment.startAlt;
p_1 = currentSegment.endPoint;
z_1 = currentSegment.endAlt;
C = currentSegment.special.centerPoint;
s_loit = currentSegment.special.turnDir;
u = currentSegment.special.speed;
R = currentSegment.special.radius;
numTurns = currentSegment.special.numTurns;

%% Doing guidance
% Getting velocity, position in NE plane and altitude
V_G = V(1:2);
v_G = norm(V_G, 2);
p = P(1:2);
z = P(3);

if(isequal(currentSegment.mode, 'line'))

    d = p_1 - p_0;  % current segment
    v = p - p_0;    % difference between real position and start of line segment
    e = p_1 - p;    % difference between endpoint and real position

    % Check to see if distance to endpoint of current segment is below
    % threshold
    if norm(e,2) < threshold
        segmentSelect = segmentSelect + 1;
        if segmentSelect >= length(segment) + 1
            terminate = true;
            fprintf("Guidance terminated. Final waypoint reached. \n")
        end
    end

    % Calculating lookahead vector

    P_L = 10;   % lookahead dynamics period

    q_L = P_L * zeta_L/pi;  % lookahead dynamics weight

    k_L = 4 * zeta_L^2;     % lookahead dynamics gain

    L1 = q_L * v_G;         % lookahead distance

    % Calculating closest point on segment
    t = dot(v,d) / dot(d,d);   % the idea is to project v onto d and using that to find closest point on the line segment to the plane

    t_clamped = max(0, min(1,t));  % clamping t to prevent crazy shit

    p_closest = p_0 + t_clamped * d;    % closest point is start point + scaling factor t * current segment

    L_vec_unit = d / norm(d,2);     % unit vector for looking ahead

    L_vec = L1 * L_vec_unit;     % scaling lookahead unit vector by lookahead distance

    % Calculating goal point
    p_goal = p_closest + L_vec;     % goal point on line segment which the plane will aim for

    if(norm(p_goal - p_0, 2) > norm(d))    % capping goal point to end of segment
        p_goal = p_1;
    end
    
    z_goal = z_0 + (z_1 - z_0) * norm(p_goal - p_0, 2) / norm(d, 2);  % interpolating goal point altitude for visualization

    trackError = p - p_goal;

    sin_eta = max(-1, min(-(V_G(1) * trackError(2) - V_G(2) * trackError(1)) / ( norm(trackError,2) * norm(V_G,2) ), 1)); % v_G × trackError

    z_desired = z_0 + (z_1 - z_0) * t_clamped;   % desired altitude is that of the closest point (interpolated)

    p_goal = [p_goal; z_goal];


elseif (isequal(currentSegment.mode, 'arcTransition'))

    d = p_1 - p_0;  % current segment
    v = p - p_0;    % difference between real position and start of line segment
    e = p_1 - p;    % difference between endpoint and real position

    % Check to see if distance to endpoint of current segment is below
    % threshold
    if norm(e,2) < threshold
        segmentSelect = segmentSelect + 1;
        if segmentSelect >= length(segment) + 1
            terminate = true;
            fprintf("Guidance terminated. Final waypoint reached. \n")
        end
    end

    % Saving start and end point into T1 and T2 for the sake of sticking to
    % notation
    T1 = p_0;
    T2 = p_1;

    % Calculating lookahead arc length
    P_L = 5;

    q_L = P_L * zeta_L/pi;

    k_L = 4 * zeta_L^2;

    L1 = q_L * v_G;

    % Getting closest point on arc
    r_prime = p - C;

    r_hat = r_prime / norm(r_prime, 2);

    p_c = C + R * r_hat; % closest point to plane that lies on the arc

    t1c = T1 - C; t2c = T2 - C;

    phi_tot = acos( dot(t1c, t2c) / (norm(t1c, 2) * norm(t2c, 2)) );  % total angle span between start and end of arc

    phi_L = L1 / (R) * s_loit; % angle spanned by lookahead arc

    p_goal = C + R * [cos(phi_L) -sin(phi_L); sin(phi_L) cos(phi_L)] *  r_hat;  % point on arc we're looking ahead towards

    phi_goal = acos( dot((t1c), (p_goal - C(1:2))) / (norm(t1c, 2) * norm((p_goal - C(1:2)), 2)));  % angle spanned by goal point on arc

    phi_closest = acos( dot(t1c, p_c - C(1:2)) / (norm(t1c, 2) * norm(p_c - C(1:2), 2)) );  % angle spanned by closest point on arc

    if(phi_goal > phi_tot)
        p_goal = T2;   % capping goal point to end of arc
        phi_goal = phi_tot;
    elseif(phi_goal < 0)
        p_goal = T1;    % capping goal to start of arc
        phi_goal = 0;
    end

    trackError = p - p_goal;

    sin_eta = max(-1, min(-(V_G(1) * trackError(2) - V_G(2) * trackError(1)) / ( norm(trackError,2) * norm(V_G,2) ), 1)); % v_G × trackError

    z_goal = z_0 + (z_1 - z_0) * (phi_goal / phi_tot);   % interpolating altitude w.r.t. swept angle around arc, lookahead point altitude for visualization

    z_desired = z_0 + (z_1 - z_0) * (phi_closest / phi_tot);  % desired altitude

    p_goal = [p_goal; z_goal];

else
  
    d = p_1 - p_0;  % current segment
    v = p - p_0;    % difference between real position and start of line segment
    e = p_1 - p;    % difference between endpoint and real position

    phi_tot = 2 * pi * numTurns;

    % Check to see if distance to endpoint of current segment is below
    % threshold
    if norm(e,2) < threshold && turns >= numTurns
        segmentSelect = segmentSelect + 1;
        phi_span = 0;
        turns = 0;
        if segmentSelect >= length(segment) + 1
            terminate = true;
            fprintf("Guidance terminated. Final waypoint reached. \n")
        end
    elseif norm(e,2) < threshold
        turns = turns + 1;
    end
    % Saving start and end point into T1 and T2 for the sake of sticking to
    % notation
    T1 = p_0;
    T2 = p_1;

    % Calculating lookahead arc length
    P_L = 5;

    q_L = P_L * zeta_L/pi;

    k_L = 4 * zeta_L^2;

    L1 = q_L * v_G;

    % Getting closest point on arc
    r_prime = p - C;

    r_hat = r_prime / norm(r_prime, 2);

    p_c = C + R * r_hat; % closest point to plane that lies on the arc

    deltaP_c = p_c - C;

    if(isempty(deltaP_c_prev))
        deltaP_c_prev = p_c - C;
    end

    deltaPhi = acos( dot(deltaP_c, deltaP_c_prev) / (norm(deltaP_c, 2) * norm(deltaP_c_prev, 2)));

    deltaP_c_prev = deltaP_c;

    t1c = T1 - C; t2c = T2 - C;

    phi_L = L1 / R * s_loit; % angle spanned by lookahead arc

    p_goal = C + R * [cos(phi_L) -sin(phi_L); sin(phi_L) cos(phi_L)] *  r_hat;  % point on arc we're looking ahead towards

    phi_goal = acos( dot((t1c), (p_goal - C(1:2))) / (norm(t1c, 2) * norm((p_goal - C(1:2)), 2)));  % angle spanned by goal point on arc

    phi_closest = acos( dot(t1c, p_c - C(1:2)) / (norm(t1c, 2) * norm(p_c - C(1:2), 2)) );  % angle spanned by closest point on arc

    phi_span = phi_span + deltaPhi;

    if(phi_goal > phi_tot)
        p_goal = T2;   % capping goal point to end of arc
        phi_goal = phi_tot;
    elseif(phi_goal < 0)
        p_goal = T1;    % capping goal to start of arc
        phi_goal = 0;
    end

    trackError = p - p_goal;

    sin_eta = max(-1, min(-(V_G(1) * trackError(2) - V_G(2) * trackError(1)) / ( norm(trackError,2) * norm(V_G,2) ), 1)); % v_G × trackError

    z_goal = z_0;   % interpolating altitude w.r.t. swept angle around arc, lookahead point altitude for visualization

    z_desired = z_0;  % desired altitude

    p_goal = [p_goal; z_goal];


end

% Calculating centripetal acceleration
a_ref = k_L * v_G/q_L * sin_eta;

% Calculating desired roll
phi_des = max(-phi_max, min(atan2(a_ref, g), phi_max));


%% Altitude and speed control references
u_dot = (u - u_prev) / Td;
u_prev = u;

% output
out = [phi_des; u; z_desired];

debug = p_goal;

% Sanity check of outputs
if any(isnan(out(:)))
    error("NaN detected in guidance output.");
    terminate = true;
end

if any(isnan(debug(:)))
    error("NaN detected in guidance debug.");
    terminate = true;
end
end

