function [out, debug] = EKF_L1_guidance(P, V)
%L1_guidance(P,V) function which computes roll angle, speed and altitude
% reference values w.r.t. waypoint geometry, current speed and current
% position
%   The function takes position (P) and velocity in NED frame (V) as input.
%   Using this info and according to a globally defined segment struct,
%   which contains waypoint segment info, L1 based guidance is performed,
%   generating a desired roll angle, speed and altitude (z position in NED)

% TODO: -implement case where path is circular arc ** done
%       -implement fix for situation where plane is far off track when **
%        guidance starts ** will be handled in waypoint preparation phase
%                           where arc transitions are added and such
%       - remove legacy code
%       - make transition to loiter more robust and less aggressive

global segmentSelect threshold terminate segment g loitThreshold
persistent phi_span prevBearing turns
if isempty(phi_span)
    phi_span = 0;
end
if isempty(turns)
    turns = 0;
end

% Misc parameters
zeta_L = 0.707; % guidance damping factor
phi_max = deg2rad(45);  % max roll reference absolute value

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

% Guidance for line segment case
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

    % == CALCULATING L1 DYNAMICS PARAMETERS ==
    P_L = 10;   % lookahead dynamics period

    q_L = P_L * zeta_L/pi;  % lookahead dynamics weight

    k_L = 4 * zeta_L^2;     % lookahead dynamics gain

    L1 = q_L * v_G;         % lookahead distance
    % == CALCULATING L1 DYNAMICS PARAMETERS ==

    % === L1 GUIDANCE CALCULATIONS ===

    % Calculating closest point on line
    t = dot(v,d) / dot(d,d);   % the idea is to project v onto d and using that to find closest point on the line segment to the plane

    t_clamped = max(0, min(1,t));  % clamping t to prevent crazy shit

    p_closest = p_0 + t_clamped * d;    % closest point is start point + scaling factor t * current segment

    closest_dist = norm(p_closest - p);

    L_vec_unit = d / norm(d,2);     % unit vector for looking ahead

    % Only lookahead if closest distance is less than L1, else dont look ahead
    if(closest_dist <= L1)
        la_dist = sqrt(L1^2 - closest_dist^2);
    else
        la_dist = 0;
    end

    L_vec = la_dist * L_vec_unit;     % scaling lookahead unit vector by lookahead distance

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


    % Guidance for arc transition segment
elseif (isequal(currentSegment.mode, 'arcTransition'))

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

    % == CALCULATING L1 DYNAMICS PARAMETERS ==
    P_L = 5;

    q_L = P_L * zeta_L/pi;

    k_L = 4 * zeta_L^2;

    L1 = q_L * v_G;

    % Minimum radius check
    d = C - p;
    crossTrackErr = norm(d) - R;
    if((L1 > R) && (abs(crossTrackErr)<= L1))
        L1 = max(abs(crossTrackErr), R);
        q_L = L1/v_G;
    end
    % == CALCULATING L1 DYNAMICS PARAMETERS ==

    % == WORKING OUT DESIRED ALTITUDE BEARING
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
    % == WORKING OUT DESIRED ALTITUDE

    % === L1 GUIDANCE CALCULATIONS ===
    chi = atan2(V_G(2), V_G(1));
    chi_d = atan2(d(2), d(1));
    gamma = acos(max(-1, min(1, ((L1^2 + norm(d)^2 - R^2)/(2*L1*norm(d))) ) ) );
    chi_l = wrapToPi(chi_d - s_loit*gamma);
    eta = max(-pi/2, min(pi/2, wrapToPi(chi_l - chi)));
    sin_eta = sin(eta);
    z_desired = z_0 + (z_1 - z_0) * (phi_closest / phi_tot);  % desired altitude
    % === L1 GUIDANCE CALCULATIONS ===

    % -LEGACY- displaying "lookahead" point for debugging
    z_goal = z_0 + (z_1 - z_0) * (phi_goal / phi_tot);   % interpolating altitude w.r.t. swept angle around arc, lookahead point altitude for visualization
    p_goal = [p_goal; z_goal];

    % Guidance for loiter segment case
else

    e = p_1 - p;    % difference between endpoint and real position

    phi_tot = 2 * pi * numTurns;    % total required angle span by loitering

    % Check to see if distance to endpoint of current segment is below
    % threshold and if turns are complete
    if norm(e,2) < threshold && turns >= numTurns
        segmentSelect = segmentSelect + 1;
        phi_span = 0;
        turns = 0;
        prevBearing = [];
        if segmentSelect >= length(segment) + 1
            terminate = true;
            fprintf("Guidance terminated. Final waypoint reached. \n")
        end
    end
    % Saving start and end point into T1 and T2 for the sake of sticking to
    % notation
    T1 = p_0;
    T2 = p_1;

    % == CALCULATING L1 DYNAMICS PARAMETERS ==
    P_L = 5;

    q_L = P_L * zeta_L/pi;

    k_L = 4 * zeta_L^2;

    L1 = q_L * v_G;

    d = C - p;
    crossTrackErr = norm(d) - R;
    if((L1 > R) && (abs(crossTrackErr)<= L1))
        L1 = max(abs(crossTrackErr), R);
        q_L = L1/v_G;
    end

    % === WORKING OUT THE LOITER PROGRESS === %
    r_prime = p - C;

    r_hat = r_prime / norm(r_prime, 2);

    p_c = C + R * r_hat; % closest point to plane that lies on the arc

    deltaP_c = p_c - C;

    if(isempty(prevBearing))
        prevBearing = atan2(deltaP_c(2), deltaP_c(1));
    end

    currBearing = atan2(p_c(2) - C(2), p_c(1) - C(1));
    deltaPhi = currBearing - prevBearing;

    % wrap to (-pi, pi]
    if deltaPhi >  pi, deltaPhi = deltaPhi - 2*pi; end
    if deltaPhi <= -pi, deltaPhi = deltaPhi + 2*pi; end

    phi_span = phi_span + deltaPhi;
    prevBearing = currBearing;

    turns = abs(phi_span)/(2*pi);
    % === WORKING OUT THE LOITER PROGRESS === %


    % --LEGACY-- - for visualization of lookahead point
    t1c = T1 - C;

    phi_L = L1 / R * s_loit; % angle spanned by lookahead arc

    p_goal = C + R * [cos(phi_L) -sin(phi_L); sin(phi_L) cos(phi_L)] *  r_hat;  % point on arc we're looking ahead towards

    phi_goal = acos( dot((t1c), (p_goal - C(1:2))) / (norm(t1c, 2) * norm((p_goal - C(1:2)), 2)));  % angle spanned by goal point on arc

    if(phi_goal > phi_tot)
        p_goal = T2;   % capping goal point to end of arc
    elseif(phi_goal < 0)
        p_goal = T1;    % capping goal to start of arc
    end

    % === L1 GUIDANCE CALCULATIONS ===
    chi = atan2(V_G(2), V_G(1));
    chi_d = atan2(d(2), d(1));
    gamma = acos(max(-1, min(1, ((L1^2 + norm(d)^2 - R^2)/(2*L1*norm(d))) ) ) );
    chi_l = wrapToPi(chi_d - s_loit*gamma);
    eta = max(-pi/2, min(pi/2, wrapToPi(chi_l - chi)));
    sin_eta = sin(eta);
    z_desired = z_0;  % desired altitude
    % === L1 GUIDANCE CALCULATIONS ===

    % --LEGACY-- SIM DEBUG VISUALIZATION
    z_goal = z_0;   % "lookahead" altitude for visualisation
    p_goal = [p_goal; z_goal]; % "lookahead point", from legacy code


end

% Calculating centripetal acceleration
a_ref = k_L * v_G/q_L * sin_eta;

% Calculating desired roll
phi_des = max(-phi_max, min(atan2(a_ref, g), phi_max));


%% Altitude and speed control references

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

