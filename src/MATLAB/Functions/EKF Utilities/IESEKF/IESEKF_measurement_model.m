function out_meas = IESEKF_measurement_model(x_hat,sensorEnumerator)
%EKF_MEASUREMENT_MODEL(x_hat, sensorEnumerator) generates measurements
%according to estimated states in the ESEKF (model measurements)

% NOTE: q is a quaternion representing a rotation from the body to the NED
% frame!
persistent mag
if(isempty(mag))
    I = 62.5833 * pi/180; % mag inclination
    D = 4.9167 * pi/180; % mag declination
    mag = 55e-6 * [cos(I)*cos(D);cos(I)*sin(D);sin(I)]; % mag field vector in NED
    mag = mag / norm(mag);
end


switch sensorEnumerator
    case EKFSensorCall.GPS
        p_n = x_hat(1);
        p_e = x_hat(2);
        p_d = x_hat(3);
        v_n = x_hat(4);
        v_e = x_hat(5);
        v_d = x_hat(6);
        p_GPS = [p_n; p_e; p_d];
        v_GPS = [v_n; v_e; v_d];
        out_meas = [p_GPS; v_GPS];

    case EKFSensorCall.BAROMETER
        p_d = x_hat(3);
        h = -p_d;

        p_0 = 1e5;

        const2 = 5.2559; % g/(R*L)
        const1 = 2.2558e-05; % L/T0;
        %press = p_0 * ((T0 - L*h)/T0)^g/(R*L);
        press = p_0 * (1 - const1 * h)^const2;
        out_meas = press;

    case EKFSensorCall.PITOT
        v_n = x_hat(4);
        v_e = x_hat(5);
        v_d = x_hat(6);
        q0 = x_hat(13);
        q1 = x_hat(14);
        q2 = x_hat(15);
        q3 = x_hat(16);
        w_n = x_hat(17);
        w_e = x_hat(18);

        rho = 1.225;

        v = [v_n; v_e; v_d];
        w = [w_n; w_e; 0];
        q = [q0; q1; q2; q3];
        v_net = v - w;
        %v_body = quatmultiply(quatmultiply(quatinv(q)', [0; v_ned]'), q'); % rotate net velocity into body frame
        v_body = quat_rotate([q(1); -q(2:end)], v_net); % rotation from NED to body frame
        v_air = v_body;
        out_meas = 0.5*rho*(v_air'*v_air);

    case EKFSensorCall.MAGNETOMETER
        q0 = x_hat(13);
        q1 = x_hat(14);
        q2 = x_hat(15);
        q3 = x_hat(16);
        q = [q0; q1; q2; q3];
        %mag = quatmultiply(quatmultiply(q', [0; mag]'), quatinv(q')); % rotate mag field into body frame
        out_meas= quat_rotate([q(1); -q(2:end)], mag);
        %out_meas = mag;
end

end

