function out_meas = EKF_measurement_model(x,enum)
%EKF_MEASUREMENT_MODEL Summary of this function goes here
%   Detailed explanation goes here

persistent mag
if(isempty(mag))
    I = 62.5833 * pi/180; % mag inclination
    D = 4.9167 * pi/180; % mag declination
    mag = 55e-6 * [cos(I)*cos(D);cos(I)*sin(D);sin(I)]; % mag field vector in NED
end
switch enum
    case GPS
        p_n = x(1);
        p_e = x(2);
        p_d = x(3);
        v_n = x(4);
        v_e = x(5);
        % v_d = x(6); not sure if gps can give this
        p_GPS = [p_n; p_e; p_d];
        v_GPS = [v_n; v_e];
        out_meas = [p_GPS; v_GPS];

    case BAROMETER
        p_d = x(3);
        h = -p_d;

        p_0 = 1e5;

        const2 = 5.2559; % g/(R*L)
        const1 = 2.2558e-05; % L/T0;
        %press = p_0 * ((T0 - L*h)/T0)^g/(R*L);
        press = p_0 * (1 - const1 * h)^const2;
        out_meas = press;

    case PITOT
        v_n = x(4);
        v_e = x(5);
        v_d = x(6);
        q0 = x(13);
        q1 = x(14);
        q2 = x(15);
        q3 = x(16);
        w_n = x(17);
        w_e = x(18);

        rho = 1.225;

        v = [v_n; v_e; v_d];
        w = [w_n; w_e; 0];
        q = [q0; q1; q2; q3];
        v_ned = v - w;
        v_body = quatmultiply(quatmultiply(q', [0; v_ned]'), quatinv(q')); % rotate net velocity into body frame
        V_air = norm(v_body(2:4));
        out_meas = 0.5*rho*V_air^2;

    case MAGNETOMETER
        q0 = x(13);
        q1 = x(14);
        q2 = x(15);
        q3 = x(16);
        q = [q0; q1; q2; q3];
        m = quatmultiply(quatmultiply(q', [0; mag]'), quatinv(q')); % rotate mag field into body frame
        out_meas = m(2:4);
end

end

