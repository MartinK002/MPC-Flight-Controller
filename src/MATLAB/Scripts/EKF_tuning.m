% Run script once simulation is over

% TODO: fix RK4 so that 

x_pos = X_out(1,1:i); % x pozicija
y_pos = X_out(2,1:i); % y pozicija
z_pos = X_out(3,1:i); % z pozicija
u = X_out(4,1:i);    % x brzina (body)
v = X_out(5,1:i);     % y brzina (body)
w = X_out(6,1:i);   % z brzina (body)
p = X_out(7,1:i);     % roll brzina
q = X_out(8,1:i);    % pitch brzina
r = X_out(9,1:i);     % yaw brzina
phi = X_out(10,1:i);   % roll
theta = X_out(11,1:i); % pitch
psi = X_out(12,1:i);   % yaw (heading)

b_a = X(17:19, 1:i); % bias akcelerometra
b_g = X(20:22, 1:i); % bias žiroskopa

wind = X(23:24, 1:i); % vjetar


%% Building EKF state vector
R_NED2b = eul2rotm(psi(1), theta(1), phi(1), 'ZYX');
R_b2NED = R_NED2b';
p0 = [x_pos(1); y_pos(1); z_pos(1)];
v0 = R_b2NED * [u(1); v(1); w(1)];
quat0 = rotm2quat(R_b2NED);
x_hat0 = [p0; v0; b_a; b_g;  quat0; wind];


%% Sampling frequencies of sensors
f_GPS = 1;
f_baro = 20;
f_pitot = 20;
f_mag = 20;

T_GPS = 1/f_GPS;
T_baro = 1/f_baro;
T_pitot = 1/f_pitot;
T_mag = 1/f_mag;

EKF_dt = 1/500;


%% Generating vector of measurements for each sensor
for idx = 1:length(t_sim)+1
    sample_time_GPS = sample_time_GPS + simstep;
    sample_time_baro = sample_time_baro + simstep;
    sample_time_pitot = sample_time_pitot + simstep;
    sample_time_mag = sample_time_mag + simstep;

    % measure and innovate if its time
    if(sample_time_GPS >= T_GPS)
        sensorEnumerator = EKFSensorCall.GPS;
        z_GPS = EKF_measurement_model(x_hat(idx), sensorEnumerator) + [stddev_GPS_pos; stddev_GPS_vel] .* randn(3,1);
        R = R_GPS;
        sample_time_GPS = 0;
        measurement = z_GPS;
        [x_hatNew, P_new] = EKF_innovate(x_hat(:,idx), measurement, P_prev, sensorEnumerator);
        P_prev = P_new;
        x_hat(:, idx) = x_hatNew;


    elseif (sample_time_baro >= T_baro)
        sensorEnumerator = EKFSensorCall.BAROMETER;
        z_baro = EKF_measurement_model(x_hat(idx), sensorEnumerator) + stddev_baro * randn();
        R = R_baro;
        sample_time_baro = 0;
        measurement = z_baro;
        [x_hatNew, P_new] = EKF_innovate(x_hat(:,idx), measurement, P_prev, sensorEnumerator);
        P_prev = P_new;
        x_hat(:, idx) = x_hatNew;


    elseif (sample_time_pitot >= T_pitot)
        sensorEnumerator = EKFSensorCall.PITOT;
        z_pitot = EKF_measurement_model(x_hat(idx), sensorEnumerator) + stddev_pitot * randn();
        R = R_pitot;
        sample_time_baro = 0;
        measurement = z_pitot;
        [x_hatNew, P_new] = EKF_innovate(x_hat(:,idx), measurement, P_prev, sensorEnumerator);
        P_prev = P_new;
        x_hat(:, idx) = x_hatNew;


    elseif (sample_time_mag >= T_mag)
        sensorEnumerator = EKFSensorCall.MAGNETOMETER;
        z_mag = EKF_measurement_model(x_hat(idx), sensorEnumerator) + stddev_mag * randn(3,1);
        R = R_mag;
        sample_time_baro = 0;
        measurement = z_mag;
        [x_hatNew, P_new] = EKF_innovate(x_hat(:,idx), measurement, P_prev, sensorEnumerator);
        P_prev = P_new;
        x_hat(:, idx) = x_hatNew;

    end

    [x_hatNew, P_new] = EKF_propagate(x_hat(:, idx), IMUMeasurements, P_prev, Q, EKF_dt);

end
