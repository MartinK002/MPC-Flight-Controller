function [x_hat, P, omega_out, eigenvalues_out] = ESEKF_wrapper(x_hat0, x_sim, xdot_sim, wind_sim, P_prev, Qc_struct, Rsens, deltaTime, b_asim, b_gsim)
%ESEKF_WRAPPER(x_hat0, x_sim, xdot_sim, wind_sim, P_prev,
%Qc_struct, Rsens, deltaTime) wraps all the EKF steps into one function to
%be used in simulation

persistent eigenvalues_prev
if(isempty(eigenvalues_prev))
    eigenvalues_prev = 0;
end
% persistent x_hat_out P_out omega_out_out
% if(isempty(x_hat_out))
%     x_hat_out = x_hat0;
% end
% if(isempty(P_out))
%     P_out = P_prev;
% end
% 
% if(isempty(omega_out_out))
%     omega_out_out = zeros(3,1);
% end
%% Extract sample times
EKF_dt = deltaTime{1};
T_GPS = deltaTime{2};
T_baro = deltaTime{3};
T_pitot = deltaTime{4};
T_mag = deltaTime{5};
%T_sim = deltaTime{6};

%% Initialize sample times
persistent sample_time_GPS sample_time_baro sample_time_pitot sample_time_mag sample_time_IMU
persistent initSampleTime
if(isempty(initSampleTime))
    sample_time_GPS = 0;
    sample_time_baro = 0;
    sample_time_pitot = 0;
    sample_time_mag = 0;
    sample_time_IMU = 0;
    initSampleTime = true;
end

%% Extract sensor covariances
persistent R_GPS R_baro R_pitot R_mag RInit
if(isempty(RInit))
    R_GPS = T_GPS*Rsens{1};
    R_baro = T_baro*Rsens{2};
    R_pitot = T_pitot*Rsens{3};
    R_mag = T_mag*Rsens{4};
    RInit = true;
end


%% Discretize process covariance
persistent Q
if(isempty(Q))
    Q = ESEKF_get_discrete_variance(Qc_struct, EKF_dt);
end
%% Initialize 1st order gyro LPF
persistent omega_filt alpha
if(isempty(omega_filt))
    omega_filt = zeros(3,1);
    alpha = EKF_dt/(1e-2 + EKF_dt);
end

%% Do EKF stuff
sample_time_GPS = sample_time_GPS + EKF_dt;
sample_time_baro = sample_time_baro + EKF_dt;
sample_time_pitot = sample_time_pitot + EKF_dt;
sample_time_mag = sample_time_mag + EKF_dt;
sample_time_IMU = sample_time_IMU + EKF_dt;

% Propagate EKF
if(sample_time_IMU >= EKF_dt)

    [f, omega_meas] = IMU_model(x_sim, xdot_sim, b_asim, b_gsim, EKF_dt);
    IMUMeasurements = [f;omega_meas];
    [x_hat, P] = ESEKF_propagate(x_hat0, IMUMeasurements, P_prev, Q, EKF_dt);
    omega_corr = omega_meas - x_hat(10:12); % correcting by bias
    sample_time_IMU = 0;
    x_hat0 = x_hat;
    P_prev = P;

    omega_filt = omega_filt + alpha*(omega_corr-omega_filt);
    omega_out = omega_filt;

end

% Measure and innovate based on sensor readings
if(sample_time_GPS >= T_GPS)
    sensorEnumerator = EKFSensorCall.GPS;
    z_GPS = GPS_model(x_sim, T_GPS);
    R = R_GPS;
    sample_time_GPS = 0;
    measurement = z_GPS;
    [x_hat, P] = ESEKF_innovate(x_hat0, measurement, P_prev, R, sensorEnumerator);
    x_hat0 = x_hat;
    P_prev = P;
end

if (sample_time_baro >= T_baro)
    sensorEnumerator = EKFSensorCall.BAROMETER;
    z_baro = bmp390_model(x_sim, T_baro);
    R = R_baro;
    sample_time_baro = 0;
    measurement = z_baro;
    [x_hat, P] = ESEKF_innovate(x_hat0, measurement, P_prev, R, sensorEnumerator);
    x_hat0 = x_hat;
    P_prev = P;
end


if (sample_time_pitot >= T_pitot)
    sensorEnumerator = EKFSensorCall.PITOT;
    z_pitot = pitot_model(x_sim, wind_sim, T_pitot);
    R = R_pitot;
    sample_time_pitot = 0;
    measurement = z_pitot;
    [x_hat, P] = ESEKF_innovate(x_hat0, measurement, P_prev, R, sensorEnumerator);
    x_hat0 = x_hat;
    P_prev = P;

    % [f, omega_meas] = IMU_model(x_sim, xdot_sim, b_asim, b_gsim, EKF_dt);
    % IMUMeasurements = [f;omega_meas];
    eigenvalues = gramian_eig_comp(x_hat0, IMUMeasurements, sensorEnumerator, T_pitot);
    eigenvalues_prev = eigenvalues;
end

if (sample_time_mag >= T_mag)
    sensorEnumerator = EKFSensorCall.MAGNETOMETER;
    z_mag = mag_model(x_sim, T_mag);
    R = R_mag;
    sample_time_mag = 0;
    measurement = z_mag;
    [x_hat, P] = ESEKF_innovate(x_hat0, measurement, P_prev, R, sensorEnumerator);
    x_hat0 = x_hat;
    P_prev = P;

end
eigenvalues_out = eigenvalues_prev;
end

