%% EKF PARAMETERS
EKF_dt = ;
% Known variances

% Covariance matrices

Q_b = diag([]);

R_GPS = [];
R_baro = [11.4336];
R_pitot = [];
R_mag = [];

R_total = blkdiag(R_GPS, R_baro, R_pitot, R_mag);