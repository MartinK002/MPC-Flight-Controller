function pitot_out = pitot_model(x, wind, Ts)
%PITOT_MODEL(x, wind) simulates the MS4525DO airspeed sensor readings
%   Inputs are simulation states and wind vector


%% Unpacking states
v_b = x(4:6);       % Body simulation velocity
w = [wind; 0];      % NE simulation wind vector
phi = x(10);        % Simulation roll
theta = x(11);      % Simulation pitch
psi = x(12);        % Simulation yaw

%% Constants
rho = 1.225;

%% Noise
stddev_pitot = 6894.7572932 * 0.25e-2 / 2;  % pressure error +/-0.25% of 1 psi span as per datasheet, taken to mean 95% confidence
noise_pitot =  sqrt(Ts)*stddev_pitot * randn();

%% Simulating measurement
R_NED2b = rotmat_NED_2_body(phi, theta, psi);
w_b = R_NED2b * w;
deltav_b = v_b - w_b;

pitot_out = 0.5 * rho * (deltav_b' * deltav_b) + noise_pitot;

end