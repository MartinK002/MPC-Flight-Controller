function gps_out = GPS_model(x, Ts)
%GPS_MODEL(x) simulates the ublox NEO M9N GPS sensor

%% Unpacking states
p = x(1:3);     % NED simulation position vector
vb = x(4:6);    % Body simulation velocity vector
phi = x(10);
theta = x(11);
psi = x(12);

%% Noise
stddev_gps_pos = 2 / 0.6745;    % from 50% CEP = 2 [m]
stddev_gps_vel = 0.05 / 2;      % from 'velocity accuracy', assuming 95% reliability interval or 2 sigma

noise_pos = sqrt(Ts)*stddev_gps_pos * randn(3,1);
noise_vel = sqrt(Ts)*stddev_gps_vel * randn(3,1);

%% Simulating measurement
R_NED2b = rotmat_NED_2_body(phi, theta, psi);
R_b2NED = R_NED2b';
v = R_b2NED * vb;

gps_pos = p + noise_pos;
gps_vel = v + noise_vel;

%% Packing to output
gps_out = [gps_pos; gps_vel];
end