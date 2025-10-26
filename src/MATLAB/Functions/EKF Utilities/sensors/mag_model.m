function mag_out = mag_model(x, Ts)
%MAG_MODEL(x), returns magnetic field vector
%   Calculates magnetometer reading based on states and empirically
%   characterized noise

% Magnetic field vector in NED
I = 62.5833 * pi/180; % mag inclination
D = 4.9167 * pi/180; % mag declination
mag = 55e-6 * [cos(I)*cos(D);cos(I)*sin(D);sin(I)]; % mag field vector in NED

% Unpacking states
phi = x(10);
theta = x(11);
psi = x(12);

% Noise
stddev_mag = sqrt([26.5180; 28.9879; 26.3760]) * 10^-6; % stddevs scaled to T from uT, continuous
noise_mag = sqrt(Ts)*stddev_mag .* randn(3,1); % scaled by sample time

% Rotation matrix from NED to body
R_NED2b = rotmat_NED_2_body(phi, theta, psi);

% Packing to output
mag_out = R_NED2b * mag + noise_mag;

end

