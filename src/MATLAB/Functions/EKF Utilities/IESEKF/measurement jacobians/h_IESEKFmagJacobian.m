function H = h_IESEKFmagJacobian(x_hat0)
%H_ESEKFMAGJACOBIAN Summary of this function goes here
%   Detailed explanation goes here

% \delta x = [\delta p (1:3) \delta v(4:6) \delta b_a(7:9) \delta b_g(10:12) \delta theta (13:15) \delta w (16:17)]'

n = length(x_hat0) - 1;

%% Extracting states
q = x_hat0(13:16); % body to NED jacobian
q_inv = [q(1); -q(2:end)];

%% Magnetic field vector in NED
I = 62.5833 * pi/180; % mag inclination
D = 4.9167 * pi/180; % mag declination
mag = 55e-6 * [cos(I)*cos(D);cos(I)*sin(D);sin(I)]; % mag field vector in NED
mag = mag / norm(mag);

%% Setting up block
R_NED2b = quat2rotm(q_inv');
temp = R_NED2b * mag;
temp_skew = [0 -temp(3) temp(2);
             temp(3) 0 -temp(1);
             -temp(2) temp(1) 0];

%% Outputting jacobian
H = zeros(3, n);
H(1:3, 13:15) = temp_skew;
%H = [zeros(3, 12) temp_skew zeros(3, 2)];
%     p+v+b_a+b_g   theta         w
end

