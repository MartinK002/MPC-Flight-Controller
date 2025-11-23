function H = h_IESEKFbaroJacobian(x_hat0)
%H_IESEKFBAROJACOBIAN(x_hat0) extracts the barometer measurement Jacobian

n = length(x_hat0) - 1;


%% Unpacking states
q = x_hat0(13:16); % body to NED quaternion

%% Constants
% I should add a way to apply EKF sensor parameters globally through a
% script somehow.
const2 = 5.2559; % g/(R*L)
const1 = 2.2558e-05; % L/T0;
p0 = 1e5;

%% Matrices
R_b2NED = quat2rotm(q');
e3 = [0; 0; 1]; % z basis vector

%% Barometer jacobian
block = p0 * const1 * const2 * (1 + const1 * x_hat0(3))^(const2 - 1) * e3' * R_b2NED;
H = zeros(1, n);
H(1, 1:3) = block;
%H = [block zeros(1, n - 3)];
%       p   v+ba+bg+theta+w
end

