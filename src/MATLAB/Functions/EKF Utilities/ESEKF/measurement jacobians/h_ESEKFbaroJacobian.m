function H = h_ESEKFbaroJacobian(x_hat0)
%H_ESEKFBAROJACOBIAN(x_hat0) extracts the barometer measurement Jacobian

n = length(x_hat0) - 1;

%% Constants
% I should add a way to apply EKF sensor parameters globally through a
% script somehow.
const2 = 5.2559; % g/(R*L)
const1 = 2.2558e-05; % L/T0;
p0 = 1e5;

%% Barometer jacobian
block = p0 * const1 * const2 * (1 + const1 * x_hat0(3))^(const2 - 1);
H = [zeros(1,2) block zeros(1, n - 3)];
end

