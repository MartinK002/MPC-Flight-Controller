function [eigenvalues, Wo_out] = gramian_eig_comp(x_hat0, IMUMeasurements, sensorEnumerator, dt)
%GRAMIAN_EIG_COMP Summary of this function goes here
%   Detailed explanation goes here

%% Get system and measurement jacobians
F = f_ESEKFpropJacobian(x_hat0, IMUMeasurements);
Fd = expm(F*dt);   % Discretize wrt sensor sample time
H = ESEKF_meas_jacobian(x_hat0, sensorEnumerator);

% Keep a copy of Gramian and state transition matrix in function scope
persistent Wo
if(isempty(Wo))
    Wo = zeros(size(F));
end

%% Compute Gramian and its eigenvalues
%STM = Fd * STM; % Get state transition matrix at k-th step by multiplying to the left
Wo_out = Fd' * Wo * Fd + H' * H;    % integrate Gramian numerically
Wo_out = (Wo_out + Wo_out')/2;
Wo = Wo_out;    % set persistant copy to latest value

eigenvalues = eig(Wo);  % compute eigenvalues
end

