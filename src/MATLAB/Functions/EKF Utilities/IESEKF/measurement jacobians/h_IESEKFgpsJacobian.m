function H = h_IESEKFgpsJacobian(x_hat0)
%H_ESEKFGPSJACOBIAN(x_hat0) returns the GPS measurement model jacobian

%% Unpacking states
q = x_hat0(13:16); % quaternion from body to NED

%% GPS Block
n = length(x_hat0) - 1;
H = zeros(6, n);

R_b2NED = quat2rotm(q');
H(1:3, 1:3) = R_b2NED;
H(4:6, 4:6) = R_b2NED;

end

