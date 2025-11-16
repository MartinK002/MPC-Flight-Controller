function H = h_ESEKFgpsJacobian(x_hat0)
%H_ESEKFGPSJACOBIAN(x_hat0) returns the GPS measurement model jacobian

%% GPS Block
n = length(x_hat0) - 1;
H = zeros(6, n);
H(1:3, 1:3) = eye(3);
H(4:6, 4:6) = eye(3);

end

