function H = h_ESEKFpitotJacobian(x_hat0)
%H_ESEKFPITOTJACOBIAN(x_hat0) exports the pitot tube jacobian

n = length(x_hat0) - 1;

%% Unpacking states
v = x_hat0(4:6);
w = [x_hat0(17:end); 0];
q = x_hat0(13:16);

%% Constants
% I should add a way to apply parameters globally
rho = 1.225;

%% Forming blocks
v_rNED = v - w;
q_inv = [q(1); -q(2:end)];
R_NED2b = quat2rotm(q_inv');
v_rb = R_NED2b * v_rNED;

blockv = rho * v_rb' * R_NED2b; % vel block
blockw = -rho * v_rb' * R_NED2b; % wind block

H_pitot = zeros(1, n);
H_pitot(4:6) = blockv;
H_pitot(16:17) = blockw(1:2); % wind block from 1:2 because w_d = 0

%% Outputting Jacobian
H = H_pitot;

end

