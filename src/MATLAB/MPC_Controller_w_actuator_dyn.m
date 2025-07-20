function u = MPC_Controller_w_actuator_dyn(x0, u0, p_ref, Td)
%MPC_CONTROLLER Summary of this function goes here
%   Detailed explanation goes here

global terminate H_debug f_debug b_debug

% REMINDER x = [x_pos, y_pos, z_pos, u, v, w, p, q, r, phi, theta, psi, dl, dm, dn, dT]'
%          u = [dl_cmd, dm_cmd, dn_cmd, dT_cmd]';

%% Defining preliminaries
n = length(x0); % number of states
m = length(u0); % number of control surfaces
l = 4; % number of outputs phi, theta psi + penalizing real control surface magnitudes
N = 50; % horizon length


%% Defining weight matrices in cost function

q_phi = 10; q_theta = 100; q_psi = 10; q_u = 50;     % weights on tracking error
Q_out = M' * diag([q_phi q_theta q_psi q_u]) * M;        % tracking error weight matrix

r_dl = 1; r_dm = 1; r_dn = 1; r_dT = 0.5;          % control surface weights
R_real = diag([r_dl r_dm r_dn r_dT]);    % control surface weight matrix

Q = blkdiag(Q_out, R_real);             % total output weight matrix

Q_N = 20*Q;  % terminal output weights

r_dl_rate = 0; r_dm_rate = 0; r_dn_rate = 0; r_dT_rate = 0;     % control effort rate weights
R_rate = diag([r_dl_rate r_dm_rate r_dn_rate r_dT_rate]);       % control effort rate weight matrix

R = zeros(m);

%% Defining output matrix
C_out = zeros(l,n); % pre-generating output matrix
C_out(1, 10) = 1; % phi
C_out(2, 11) = 1; % theta
C_out(3, 12) = 1; % psi
C_out(4, 4) = 1; % u

C_out(5, 13) = 1; % dl
C_out(6, 14) = 1; % dm
C_out(7, 15) = 1; % dn
C_out(8, 16) = 1; % dT


%% Getting current operating point
x_op = x0;
u_op = u0;

%% Getting delta x_0
delta_x_0 = x0 - x_op; % in the future, when a system for only linearizing when deviation from op point is significant enough is implemented,
                       % this will make sense, right now it defaults to 0

%% Getting current reference

y_d = [p_ref; 0; 0; 0; 0]; % desired phi, theta, psi, u + controls

%% Defining goal, input limits, etc.

y_op = sparse(C_out) * x_op;    % sparsing inline because if I sparse before ss, ss() throws up an annoying warning
delta_y_d = y_d - y_op;
u_max = [0.5236; 0.5236; 0.5236; 1]; % max +30 deg deflection and 100% throttle
u_min = [-0.5236; -0.5236; -0.5236; 0.1]; % min -30 deg deflection and 10% throttle


%% Linearizing continuous dynamics

[A_c, B_c] = num_linearize(x_op, u_op); % linearization via numerical jacobian calculation

%% Converting continuous dynamics to discrete dynamics

sysd = c2d(ss(A_c, B_c, C_out, []), Td, 'zoh');
Ad = sysd.A; % discrete A
Bd = sysd.B; % discrete B
C_out = sparse(C_out); % officially sparsing it

%% Building stacked vectors and matrices

U_op = repmat(u_op, N, 1);  % stacked operating point control vectors
U_max = repmat(u_max, N, 1);    % stacked o.p. max c.v.
U_min = repmat(u_min, N, 1);    % stacked o.p. min c.v.
delta_Y_d = repmat(delta_y_d, N, 1);    % stacked (y_desired - y_op)

% Preallocating Sx, Su
Sx = zeros(n*N, n);
Su = zeros(n*N, m*N);

Ad_power = eye(n);

for i = 1:N
    % Sx block row
    Ad_power = Ad * Ad_power;  % Ad^i
    Sx((i-1)*n+1:i*n, :) = Ad_power;

    % Su block row
    Ad_power_inner = eye(n);  % Reset to Ad^0
    for j = 1:i
        idx_row = (i-1)*n + 1 : i*n;
        idx_col = (j-1)*m + 1 : j*m;
        Su(idx_row, idx_col) = Ad_power_inner * Bd;
        Ad_power_inner = Ad * Ad_power_inner;  % Update for next column
    end
end

Sx = sparse(Sx);
Su = sparse(Su);

%% Defining Q_big and R_big

Q_big_blocks = [repmat({Q}, 1, N-1), Q_N];
Q_big = blkdiag(Q_big_blocks{:});
Q_big = sparse(Q_big);
R_big_blocks = repmat({R}, 1, N);
R_big = blkdiag(R_big_blocks{:});
R_big = sparse(R_big);
R_rate_blocks = repmat({R_rate}, 1, N-1);
R_rate_big = blkdiag(R_rate_blocks{:});
R_rate_big = sparse(R_rate_big);

%% Defining C_out_big

C_blocks_out = repmat({C_out}, 1, N);
C_out_big = blkdiag(C_blocks_out{:});
C_out_big = sparse(C_out_big);

%% Defining output Sx and Su (Sox, Sou)

Sox = C_out_big * Sx; Sox = sparse(Sox);
Sou = C_out_big * Su; Sou = sparse(Sou);

%% Defining QP matrices

H = Sou' * Q_big * Sou  + R_big;
f = (2 * (delta_x_0' * Sox' * Q_big * Sou - delta_Y_d' * Q_big * Sou + U_op' * R_big))';

%% Defining QP constraints

A_ineq = [eye(m*N); -eye(m*N)];
b_ineq = [U_max - U_op; -U_min + U_op];

%% Solving the QP

delta_U = sdpvar(m*N,1);

D = kron(diag(ones(N-1,1), -1) - eye(N), eye(m));
D = D(1:end-m, :); % remove last row (no delta after final input)

J = delta_U' * H * delta_U + f' * delta_U + (D*delta_U)' * R_rate_big * (D*delta_U);
constraints = [A_ineq * delta_U <= b_ineq];
options = sdpsettings('solver','osqp','verbose',1,'cachesolvers',1,'removeequalities',1);
optimize(constraints, J, options);
% U = quadprog(H, f, A_ineq, b_ineq);

delta_Uopt = double(delta_U);   % converting from sdpvar to double
u = delta_Uopt(1:m) + u_op; % Returning only the first m elements of solution and adding to u_op to get full control vector

% Check for NaN
if any(isnan(delta_Uopt)) || any(abs(delta_Uopt) > 1000)
    warning("MPC returned invalid control. Holding previous u.");
    u = u0;     % defaulting to previous u
    terminate = true;   % debug stuff
    H_debug = H;
    f_debug = f;
    b_debug = b_ineq;
    return;
end



end

