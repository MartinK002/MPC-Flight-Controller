function u = MPC_fun(x0, u0, p_ref, Td)
%MPC_fun(x0, u0, alfa_dot, p_ref) Calculates low level MPC controller output
%   Detailed explanation goes here

global terminate H_debug f_debug b_debug
%% Initializing the MPC control

% For now, x0 = x0trim, when I implement occasional linearization i'll
% store x0trim properly
x0trim = x0;
u0trim = u0;
delta_x0 = x0 - x0trim;


% Grabbing important inputs
u_airspeed = x0(4);
v = x0(5);
w = x0(6);
p = [x0(10); x0(12); x0(3)]; %phi, psi, z

% Horizon length
N = 50;

% Weight matrices
QN = diag([1 1 1 1]);
Q = diag([1 1 1 1]);
R = diag([1 1 1 1]);

% states and inputs
n = 12;
m = 4;
l = 4;

% reference output
y_ref = [p_ref(1:3) - p; p_ref(4) - u_airspeed]; % reference already formulated in delta form by subtracting from trim

% input box constraints
umax = [0.5236; 0.5236; 0.5236; 1] - u0trim;    % delta already formulated by subtracting from trim
umin = [-0.5236; -0.5236; -0.5236; 0.1] - u0trim;

% intermediate variable constraints
[grad_alfa, grad_beta] = lin_alfa_beta(u_airspeed, v, w);   % alfa ~= alfa_0 + dalfa/du * delta u ......
c_part1 = [0 0 0 grad_alfa 0 0 0 0 0 0];
c_part2 = [0 0 0 grad_beta 0 0 0 0 0 0];

Va = sqrt(u_airspeed^2 + v^2 + w^2);
alfa0 = atan2(w, u_airspeed); % trim alpha
beta0 = asin(v/Va); % trim beta

ymax = [0.1745 - alfa0; 0.1745 - beta0]; % +/-10 deg, subtracted from trim into delta form
ymin = [-0.1745 - alfa0; -0.1745 - beta0];

% linearization

[Ac, Bc] = num_linearize(x0trim, u0trim);
Cd = [0 0 0 0 0 0 0 0 0 1 0 0; 0 0 0 0 0 0 0 0 0 0 0 1; 0 0 1 0 0 0 0 0 0 0 0 0; 0 0 0 1 0 0 0 0 0 0 0 0];
C_constr = [c_part1; c_part2];


sysd = c2d(ss(Ac, Bc, Cd, [0]), Td, 'zoh');

Ad = sysd.A;
Bd = sysd.B;

% declaring prediction model matrices

Sx = zeros(n*N, n);
Y_ref = repmat(y_ref, N, 1);
Ycmax = repmat(ymax, N, 1);
Ycmin = repmat(ymin, N, 1);
Umax = repmat(umax, N, 1);
Umin = repmat(umin, N, 1);
U_trim = repmat(u0trim, N, 1);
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

% Formulating Qbig i Rbig
Qbig_blocks = [repmat({Q}, 1, N-1), QN];
Qbig = blkdiag(Qbig_blocks{:});
Qbig = sparse(Qbig);
Rbig_blocks = repmat({R}, 1, N);
Rbig = blkdiag(Rbig_blocks{:});
Rbig = sparse(Rbig);

% Formulating output block matrix
C_blocks_out = repmat({Cd}, 1, N);
C_big_out = blkdiag(C_blocks_out{:});
C_big_out = sparse(C_big_out);
Sox = C_big_out * Sx; Sox = sparse(Sox);
Sou = C_big_out * Su; Sou = sparse(Sou);

% Formulating i.v. constraint block matrix
C_blocks_constr = repmat({C_constr}, 1, N);
C_big_constr = blkdiag(C_blocks_constr{:});
C_big_constr = sparse(C_big_constr);
Scx = C_big_constr * Sx; Scx = sparse(Scx);
Scu = C_big_constr * Su; Scu = sparse(Scu);



% Cost function and constraint formulation
H = Sou'*Qbig*Sou + Rbig;
f = (2 * (delta_x0'*Sox'*Qbig*Sou - Y_ref'*Qbig*Sou + U_trim'*Rbig))';

A_ineq = [eye(m*N);-eye(m*N)];
b_ineq = [Umax;-Umin];  % U less than max - trim and greater than min - trim (is my logic sound)

% Solving the QP
U = sdpvar(m*N,1);
J = U'*H*U + f'*U;
Constraints = [A_ineq*U <= b_ineq];
options = sdpsettings('solver','osqp','verbose',1,'cachesolvers',1,'removeequalities',1);
optimize(Constraints, J, options);
% U = quadprog(H, f, A_ineq, b_ineq);
Uopt = double(U);
% Vracanje samo prvog upravljackog vektora
u = Uopt(1:m) + u0trim;     % Uopt is delta U, added to trim u

if any(isnan(Uopt)) || any(abs(Uopt) > 1000)
    warning("MPC returned invalid control. Holding previous u.");
    u = u0; % or trim
    terminate = true;
    H_debug = H;
    f_debug = f;
    b_debug = b_ineq;
    return;
end


end