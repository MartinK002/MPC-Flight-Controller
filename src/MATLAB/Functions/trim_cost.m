function J = trim_cost(xu)
    % xu = [u; w; theta; dm; dT]

    % Unpack optimization variables
    u     = xu(1);
    w     = xu(2);
    theta = xu(3);
    dm    = xu(4);
    dT    = xu(5);

    % Fixed variables for level flight
    x = 0; y = 0; z = 0;
    v = 0;                        % no sideslip
    p = 0; q = 0; r = 0;          % no rotation
    phi = 0; psi = 0;             % wings level, heading arbitrary
    dl = 0; dn = 0;               % no aileron, no rudder
    alfa_dot = 0;

    % Full state and input vectors
    X = [x; y; z; u; v; w; p; q; r; phi; theta; psi];
    U = [dl; dm; dn; dT];

    % Get state derivative
    X_dot = RC_MODEL(U, X, alfa_dot);

    % Only penalize accelerations (u̇, ẇ) and q̇ (pitch)
    idx = [4, 6, 8];  % u_dot, w_dot, q_dot
    J = norm(X_dot(idx))^2 + 1000 * abs(X_dot(3))^2 + 100 * abs(X_dot(11))^2 + 100 * abs(X(8))^2;
end