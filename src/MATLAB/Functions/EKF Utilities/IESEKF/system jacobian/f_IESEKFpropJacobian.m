function F = f_IESEKFpropJacobian(x_hat0, IMUMeasurements)
%F_IESEKFPROPJACOBIAN(x_hat0, IMUMeasurements) gets the error state model
%jacobian

% Error states:
%\delta x = [\delta p (1:3) \delta v(4:6) \delta b_a(7:9) \delta b_g(10:12) \delta theta (13:15) \delta w (16:17)]' 

%% Unpacking inputs
f = IMUMeasurements(1:3);
omega = IMUMeasurements(4:end);
n = length(x_hat0) - 1;

%% Creating skew matrices
% omega skew
b_g = x_hat0(10:12);
omegac = omega - b_g;
omega_skew = [0 -omegac(3) omegac(2);
              omegac(3) 0 -omegac(1);
             -omegac(2) omegac(1) 0];

% f skew
b_a = x_hat0(7:9);
fc = f - b_a;
f_skew = [0 -fc(3) fc(2);
          fc(3) 0 -fc(1);
         -fc(2) fc(1) 0];

%% Position derivative block
F_pdot = zeros(3,n);
F_pdot(1:3, 1:3) = -omega_skew;
F_pdot(1:3, 4:6) = eye(3);
%F_pdot = [-omega_skew eye(3)     zeros(3, n - 6)]; % position block
%               p       v       b_a + b_g + q + w

%% Velocity derivative block
F_vdot = zeros(3, n);
F_vdot(1:3, 4:6) = -omega_skew;
F_vdot(1:3, 7:9) = -eye(3);
F_vdot(1:3, 13:15) = f_skew;
%F_vdot = [zeros(3, 3)  -omega_skew  -eye(3)   zeros (3,3)     f_skew      zeros(3,2)];
%            p                v        b_a         b_g      \delta theta        w

%% Bias blocks
F_bdot = zeros(6, n);

%% Quaternion derivative block
F_qdot = zeros(3, n);
F_qdot(1:3, 10:12) = -eye(3);
F_qdot(1:3, 13:15) = -omega_skew;
%F_qdot = [zeros(3, 9)  -eye(3)  -omega_skew  zeros(3,2)];
%         p + v + b_a    b_g    \delta theta      w

%% Wind blocks
F_wdot = zeros(2, n);

%% Packing to output
F = [F_pdot; F_vdot; F_bdot; F_qdot; F_wdot];

end

