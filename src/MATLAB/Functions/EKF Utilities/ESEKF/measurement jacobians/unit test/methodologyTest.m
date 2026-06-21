clc
clear all
close all

%% test case values
dt = 1/100;
angle = deg2rad([10 10 0]);
q = eul2quat(angle);
x_hat0_test = [35 -10 -20 10 0 0 q zeros(10,1)'].';
IMUMeasurements = [1.4090
                   1.4172
                   0.6715
                  -0.2415
                   0.1434
                   0.3260];

varVec_pos = zeros(3,1);    % δp process noise
varVec_vel = [0.0048; 0.0044; 0.0045]; % δv process noise = var(accelerometer)
varVec_quat = [0.0006; 0.0007; 0.0011]*0.01; % δθ process noise = var(gyroscope)
varVec_ba = [4.797e-07; 4.476e-07; 4.528e-07]; % δb_a process noise = var(b_a)
varVec_bg = [7.264e-08; 8.729e-08; 1.258e-07]; % δb_g process noise = var(b_g)
varVec_bm = [4.797e-07; 4.476e-07; 4.528e-07]; % unknown but copied from ba
varVec_b = 1e-3;

cell = {varVec_pos, varVec_vel, varVec_quat, varVec_ba, varVec_bg, varVec_bm, varVec_b};

Qd = ESEKF_get_discrete_variance_final(cell, dt);
QdTest = Qd;

Qd12 = chol(Qd, 'upper');
Qd12Test = chol(QdTest, 'upper');

epsilon = 1.1921e-07;
Qd12Test(Qd12Test > 0 & abs(Qd12Test) < epsilon) = epsilon;
Qd12Test(Qd12Test < 0 & abs(Qd12Test) < epsilon) = -epsilon;

S0 = [1.5377    1.4172    1.3703    0.3714   -1.4224    0.1873    0.9610    0.5080   -0.0348   -2.3299   -0.1952   -0.1461   -0.2612    1.6039    0.4716    0.2398    0.8577   -0.2919    0.1644
         0    1.6715   -1.7115   -0.2256    0.4882   -0.0825    0.1240    0.2820   -0.7982   -1.4491   -0.2176   -0.5320    0.4434    0.0983   -1.2128   -0.6904   -0.6912    0.3018    0.7477
         0         0    0.8978    1.1174   -0.1774   -1.9330    1.4367    0.0335    1.0187    0.3335   -0.3031    1.6821    0.3919    0.0414    0.0662   -0.6516    0.4494    0.3999   -0.2730
         0         0         0   0.0891   -0.1961   -0.4390   -1.9609   -1.3337   -0.1332    0.3914    0.0230   -0.8757   -1.2507   -0.7342    0.6524    1.1921    0.1006   -0.9300    1.5763
         0         0         0         0    2.4193   -1.7947   -0.1977    1.1275   -0.7145    0.4517    0.0513   -0.4838   -0.9480   -0.0308    0.3271   -1.6118    0.8261   -0.1768   -0.4809
         0         0         0         0         0    1.8404   -1.2078    0.3502    1.3514   -0.1303    0.8261   -0.7120   -0.7411    0.2323    1.0826   -0.0245    0.5362   -2.1321    0.3275
         0         0         0         0         0         0    3.9080   -0.2991   -0.2248    0.1837    1.5270   -1.1742   -0.5078    0.4264    1.0061   -1.9488    0.8979    1.1454    0.6647
         0         0         0         0         0         0         0    1.0229   -0.5890   -0.4762    0.4669   -0.1922   -0.3206   -0.3728   -0.6509    1.0205   -0.1319   -0.6291    0.0852
         0         0         0         0         0         0         0         0    0.7062    0.8620   -0.2097   -0.2741    0.0125   -0.2365    0.2571    0.8617   -0.1472   -1.2038    0.8810
         0         0         0         0         0         0         0         0         0   0.3617    0.6252    1.5301   -3.0292    2.0237   -0.9444    0.0012    1.0078   -0.2539    0.3232
         0         0         0         0         0         0         0         0         0         0    1.1832   -0.2490   -0.4570   -2.2584   -1.3218   -0.0708   -2.1237   -1.4286   -0.7841
         0         0         0         0         0         0         0         0         0         0         0   0.0642    1.2424    2.2294    0.9248   -2.4863   -0.5046   -0.0209   -1.8054
         0         0         0         0         0         0         0         0         0         0         0         0   0.0667    0.3376    0.0000    0.5812   -1.2706   -0.5607    1.8586
         0         0         0         0         0         0         0         0         0         0         0         0         0    2.0001   -0.0549   -2.1924   -0.3826    2.1778   -0.6045
         0         0         0         0         0         0         0         0         0         0         0         0         0         0    1.9111   -2.3193    0.6487    1.1385    0.1034
         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0    1.0799    0.8257   -2.4969    0.5632
         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0   0.0149    0.4413    0.1136
         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0   0.3981   -0.9047
         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0         0    0.5323];


%% Prior update

P0 = S0'*S0;
x_hat_new = x_hat0_test + xdot(x_hat0_test, IMUMeasurements) * dt;

F = F_func(x_hat0_test, IMUMeasurements, dt);

PNew_vanilla = F*P0*F' + QdTest;

priorStackMatrix = ...
    [S0*F'; Qd12Test];

[~, R] = qr(priorStackMatrix);
SNew = R(1:19, 1:19);
D = diag(sign(diag(SNew)));
SNew = D* SNew;

PNew_SR = SNew'*SNew;

abs(PNew_SR - PNew_vanilla) ./ PNew_vanilla * 100
max(abs(ans))
  %  1.0e-03 *
  % 
  % Columns 1 through 14
  % 
  %   0.0160    0.1279    0.1781    0.3301    0.0335    0.0673    0.0749    0.2873    0.2977    0.3071    0.4236    0.0816    0.2786    0.0679
  % 
  % Columns 15 through 19
  % 
  %   0.4236    0.1772    0.3071    0.1279    0.3854
  % Vrlo dobro poklapanje!


%% Posterior GPS update
x_hat0_test = x_hat_new;
S0 = SNew;
P0 = S0'*S0;

R_GPS_P = [0.5 -0.01 -0.01;
           -0.1 0.24 -0.005;
           -0.01 -0.005 0.1];
rootR = chol(R_GPS_P, 'upper');

H_GPS_P = zeros(3,19);
H_GPS_P(1:3, 1:3) = eye(3);

S_vanilla = H_GPS_P*P0*H_GPS_P' + R_GPS_P;
K = P0*H_GPS_P' / S_vanilla;
I = eye(19);
PNew_vanilla = (I - K*H_GPS_P) * P0 * (I - K*H_GPS_P)' + K*R_GPS_P*K';

posteriorStackedMatrix = [rootR;
                          S0*H_GPS_P']

% [~, R] = qr(posteriorStackedMatrix);
% D = diag(sign(diag(R)));
% R = D*R;
% R = R';
[~, R] = qr(posteriorStackedMatrix)
rootY = R(1:3, 1:3);

K_SR = (rootY^-1*((rootY^-1)'*H_GPS_P)*S0'*S0)'

% rootY = R(1:3, 1:3);
% KrootY = R(4:end, 1:3);
% SNew = R(4:end, 4:end)';

K_SR = KrootY*inv(rootY)
PNew_SR = SNew'*SNew;

abs(PNew_SR - PNew_vanilla) ./ PNew_vanilla * 100
max(abs(ans))
PNew_SR(1,5)
PNew_vanilla(1,5)
