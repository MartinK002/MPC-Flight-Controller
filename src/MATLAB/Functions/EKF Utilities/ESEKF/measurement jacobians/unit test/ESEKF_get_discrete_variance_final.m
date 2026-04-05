function Qd = ESEKF_get_discrete_variance_final(diagCell, dt)
% Build discrete-time process noise covariance Q_d for the ESEKF
%
% Expected diagCell order (CRITICAL):
%   diagCell{1} = pos_placeholder (3x1)              -- often zeros
%   diagCell{2} = sigma_f2      (3x1)                -- accel measurement noise variances
%   diagCell{3} = sigma_bf2     (3x1)                -- accel-bias RW variances
%   diagCell{4} = sigma_bomg2   (3x1)                -- gyro-bias RW variances
%   diagCell{5} = sigma_omg2    (3x1)                -- gyro measurement noise variances
%   diagCell{6} = sigma_mag2    (3x1)                -- magnetometer bias variance
%   diagCell{7} = sigma_baro2   (1x1)                -- barometer bias variance

% Output Qd is 17x17 matching error-state:
% δx = [ δp(1:3); δv(4:6); δθ(7:9); δb_a(10:12); δb_g(13:15); δb_m(16:18); δb_b(19);]

dim = sum(cellfun(@numel, diagCell)); % 19 esekf states

%% Get diagonal matrices
diagPos = diag(diagCell{1});
diagVel = diag(diagCell{2});
diagTheta = diag(diagCell{5});
diagBa = diag(diagCell{3});
diagBg = diag(diagCell{4});
diagBm = diag(diagCell{6});
diagBb = diag(diagCell{7});

%% Quaternion dot block
QdQuatBlock = zeros(3, dim);
qBiasBlock = -diagBg * dt^2/2;
qMainBlock = diagTheta*dt + diagBg*dt^3/3;
QdQuatBlock(1:3, 13:15) = qBiasBlock;
QdQuatBlock(1:3, 7:9) = qMainBlock;

%% Velocity dot block
QdVelBlock = zeros(3, dim);
velBlock = diagVel*dt + diagBa*dt^3/3;
posBlock = diagBa*dt^4/8 + diagVel*dt^2/2;
baBlock = -diagBa*dt^2/2;
QdVelBlock(1:3, 4:6) = velBlock;
QdVelBlock(1:3, 1:3) = posBlock;
QdVelBlock(1:3, 10:12) = baBlock;

%% Position dot block
QdPosBlock = zeros(3,dim);
velBlock = diagVel*dt^2/2 + diagBa*dt^4/8;
posBlock = diagVel*dt^3/3 + diagBa*dt^5/20;
baBlock = -diagBa*dt^3/6;
QdPosBlock(1:3, 4:6) = velBlock;
QdPosBlock(1:3, 1:3) = posBlock;
QdPosBlock(1:3, 10:12) = baBlock;

%% Gyro dot block
QdGyroBlock = zeros(3,dim);
thetaBlock = -diagBg*dt^2/2;
gyroMainBlock = diagBg*dt;
QdGyroBlock(1:3, 7:9) = thetaBlock;
QdGyroBlock(1:3, 13:15) = gyroMainBlock;

%% Accel dot block
QdAccelBlock = zeros(3,dim);
velBlock = -diagBa*dt^2/2;
posBlock = -diagBa*dt^3/6;
baBlock = diagBa*dt;
QdAccelBlock(1:3, 1:3) = posBlock;
QdAccelBlock(1:3, 4:6) = velBlock;
QdAccelBlock(1:3, 10:12) = baBlock;

%% Mag dot block
QdMagBlock = zeros(3, dim);
QdMagBlock(1:3, 16:18) = diagBm*dt;

%% Baro dot block
QdBaroBlock = zeros(1,dim);
QdBaroBlock(1, 19) = diagBb*dt;

%% Outputting process covariance
Qd = [QdPosBlock; QdVelBlock; QdQuatBlock; QdAccelBlock; QdGyroBlock; QdMagBlock; QdBaroBlock];
Qd = (Qd + Qd')/2;



end

