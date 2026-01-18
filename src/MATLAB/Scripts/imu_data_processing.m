clc
clear all
% Scale wrt settings
accFactor = 1/16384*9.81;
gyrFactor = 1/131*pi/180;
data = readmatrix('../../../signals/ICM20948 log.txt');
accScaled = data(:,1:3).*accFactor;
gyrScaled = data(:,4:6).*gyrFactor;
scaledData = [accScaled gyrScaled];

% get mean
axm = mean(accScaled(:,1));
aym = mean(accScaled(:,2));
azm = mean(accScaled(:,3)- 9.80645);

gxm = mean(gyrScaled(:,1));
gym = mean(gyrScaled(:,2));
gzm = mean(gyrScaled(:,3));

% get variance
axv = var(accScaled(:,1));
ayv = var(accScaled(:,2));
azv = var(accScaled(:,3)- 9.80645);

gxv = var(gyrScaled(:,1));
gyv = var(gyrScaled(:,2));
gzv = var(gyrScaled(:,3));

meanVect = [axm aym azm gxm gym gzm]
varVect = [axv ayv azv gxv gyv gzv] %/ 20e-3

axd = diff(accScaled(:,1));
ayd = diff(accScaled(:,2));
azd = diff(accScaled(:,3));

gxd = diff(gyrScaled(:,1));
gyd = diff(gyrScaled(:,2));
gzd = diff(gyrScaled(:,3));

Ts = 5e-3;
% qax = var(axd)/Ts;
% qay = var(ayd)/Ts;
% qaz = var(azd)/Ts;
% 
% qgx = var(gxd)/Ts;
% qgy = var(gyd)/Ts;
% qgz = var(gzd)/Ts;

etaMeans = [];
dispStrings = {"Accelx: ", "Accely: ", "Accelz: ", "Gyrox: ", "Gyroy: ", "Gyroz: "};
titleStrings = {"$\dot{b_{ax}}$", "$\dot{b_{ay}}$", "$\dot{b_{az}}$", "$\dot{b_{gx}}$", "$\dot{b_{gy}}$", "$\dot{b_{gz}}$"}
figure(3)
M_gyr = 4;
M_acc = 2;
for i = 1:6
    raw = scaledData(:,i);          % e.g., gyro Y in rad/s
    rawNoBias = raw - mean(raw);    % remove bias
    fs = 1/Ts;
    M_sec = 10;              % smoothing window in seconds, tune (2s is a reasonable start)
    M = max(3, round(M_sec*fs)); 
    smoothRawNoBias = movmean(raw, M, 'Endpoints','shrink');
    %smoothRawNoBias = sgolayfilt(raw, 3, 101);
    % [var_eta, Qc, Qb, eta] = estimate_bias_raw(raw, Ts);
    increments = diff(smoothRawNoBias);
    eta = increments/Ts;
    Qb = var(increments);
    Qc = Qb/Ts; % variance of continuous ODE

    %fprintf('var_eta = %.3e (units^2/s^2)\n', var_eta);
    fprintf(dispStrings{i});
    fprintf('Qc = %.3e (units^2/s)\n', Qc);
    fprintf('Qb = %.3e (units^2)\n', Qb);
    subplot(230+i)
    histogram(eta);
    title(titleStrings{i}, 'Interpreter', 'latex', 'FontSize', 20)
    etaMeans(i) = mean(eta);
end
etaMeans



figure(1)
plot(1:length(accScaled(:,1)), accScaled - [0 0 9.80645])
xlabel('Samples');
ylabel('$f_{meas}$ [$m/s^2$]', 'Interpreter', 'latex', 'FontSize', 28)

figure(2)
plot(1:length(gyrScaled(:,1)), gyrScaled)
xlabel('Samples');
ylabel('$\omega_{meas}$ [rad/s]', 'Interpreter', 'latex', 'FontSize', 28)