clc
clear all
close all

nStates = 19;
% x_hat = [px py pz vx vy vz a1 a2 a3 bax bay baz bgx bgy bgz bmx bmy bmz bb]
syms px py pz vx vy vz q0 q1 q2 q3 bax bay baz bgx bgy bgz bmx bmy bmz bb

%% GPS jacobian
H_GPS = zeros(6,nStates);
H_GPS(1:3, 1:3) = eye(3);
H_GPS(4:6, 4:6) = eye(3);

H_GPSarray = H_GPS.';
H_GPSarray = H_GPSarray(:)

P_test = randn(19,19);
P_test = P_test * P_test';

% in P = HP0H' + R, the HP0H' part is just P0(1:6, 1:6), so we can skip
% matmul
test = H_GPS * P_test * H_GPS';
test == P_test(1:6, 1:6)

%% Mag jacobian

%syms magx magy magz
%mag = [magx; magy; magz];
sin_i = 0.8876;
cos_i = 0.4504;
sin_d = 0.0857;
cos_d = 0.9963;
mag = [cos_i*cos_d; cos_i*sin_d; sin_i];
s = 1;
R_body2NED = [1 - 2*s*(q2^2 + q3^2)   2*s*(q1*q2 - q3*q0)   2*s*(q1*q3 + q2*q0);
              2*s*(q1*q2 + q3*q0)    1 - 2*s*(q1^2+q3^2)   2*s*(q2*q3 - q1*q0);
              2*s*(q1*q3 - q2*q0)    2*s*(q2*q3 + q1*q0)  1 - 2*s*(q1^2 + q2^2)];
% syms r11 r12 r13 r21 r22 r23 r31 r32 r33
% R_body2NED = [r11 r12 r13;
%      r21 r22 r23;
%       r31 r32 r33];

H_mag = sym(zeros(3,nStates));
R_NED2body = R_body2NED.';
magRotated = R_NED2body * mag;

mag_skew = [0 -magRotated(3) magRotated(2);
            magRotated(3) 0 -magRotated(1);
           -magRotated(2) magRotated(1) 0];

H_mag(1:3, 7:9) = mag_skew;
H_mag(1:3, 16:18) = eye(3);

H_magArray = H_mag.';
H_magArray = H_magArray(:)

idx = 1;
for(i = 1:length(H_magArray))
    if(~isequal(H_magArray(i), sym(0)))
        H_magArrayNoZeros(idx) = H_magArray(i);
        idx = idx + 1;
    end
end

H_magArrayNoZeros.'
states = [px py pz vx vy vz q0 q1 q2 q3 bax bay baz bgx bgy bgz bmx bmy bmz bb].';
%H_mag = matlabFunction(H_mag, "File", "H_mag.m", "Vars", {[states]});
%H_magArray = matlabFunction(H_magArrayNoZeros, "File", "H_magArray.m", "Vars", {[states]});
figure(1)
spy(H_mag, 'o', 20)
hold on
yline(1, ':b', 'LineWidth', 2);
yline(3, ':b', 'LineWidth', 2);
xline(7, '--r', 'LineWidth', 2);
xline(9, '--r', 'LineWidth', 2);
xline(16, '--r', 'LineWidth', 2);
hold off
grid on
axis equal
hold off

%% Baro jacobian
syms p0 L T0 g R
h = -pz;
c1 = L/T0;
c2 = g/(R*L);

syms c1 c2
H_baro = sym(zeros(1,nStates));
% y_baro = p0*(1 - L/T0 * h)^(g/(R*L))
% because h = -pz
% y_baro = p0*(1 + L/T0 * pz)^(g/(R*L))

H_baro(1,3) = p0*c1*c2*(1-c1*h)^(c2-1); % pz or pd
H_baro(1,19) = 1;   % bias

syms h_baro
H_baro(1,3) = h_baro;

K = sym('K', [19 1]);

P0 = sym('P0', [19 19]);

eyeMinusKH = eye(nStates) - K*H_baro
spy(eyeMinusKH);
