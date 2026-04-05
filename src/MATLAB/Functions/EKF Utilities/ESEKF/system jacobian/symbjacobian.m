clc
clear all
close all

syms fx fy fz
f = [fx; fy; fz];
syms omegax omegay omegaz
omega = [omegax; omegay; omegaz];

% x_hat = [px py pz vx vy vz a1 a2 a3 bax bay baz bgx bgy bgz bmx bmy bmz bb]
syms px py pz vx vy vz q0 q1 q2 q3 bax bay baz bgx bgy bgz bmx bmy bmz bb

nStates = 19;

F = sym(zeros(nStates));

%% pDot block
F(1:3, 4:6) = eye(3);

%% vDot block

ba = [bax; bay; baz];
% fc = f - ba;
syms fc1 fc2 fc3
fc = [fc1; fc2; fc3];

f_skew = [0 -fc(3) fc(2);
          fc(3) 0 -fc(1);
         -fc(2) fc(1) 0];
s = 1; % ||q||^{-2}
% R = [1 - 2*s*(q2^2 + q3^2)   2*s*(q1*q2 - q3*q0)   2*s*(q1*q3 + q2*q0);
%       2*s*(q1*q2 + q3*q0)    1 - 2*s*(q1^2+q3^2)   2*s*(q2*q3 - q1*q0);
%       2*s*(q1*q3 - q2*q0)    2*s*(q2*q3 + q1*q0)  1 - 2*s*(q1^2 + q2^2)];
syms r11 r12 r13 r21 r22 r23 r31 r32 r33
R = [r11 r12 r13;
    r21 r22 r23;
     r31 r32 r33];

F(4:6, 9:11) = -R*f_skew;
F(4:6, 12:14) = -R;

%% alphaDot block

bg = [bgx; bgy; bgz];
omegac = omega - bg;
% syms omegac1 omegac2 omegac3
% omegac = [omegac1; omegac2; omegac3];
omega_skew = [0 -omegac(3) omegac(2);
              omegac(3) 0 -omegac(1);
             -omegac(2) omegac(1) 0];

F(7:9, 9:11) = -omega_skew;
F(7:9, 13:15) = -eye(3);

%% biasaDot block
F(10:12, :) = zeros(3, nStates);

%% biasgDot block
F(13:15, :) = zeros(3, nStates);

%% biasmDot block
F(16:18, :) = zeros(3, nStates);

%% biasaDot block
F(19, :) = zeros(1, nStates);

syms dt
Fd = eye(nStates) + F*dt;

states = [px py pz vx vy vz q0 q1 q2 q3 bax bay baz bgx bgy bgz bmx bmy bmz bb].';
IMUMeasurements = [f;omega];
F_func = matlabFunction(Fd, "File", "F_func.m", "Vars", {[states], [IMUMeasurements], dt});

Fnav = Fd(1:9, 1:9).';
Fnavels = Fnav(:);
Fb = Fd(1:9, 10:end).';
Fbels = Fb(:);

idx = 1;
for(i = 1:length(Fnavels))
    if(~isequal(Fnavels(i), sym(0)))
        FnavelsNoZeros(idx) = Fnavels(i);
        idx = idx + 1;
    end
end
FnavelsNoZeros.'

idx = 1;
for(i = 1:length(Fbels))
    if(~isequal(Fbels(i), sym(0)))
        FbelsNoZeros(idx) = Fbels(i);
        idx = idx + 1;
    end
end
FbelsNoZeros.'

mask = arrayfun(@(x) ~isequal(x, sym(0)), Fnavels);
[rows, cols, res] = find(mask);

rows_cols = [rows cols] - 1; % corrected for c indexing starting at 0
%[rows, cols] = find(~isAlways(F == 0));
figure(1)
spy(Fd, 'o', 20)
grid on
hold on
xline(9.5, '--r', 'LineWidth', 2);
yline(9.5, '--r', 'LineWidth', 2);
hold off

Fn_func = matlabFunction(FnavelsNoZeros, "File", "Fn_func.m", "Vars", {[states], [IMUMeasurements], dt});
Fb_func = matlabFunction(FbelsNoZeros, "File", "Fb_func.m", "Vars", {[states], [IMUMeasurements], dt});