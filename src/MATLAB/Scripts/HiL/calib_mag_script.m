clc
clear all

mag = readmatrix('mag_log.txt');

magx = mag(:, 1);
magy = mag(:, 2);
magz = mag(:, 3);

magx_offset = (max(magx) + min(magx))/2;
magy_offset = (max(magy) + min(magy))/2;
magz_offset = (max(magz) + min(magz))/2;


D = [magx.*magx, magy.*magy, magz.*magz, ...
     2*magx.*magy, 2*magx.*magz, 2*magy.*magz, ...
     2*magx,   2*magy,   2*magz];

v = D \ ones(size(magx, 1), 1);

M = [ v(1), v(4), v(5), v(7); ...
      v(4), v(2), v(6), v(8); ...
      v(5), v(6), v(3), v(9); ...
      v(7), v(8), v(9), -1  ];


M33 = M(1:3, 1:3);
vc  = M(1:3, 4);

center = -M33 \ vc;

% Translate to center for axis/radii extraction
T = eye(4);
T(4, 1:3) = center';
Mt = T * M * T';       % translated matrix

% Eigendecomposition of the inner 3x3 of translated matrix
[evecs, evals] = eig(Mt(1:3,1:3) / -Mt(4,4));
evals = diag(evals);

% Semi-axes are 1/sqrt(eigenvalue)
radii = 1 ./ sqrt(evals);


r = mean(radii);

% Scale matrix: stretch each axis back to sphere
S = diag(r ./ radii);

% Full correction: rotate to principal axes, scale, rotate back
W_inv = evecs * S * evecs';


mag_shifted = mag - center';   % broadcasting center across rows

% Step 2: Apply soft iron correction
mag_cal = (W_inv * mag_shifted')'; % result is [Nx3]

mag_calx = mag_cal(:, 1);
mag_caly = mag_cal(:, 2);
mag_calz = mag_cal(:, 3);

centerx = (max(mag_calx) + min(mag_calx))/2;
centery = (max(mag_caly) + min(mag_caly))/2;
centerz = (max(mag_calz) + min(mag_calz))/2;

figure(1)
subplot(1,2,1)
plot3(magx, magy, magz, '*b');
xlabel('B_{x, raw}');
ylabel('B_{y, raw}');
zlabel('B_{z, raw}');
grid on
axis equal

subplot(1,2,2)
plot3(mag_calx, mag_caly, mag_calz, '*r');
hold on
plot3(centerx, centery, centerz, 'ok');
xlabel('B_{x, corr}');
ylabel('B_{y, corr}');
zlabel('B_{z, corr}');
grid on
axis equal

figure(2)
plot3(magx, magy, magz, '*b');
hold on
plot3(mag_calx, mag_caly, mag_calz, '*r');
hold off
xlabel('B_{x}');
ylabel('B_{y}');
zlabel('B_{z}');
legend('Raw', 'Corrected')
grid on
axis equal

fprintf("Hard iron bias offset: \n " + ...
    " %f %f %f \n", center(1), center(2), center(3));
fprintf("Correction matrix: \n" + ...
    "  %f %f %f\n" + ...
    "  %f %f %f\n" + ...
    "  %f %f %f\n", ...
    W_inv(1,1), W_inv(1,2), W_inv(1,3), ...
    W_inv(2,1), W_inv(2,2), W_inv(2,3), ...
    W_inv(3,1), W_inv(3,2), W_inv(3,3));
