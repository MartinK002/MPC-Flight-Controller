clc
clear all
close all

mag = load("mag_log_var.txt");
normMag = zeros(size(mag));
sqrt(var(mag))

for(i = 1:size(mag,1))

    normMag(i,:) = mag(i, :) / norm(mag(i, :));

end
normMagx = normMag(:,1);
normMagy = normMag(:,2);
normMagz = normMag(:,3);

root_var_magx = sqrt(var(normMagx))
root_var_magy = sqrt(var(normMagy))
root_var_magz = sqrt(var(normMagz))

figure(1)
subplot(3,1,1)
plot(0:length(normMagx)-1, normMagx, 'r');
xlabel('N_{samples}');
ylabel('B_x');
grid on

subplot(3,1,2)
plot(0:length(normMagy)-1, normMagy, 'b');
xlabel('N_{samples}');
ylabel('B_y');
grid on

subplot(3,1,3)
plot(0:length(normMagz)-1, normMagz, 'k');
xlabel('N_{samples}');
ylabel('B_z');
grid on

