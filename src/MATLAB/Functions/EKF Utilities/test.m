Fs = 500;
L = length(t_ekf);

dt = 1/Fs;
tau = 1e-2;
alpha = dt / (tau + dt);
Y = fft(theta_est);
semilogx(Fs/L*(0:L-1),abs(Y),"LineWidth",3)

theta_filt = theta_est(1);
for i = 1:length(theta_est)
    theta_filt = theta_filt + alpha*(theta_est(i) - theta_filt);
    theta_plot(i) = theta_filt;
end
plot(t_ekf, theta_est, 'k');
hold on
plot(t_ekf, theta_plot, '--r');
grid on
hold off