% This script interpolates the nonlinearity factor Kf of control surfaces
% based on data from literature.

x = linspace(10, 20, 4);
Kf = [1 0.98 0.9 0.775];
Kfl = [1 0.987 0.958 0.871];
Kfn = [1 0.98  0.905 0.787];


x_plot = x(1):1e-3:x(end);

Kfmplot = interp1(x, Kf, x_plot, 'pchip','extrap');
Kflplot = interp1(x, Kfl, x_plot, 'pchip', 'extrap');
Kfnplot = interp1(x, Kfn, x_plot, 'pchip', 'extrap');

figure(1)
subplot(311)
plot(x_plot, Kfmplot, x, Kf, 'o', 'LineWidth',2)
subplot(312)
plot(x_plot, Kflplot, x, Kfl, 'o', 'LineWidth',2)
subplot(313)
plot(x_plot, Kfnplot, x, Kfn, 'o', 'LineWidth',2)




