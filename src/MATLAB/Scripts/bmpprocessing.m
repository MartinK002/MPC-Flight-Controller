pressure = readmatrix('../../../signals/BMP390 log.txt'); % read + scale down to Pa
pressure = pressure/1000;
p0 = 101325;

T0 = 288.15;
L = 0.0065;
R = 287.05;
g = 9.80665;
const1 = T0/L;
const2 = R*L/g;

h = const1 * (1 - (pressure./p0).^const2);
hmean = mean(h(13000:end));
noise = h(13000:end) - hmean;
var(noise) % 0.0813 m^2, 0.2851 m stddev, a bit unconfident in these figs because of drift in temp

var(pressure(13000:end) - mean(pressure(13000:end)))/20e-3

pressmean = mean(pressure(13000:end));

figure(1)
plot(13000:length(h), pressure(13000:end));
hold on
xlabel('N samples');
ylabel('h [m]');




