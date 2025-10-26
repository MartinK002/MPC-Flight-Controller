function baro_out = bmp390_model(x, Ts)
%BMP390_MODEL(x) models the BMP390 altitude pressure sensor

%% Unpacking states
p_d = x(3);
h = -p_d; % converting NED z position to altitude above reference

%% Noise
stddev_baro = sqrt(571.6784);
noise_baro = sqrt(Ts)*stddev_baro * randn();

%% Constatns
p_0 = 1e5;
const2 = 5.2559; % g/(R*L)
const1 = 2.2558e-05; % L/T0;
%press = p_0 * ((T0 - L*h)/T0)^g/(R*L);

%% Outputting pressure
baro_out = p_0 * (1 - const1 * h)^const2 + noise_baro;

end