function x = RK4_step(f, x_prev, u)
%RK4_STEP Summary of this function goes here
%   Detailed explanation goes here

% TODO: fix so that we can simulate stochastic effects

global EKF_dt
dt = EKF_dt;

k1 = f(x_prev, u);
k2 = f(x_prev + 0.5*dt*k1, u);
k3 = f(x_prev + 0.5*dt*k2, u);
k4 = f(x_prev + dt*k3, u);
x = x_prev + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);

end

