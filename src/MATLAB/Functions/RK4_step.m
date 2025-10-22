function x = RK4_step(f, x_prev, u, dt)
%RK4_STEP(f, x_prev, u) simulates one time step of the dynamic model f

k1 = f(x_prev, u);
k2 = f(x_prev + 0.5*dt*k1, u);
k3 = f(x_prev + 0.5*dt*k2, u);
k4 = f(x_prev + dt*k3, u);
x = x_prev + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);

end

