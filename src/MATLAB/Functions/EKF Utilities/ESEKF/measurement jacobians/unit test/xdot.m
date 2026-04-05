function dotx = xdot(x,u)
dotx = zeros(20,1);

f = u(1:3);
omega = u(4:end);

pdot = x(4:6);

q = x(7:10);
R_b2NED = quat2rotm(q.');
g = [0;0;9.81];
b_a = x(11:13);
vdot = R_b2NED*(f - b_a) + g;

Omega = @(omx, omy, omz) [0 -omx -omy -omz; omx  0  omz -omy; omy -omz  0  omx; omz  omy -omx  0];
b_g = x(14:16);
omegac = omega - b_g;
qdot = 0.5 * Omega(omegac(1), omegac(2), omegac(3)) * q;

dotx(1:3) = pdot;
dotx(4:6) = vdot;
dotx(7:10) = qdot;
end