clc
clear
% This script calculates the inertia tensor of the airframe of the plane.
% The calculation is based on the use of primitive shapes to work out the
% inertia values of the complex airplane geometry.
%% TRUP AVIONA
R2 = 5.415e-2;
r1 = 2.25e-2;
r3 = 1.695e-2;
h_cil = 19.1e-2;
h_k1 = 25.5e-2;
h_k3 = 46.5e-2;

% Cilindrični dio
m_cil = 0.3098;
Ix_cil = 1/2*m_cil*(R2)^2
Iy_cil = 1/12*m_cil*(3*R2^2+h_cil^2)
Iz_cil = Iy_cil

% Prednji konus (konus I)
dx = 1e-4;
x = [0:dx:h_k1]';
R_k1 = r1 + (R2-r1)/h_k1 .* x;
% rho_k1 = 175.88;
rho_k1 = 340.032;
dV = pi.*R_k1.^2*dx;
dm = rho_k1*dV;
M_k1 = sum(dm);
x_cgk1 = sum(dm .* x)/M_k1; %% od vrha do debljeg kraja, jupii
dIx_k1 = 0.5 * dm .* R_k1.^2;
Ix_k1 = sum(dIx_k1)

dIy_k1 = 0.25 * dm .* R_k1.^2 + dm .* (x-x_cgk1).^2;
Iy_k1 = sum(dIy_k1)
Iz_k1 = Iy_k1

% Stražnji konus (konus III)
dx = 1e-4;
x = [0:dx:h_k3];
R_k3 = R2 + (r3-R2)/h_k3 .* x;
% rho_k3 = 176.27;
rho_k3 = 74.938;
dV = pi.*R_k3.^2*dx;
dm = rho_k3*dV;
M_k3 = sum(dm);
x_cgk3 = sum(dm .* x)/M_k3;
dIx_k3 = 0.5 * dm .* R_k3.^2;
Ix_k3 = sum(dIx_k3)

dIy_k3 = 0.25 * dm .* R_k3.^2 + dm .* (x-x_cgk3).^2;
Iy_k3 = sum(dIy_k3)
Iz_k3 = Iy_k3

x_cgpravo = 30.3e-2;

Ix_uk = Ix_k1 +Ix_cil + Ix_k3
Iy_uk = Iy_k1 + M_k1 * (x_cgk1 - x_cgpravo)^2 + Iy_cil + m_cil*(h_k1 + h_cil/2 - x_cgpravo)^2 + Iy_k3 + M_k3*(h_k1 + h_cil + x_cgk3 - x_cgpravo)^2
Iz_uk = Iy_uk

% Krilo
m_krilo = 0.351;
d = 156e-2;  % raspon krila (os y)
w = 19.2e-2; % duljina profila krila (os x)
% h = 0 - pretpostavka da je dovoljno tanko

Ix_krilo = 1/12 * m_krilo * (d^2 + 0^2)
Iy_krilo = 1/12 * m_krilo * (w^2 + 0^2)
Iz_krilo = 1/12 * m_krilo * (d^2 + w^2)


z_cg = 6e-2;
z_wing_cg = 9.6e-2;
x_wing_cg = 31e-2 + 8.3e-2;
% x_cgpravo_fuselage = x_cgpravo + 6e-2;

z_cg_uk = (0.884*6e-2 + 0.351*z_wing_cg)/(0.884+0.351); % 6.9cm
x_cg_uk = 0.3750; % stvarni CG aviona s krilom od vrha propelera do CoM

Ix = Ix_uk + 0.884*(z_cg-z_cg_uk)^2 + Ix_krilo + 0.351*(z_wing_cg - z_cg_uk)^2

Iy = Iy_uk + 0.884*(x_cgpravo - x_cg_uk)^2 + Iy_krilo + 0.351*(x_cg_uk - x_wing_cg)^2

Iz = Iz_uk + 0.884*(x_cgpravo - x_cg_uk)^2 + Iz_krilo + 0.351*(x_cg_uk - x_wing_cg)^2

I = diag([Ix Iy Iz])
I_inv = inv(I)

x_cgtest = (M_k1*x_cgk1 + m_cil*(h_k1+h_cil/2) + M_k3*(h_k1+h_cil+x_cgk3))/(M_k1+m_cil+M_k3) % matches x_cgpravo
