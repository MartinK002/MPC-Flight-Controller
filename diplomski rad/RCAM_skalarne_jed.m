function [DX] = RCAM_skalarne_jed(X,U)


x1 = X(1);
x2 = X(2);
x3 = X(3);
x4 = X(4);
x5 = X(5);
x6 = X(6);
x7 = X(7);
x8 = X(8);
x9 = X(9);

u1 = U(1);
u2 = U(2);
u3 = U(3);
u4 = U(4);
u5 = U(5);

% Opće konstante (masa i geometirja aviona)
m = 120000; % MASA (kg) **

cbar = 6.6; % MAC (m) **
lt = 24.8; % udaljenost AC repa i tijela (m) **
S = 260; % površina krila (m2) **
St = 64; % površina repa (m2) **

Xcg = 0.23*cbar; % x CoG u Fm (m) **
Ycg = 0; % y CoG u Fm (m) **
Zcg = 0.10*cbar; % z CoG u Fm (m) **

Xac = 0.12*cbar; % x AC u Fm (m) **
Yac = 0; % y AC u Fm (m) **
Zac = 0; % z AC u Fm (m) **

% Konstante motora
Xapt1 = 0.0; % **
Yapt1 = -7.94;% **
Zapt1 = -1.9;% **

Xapt2 = 0.0;% **
Yapt2 = 7.94;% **
Zapt2 = -1.9;% **

% Ostale konstante
ro = 1.225;
g = 9.81;
depsda = 0.25;  
alpha_L0 = -11.5*pi/180;
n = 5.5;
a3 = -768.5;
a2 = 609.2;
a1 = -155.2;
a0 = 15.212;
alpha_switch = 14.5*pi/180;

%--------1 Limiti upravljačkih površina/aktuatora ---------------------
% Znači apsolutno sve tu se mora promijenit, pogotovo 4 i 5 jer imam jedan
% motor
u1min = -25*pi/180;
u1max = 25*pi/180;

u2min = -25*pi/180;
u2max = 10*pi/180;

u3min = -30*pi/180;
u3max = 30*pi/180;

u4min = 0.5*pi/180;
u4max = 10*pi/180;

u5min = 0.5*pi/180;
u5max = 10*pi/180;

if (u1>u1max)
    u1 = u1max;
elseif (u1<u1min)
    u1 = u1min;
end

if (u2>u2max)
    u2 = u2max;
elseif (u2<u2min)
    u2 = u2min;
end

if (u3>u3max)
    u3 = u3max;
elseif (u3<u3min)
    u3 = u3min;
end

if (u4>u4max)
    u4 = u4max;
elseif (u4<u4min)
    u4 = u4min;
end

if (u5>u5max)
    u5 = u5max;
elseif (u5<u5min)
    u5 = u5min;
end


%--------2 Pomoćne varijable ------------------------------------------
% Računanje zračne brzine
Va = sqrt(x1^2 + x2^2 + x3^2); % moglo bi i norm(X(1:3),2)

% Računanje alfa i beta
alpha = atan2(x3,x1);
beta = asin(x2/Va);

% Računanje dinamičkog tlaka
Q = 0.5 * ro * Va^2;

%--------3 Bezdimenzijski koef. aerodin. sila u stability axis sustavu-
% Računanje CL_wb
if alpha<=alpha_switch
    CL_wb = n*(alpha - alpha_L0);
else
    CL_wb = a3*alpha^3 + a2*alpha^2 + a1*alpha + a0;
end

% Računanje CL_t
% ** problem u ovom dijelu je modeliranje repa. Biti će potrebno modelirati
% kao dijelomično pomični stabilizator
epsilon = depsda*(alpha - alpha_L0);
alpha_t = alpha - epsilon + u2 + 1.3*x5*lt/Va;
CL_t = 3.1*(St/S)*alpha_t;

% Ukupni koef. uzgona
CL = CL_wb + CL_t;

% Ukupni otpor (bez repa)
CD = 0.13 + 0.07*(5.5*alpha + 0.654)^2;

% Računanje poprečne sile
CY = -1.6*beta + 0.24*u3;

eta11 = -1.4*beta;
eta21 = -0.59 - (3.1*(St*lt)/(S*cbar)) * (alpha - epsilon);
eta31 = (1 - alpha*(180/(15*pi)))*beta;

eta = [eta11; eta21; eta31];

mew11 = Xcg - Xapt1;
mew12 = Yapt1 - Ycg;
mew13 = Zcg - Zapt1;
mew1 = [mew11;mew12;mew13];

mew21 = Xcg - Xapt2;
mew22 = Yapt2 - Ycg;
mew23 = Zcg - Zapt2;
mew2 = [mew21;mew22;mew23];


Ixx =m*40.07;
Iyy =m*64;
Izz =m*99.92;
Ixz =m*-2.0923;


dr1 = Xcg-Xac;
dr2 = Ycg-Yac;
dr3 = Zcg-Zac;
delta_r = [dr1; dr2; dr3]; % rcg_b - rac_b

x1tox3dot = [(g*m*u4 - g*m*sin(x8) + g*m*u5 + m*x2*x6 - m*x3*x5 - CD*Q*S*cos(alpha) + CL*Q*S*sin(alpha))/m;
                                             x3*x4 - x1*x6 + (CY*Q*S + g*m*cos(x8)*sin(x7))/m;
              x1*x5 - x2*x4 - (CL*Q*S*cos(alpha) + CD*Q*S*sin(alpha) - g*m*cos(x7)*cos(x8))/m];

x4tox6dot = [- (Izz*(Iyy*x5*x6 - x5*(Ixz*x4 + Izz*x6) + Q*S*dr2*(CL*cos(alpha) + CD*sin(alpha)) + CY*Q*S*dr3 + (Q*S*cbar*(50*Va*eta11 - 30*Va*u1 + 11*Va*u3 - 550*cbar*x4 + 250*cbar*x6))/(50*Va)))/(Ixz^2 - Ixx*Izz) - (Ixz*(Iyy*x4*x5 - x5*(Ixx*x4 + Ixz*x6) + g*m*mew12*u4 + g*m*mew22*u5 + Q*S*dr2*(CD*cos(alpha) - CL*sin(alpha)) + CY*Q*S*dr1 - (Q*S*cbar*(100*Va*eta31 - 63*Va*u3 + 170*cbar*x4 - 1150*cbar*x6))/(100*Va)))/(Ixz^2 - Ixx*Izz);
                                                                                                                                                                                   -(Ixz*x6^2 - Ixz*x4^2 + Ixx*x4*x6 - Izz*x4*x6 - g*m*mew13*u4 - g*m*mew23*u5 - Q*S*cbar*eta21 + (31*Q*St*lt*u2)/10 - CD*Q*S*dr3*cos(alpha) + CL*Q*S*dr1*cos(alpha) + CD*Q*S*dr1*sin(alpha) + CL*Q*S*dr3*sin(alpha) + (403*Q*St*lt^2*x5)/(100*Va))/Iyy;
  (Ixz*(Iyy*x5*x6 - x5*(Ixz*x4 + Izz*x6) + Q*S*dr2*(CL*cos(alpha) + CD*sin(alpha)) + CY*Q*S*dr3 + (Q*S*cbar*(50*Va*eta11 - 30*Va*u1 + 11*Va*u3 - 550*cbar*x4 + 250*cbar*x6))/(50*Va)))/(Ixz^2 - Ixx*Izz) + (Ixx*(Iyy*x4*x5 - x5*(Ixx*x4 + Ixz*x6) + g*m*mew12*u4 + g*m*mew22*u5 + Q*S*dr2*(CD*cos(alpha) - CL*sin(alpha)) + CY*Q*S*dr1 - (Q*S*cbar*(100*Va*eta31 - 63*Va*u3 + 170*cbar*x4 - 1150*cbar*x6))/(100*Va)))/(Ixz^2 - Ixx*Izz)];

x7tox9dot = [x4 + x6*cos(x7)*tan(x8) + x5*sin(x7)*tan(x8);
                     x5*cos(x7) - x6*sin(x7);
           (x6*cos(x7) + x5*sin(x7))/cos(x8)];


DX = [x1tox3dot;
      x4tox6dot;
      x7tox9dot];
  
% B1 --> [0 0 0 g g;
%         0 0 0 0 0;
%         0 0 0 0 0;] * [u1 u2 u3 u4 u5]'
end

