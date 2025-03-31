%% Simbolički izvod
clc
clear

% pokušao sam definirati što više simbola kako bi jednadžbe bile što
% jednostavnije. Važno je napomenuti da CD CY CL Va Q alpha i beta ovise o
% varijablama stanja. Kasno sam tek shvatio da i CY i CL ovise o upr.
% varijablama....

syms m g alpha beta Q CD CY CL Va
syms x1 x2 x3 x4 x5 x6 x7 x8 x9 u1 u2 u3 u4 u5
syms S St lt cbar 
syms Xcg Ycg Zcg Xac Yac Zac
syms Xapt1 Yapt1 Zapt1 Xapt2 Yapt2 Zapt2
syms eta11 eta21 eta31
syms Ixx Iyy Izz Ixz
syms mew11 mew12 mew13 mew21 mew22 mew23
syms dr1 dr2 dr3

wbe_b = [x4;x5;x6];
V_b = [x1;x2;x3];

Ib = [Ixx 0 Ixz;
       0 Iyy 0;
      Ixz 0 Izz];
invIb = inv(Ib);
%% X1 do X3 simbolički izračunati
FA_s = [-CD*Q*S;
         CY*Q*S;
        -CL*Q*S];

C_bs = [cos(alpha) 0 -sin(alpha);
        0 1 0;
        sin(alpha) 0 cos(alpha)];
        
FA_b = C_bs * FA_s;

F1 = u4*m*g;
F2 = u5*m*g;

FE1_b = [F1;0;0];
FE2_b = [F2;0;0];
FE_b = FE1_b + FE2_b;

g_b = [-g*sin(x8);
        g*cos(x8)*sin(x7);
        g*cos(x8)*cos(x7)];

Fg_b = m*g_b;
F_b = Fg_b + FE_b + FA_b;
x1tox3dot = (1/m)*F_b - cross(wbe_b,V_b);
simplify(x1tox3dot)
% ----------------------------------------------- %
%% X7 do X9 simbolički izračunati

H_phi = [1 sin(x7)*tan(x8) cos(x7)*tan(x8);
         0 cos(x7) -sin(x7);
         0 sin(x7)/cos(x8) cos(x7)/cos(x8)];

x7tox9dot = H_phi*wbe_b;
simplify(x7tox9dot)
% ----------------------------------------------- %
%% X4 do X9 simbolički izračunati
% ovaj skup jednadžbi je u biti najproblematičniji jer se radi o ogromnim
% kobasicama. 
% mew1 = [Xcg - Xapt1;
%         Yapt1 - Ycg;
%         Zcg - Zapt1];
mew1 = [mew11;mew12;mew13];

% mew2 = [Xcg - Xapt2;
%         Yapt2 - Ycg;
%         Zcg - Zapt2];
mew2 = [mew21;mew22;mew23];

MEcg1_b = cross(mew1,FE1_b);
MEcg2_b = cross(mew2, FE2_b);

MEcg_b = MEcg1_b + MEcg2_b;

eta = [eta11; eta21; eta31];

dCMdx = (cbar/Va)*[-11 0 5;
                    0 (-4.03*(St*lt^2)/(S*cbar^2)) 0;
                    1.7 0 -11.5];

dCMdu = [-0.6 0 0.22;
          0 (-3.1*(St*lt)/(S*cbar)) 0;
          0 0 -0.63];

CMac_b = eta + dCMdx*wbe_b + dCMdu*[u1;u2;u3];

MAac_b = CMac_b*Q*S*cbar;

rcg_b = [Xcg;Ycg;Zcg];
rac_b = [Xac;Yac;Zac];
delta_r = [dr1; dr2; dr3]; % rcg_b - rac_b
MAcg_b = MAac_b + cross(FA_b,delta_r);
Mcg_b = MAcg_b + MEcg_b;

x4tox6dot = invIb*(Mcg_b - cross(wbe_b,Ib*wbe_b));
gamma = (Ixz^2 - Ixx*Izz);
simplify(x4tox6dot)