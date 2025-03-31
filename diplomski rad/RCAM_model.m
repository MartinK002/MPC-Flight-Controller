function [DX] = RCAM_model(X,U)

%------------------------RCAM MODEL ZRAKOPLOVA-------------------------
% Ova funkcija sadrži Research Civil Aircraft Model (RCAM) zrakoplova u
% diplomskom radu. Model je baziran na GARTEUR/TP-088-3 uz određene
% prepravke specifične za korištenu konfiguraciju zrakoplova. Zahvaljujem
% dr. Christopheru Lumu sa Sveučilišta u Washingtonu na vrlo korisnim video
% lekcijama o dotičnoj temi.

% Upravljačke varijable i varijable stanja RCAM modela prema GARTEUR-u su:
% X = [u v w p q r fi theta psi]
% u v w - linearne brzine u body frameu
% p q r - kutne brzine
% fi theta psi - Eulerovi kutovi zrakoplova

% U = [delta_A delta_E delta_R delta_TH1 delta_TH2]
% A, E i R su aileron, elevator i rudder, TH je throttle

%--------0.1 Vektor varijabli stanja ---------------------------------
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

%--------0.2 konstante ---------------------------------
%U biti sve tu se treba promijeniti, ali za svaki slučaj one konstante koje
%ne valjaju biti će označene s **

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

% Definicija vektora wbe_b i V_b (kutne i linearne brzine u body axis
% sustavu)
wbe_b = [x4;x5;x6];
V_b = [x1;x2;x3];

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

%--------4 Aerodinamička sila u body axis sustavu ---------------------
% Računanje stvarnih sila u stability axis sustavu
FA_s = [-CD*Q*S;
         CY*Q*S;
        -CL*Q*S];

% Rotacija sila u body axis sustav
C_bs = [cos(alpha) 0 -sin(alpha);
        0 1 0;
        sin(alpha) 0 cos(alpha)];
        
FA_b = C_bs * FA_s;

%--------5 Bezdim. koef. aerodin. momenata. oko aerodin. centra u body sustavu ---------------------
% Bezdimenzijski momenti u Fb
eta11 = -1.4*beta;
eta21 = -0.59 - (3.1*(St*lt)/(S*cbar)) * (alpha - epsilon);
eta31 = (1 - alpha*(180/(15*pi)))*beta;

eta = [eta11; eta21; eta31];

dCMdx = (cbar/Va)*[-11 0 5;
                    0 (-4.03*(St*lt^2)/(S*cbar^2)) 0;
                    1.7 0 -11.5];

dCMdu = [-0.6 0 0.22;
          0 (-3.1*(St*lt)/(S*cbar)) 0;
          0 0 -0.63];

% Računanje CM = [Cl;Cm;Cn] oko AC u body axisu
CMac_b = eta + dCMdx*wbe_b + dCMdu*[u1;u2;u3];

%--------6 Aerodinamički momenti oko aerodin. centra u body sustavu ---------------------
% Računanje momenata
MAac_b = CMac_b*Q*S*cbar;

%--------7 Aerodin momenti oko težišta u body sustavu ---------------------
% Prijenos momenta u CoG
rcg_b = [Xcg;Ycg;Zcg];
rac_b = [Xac;Yac;Zac];
MAcg_b = MAac_b + cross(FA_b,rcg_b - rac_b);

%--------8 Pogonski efekti ---------------------
% Računanje potiska motora
% ** konfiguracija motora u mom modelu je drugačija, trebat će drugačiji
% izračun ali je filozofija ista
% Koliko vidim u RCAM dokumentu silu izražavaju koristeći težinu zrakoplova
% što je zapravo vrlo pogodno i pojednostavljuje modeliranje
F1 = u4*m*g;
F2 = u5*m*g;

% Pretpostavka da je potisak poravnat s obzirom na body axis
FE1_b = [F1;0;0];
FE2_b = [F2;0;0];

FE_b = FE1_b + FE2_b;

% Moment uzrokovan posmakom motora u odnosu na CoG
mew1 = [Xcg - Xapt1;
        Yapt1 - Ycg;
        Zcg - Zapt1];

mew2 = [Xcg - Xapt2;
        Yapt2 - Ycg;
        Zcg - Zapt2];

MEcg1_b = cross(mew1,FE1_b);
MEcg2_b = cross(mew2, FE2_b);

MEcg_b = MEcg1_b + MEcg2_b;

%--------9 Gravitacijski efekti ---------------------
% Gravitacijske sile u body frameu (nema momenta oko CoG)
g_b = [-g*sin(x8);
        g*cos(x8)*sin(x7);
        g*cos(x8)*cos(x7)];
    
Fg_b = m*g_b;

%--------10 Eksplicitni oblik jednadžbi gibanja prvoga reda ---------------------
% Matrica inercija
% ** Mogu Ib izračunati za vlastiti avion, a ne koristiti aproksimaciju u
% RCAM-u
Ib = m*[40.07 0 -2.0923;
        0 64 0;
        -2.0923 0 99.92];
% Inverz Ib
invIb = (1/m) * [0.0249836 0 0.0005231;
                 0 0.0156250 0;
                 0.0005231 0 0.0100189];

% Formulacija F_b
F_b = Fg_b + FE_b + FA_b;
x1tox3dot = (1/m)*F_b - cross(wbe_b,V_b);

% Formulacija Mcg_b
Mcg_b = MAcg_b + MEcg_b;
x4tox6dot = invIb*(Mcg_b - cross(wbe_b,Ib*wbe_b));

% Računanje derivacija fi, theta i psi
H_phi = [1 sin(x7)*tan(x8) cos(x7)*tan(x8);
         0 cos(x7) -sin(x7);
         0 sin(x7)/cos(x8) cos(x7)/cos(x8)];

x7tox9dot = H_phi*wbe_b;

DX = [x1tox3dot;
      x4tox6dot;
      x7tox9dot];


end

