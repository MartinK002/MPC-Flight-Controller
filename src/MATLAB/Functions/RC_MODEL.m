function dx = RC_MODEL(U, X, wind)
%RC_MODEL(u,y) - ODE za simulaciju dinamike RC letjelice

% VARIJABLE STANJA: položaj u NED koordinatnom sustavu: x, y, z (NORTH, EAST, DOWN)
%                   brzine u osima tromosti: u, v, w
%                   kutne brzine u osima tromosti: p, q, r
%                   eulerovi kutevi: phi, theta, psi
%                   otkloni kormila: dl, dm, dn, dT

% ZA DORADITI: -dodati fizikalne parametre u formule za koeficijente momenata i sila*
%              -izračunati normalizirani položaj težišta h_mbar***
%              -izračunati sve s _star u nazivu***
%              -provesti izračun K_f-ova***** POTREBNO PROVJERITI RASPONE
%              GIBANJA ZA SVA KRILCA; STAVLJENO 20° ZA SVE
%              -modelirati potisak***** POTREBNO BOLJE MODELIRATI
%              -izračunati matricu inercije
%              -dodati utjecaj C_L na C_D *****
%              -provjeriti jesu li odabrane sve dobre normirane veličine!!!!!
%              
               
%% Definiranje varijabli stanja i upravljačkih varijabli
d2r = pi/180;
r2d = d2r^-1;

% Varijable pozicije u NED
x_pos = X(1);
y_pos = X(2);
z_pos = X(3);

% Linearne brzine u body sustavu
ub = X(4);
vb = X(5);
wb = X(6);

% Kutne brzine u body sustavu
p = X(7);
q = X(8);
r = X(9);

% Eulerovi kutevi (stav)
phi = X(10);
theta = X(11);
psi = X(12);

% Upravljacke povrsine
dl = X(13);
dm = X(14);
dn = X(15);
dT = X(16);

% Upravljačke varijable
dl_cmd = U(1); % aileron  +-8 deg
dm_cmd = U(2); % elevator +-20 deg
dn_cmd = U(3); % rudder   +-30 deg **updateaj Kf u jednom momentu
dT_cmd = U(4); % gas

% Vjetar
w_n = wind(1);
w_e = wind(2);

%% Actuator lag implementation

% PT1 time constants of servos (control sufraces) and BLDC
T_sl = 50e-3; 
T_sm = 50e-3; 
T_sn = 50e-3; 
T_sT = 100e-3;

% PT1 diff. equations
dl_dot = 1/T_sl * (-dl + dl_cmd);
dm_dot = 1/T_sm * (-dm + dm_cmd);
dn_dot = 1/T_sn * (-dn + dn_cmd);
dT_dot = 1/T_sT * (-dT + dT_cmd);

% Packing into derivative vector
d_dot = [dl_dot; dm_dot; dn_dot; dT_dot];

%% Nužni fizikalni parametri
m = 1.238; % masa aviona kg, MOŽE SE PROMIJENITI
S_ref =  0.3042; % referentna površina m^2
b = 156e-2; % raspon krila m
Ix = 0.0725;
Iy = 0.0342;
Iz = 0.1053;
I = diag([Ix Iy Iz]); % matrica inercije kg m^2
I_inv =  [13.7940         0          0;
         0           29.2722         0;
         0                0    9.4926]; % inverz matrice inercije
c_Aw = 0.1950; % duljina tetive krila m
rho = 1.225; % gustoća zraka kg m^-3
%r_T = 1e-2; % krak sile potiska od CoM PROVJERI
i_w = 0*d2r; i_h = 0*d2r; % postavni kutevi horizontalnog i glavnog krila PROVJERI!!!
h_mbar = 0.3333; % (l_m-l_Aw)/c_Aw % normalizirani položaj CoM
g = 9.81;
F_prop = 0.5*m*g*dT;
alfa_t = 4.5*d2r;
r_krakT = [32e-2; 0; -1.5e-2]; 


%% Matrice rotacije

Rot_phi = [1      0        0;
           0 cos(phi) sin(phi);
           0 -sin(phi) cos(phi)];

Rot_theta = [cos(theta)  0 -sin(theta);

                   0     1     0;
             sin(theta)  0 cos(theta)];

Rot_psi = [ cos(psi) sin(psi) 0;
           -sin(psi) cos(psi) 0;
                0       0     1];

R_NED2b = Rot_phi*Rot_theta*Rot_psi;  % rotacija iz NED u body
R_b2NED = R_NED2b';                   % rotacija iz body u NED


%% Momenti, sile (aerodinamičke i pogonske)

% bezdimenzijski parametri, koeficijenti nelinearnosti
% uključivanje vjetra u dinamiku
w_body = R_NED2b * [w_n; w_e; 0];
vel_corrected = [ub; vb; wb] - w_body;

u = vel_corrected(1);
v = vel_corrected(2);
w = vel_corrected(3);

Va = sqrt(u^2+v^2+w^2);
alfa = atan2(w,u);      % napadni kut
beta = asin(v/Va);   % kut klizanja
Q = 0.5*rho*Va^2;         % dinamički tlak

% vektori linearne i kutne brzine
omega_b = [p;q;r];
v_b = [ub;vb;wb];

% bezdimenzijske kutne brzine
p_star = p/(Va/b);
r_star = r/(Va/b);
q_star = q/(Va/c_Aw);
% alfa_dot_star = alfa_dot/(Va/c_Aw); 

% koeficijenti nelinearnosti
delta_interp = linspace(10, 20, 4);
Kfm_interp = [1 0.98 0.9 0.775];
Kfl_interp = [1 0.987 0.958 0.871];
Kfn_interp = [1 0.98  0.905 0.883];

if abs(dm)>10*d2r
    Kfm = interp1(delta_interp, Kfm_interp, abs(dm)*r2d, 'pchip', 'extrap');
else
    Kfm = 1;
end
if abs(dl)>10*d2r
    Kfl = interp1(delta_interp, Kfl_interp, abs(dl)*r2d, 'pchip', 'extrap');
else
    Kfl = 1;
end
if abs(dn)>10*d2r
    Kfn = interp1(delta_interp, Kfn_interp, abs(dn)*r2d, 'pchip', 'extrap');
else
    Kfn = 1;
end

% računanje koeficijenata
C_Nalfa = 5.36; % derivacija C_N po alfa

C_N = 5.36*alfa + 0.592*i_h + 4.38*i_w + 0.39*Kfm*dm + 0.0955 - 1.5734 * q_star; % - 0.5012 * alfa_dot_star;
 
C_D = 0.0227 + (1/C_Nalfa) * C_N^2; % C_N = C_N, C_Nalfa = C_Lalfa

C_m = 0.0955*h_mbar - dm*(1.08*Kfm - 0.332*Kfm*h_mbar) + alfa*(5.36*h_mbar - 2.31) + i_w*(4.38*h_mbar - 0.464) + i_h*(0.592*h_mbar - 1.84) - 0.0621  - 4.3654 * q_star; % - 1.3907 * alfa_dot_star;

C_Y = 0.0593*r_star - 0.0138*p_star - 0.239*beta + 0.115*Kfn*dn;

C_n = 0.00455*p_star - 0.0195*r_star - 0.0395*Kfn*dn + beta*(0.00995*C_N^2 + 0.0392) - 0.0453*C_N*Kfl*dl;

C_l = 0.596*Kfl*dl - 0.3*p_star - 0.0175*beta + 0.00665*Kfn*dn + r_star*(0.825*alfa + 0.763*i_w + 0.0201);

C_X = -C_D*cos(alfa) + C_N*sin(alfa);
% Računanje aerodinamičkih sila

X = Q * S_ref * C_X;
Y = Q * S_ref * C_Y;
Z = Q * S_ref * -C_N;

F_A = [X; Y; Z];  % ukupna aerodinamička sila
F_T = [F_prop*cos(alfa_t); 0; -F_prop*sin(alfa_t)];  % ukupna sila propelera
g_NED = [0; 0; g];

g_b = R_NED2b * g_NED;  % rotacija g iz NED u osi aviona

R = F_A + F_T;          % rezultantna sila (zbroj aero i sile propelera)
global R_spec
R_spec = 1/m * R;

L = Q * S_ref * C_l * b;
M = Q * S_ref * C_m * c_Aw;
N = Q * S_ref * C_n * b;

M_A = [L; M; N];  % ukupni aerodinamički moment
% M_T = [0; F_prop*r_T; 0];  % ukupni moment radi sile potiska
M_T = cross(r_krakT, F_T);

M_R = M_A + M_T;        % rezultantni moment (zbroj aero i momenta propelera)


%% Derivacija pozicije

rdot = R_b2NED * v_b;

%% Translacijska jednadžba gibanja

v_bdot = (1/m)*R + g_b - cross(omega_b, v_b);

%% Rotacijska jednadžba gibanja

omega_bdot = I_inv*(M_R - cross(omega_b, I*omega_b));

%% Derivacija stava

R_stav = [1 sin(phi)*tan(theta) cos(phi)*tan(theta);
         0 cos(phi) -sin(phi);
         0 sin(phi)/cos(theta) cos(phi)/cos(theta)];

s_dot = R_stav * omega_b;


%% Konačni vektor derivacija
dx = [rdot; v_bdot; omega_bdot; s_dot; d_dot];
end