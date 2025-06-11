function dx = RC_MODEL(U,alfa_dot,x)
%RC_MODEL(u,y) - ODE za simulaciju dinamike RC letjelice

% VARIJABLE STANJA: položaj u "lokalnom" koordinatnom sustavu: x, y, z (koordinatni sustav Zemlje)
%                   brzine u osima tromosti: u, v, w
%                   kutne brzine u osima tromosti: p, q, r
%                   eulerovi kutevi: fi, theta, psi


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
x_pos = x(1);
y_pos = x(2);
z_pos = x(3);
u = x(4);
v = x(5);
w = x(6);
p = x(7);
q = x(8);
r = x(9);
phi = x(10);
theta = x(11);
psi = x(12);

dl = U(1); % aileron
dm = U(2); % elevator
dn = U(3); % rudder
dT = U(4); % gas

r_pos = [x_pos;y_pos;z_pos];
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
r_T = 1e-2; % krak sile potiska od CoM PROVJERI!!!
i_w = -2*d2r; i_h = 0*d2r; % postavni kutevi horizontalnog i glavnog krila PROVJERI!!!
h_mbar = 0.3333; % (l_m-l_Aw)/c_Aw % normalizirani položaj CoM


%% Momenti, sile (aerodinamičke i pogonske)

% bezdimenzijski parametri, postavni kutevi, koeficijenti nelinearnosti
Va = max(norm([u;v;w],2), 1e-4);   % airspeed, dodan 1e-4 da se ne dijeli s 0
alfa = atan2(w,u);      % napadni kut
beta = atan2(v, sqrt(u^2 + w^2));   % kut klizanja
Q = rho*Va^2/2;         % dinamički tlak
% bezdimenzijske kutne brzine
p_star = p/(Va/b);
r_star = r/(Va/b);
q_star = q/(Va/c_Aw);
alfa_dot_star = alfa_dot/(Va/c_Aw); 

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

% C_N = 5.35*alfa + 0.592*i_h + 4.37*i_w + 0.39*Kf*dm + 0.0953 - 0.5207*alfa_dot - 1.5734 * q_star;
C_N = 5.36*alfa + 0.592*i_h + 4.38*i_w + 0.39*Kfm*dm + 0.0955 - 0.5012*alfa_dot_star - 1.5734 * q_star;
 
C_D = 0.0227 + 1/C_Nalfa*C_N^2; % C_N = C_N, C_Nalfa = C_Lalfa

% C_m = 0.0953*h_mbar - dm*(1.08*Kf - 0.332*Kf*h_mbar) + alfa*(5.35*h_mbar - 2.29) + i_w*(4.37*h_mbar - 0.44) + i_h*(0.592*h_mbar - 1.84) - 0.0616 - 1.4448*alfa_dot - 4.3654 * q_star;
C_m = 0.0955*h_mbar - dm*(1.08*Kfm - 0.332*Kfm*h_mbar) + alfa*(5.36*h_mbar - 2.31) + i_w*(4.38*h_mbar - 0.464) + i_h*(0.592*h_mbar - 1.84) - 0.0621  - 1.3907*alfa_dot_star - 4.3654 * q_star;

% C_Y = 0.0593*r_star - 0.0138*p_star - 0.239*beta + 0.115*Kfn*dn;
C_Y = 0.0593*r_star - 0.0138*p_star - 0.239*beta + 0.115*Kfn*dn;
 
% C_n = 0.00455*p_star - 0.0195*r_star - 0.0395*Kfn*dn + beta*(0.00995*C_N^2 + 0.0392) - 0.0453*C_N*Kfl*dl;
C_n = 0.00455*p_star - 0.0195*r_star - 0.0395*Kfn*dn + beta*(0.00995*C_N^2 + 0.0392) - 0.0453*C_N*Kfl*dl;
 
 
% C_l = 0.596*Kfl*dl - 0.3*p_star - 0.0175*beta + 0.00665*Kfn*dn + r_star*(0.825*alfa + 0.763*i_w + 0.0201);
C_l = 0.596*Kfl*dl - 0.3*p_star - 0.0175*beta + 0.00665*Kfn*dn + r_star*(0.825*alfa + 0.763*i_w + 0.0201);
 

% R_DNY2XYZ = [cos(alfa)*cos(beta) -sin(beta) sin(alfa)*cos(beta);
%              cos(alfa)*sin(beta)  cos(beta) sin(alfa)*sin(beta)
%              -sin(alfa)                0          cos(alfa)];

C_K = (C_Y + C_D*sin(beta))/cos(beta);  % izračun bočne sile u aerodinamičkom sustavu
C_X = -C_D*cos(alfa)*cos(beta) - C_K*cos(alfa)*sin(beta) + C_N*sin(alfa);  % izražun C_X preko definicijske jednadžbe
C_Ft =[-C_X; C_Y; -C_N]; % [C_X, C_Y, C_Z] C_L = C_N za mene


% Rezultantna sila i pogonska sila
R = Q * S_ref * C_Ft; % [X Y Z]';
F = [0.8*dT*m*9.81; 0; 0]; % za početak, potisak se modelira kao 0% do 80% težine aviona

% Rezultantni aero moment i moment radi potiska
L = Q * S_ref*b*C_l;
M = Q * S_ref*c_Aw*C_m;
N = Q * S_ref*b*C_n;

M_A = [L;M;N];
M_F = [0; F*r_T; 0];

%% Brzine u Zemaljskom koordinatnom sustavu North East Down
V_t = [u;v;w];
rot_psi = [cos(psi) sin(psi) 0;
          -sin(psi) cos(psi) 0;
          0         0        1];

rot_theta = [cos(theta) 0 -sin(theta);
              0         1       0    ;
              sin(theta) 0  cos(theta)];

rot_phi = [1       0        0;
          0    cos(phi)  sin(phi);
          0   -sin(phi)  cos(phi)];

R_t2NED = rot_psi*rot_theta*rot_phi;

r_dot = R_t2NED * V_t;  % zadnja komponenta je okrenuta prema dolje kad je +!


%% Jednadžba sila u osima tromosti aviona

omega_tilda = [0 -r q;
               r  0 -p;
              -q  p  0];

g_NED = [0; 0; 9.81];
v_tdot = 1/m * R + 1/m * F + R_t2NED'*g_NED - omega_tilda*V_t;

%% Jednadžba momenata u osima tromosti aviona
omega_t = [p;q;r];

%I*domega_t + omega_tilda*I*omega_t = M + M_F
% I*domega_t = M + M_F - omega_tilda*I*omega_t
% domega_t = I_inv*(M + M_F - omega_tilda*I*omega_t)
domega_t = I_inv*(M_A + M_F - omega_tilda*I*omega_t);


%% Derivacija stava
R_s = [1 sin(phi)*tan(theta) cos(phi)*tan(theta);
       0       cos(phi)            -sin(phi);
       0  sin(phi)/cos(theta)       cos(phi)/cos(theta)];
s_dot = R_s*omega_t;

%% Vraćanje vektora derivacije stanja

dx = [r_dot; v_tdot; domega_t; s_dot];
end

