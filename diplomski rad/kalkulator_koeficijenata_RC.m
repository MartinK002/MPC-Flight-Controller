clc
clear
%% Skripta za izračun aerodinamičkih koeficijenata letjelice
syms alfa1 beta1 i_w i_h h_mbar1 Kf Kfn Kfl dm dl dn p_star r_star C_L alfa_dot q
r2d = 180/pi;
d2r = r2d^(-1);
%% Geometrija
c_rw = 19.5e-2; 
c_tw = 19.5e-2;
b_w = 146.7e-2;
LAMBDA_m = 0;
l_0w = 31e-2;
C_Lmax = 1.45;
h = -2.5e-2; % visina h u odnosu na krilo (+ il -?*********)
d_exit = 2.3e-2;
C_Lspooky = 0.473;
D_B = 10.9e-2; % visina aviona 
ni_pk = 0;

% KRILO
% Kutevi strijele % sve bi trebalo bit 0
tgLAMBDA_LE = (c_rw-c_tw)/b_w;
LAMBDA_LE = atan(tgLAMBDA_LE);
tgLAMBDA_025 = tgLAMBDA_LE - 0.25*(c_rw - c_tw)/(b_w/2);
LAMBDA_025 = atan(tgLAMBDA_025);
tgLAMBDA_t = tgLAMBDA_LE - 0.3*(c_rw - c_tw)/(b_w/2);
LAMBDA_t = atan(tgLAMBDA_t);
tgLAMBDA_HL = tgLAMBDA_LE - (1-0.2)*(c_rw - c_tw)/(b_w/2);
LAMBDA_HL = atan(tgLAMBDA_HL);

% Površina polukrila
S_w = 2* (c_rw+c_tw)/2 * b_w/2;
AR = b_w^2/S_w;

% Apscisa i tetiva
lambda_krilo = c_tw/c_rw;
x_Aw = b_w*(1 + 2*lambda_krilo)/(6*(1+lambda_krilo))*tgLAMBDA_LE;
c_Aw = 4/3* S_w/b_w * (1 - lambda_krilo/(lambda_krilo + 1)^2);
l_Aw = l_0w + x_Aw;

% NACA4412
t_bar65 = 0.12;
x_tbar65 = 0.3;
c_dmin65 = 0.032;
alfa_0L65 = -1.25*d2r;
c_lalfa65 = 5.9;
c_m065 = -0.07; 

% Krilca
c_dl_c = 4e-2/c_rw;
y_in = 30e-2;
y_out = 70e-2;

% Zakrilca
% b_f_2 = 2.17;
% c_f_c = 0.2;

% TIJELO
L_B = 0.9670;
W_B = 10e-2;
S_max = (10e-2)*(9e-2);
d_e = 2*sqrt(S_max/pi);
d_prednji = 4.9e-2;
d_maksimalni = d_e; 
d_straznji = ((2.3+1.3+0.6)*10^(-2) + d_exit)/2;
h_k1 = 12e-2;
h_k2 = 33e-2;
h_k3 = 46.5e-2;
V_k1 = pi/3 * h_k1 * (d_prednji^2 + d_e^2 + d_prednji*d_e);
V_k2 = d_e^2 * pi/4 * h_k2;
V_k3 = pi/3 * h_k3 * (d_e^2 + d_straznji^2 + d_straznji*d_e);
V_B = V_k1 + V_k2 + V_k3;
%!!!PROVJERI!!!
S_k1 = pi*((d_e/2 + d_prednji/2)*sqrt(h_k1^2 + (d_e/2 - d_prednji/2)^2));
S_k2 = (d_e*pi)*h_k2;
S_k3 = pi*((d_e/2 + d_straznji/2)*sqrt(h_k3^2 + (d_e/2 - d_straznji/2)^2));
S_B = S_k1 + S_k2 + S_k3;

% HORIZONTALNI REP
b_h = 44.1e-2;
l_0h = 88.5e-2;
c_rh = 13.2e-2;
c_th = c_rh;
h_0h = l_0h - l_Aw;
lambda_horizontalno = 1;
LAMBDA_mh = 0;

% NACA 0009
t_bar9 = 0.09;
x_tbar9 = 0.30;
c_dmin9 = 0.052;
c_lalfa9 = 6.09;

% Visinsko kormilo
c_deltam_c = 4.6/13.2;

% Korisna površina repa
%d_h = 0.316; % vjv krivo s njihove strane
S_hpravo = (40e-2) * c_th; % zap je krivo izracunato za C_D, ZAMIJENI S S_Hpravo
%S_hpravo = (b_h - 0.37) * c_th;
A_h = (40e-2)^2/S_hpravo;

% VERTIKALNI REP
c_rv = 23e-2;
c_tv = 9.2e-2;
l_0v = 78.5e-2;
LAMBDA_LEv = 40*d2r;
tgLAMBDA_LEv = tan(LAMBDA_LEv);
b_v = (16e-2)*2;
lambda_vertikalno = c_tv/c_rv;
c_deltan_c = ((c_rv/4e-2)^-1 + (c_tv/4e-2)^-1)/2;
% Izložena površina
S_v = (c_rv + c_tv)/2 * b_v/2;

% Vitkost
A_v = (b_v)^2/(2*S_v);
% Tetiva i apscisa
c_Av = 0.1647;      % izračunato preko integralne relacije: 1/S_v * \int_{0}^{b_v} { c(y) = -0.8y + c_tv } dy
x_Av =b_v*(1 + 2*lambda_vertikalno)/(6*(1+lambda_vertikalno))*tgLAMBDA_LEv;

% NACA 0009
t_bar9 = 0.09;
x_tbar9 = 0.30;
c_dmin9 = 0.052;
c_lalfa9 = 6.09;

% Kutevi strijele
tgLAMBDA_tv = tgLAMBDA_LEv - x_tbar9*(c_rv-c_tv)/(b_v/2);
LAMBDA_tv = atan(tgLAMBDA_tv);
tgLAMBDA_mv = tgLAMBDA_LEv - 0.5*(c_rv-c_tv)/(b_v/2);
LAMBDA_mv = atan(tgLAMBDA_mv);

% ZRAKOPLOV 
b = 156e-2;
c_0 = c_tw;
l_0 = l_0w;
l_m = 37.5e-2; % PROMIJENITI PO POTREBI
lambda_0 = c_tw/c_0;
% Površina krila sa podtrupnim dijelom
S_ref = 2*(c_0 + c_tw)/2 * b/2;

% Apscisa i tetiva
x_A0 = b*(1 + 2*lambda_0)/(6*(1+lambda_0))*tgLAMBDA_LE;
c_A0 = 4/3 * S_ref/b * (1 - lambda_0/(lambda_0 + 1)^2);

l_A0 = l_0 + x_A0;
h_m0 = l_m - l_A0;

V = 5; % brzina leta m/s PROMJENA PO POTREBI
AR0 = b^2/S_ref;
Ma = V/340;
% OSWALDOV KOEFICIJENT OTPORA
e = 1.78*(1-0.045*AR0^0.68)-0.64;
K = 1/(e*pi*AR0);
ni = 1.46e-5;
%% OTPOR

% Radi krila
Re = V*c_A0/ni;
% c_fploce = 3.91/(log(Re))^2.58;
c_fploce = 1.3/sqrt(Re);
F_F = (1 + 0.6*t_bar65/x_tbar65 + 100*t_bar65^4);
F_Ma = 1;
c_d = F_F * F_Ma * 2 * c_fploce;
F_S = (cos(LAMBDA_t))^0.28;
C_DfW = S_w/S_ref * c_d * F_S;

% Radi tijela       *** tu ima stvari koje su nebitne za moj avion
Re = V*L_B/ni;  % iako je 1e5, zbog elise bi trebalo bit turbulentno ***
c_fploce = 3.91/(log(Re))^2.58;
f = L_B/d_e;
F_F = 1 + 60/(f^3) + f/400;
F_F = F_F * 1.3; % 10% ne treba jer nema kabine
F_Ma = 1;
C_DfB = S_B/S_ref * c_fploce * F_F * F_Ma;
% S_front = 0.3;
% C_VB = 0.07 * S_front/S_ref; nebitno jer nema kabine
C_p = 0.139 + 0.419*(Ma - 0.161)^2;
S_base = d_straznji^2*pi/4;
C_Dbase = C_p*S_base/S_ref;

C_DB = C_DfB + C_Dbase;

% Horizontalni rep
Re = sqrt(0.95)*V*c_rh/ni; 
%c_fploce = 3.91/(log(Re))^2.58;
c_fploce = 1.3/sqrt(Re);
F_F = 1.1 * (1 + 0.6*t_bar9/x_tbar9 + 100*t_bar9^4);
c_d = 2*c_fploce*F_Ma * F_F;
F_S = 1;

C_Dfh = S_hpravo/S_ref*c_d*F_S;

% Vertikalni rep    % bilo bi pametno svejedno racunat za moj avion
Re = V*c_Av/ni;
c_fploce = 1.3/sqrt(Re);
F_F = 1.1 * (1 + 0.6*t_bar9/x_tbar9 + 100*t_bar9^4);
c_d = 2*c_fploce*F_Ma * F_F;
F_S = (cos(LAMBDA_tv))^0.28;
C_DfV = S_v/S_ref*c_d*F_S;

% Podvoz    - nema ga
% S_front = 0.09;
% S_noge = 0.015;
% C_Dkotac = 3*(0.25*S_front/S_ref + 1.2*S_noge/S_ref);

% Ukupni otpor
C_D0 = C_DfW + C_DB + C_Dfh + C_DfV

%% Normalna sila i moment propinjanja

% Krilo
beta = sqrt(1-Ma^2);
% AR*beta = -7.5223, lambda = 1, 
C_LalfaW = 2*pi*AR / ( 2 + sqrt( 4 + (2*pi*AR/c_lalfa65)^2 * (1 + tan(LAMBDA_m)^2) ) );
h_cbar = 0.24;% 2-8 otprilike konvergira ka 0.25, ali nek je 0.24 jer je krivulja dosta 'ispod'
d_bar = d_e/b;
K_BW = 1 + 3*d_bar - lambda_krilo*d_bar*(1-d_bar);
k_WB = ((1+0.41*d_bar)/(1+d_bar))^2*K_BW;
alfa_ef = K_BW*alfa1 + k_WB*(i_w - alfa_0L65);
alfa_ef = vpa(alfa_ef, 3);
C_NWB = C_LalfaW*S_w/S_ref*alfa_ef;
C_NWB = vpa(C_NWB,3);

C_m0W = c_m065 * (AR*cos(LAMBDA_m))/(AR+2*cos(LAMBDA_m))*S_w/S_ref;

C_mBW = C_m0W - C_NWB*(h_cbar - h_mbar1);
C_mBW = expand(C_mBW);
C_mBW = vpa(collect(C_mBW, [alfa1, i_w]),3);

% Tijelo

K_f = 0.85; % iz 3-18 za 0.369
C_mB = K_f*W_B^2*L_B/(c_Aw*S_ref)*alfa1;
C_mB = vpa(C_mB,3);

% Savijanje struje
K_A = 1/AR0 - 1/(1+AR0^1.7);
K_lambda = (10-3*lambda_krilo)/7;
l_chcw = l_0h + c_th/4 - (l_Aw + c_Aw/4);
K_H = (1 - abs(h)/b)/(l_chcw/(b/2))^(1/3);
depsdalfa = 4.44*(K_A*K_lambda*K_H*sqrt(cos(LAMBDA_025)))^1.19;

% Horizontalni rep
alfa_h = alfa1 - depsdalfa*alfa_ef;
alfa_h = vpa(alfa_h, 3);

beta = sqrt(1-0.98*Ma^2);
C_Nalfah = 2*pi*A_h / ( 2 + sqrt( 4 + (2*pi*A_h/c_lalfa9)^2 * (1 + tan(LAMBDA_mh)^2/(beta^2)) ) );
h_calfabar = (h_0h + 0.23*c_th)/c_Aw;

d_bar = d_exit/b_h;
K_Bh = 1 + 3*d_bar - lambda_horizontalno*d_bar*(1-d_bar);
k_WB = ((1+0.41*d_bar)/(1+d_bar))^2*K_Bh;
C_ldeltaprof = 4.655; % 2-14 4.75,4.56 - - - interpolirano 4.655
C_Ndeltah = 0.9*(C_Nalfah/c_lalfa9)*C_ldeltaprof*cos(0)*Kf;
C_Ndeltah = vpa(C_Ndeltah, 3);
C_NhB = 0.98*S_hpravo/S_ref*(C_Nalfah*(K_Bh*alfa_h + k_WB*i_h)+C_Ndeltah*dm); % maknuto 0.85, nema slota
C_NhB = vpa(C_NhB,3);
C_NhB_krilo = 0.98*S_hpravo/S_ref*(C_Nalfah*(K_Bh*alfa_h + k_WB*i_h));
C_NhB_krilo = vpa(C_NhB_krilo,3);
C_NhB_kormilo = 0.98*0.85*S_hpravo/S_ref*(C_Ndeltah*dm);
C_NhB_kormilo = vpa(C_NhB_kormilo,3);

x_delta_c = 0.44; % 2-17, nema procjepa
h_cdeltabar = (h_0h + c_th*x_delta_c)/c_Aw;
%C_mhB = -(0.218*alfa1 + 0.447*i_h - 0.251*i_w - 0.0131)*(h_calfabar-h_mbar1) - 0.216*Kf*dm*(h_cdeltabar-h_mbar1); 
C_mhB = -C_NhB_krilo*(h_calfabar-h_mbar1) - C_NhB_kormilo*(h_cdeltabar-h_mbar1);
C_mhB = expand(C_mhB);
C_mhB = vpa(collect(C_mhB,[alfa1, i_h, i_w, dm]), 3);

% Ukupno
C_N = C_NWB + C_NhB;
C_N = vpa(C_N, 3)

C_m = C_mBW + C_mB + C_mhB;
C_m = vpa(collect(C_m,[alfa1, i_h, i_w, dm]),3)

% ** tu smo stali 
%% Bočna sila i moment skretanja

% Vertikalni rep

C_Nalfav = 2*pi*A_v / ( 2 + sqrt( 4 + (2*pi*A_v/c_lalfa9)^2 * (1 + tan(LAMBDA_mv)^2) ) );
C_ldeltaprof = 4.65; % 2-14
C_Ndeltav = 0.9*(C_Nalfav/c_lalfa9)*C_ldeltaprof*cos(LAMBDA_mv)*Kfn; % nema slota pa samo 0.9
C_Ndeltav = vpa(C_Ndeltav,3);
y_cbar = 0.4274; % 2.12 interpolacija među lambda 0 i 0.5
h_cbarv = 0.2743; % 2-9 interpolacija lambda 0.4, Am = 0.8106, Abeta = -1.9874 0.2743
x_1 = 18e-2; % max visina VS
x_2 = 15.8e-2; % min visina VS
r_v = x_1 - x_2;
z_c = r_v + b_v/2*y_cbar;
l_cv = l_0v + x_Av + c_Av*h_cbarv;
x_delta_c = 0.42; % 2-17
l_deltav = l_0v + x_Av + c_Av*x_delta_c;
d_vbar = (x_1-x_2)/x_1;
K_VB = 1 + 3*d_vbar - lambda_vertikalno*d_vbar*(1-d_vbar);

% Skretanje struje
K_SS = 0.85; % pretpostavljeno prema knjizi

% Bočna sila zrakoplova

C_Ybetav = -K_SS * S_v/S_ref*C_Nalfav*K_VB;
C_Ydeltan = K_SS*S_v/S_ref*C_Ndeltav;
C_Ydeltan = vpa(C_Ydeltan,3);
C_Yp = C_Ybetav*abs(z_c)/b;
C_Yr = K_SS*S_v/S_ref*C_Nalfav*(l_cv-l_m)/b;

C_Y = C_Ybetav*beta1 + C_Yp*p_star + C_Yr*r_star + C_Ydeltan*dn;
C_Y = vpa(C_Y,3)

% Moment skretanja zrakoplova
l_cw = l_Aw + h_cbar*c_Aw;
B_1 = tgLAMBDA_025/(AR0 + 4*cos(LAMBDA_025))*(cos(LAMBDA_025) - AR0/2 - AR0^2/(8*cos(LAMBDA_025)));
B_2 = 6*sin(LAMBDA_025)^2/(AR0*cos(LAMBDA_025)*(AR0+4*cos(LAMBDA_025)));
C_nbetaW = C_L^2/(pi*AR0)*(1/4 - B_1 - B_2*(l_cw-l_m));
C_nbetaW = vpa(C_nbetaW, 3);
C_nbetaB = -1.3*V_B*D_B/(S_ref*b*W_B); % nije ko C_mB
C_nbetav = -C_Ybetav*(l_cv-l_m)/b;
C_nbeta = C_nbetaW + C_nbetaB + C_nbetav;
C_np = -C_Yp*(l_cv-l_m)/b;
C_nr = -C_Yr*(l_cv-l_m)/b;

y_cWbar = 0.46; % 2-12 lambda 1, Abeta = -7.5223, Am = 0, ne vidi se na dijagramu
y_c = W_B/2 + b_w/2*y_cWbar;
y_l = (y_in+y_out)/2;
c_yin = c_rw + (c_tw-c_rw)/(b_w/2 - 0) * (y_in-W_B/2); % cord na početku krilaca
%S_e = (c_yin + c_tw)/2 * (b_w/2 - (y_in-W_B/2)); % površina dijela krila s krilcima (polovica)
S_e = (y_out-y_in)*c_yin;
%y_e = (b_w/2 - (y_in-W_B/2))/2 + (y_in); % udaljenost do polovice povrsine s krilcima
y_e = y_in + (y_out-y_in)/2;
C_ldeltaprof = 3.625; % 2-14
C_ldeltal = cos(LAMBDA_LE)*2*S_e/S_ref*y_e/b*C_ldeltaprof*Kfl;
C_ldeltal = vpa(C_ldeltal,3);

C_ndeltal = -2*K*C_L*C_ldeltal*y_c/y_l;
C_ndeltal = vpa(C_ndeltal,3);
C_ndeltan = -C_Ydeltan*(l_deltav-l_m)/b;
C_ndeltan = vpa(C_ndeltan,3);

% Ukupni moment skretanja
C_n = C_nbeta * beta1 + C_np * p_star + C_nr * r_star + C_ndeltal * dl + C_ndeltan * dn;
C_n = vpa(C_n,3)

%% Moment valjanja
C_lbetani = -S_w/S_ref*C_LalfaW*y_c/b*ni_pk;
C_lbetaCL = -S_w/S_ref*sin(LAMBDA_025)*y_c/b*C_L;
C_lbetazwhat = 1.2*sqrt(AR)*(D_B+W_B)/b*h/b;
C_lbetaw = C_lbetani + C_lbetaCL + C_lbetazwhat;
C_lbetaw = vpa(C_lbetaw,3);

C_lbetav = -K_SS*S_v/S_ref*C_Nalfav*abs(z_c)/b;
C_lbetav = vpa(C_lbetav, 3);
C_lbeta = C_lbetaw + C_lbetav;
C_lbeta = vpa(C_lbeta,3);

C_NalfaW = 2*pi*AR0 / ( 2 + sqrt( 4 + (2*pi*AR0/c_lalfa65)^2 * (1 + tan(LAMBDA_m)^2/(beta^2)) ) );
f1 = 0.0641; %4-14 lambda = 1, Abeta = - 8, Am = 0, prelazi prek ekrana
lambda_podtrupno = c_rw/c_0;
S_podtrupno = (c_0+c_rw)*W_B;
ARpodtrupno = W_B^2/S_podtrupno;
C_NalfaW0 = 2*pi*ARpodtrupno / ( 2 + sqrt( 4 + (2*pi*ARpodtrupno/c_lalfa65)^2 * (1 + tan(LAMBDA_m)^2/(beta^2)) ) );
f2 = 0.034; %4-14 lambda = 1, Am = 0, Abeta = -0.2564
C_lp = -1/(b^2*S_ref)*( S_ref*b^2*C_NalfaW*f1 -  S_podtrupno*W_B^2*C_NalfaW0*f2 );
C_lr = C_NWB/6 + C_Yr*abs(z_c)/b;
C_lr = vpa(C_lr,3);

C_ldeltan = C_Ydeltan*abs(z_c)/b;
C_ldeltan = vpa(C_ldeltan, 3);

% Ukupno
C_l = C_lbeta*beta1 + C_lp*p_star + C_lr*r_star + C_ldeltal*dl + C_ldeltan*dn;
C_l = vpa(C_l, 3)

%% NESTACIONARNI GRADIJENTI Z i m

C_Nalfadot = -0.98 * S_hpravo/S_ref * C_Nalfah * depsdalfa * (l_chcw)/c_Aw
C_malfadot = C_Nalfadot * (l_chcw + l_cw - l_m)/c_Aw

C_Nq = -0.98 * S_hpravo/S_ref * C_Nalfah * (l_chcw + l_cw - l_m)/c_Aw
C_mq = C_Nq * (l_chcw + l_cw - l_m)/c_Aw

%% PITANJA

% bolji dijagrami? x
% CD o CL i beta^2 x
% skretanje struje (ono kaj je ~1) 0.98 otprilike x
% l_cw?, V_B, koji CL za Cl? x l_cw = l_Aw + h_cbar*c_Aw
% S_delta?, lambda_HL?, iw, ih x
% oni p*, q*? Jesu bezdimenzijski? x
% Kf za upravljačke površine, eta raznih krilaca kako se određuje? Q_B? x
% Zašto je A*beta nekad pozitivan, nekad negativan? x
% Oswaldov koeficijent? x
% zašto za VS ide 2*b_v/2? x
% zašto za Av ide (2*b_v)^2? x
% koje karakteristične veličine da koristim za izračun pojedinih sila iz
% koeficijenata? x
% Prijedlog za pojednostavljenje modela? x 

%% ekstra pitanja

% komentari na koeficijente - čine li se vrijednosti OK?
% linija 241 - uvrstio negativni h jer se rep nalazi ispod krila, je li to ok?
% trebaju li se ovi c-ovi rotirati?
% pitanja za ograničavanje varijabli stanja - koje treba ograničiti?
% koliko često uzorkovati stanja aviona?
% maksimalni napadni kut: koji iznos uzeti za ograničenje (da ne bi došlo do loma
% uzgona?

% CD računati u ovisnosti o Re ili uzeti najveći očekivani Re i s time
% raditi?