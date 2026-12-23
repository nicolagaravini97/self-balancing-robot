clear all
close all
clc

%% Definizione dei parametri

mg=0.95;
mw=0.02;
Ig=0.0715;
Iw=0.000016;
Im=0.000001;
Ir=0.0001;
bm=0.001;
bw=0.001;
br=0.001;
n=18.75;
r=0.04;
l=0.11;
R=2.4;
%k=0.1175;
k=0.017872;

a1=(mg*r/2+mw*r+1/r*(Ir+Im*n^2+Ir));
b1=(bw/r+1/r*(bm*n^2+k^2*n^2/R+br));
c1=(mg*r*l/2-Im*n^2-Ir);
d1=-((bm+k^2/R)*n^2+br);

a=k*n/R;

a2=(mg*l/2-1/r*(Im*n^2+Iw));
b2=-1/r*((bm+k^2/R)*n^2+br);
c2=(mg*l^2/2+Ig/2+Im*n^2+Ir);
d2=((bm+k^2/R)*n^2+br);
e2=-(mg*9.81*l)/(2);
f1=a;
f2=-a;

 k2=(c1*b2-b1*c2)/(a1*c2-a2*c1);
 k3=(c1*e2)/(a1*c2-a2*c1);
 k4=(c1*d2-d1*c2)/(a1*c2-a2*c1);
k5=(c1+c2)/(a1*c2-a2*c1);
k6=(-c1)/(a1*c2-a2*c1);

k5=f1-c1*(a2*f1/a1-f2)/(a1*(a2*c1/a1-c2))

 h2=(a2*b1-a1*b2)/(a1*c2-a2*c1);
 h3=(-a1*e2)/(a1*c2-a2*c1);
 h4=(a2*d1-a1*d2)/(a1*c2-a2*c1);
h5=-(a1+a2)/(a1*c2-a2*c1);
h6=a1/(a1*c2-a2*c1);

h5=(a2*f1/a1-f2)/(a2*c1/a1-c2)

%% Funzioni di trasferimento cascata

s = tf('s');
% Outer loop
% FdT avente come output x(t) e theta(t) come input
Gx = (s*k4 + k3)/(s*(s-k2))
figure(1)
 margin(Gx)
 grid on; hold on;

 figure(2)
 rlocus(Gx)
 grid on; hold on;
 
% FdT avente come output x(t) e Va(t) come input (Va: tensione di armatura)
GxV = (k5)/(s*(s-k2))
zpk(GxV)
% FdT avente come output x(t) e F_d(t) come input (F_d: forza di disturbo)
GxF = (k6)/(s*(s-k2))

% Inner loop
% FdT avente come output theta(t) e Va(t) come input
Gt = (h5)/(s^2 - s*h4 - h3)
 figure(3)
 margin(Gt)
 grid on; hold on;

 figure(4)
 rlocus(Gt)
 grid on; hold on;
% FdT avente come output theta(t) e x(t) come input
Gtx = (s*h2)/(s^2 - s*h4 - h3)
% FdT avente come output theta(t) e F_d(t) come input
GtF = (h6)/(s^2 - s*h4 - h3)

zpk(Gx)
zpk(GxV)
zpk(GxF)
zpk(Gt)
zpk(Gtx)
zpk(GtF)

% Per riuscire a portare le FdT su Simulink, conviene scomporle in 
% numeratore e denominatore 
[numGx,denGx] = tfdata(Gx,'v');
[numGxV,denGxV] = tfdata(GxV,'v');
[numGxF,denGxF] = tfdata(GxF,'v');
[numGt,denGt] = tfdata(Gt,'v');
[numGtx,denGtx] = tfdata(Gtx,'v');
[numGtF,denGtF] = tfdata(GtF,'v');

% Trasformo le due funzioni di trasferimento in funzioni zpk
[Zt,Pt,Kt] = tf2zp(numGt,denGt);
Gt_zpk = zpk(Zt,Pt,Kt)
[Zx,Px,Kx] = tf2zp(numGx,denGx);
Gx_zpk = zpk(Zx,Px,Kx)

%% Regolatore in feedback con Gt1 per rendere il sistema stabile

% Regolatore più semplice, con solo un guadagno negativo
Rs = -27.5;
% Regolatore con anche polo e zero
Rt1 = -26*(s+15)/(s+80)
Rt1 = -47.981*(s+17.5)/(s+110.5)
Rt1 = -10*(s+19.5)/(s+100)
Rt1 = -1000*(s+4)*(s+15)/((s+1000)*(s-3))
%11 Settembre
Rt1 = -16*s^0;
Rt1 = -200*(s+10)/(s+100)
Rt1 = -400*(s+10)/(s+50)
Rt1 = -1000*(s+10)/(s+200)
Rt1 = -16*s^0;
Rt1 = -20*s^0;
Rt1 = -17.8*s^0;
[numRt1,denRt1] = tfdata(Rt1,'v');
% Rt1 = -2.1

% La funzione di sensitività complementare dell'anello stabilizzante, su
% cui verrà costruito il regolatore Rin, è:
Ft = feedback(Rt1*Gt,1);
zpk(Ft)

%% Regolatore Statico  Rt2_s

mu_t = dcgain(Ft);
mu_tF = abs(dcgain(GtF));
Dmax = mu_t*mu_tF;
Tmax = deg2rad(15);
F_d = 2;

mu_Lt = (Tmax+Dmax-(0.05*Tmax)) / (0.05*Tmax);
% Il limite inferiore per il guadagno d'anello è 166.5 che converto in dB
mu_Lt_min = mag2db(mu_Lt);      % 44.5

% Il regolatore statico viene scelto come un semplice guadagno, andando
% quindi ad imporre che il guadagno del regolatore dinamico sia unitario
mu_Rt = mu_Lt_min / mu_t;

% Ne consegue che il regolatore statico è:
Rt2_s = mu_Rt * s^0

% Sistema esteso, usato per ricavare il regolatore dinamico:
Gte_1 = Ft * Rt2_s 
figure(5)
bode(Gte_1)
grid on; hold on;
figure(111)
rlocus(Gte_1)

%% RA

wc_star = 50; % [rad/s]
Mf_star = 80;

% Margine di fase e di ampiezza che il sistema esteso presenta in 
% corrispondenza di wc_star
[M,P] = bode(Gte_1,wc_star);

%Attenuazione desiderata
A=-1/M

% Calcolo ora lo sfasamento necessario, dove Mf_star è il margine di fase
% desiderato, P la fase del sistema esteso in corrispondenza della wc_star
phi_star = (-180 + 85 - P)/2;
alpha = 0.01;
rho=0.26;
tau=rho/(wc_star*sqrt(alpha));
Rt2_a=((1+tau*s))/((1+alpha*tau*s))
zpk(Rt2_a)
Rt2 = Rt2_s * Rt2_a;
[numRt2,denRt2] = tfdata(Rt2,'v');
figure(6)
% Il che implica la seguente funzione ad anello
L_1 = Rt2_a * Gte_1;
margin(L_1)
grid on; hold on;
% Funzione ad anello chiuso
G_1 = feedback(L_1,1)

% Analisi della risposta al gradino di 15°
opt_theta = stepDataOptions('StepAmplitude',Tmax)
figure(7)
step(G_1,opt_theta)
grid on; hold on;

figure(8)
rlocus(L_1)
grid on; hold on;

Gte_2=Gte_1*Rt2_a;
zpk(Gte_2)
figure(55)
pzmap(Gte_2)

% Margine di fase e di ampiezza che il sistema esteso presenta in 
% corrispondenza di wc_star
[M,P] = bode(Gte_2,wc_star);
% Siccome in corrispondenza di wc_star la fase del sistema esteso è
% maggiore del limite dato dal margine di fase desiderato, progetto il
% regolatore dinamico come una rete ritardatrice, per attraversare nella
% pulsazione desiderata, senza alterare di molto la fase112.78

% L'attenuazione necessaria è:
M_star = (1/M);

% Calcolo ora lo sfasamento necessario, dove Mf_star è il margine di fase
% desiderato, P la fase del sistema esteso in corrispondenza della wc_star
phi_star = (-180 + Mf_star - P);

% Prima di procedere alla sintesi del regolatore, è necessario controllare
% che le condizioni per la fattibilità di tale sintesi siano soddisfatte:
if ( M_star < 1 )
    disp('Condizione attenuazione soddisfatta');
else 
    return;
end

if ( ( phi_star < 0 ) && ( phi_star > -90 ) )
    disp('Condizione sfasamento soddisfatta');
else 
    return;
end

if ( M_star < cos(deg2rad(phi_star)) )
    disp('Condizione sul segno di alpha_t soddisfatta');
else 
    return;
end

% Siccome tutte le condizioni sono soddisfatte è possibile procedere ora
% con il calcolo dei parametri della RR tramite formule di inversione:
tau_t = (cos(deg2rad(phi_star))-(1/M_star))/(wc_star*sin(deg2rad(phi_star)))
alpha_t = (M_star - cos(deg2rad(phi_star)))/(cos(deg2rad(phi_star))-(1/M_star))

% Infine è quindi possibile definire il regolatore dinamico Rd_t:
Rt2_d = (1 + (alpha_t * tau_t * s))/((1 + (tau_t * s)))

% Concludendo il regolatore Rt2 diventa:
Rt2 = Rt2_s * Rt2_d * Rt2_a;
[numRt2,denRt2] = tfdata(Rt2,'v');
figure(6)
bode(Rt2)
% Il che implica la seguente funzione ad anello
L_1 = Rt2_d * Gte_2;
margin(L_1)
% Funzione ad anello chiuso
G_1 = feedback(L_1,1)

% Analisi della risposta al gradino di 15°
opt_theta = stepDataOptions('StepAmplitude',Tmax)
figure(7)
step(G_1,opt_theta)
grid on; hold on;

% Dalla risposta a gradino si nota la presenza di una coda d'assestamento, 
% dovuta alla vicinanza dello zero della RR con un polo del sistema,
% evidente dal luogo delle radici
figure(34)
rlocus(L_1)
grid on; hold on;

%% Regolatore Dinamico  Rt2_d

%Traduzione delle specifiche dinamiche in frequenziali:
wc_min = 43;
Mf_min = 75;

% Pulsazione di attraversamento desiderata:
wc_star = 50; % [rad/s]
% Margine di fase desiderato
Mf_star = 80; % [°]

% Margine di fase e di ampiezza che il sistema esteso presenta in 
% corrispondenza di wc_star
[M,P] = bode(Gte_1,wc_star);
% Siccome in corrispondenza di wc_star la fase del sistema esteso è
% maggiore del limite dato dal margine di fase desiderato, progetto il
% regolatore dinamico come una rete ritardatrice, per attraversare nella
% pulsazione desiderata, senza alterare di molto la fase

% L'attenuazione necessaria è:
M_star = (1/M);

% Calcolo ora lo sfasamento necessario, dove Mf_star è il margine di fase
% desiderato, P la fase del sistema esteso in corrispondenza della wc_star
phi_star = (-180 + Mf_star - P);

% Prima di procedere alla sintesi del regolatore, è necessario controllare
% che le condizioni per la fattibilità di tale sintesi siano soddisfatte:
if ( M_star < 1 )
    disp('Condizione attenuazione soddisfatta');
else 
    return;
end

if ( ( phi_star < 0 ) && ( phi_star > -90 ) )
    disp('Condizione sfasamento soddisfatta');
else 
    return;
end

if ( M_star < cos(deg2rad(phi_star)) )
    disp('Condizione sul segno di alpha_t soddisfatta');
else 
    return;
end

% Siccome tutte le condizioni sono soddisfatte è possibile procedere ora
% con il calcolo dei parametri della RR tramite formule di inversione:
tau_t = (cos(deg2rad(phi_star))-(1/M_star))/(wc_star*sin(deg2rad(phi_star)))
alpha_t = (M_star - cos(deg2rad(phi_star)))/(cos(deg2rad(phi_star))-(1/M_star))

% Infine è quindi possibile definire il regolatore dinamico Rd_t:
Rt2_d = (1 + (alpha_t * tau_t * s))/((1 + (tau_t * s)))

% Concludendo il regolatore Rt2 diventa:
Rt2 = Rt2_s * Rt2_d;
[numRt2,denRt2] = tfdata(Rt2,'v');
figure(6)
bode(Rt2)
% Il che implica la seguente funzione ad anello
L_1 = Rt2_d * Gte_1;
margin(L_1)
% Funzione ad anello chiuso
G_1 = feedback(L_1,1)

% Analisi della risposta al gradino di 15°
opt_theta = stepDataOptions('StepAmplitude',Tmax)
figure(7)
step(G_1,opt_theta)
grid on; hold on;

% Dalla risposta a gradino si nota la presenza di una coda d'assestamento, 
% dovuta alla vicinanza dello zero della RR con un polo del sistema,
% evidente dal luogo delle radici
figure(8)
rlocus(L_1)
grid on; hold on;

%% Tuning pratico

wc_star = 50; % [rad/s]
% Nonchè il margine di fase desiderato
Mf_star = 80; % [°]

% Una volta scelta la pulsazione di attraversamento calcolo il margine di
% fase e di ampiezza che il sistema esteso presenta in corrispondenza di
% tale pulsazione.
[M,P] = bode(Gte_1,wc_star);

% Definiamo il valore di alpha tramite la formula pratica:
alpha_2 = 1/M;

% Infine poniamo tau, pari a:
tau_2 = 10 / (wc_star*alpha_2);

% Infine è quindi possibile definire il regolatore dinamico Rd_t:
Rt2_d = (1 + (alpha_2 * tau_2 * s))/((1 + (tau_2 * s)))
% Concludendo il regolatore diventa:
Rt2 = Rt2_s * Rt2_d;
[numRt2_d,denRt2_d] = tfdata(Rt2_d,'v');

% Il che implica la seguente funzione ad anello
L_1 = Rt2_d * Gte_1;
bode(L_1)
figure(9)
margin(L_1)
grid on; hold on;

% L'ultima fase comprende la verifica della sintesi, osservando la risposta
% al gradino del sistema in retroazione e verificando che le specifiche 
% siano soddisfatte.
%
% Funzione ad anello chiuso ottenuto dal tuning #2
G_1 = L_1/(1+L_1);

% Analisi della risposta al gradino di 15°
opt_theta = stepDataOptions('StepAmplitude',Tmax)
figure(10)
step(G_1,opt_theta)
grid on; hold on;

% Notiamo che la risposta a gradino presenta una marcata coda
% d'assestamento, per comprenderne la natura/causa conviene analizzare il
% luogo delle radici:

figure(21)
rlocus(L_1)
grid on; hold on;

%% Progetto della RR per cancellazione

wc_star=50;
 [P_Gte,Z_Gte] = pzmap(Gte_2)
    [M,P] = bode(Gte_2,wc_star);
% Ridefinisco la RR, fissando lo zero in corrispondenza del polo a bassa
% frequenza del sistema esteso:
 tau_z = -1/P_Gte(3);

 w_b = 1/tau_z
 rho = wc_star / w_b

% A partire dalle equazioni che definiscono i grafici per il tuning pratico,
% ricavo l'amplificazione che lo zero introduce alla frequenza ricercata:
 Mz = sqrt(1 + rho^2)

% Calcoliamo l'attenuazione che il polo deve introdurre in modo da
% attraversare alla frequenza wc_star:
 Mp = -(mag2db(M) + mag2db(Mz))

% Ricaviamo il rho che corrisponde all'attenuazione ricercata:
 rho_star = sqrt(Mp^2 - 1)

% Verifico che il margine di fase risulti accettabile rispetto
% alle specifiche.
 180 + P + atan(rho) + atan(rho_star) % circa 90

% Ricavo la costante di tempo del polo della RR:
 tau_t_canc = rho_star / wc_star

% Ne deriva, quindi, che il nuovo regolatore dinamico diventi:
 Rt2_d_canc = (1 + (tau_z * s))/(((1 + (tau_t_canc * s))*(1+s*1/500)^2))
zpk(Rt2_d_canc)
 Rt2 = Rt2_a * Rt2_d_canc * Rt2_s;
 zpk(Rt2)
 [numRt2,denRt2] = tfdata(Rt2,'v');

 figure(9)
 

% Il che implica la seguente funzione ad anello
 
 L_1_canc = Rt2_d_canc * Gte_2;

% andiamo ora ad analiizare come variano i margini di fase ed ampiezza a
% seguito del nuovo regolatore dinamico
 margin(L_1_canc)
 grid on; hold on;

% Funzione ad anello chiuso ottenuto dal tuning #1
 G_1_canc = feedback(L_1_canc,1)

% Visualizziamo la risposta a gradino tenendo conto dell'ampiezza del
% gradino rispetto a cui abbiamo dimensionato il regolatore
 opt_theta = stepDataOptions('StepAmplitude',Tmax)

 figure(10)
 step(G_1_canc,opt_theta)
 grid on; hold on;

 figure(11)
 rlocus(L_1_canc)
 grid on; hold on;

%% Analisi Q(s)

Qt = Rt2 / (1 + L_1_canc)

figure(56)
bode(Qt)
grid on; hold on;
bode(Rt2)

% Osservando i diagrammi di bode del regolatore e della rispettiva Q(s), è
% evidente che queste abbiano un grave difetto, ovvero non presentare alcun
% polo ad alta frequenza per limitare l'effetto dei rumori di misura,
% ricordiamo che da specifica, sulle misure è presente un rumore ad alta
% frequenza di tipo sinusoidale con: 
w_noise = 4500 % [rad/s]
A_noise = 0.02

% E' quindi necessario inserire poli almeno ad una decade di distanza dalla
% pulsazione di attraversamento e dalla pulsazione dei disturbi (circa 500
% rad/s), ne segue che la pulsazione dei poli sarà:
tau_p_hf = 1/1000;

Rt2_d = (1 + (alpha_t * tau_t * s))/((1 + (tau_t * s))*(1 + tau_p_hf*s)^2)
Rt2 = Rt2_s * Rt2_d;
[numRt2,denRt2] = tfdata(Rt2,'v');
figure(10)
bode(Rt2)
% Il che implica la seguente funzione ad anello
L_1 = Rt2_d * Gte_1;
margin(L_1)
% Funzione ad anello chiuso
G_1 = feedback(L_1,1)

% Analisi della risposta al gradino di 15°
opt_theta = stepDataOptions('StepAmplitude',Tmax)
figure(11)
step(G_1,opt_theta)
grid on; hold on;

% Dalla risposta a gradino si nota la presenza di una coda d'assestamento, 
% dovuta alla vicinanza dello zero della RR con un polo del sistema,
% evidente dal luogo delle radici
figure(12)
rlocus(L_1)
grid on; hold on;

Qt = Rt2 / (1 + L_1)

figure(13)
bode(Qt)
grid on; hold on;
bode(Rt2)

%% Pre-filtraggio del segnale di riferimento

% Filtro di Butterworth del secondo ordine
wc_pref = 5;
s_1 = s/wc_pref;
B_2 = s_1^2+1.414*s_1+1;
Rpf_t = 1/B_2;
[numRpf_t,denRpf_t] = tfdata(Rpf_t, 'v');

%% Rv con Predittore di Smith

% Progetto il regolatore come se gli zeri fossero tutti a fase non minima
Gx = (s*k4 + k3)/(s*(s-k2))
zpk(Gx)

% Zero a fase non minima z=-0.05913. Costante di tempo dello zero:
Tz=-1/(-0.05913)
Gx_z = (11.036*(s+0.05913))/(s*(s+276.6))
figure(19)
margin(Gx_z)
grid on; hold on;

%% Rv con Predittore di Smith, FATTO BENE

% Progetto il regolatore come se gli zeri fossero tutti a fase non minima
Gx = (s*k4 + k3)/(s*(s-k2))
zpk(Gx)

% Zero a fase non minima z=-0.05913. Costante di tempo dello zero:
Tz=-1/(-0.04825);
Gx_z = (13.005*(-s-0.04825))/(s*(s+325.9))
figure(19)
margin(Gx_z)
grid on; hold on;

Gx0 = 13.005*((-s)-0.04825)/(s*(s+325.9))
 [numGx0,denGx0] = tfdata(Gx0, 'v');
Gxp = (13*s-0.6274)/(-13*s-0.6274)
 [numGxp,denGxp] = tfdata(Gxp, 'v');
Tau=atan(Tz);
T = exp(-Tau*s)
 [numT,denT] = tfdata(T, 'v');

Rx=-8685/((s+0.04825)*(s+100))
zpk(Rx)
[numRx,denRx] = tfdata(Rx, 'v');

 Lx = Rx*Gx_z;
 figure(7)
 bode(Lx)
 margin(Lx)
 
Fx = Lx/(1+Lx);
x_movement = 0.1;
opt_x = stepDataOptions('StepAmplitude',x_movement)
figure(7)
step(Fx,opt_x)
grid on; hold on; 
 
 figure(9)
 rlocus(Lx)
 grid on; hold on;
 figure(10)
 nyquist(Lx)
 grid on; hold on;

 %% Rv con Predittore di Smith, TERZO MODO

% Progetto il regolatore come se gli zeri fossero tutti a fase non minima
Gx = (s*k4 + k3)/(s*(s-k2))
zpk(Gx)

% Zero a fase non minima z=-0.05913. Costante di tempo dello zero:
Tz=-1/(-0.04825)
Gx_z = (13.005*(s+0.04825))/(s*(s+325.9))
figure(19)
margin(Gx_z)
grid on; hold on;

Gx0 = (13.005*(s+0.04825))/(s*(s+325.9))
zpk(Gx0)
 [numGx0,denGx0] = tfdata(Gx0, 'v');
Gxp = (s-0.04825)/(s+0.04825)
 [numGxp,denGxp] = tfdata(Gxp, 'v');
Tau=atan(Tz);
T = exp(-Tau*s)
%T = 1*s^0;
 [numT,denT] = tfdata(T, 'v');
 
% Sistema esteso
Gxe=(13.005*(s+0.04825))/(s*(s+325.9)*(s+0.04825))
figure(98)
margin(Gxe)
grid on; hold on;
% L'ampiezza del sistema esteso nella pulsazione di attraversamento
% desiderata di 4.5rad/s è:
[Mx,Px] = bode(Gxe,4.5);
% Amplificazione desiderata:
Mx_star = -mag2db(Mx);
mu_x=10^(Mx_star/20)
Rx_1=mu_x/(s+0.04825)
zpk(Rx_1)
Lx=Gx0*Rx_1;
figure(91)
margin(Lx)
grid on; hold on;

Qx = Rx / (1 + Lx)

figure(56)
bode(Qx)
grid on; hold on;
bode(Rx)

Rx = 10458*(s+0.09227)/(s*(s+0.04825)*(s+100)) 
Rx=9460.8/((s+0.04825)*(s+100))
Rx=Rx_1*100/(s+100);
zpk(Rx)
[numRx,denRx] = tfdata(Rx, 'v');

 Lx = Rx*Gx_z;
 figure(7)
 bode(Lx)
 margin(Lx)
 grid on; hold on;
 
Fx = Lx/(1+Lx);
x_movement = 0.1;
opt_x = stepDataOptions('StepAmplitude',x_movement)
figure(7)
step(Fx,opt_x)
grid on; hold on; 
 
 figure(9)
 rlocus(Lx)
 grid on; hold on;
 figure(10)
 nyquist(Lx)
 grid on; hold on;

%% Regolatore Statico  Rx_s

% Gx ha un polo nell'origine, quindi il suo dcgain è infinito
% Per definire il guadagno statico del nostro regolatore (mu_r_x) è
% necessario definire i guadagni statici della funzione di trasferimento 
% F_x(s) e G_xF(s), rispettivamente mu_x e mu_xF:
% Per il momento trascuriamo la funzione di trasferimento G_xF, osservando
% la matrice B, è possibile vedere che l'effetto del secondo ingresso è
% trascurabile rispetto agli altri termini che compongono la suddetta
% matrice, quindi per il momento consideriamo di trascurne gli effetti.
% mu_x = dcgain(Gx);

% Siccome il nostro sistema è un sistema di tipo 0 e i segnale di
% riferimento sono dei gradini, l'errore a regime è definito come
% e_inf = W/(1+mu)
% nel caso in esame si ha:
% e_inf = |x_ref|/(1+mu_L) < 0.05*|x_ref|
% consideriamo il valore del riferimento pari al peggior caso possibile,
% ovvero quello di x_movement:
% |theta_ref|_max = x_movement = 0.1
x_movement = 0.1;
x_ref_max = x_movement;

% mu_Lx = ( x_ref_max - (0.05 * x_ref_max) )/( 0.05 * x_ref_max );

% questo ci fornisce un limite inferiore per il guadagno d'anello:
% mu_Lx_min = 25;
% mu_Lx_dB_min = mag2db(mu_Lx_min); 

% Il regolatore statico viene scelto come un semplice guadagno, andando
% quindi ad imporre che il guadagno del regolatore dinamico sia unitario
% mu_rx = mu_Lx_min / mu_x;

% Ne consegue che il regolatore statico è:
% Rx2_s = mu_rx * s^0
% Rx2_s = 1/s

% Sistema esteso, usato per ricavare il regolatore dinamico:
% Gxe_1 = Gx * Rx2_s 
% figure(5)
% margin(Gxe_1)
% grid on; hold on;
% figure(112)
% rlocus(Gxe_1)

%% Regolatore Dinamico  Rx_d

Gx0 = 11.006*((-s)-0.05913)/(s*(s+276.6))
 [numGx0,denGx0] = tfdata(Gx0, 'v');
Gxp = (s-0.05913)/((-s)-0.05913)
 [numGxp,denGxp] = tfdata(Gxp, 'v');
T = exp(-Tz*s)
 [numT,denT] = tfdata(T, 'v');
 
Rx=0.1*s^0;
Rx=5913*(s+0.0001)/((s+100)*(s+1)*(s+0.05913))
Rx=59.13*(s+1)/(s+0.05913)
Rx=9460.8/((s+0.05913)*(s+100))
zpk(Rx)
[numRx,denRx] = tfdata(Rx, 'v');

 Lx = Rx*Gx_z;
 figure(7)
 bode(Lx)
 margin(Lx)
 
Fx = Lx/(1+Lx);
x_movement = 0.1;
opt_x = stepDataOptions('StepAmplitude',x_movement)
figure(7)
step(Fx,opt_x)
grid on; hold on; 
 
 figure(9)
 rlocus(Lx)
 grid on; hold on;
 figure(10)
 nyquist(Lx)
 grid on; hold on;

%% Pre-filtraggio del segnale di riferimento

% Filtro di Butterworth del secondo ordine
wc_pref = 2;
s_2 = s/wc_pref;
B_3 = s_2^2+1.414*s_2+1;
Rpf_x = 1/B_3;
[numRpf_x,denRpf_x] = tfdata(Rpf_x, 'v');

%% Filtri anti-aliasing

wc_pref_At = 200;
s_3 = s/wc_pref_At;
B_4 = s_3^2+1.414*s_3+1;
RA_t = 1/B_4;
[numRA_t,denRA_t] = tfdata(RA_t, 'v');

wc_pref_Ax = 50;
s_4 = s/wc_pref_Ax;
B_5 = s_4^2+1.414*s_4+1;
RA_x = 1/B_5;
[numRA_x,denRA_x] = tfdata(RA_x, 'v');

%% Discretizzazione

% La wc dell'inner loop è circa 40
% Prendo ws = 5wc = 250, quindi un tempo di campionamento di almeno 0.004s
% La wc dell'outer loop è circa 4
% Prendo ws = 5wc = 20, quindi un tempo di campionamento di almeno 0.05s

Tc = 0.0001
Tc_out = 0.001

% Converto regolatori e filtri con Tustin
[numRt2_dis,denRt2_dis]=c2dm(numRt2,denRt2,Tc,'prewarp',50)
[numRpf_t_dis,denRpf_t_dis]=c2dm(numRpf_t,denRpf_t,Tc,'prewarp',50)
[numRpf_x_dis,denRpf_x_dis]=c2dm(numRpf_x,denRpf_x,Tc_out,'prewarp',5)
[numRt1_dis,denRt1_dis]=c2dm(numRt1,denRt1,Tc,'tustin')
%[numRt2_dis,denRt2_dis]=c2dm(numRt2_canc,denRt2_canc,Tc,'prewarp',45)
[numRx_dis,denRx_dis]=c2dm(numRx,denRx,Tc_out,'prewarp',3.5)
[numT_dis,denT_dis]=c2dm(numT,denT,Tc_out,'ZOH')
[numGx0_dis,denGx0_dis]=c2dm(numGx0,denGx0,Tc_out,'prewarp',3.5)
[numGxp_dis,denGxp_dis]=c2dm(numGxp,denGxp,Tc_out,'prewarp',3.5)
[numRA_t_dis,denRA_t_dis]=c2dm(numRA_t,denRA_t,Tc_out,'prewarp',100)
[numRA_x_dis,denRA_x_dis]=c2dm(numRA_x,denRA_x,Tc_out,'prewarp',50)

[numGt_dis,denGt_dis]=c2dm(numGt,denGt,Tc,'prewarp',50)
[numGtx_dis,denGtx_dis]=c2dm(numGtx,denGtx,Tc,'prewarp',50)
[numGtF_dis,denGtF_dis]=c2dm(numGtF,denGtF,Tc,'prewarp',50)
[numGx_dis,denGx_dis]=c2dm(numGx,denGx,Tc_out,'prewarp',5)
[numGxV_dis,denGxV_dis]=c2dm(numGxV,denGxV, Tc_out,'prewarp',5)
[numGxF_dis,denGxF_dis]=c2dm(numGxF,denGxF, Tc_out,'prewarp',5)