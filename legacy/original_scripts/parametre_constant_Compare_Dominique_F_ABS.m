format longG
% Initialisation boucle de temps
Config.dt    = 0.005;
Config.t_fin = 10.0;
Config.time  = 0:Config.dt:Config.t_fin;
Config.Nt    = length(Config.time);


% longueur de la poutre
Config.L = 0.47;
% Pas de discreisation du corps
Config.dX = Config.L/41;
% Construction du corps et de ses parametres
Config.X  = 0:Config.dX:Config.L;
% Nombre de noeuds discreisant le corps
Config.Nx = length(Config.X);

% Deinitio des variables actionnes
% K1, K2, K3, ...
% si valeur est ?1 -> la variable est actionne
% si valeur est ?0 -> la variable n'est pas actionne
% Config.V_a = [1,1,1,0,0,0];
Config.V_a = [1,1,1,0,0,0];
% Deinition de la taille de la base pour chaque variable
Const.dim_base_k = 5*[1,1,1,0,0,0];
% Const.dim_base_k = 3*[1,1,1,0,0,0];
% Calcul de la taille de q 
Const.dim_base   = Config.V_a*Const.dim_base_k';

% Valeur de la gravit?
Const.Gamma_g = 0;


%�⾶
Const.Rc  = 0.0157/2;
%�ھ�
Const.pipe.d = 0.0063;
%ˮaire of fluid
Const.pipe.A = pi*(Const.pipe.d/2)^2;
%aire of solid
Const.A=pi*(Const.Rc^2-(Const.pipe.d/2)^2);
Aire = pi*(Const.Rc^2-(Const.pipe.d/2)^2);


% Const.rho_beam =  767.698259187621;
Const.rho_beam =  767.698259187621;
Const.rho_fluid = 1000;
Const.rho_fluid_L = Const.rho_fluid*Const.pipe.A;



% added mass
Const.rho = Const.rho_beam + Const.rho_fluid*(Const.pipe.A/Const.A);
% Const.rho = Const.rho_beam; 


% 
% I1 = (pi*Const.Rc^4)/2;%(pi*(2*Const.Rc)^4)/32;
% I2 = (pi*Const.Rc^4)/4;%(pi*(2*Const.Rc)^4)/64;
% I3 = (pi*Const.Rc^4)/4;%(pi*(2*Const.Rc)^4)/64;
% 
% Gj = 10e4*Const.rho;
% E  = 10e4*Const.rho;

Const.mu = 1e-3;
Const.G = 305.03e6;
Const.E = 4067998.35602155;

I1 = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/2;%(pi*(2*Const.Rc)^4)/32;
I2 = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/4;%(pi*(2*Const.Rc)^4)/64;
I3 = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/4;%(pi*(2*Const.Rc)^4)/64;

% H = diag([Gj*I1,E*I2,E*I3,E*Aire,Gj*Aire,Gj*Aire]);
% H = diag([3.5e7,3.5e7,3.5e7,4.2e8,1.61e8,1.61e8]);

Const.GI = Const.G*I1;
Const.EI = Const.E*I2;
Const.EA = Const.E*Aire;
Const.GA = Const.G*Aire;


% definition des matrices constantes dans ce pb
% --------------------- %
% Constantes control %

V_a = Config.V_a;

M_selec = eye(6,6);
M_selec_K = zeros(3,3);

[row,col] = find(V_a==1);

Const.B = M_selec(:,col);
Const.B_bar = M_selec;
Const.B_bar(:,col)=[];

[row,col] = size(col);

Const.dim_B = col;

% Courbure impos�e
Const.Xi_c = Const.B_bar'*[0;0;0;1;0;0];
Const.Xi_0 = Const.B'*[0;0;0;1;0;0];

%---------------%
% constante g�om�trique %

Const.M      = zeros(3,3);
Const.M(1,1) = Const.rho*pi*(Const.Rc^2-(Const.pipe.d/2)^2);
Const.M(2,2) = Const.rho*pi*(Const.Rc^2-(Const.pipe.d/2)^2);
Const.M(3,3) = Const.rho*pi*(Const.Rc^2-(Const.pipe.d/2)^2);

Const.J      = zeros(3,3);
Const.J(1,1) = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/2;
Const.J(2,2) = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/4;
Const.J(3,3) = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/4;


Const.M_cal = [Const.rho*[Const.J,zeros(3)];[zeros(3),Const.M]];

Const.M_cal_prime = zeros(6);

Const.M_cal_bar   = Const.B'*Const.M_cal*Const.B;

Const.G  = Const.B*inv(Const.M_cal_bar)*Const.B';