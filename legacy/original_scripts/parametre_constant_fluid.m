%% fluid part



Const.U_fluid = 5.24018818825284;

Const.J_fluid = zeros(3,3);
Const.J_fluid(1,1) = Const.rho_fluid*pi*(Const.pipe.d/2)^4/2;
Const.J_fluid(2,2) = Const.rho_fluid*pi*(Const.pipe.d/2)^4/4;
Const.J_fluid(3,3) = Const.rho_fluid*pi*(Const.pipe.d/2)^4/4;

%% calculate the pressure at the begaining

Const.p_air=1.013e5;
Const.Gamma_b = 3.2;

Const.epsilon = 0.01;
Const.mju_viscosity = 1e-3;

% Gamma_b the pressure decrease when fluid get into air.
% darcy friction
% Const.epsilon - absolute pipe rpughness from 0.001-0.01
% Const.mju dynamic viscosity 
% water 1e-3; air 1.983e-5; glycerol 1; honey 10
% Swamee-Jain equation
Const.f_darcy = Swamee_Jain(Const);

%% Moody chart and Reynolds number
%f_darcy=Const.chat
% P_partial_s=f_darcy*rho_fluid*U^2*l\d\2
% p=p-X*f_darcy*rho_fluid*U^2*l\d\2

% f_darcy need to be found in mondy chat
% for the Raynolds number, speed of fluid set to be constant?   