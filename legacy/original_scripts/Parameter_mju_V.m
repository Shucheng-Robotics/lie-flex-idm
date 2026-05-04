format longG
parametre_constant_Compare_Dominique_F_ABS;
parametre_constant_fluid;

Beta=Const.rho_fluid*Const.pipe.A/(Const.rho_fluid*Const.pipe.A+Const.rho_beam*Aire);
Gamma=Const.Gamma_g*Config.L^3*(Const.rho_fluid_L+Const.rho_beam*Aire)/Const.EI;
U_bar=(Const.rho_fluid_L/Const.EI)^(1/2)*Const.U_fluid*Config.L;
E=Const.E;
rho_pipe=Const.rho;
rho_fluid=Const.rho_fluid;
all.M.m=Const.rho_fluid*Const.pipe.A+Const.rho*Aire;

A=[Beta, U_bar, Gamma, rho_pipe , rho_fluid, E, Const.U_fluid];
A

% ELLL=Const.Gamma_g*Config.L^3*(Const.rho_fluid_L+Const.rho*Aire)/I2/18.9
% NEW_GAMMMA=10;
% GAMMMA=NEW_GAMMMA*Const.EI/(Config.L^3*(Const.rho_fluid_L+Const.rho_beam*Aire));
% GAMMMA
%  Beta_new = 0.2;
%  rho_new = (Const.rho_fluid*Const.pipe.A/Beta_new-Const.rho_fluid*Const.pipe.A)/Aire;
%  E_new = Const.Gamma_g*Config.L^3*(Const.rho_fluid_L+Const.rho*Aire)/I2/10;
%  rho_new
%  E_new


U_bar_new=4;
U_fluid_new = U_bar_new/((Const.rho_fluid_L/Const.EI)^(1/2))/Config.L;
U_fluid_new

