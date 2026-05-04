
function [F_0,F_1,F_bar,F_bar_prime] = Forces_exterieur(X,q,r,eta,Const,Config,eta_dot,Xi,Xi_dot,time)


R = quaternion_to_matrice(q);
g = [R,r;0 0 0 1];

%% Const.Rc to Const.A 

Gamma_g = Const.Gamma_g;
Aire = Const.A;
t = 0;


F_0 = zeros(6,1);
F_1 = [R',zeros(3,3);zeros(3,3),R']*Const.F1;
%% fluid part
% defination of v_b omega_b dot_v_b e1=[1;0;0] k
% U_fluid=15*sin(time);
% U_fluid_dot=15*cos(time);
U_fluid=Const.U_fluid;
U_fluid_dot=0;

eta_prime = -ad_(Xi)*eta + Xi_dot;
k=[Xi(1,1);Xi(2,1);Xi(3,1)];
k_dot=[Xi_dot(1,1);Xi_dot(2,1);Xi_dot(3,1)];
e1=[1;0;0];
omega_b=[eta(1,1);eta(2,1);eta(3,1)];

v_b=[eta(4,1);eta(5,1);eta(6,1)];
v_b_dot=[eta_dot(4,1);eta_dot(5,1);eta_dot(6,1)];

%% P0 need to be upload
% p0=Const.p_air+Config.L*Const.f_darcy*Const.rho_fluid*U_fluid*U_fluid*(0.5)*(1/Const.pipe.d)+Const.Gamma_b*Const.rho_fluid*U_fluid*U_fluid*(1/2);
% P_partial_s=Const.pipe.A*Const.f_darcy*Const.rho_fluid*U_fluid*U_fluid*(1/2)*(1/Const.pipe.d);
% P=p0*Const.A-X*P_partial_s;
% f_fluid=-Const.rho_fluid_L*(v_b_dot+hat_(omega_b)*v_b+U_fluid_dot*e1+2*hat_(omega_b)*(U_fluid*e1)+hat_(k)*(U_fluid*U_fluid*e1))-(P_partial_s+Const.rho_fluid_L*Const.Gamma_b*U_fluid*U_fluid*(1/2)*(1/Const.pipe.d))*e1-P*hat_(k)*e1;

%% Without P and Gamma
% f_fluid=-Const.rho_fluid_L*(v_b_dot+hat_(omega_b)*v_b+U_fluid_dot*e1+2*hat_(omega_b)*(U_fluid*e1)+hat_(k)*(U_fluid*U_fluid*e1));
% % Torque 
% J_f=Const.J_fluid;
% omega_b_dot=[eta_dot(1,1);eta_dot(2,1);eta_dot(3,1)];
% omega_b_prime=[eta_prime(1,1);eta_prime(2,1);eta_prime(3,1)];
% Torque_fluid=-R*((J_f*omega_b_dot)+hat_(omega_b)*(J_f*omega_b)+U_fluid*((J_f*omega_b_prime)+hat_(k)*(J_f*omega_b)));

%% added mass
f_fluid=-Const.rho_fluid_L*(U_fluid_dot*e1+2*hat_(omega_b)*(U_fluid*e1)+hat_(k)*(U_fluid*U_fluid*e1));

% Torque 
J_f=Const.J_fluid;
% omega_b_dot=[eta_dot(1,1);eta_dot(2,1);eta_dot(3,1)];
% omega_b_prime=[eta_prime(1,1);eta_prime(2,1);eta_prime(3,1)];
% 去除K*2项：U_fluid*hat_(k)*(J_f*k)
% Torque_fluid=-U_fluid*((J_f*k_dot)+J_f*(hat_(omega_b)*k)+hat_(omega_b)*(J_f*k)+hat_(k)*(J_f*omega_b)+U_fluid*hat_(k)*(J_f*k));

Torque_fluid=-U_fluid*((2*J_f*k_dot)+J_f*(hat_(omega_b)*k)+hat_(omega_b)*(J_f*k)+hat_(k)*(J_f*omega_b));

f_g=[0;   0; -Const.rho*Aire*Gamma_g];

F_bar_A=Torque_fluid;
F_bar_B=f_fluid+R'*f_g;
%% end

F_bar = [F_bar_A;F_bar_B];

% F_bar = [zeros(3,1);R'*[0;   0; -Const.rho*Aire*Gamma_g]];
% F_bar = [zeros(3,1);R'*[0;   0; 0]];
F_bar_prime = zeros(6,1);

if X <= 0
    F_bar       = zeros(6,1);
    F_bar_prime = zeros(6,1);
end
if X >= Config.L
    F_bar       = zeros(6,1);
    F_bar_prime = zeros(6,1);
end
