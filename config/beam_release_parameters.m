function [Const, Config] = beam_release_parameters(varargin)
%BEAM_RELEASE_PARAMETERS Build default parameters for the released flexible pipe demo.
%
%   [Const, Config] = beam_release_parameters('dt',0.005,'tFinal',10.0)
%   returns the structures consumed by IDM_ORIN_spectral, TIDM_spectral and
%   Time_integration_Newton_beam_released_spectral.

p = inputParser;
p.addParameter('dt', 0.005, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('tFinal', 10.0, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('length', 0.47, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('UFluid', 5.24018818825284, @(x) isnumeric(x) && isscalar(x));
p.addParameter('trace', false, @(x) islogical(x) || isnumeric(x));
p.addParameter('verbose', false, @(x) islogical(x) || isnumeric(x));
p.parse(varargin{:});

Const = struct();
Config = struct();
Config.dt    = p.Results.dt;
Config.t_fin = p.Results.tFinal;
Config.time  = 0:Config.dt:Config.t_fin;
Config.Nt    = numel(Config.time);
Config.option = odeset('RelTol', 1e-8, 'AbsTol', 1e-8);
Config.Trace_transitoire = double(p.Results.trace);
Config.Verbose = logical(p.Results.verbose);
Config.NewtonTol = 1e-6;
Config.MaxNewtonIterations = 50;

% Geometry and spatial discretization.
Config.L = p.Results.length;
Config.dX = Config.L/41;
Config.X  = 0:Config.dX:Config.L;
Config.Nx = numel(Config.X);

% Actuated strain components: [k1 k2 k3 v1 v2 v3].
Config.V_a = [1,1,1,0,0,0];
Const.dim_base_k = 5*[1,1,1,0,0,0];
Const.dim_base   = Config.V_a*Const.dim_base_k';

% Gravity and pipe geometry.
Const.Gamma_g = 0;
Const.Rc  = 0.0157/2;
Const.pipe = struct();
Const.pipe.d = 0.0063;
Const.pipe.A = pi*(Const.pipe.d/2)^2;
Const.A = pi*(Const.Rc^2 - (Const.pipe.d/2)^2);

% Material and fluid density.
Const.rho_beam = 767.698259187621;
Const.rho_fluid = 1000;
Const.rho_fluid_L = Const.rho_fluid*Const.pipe.A;
Const.rho = Const.rho_beam + Const.rho_fluid*(Const.pipe.A/Const.A);

% Linear elastic constants.
Const.mu = 1e-3;
Const.G = 305.03e6;
Const.E = 4067998.35602155;
I1 = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/2;
I2 = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/4;
I3 = I2; %#ok<NASGU>
Const.GI = Const.G*I1;
Const.EI = Const.E*I2;
Const.EA = Const.E*Const.A;
Const.GA = Const.G*Const.A;

% Selection matrices.
M_selec = eye(6,6);
[row,col] = find(Config.V_a == 1); %#ok<ASGLU>
Const.B = M_selec(:,col);
Const.B_bar = M_selec;
Const.B_bar(:,col) = [];
[~, Const.dim_B] = size(col);
Const.Xi_c = Const.B_bar'*[0;0;0;1;0;0];
Const.Xi_0 = Const.B'*[0;0;0;1;0;0];

% Distributed inertia in body coordinates.
Const.M = zeros(3,3);
Const.M(1,1) = Const.rho*pi*(Const.Rc^2-(Const.pipe.d/2)^2);
Const.M(2,2) = Const.M(1,1);
Const.M(3,3) = Const.M(1,1);
Const.J = zeros(3,3);
Const.J(1,1) = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/2;
Const.J(2,2) = pi*(Const.Rc^4-(Const.pipe.d/2)^4)/4;
Const.J(3,3) = Const.J(2,2);
Const.M_cal = [Const.rho*[Const.J, zeros(3)]; zeros(3), Const.M];
Const.M_cal_prime = zeros(6);
Const.M_cal_bar = Const.B'*Const.M_cal*Const.B;
Const.G = Const.B / Const.M_cal_bar * Const.B';

% Fluid model.
Const.U_fluid = p.Results.UFluid;
Const.J_fluid = zeros(3,3);
Const.J_fluid(1,1) = Const.rho_fluid*pi*(Const.pipe.d/2)^4/2;
Const.J_fluid(2,2) = Const.rho_fluid*pi*(Const.pipe.d/2)^4/4;
Const.J_fluid(3,3) = Const.J_fluid(2,2);
Const.p_air=1.013e5;
Const.Gamma_b = 3.2;
Const.epsilon = 0.01;
Const.mju_viscosity = 1e-3;
Const.f_darcy = Swamee_Jain(Const);

% Default base and modal initial conditions.
Const.r_0 = [0;0;0];
Const.q_0 = [0.7071068; 0; 0.7071068; 0];
Const.eta_0 = zeros(6,1);
Const.eta_dot_0 = zeros(6,1);
Const.F1 = zeros(6,1);
Const.q = zeros(Const.dim_base,1);
Const.q_dot = zeros(Const.dim_base,1);
Const.q_dot_dot = zeros(Const.dim_base,1);
if Const.dim_base >= 11
    Const.q(6) = 0.1;
    Const.q(11) = 0.1;
    Const.q_dot(6) = 0.1;
end
Const.eta_dot = zeros(6,1);
end
