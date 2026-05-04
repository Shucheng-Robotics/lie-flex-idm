function [Const, Config] = continuum_arm_parameters(varargin)
%CONTINUUM_ARM_PARAMETERS Build a continuum-robot/flexible-arm demonstration model.
%
%   [Const, Config] = continuum_arm_parameters('length',0.6,'tipForce',[0;0;0;0;0;-1])
%   starts from the beam-release parameterization but disables internal-fluid
%   loads and enables gravity/terminal wrench terms. This is intended as a
%   portfolio example showing how the same IDM/TIDM functions can be reused for
%   continuum robots and flexible manipulators.

p = inputParser;
p.addParameter('dt', 0.01, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('tFinal', 0.5, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('length', 0.6, @(x) isnumeric(x) && isscalar(x) && x > 0);
p.addParameter('gravity', 9.81, @(x) isnumeric(x) && isscalar(x));
p.addParameter('tipForce', zeros(6,1), @(x) isnumeric(x) && isequal(size(x), [6,1]));
p.addParameter('initialBendAmplitude', 0.08, @(x) isnumeric(x) && isscalar(x));
p.parse(varargin{:});

[Const, Config] = beam_release_parameters( ...
    'dt', p.Results.dt, ...
    'tFinal', p.Results.tFinal, ...
    'length', p.Results.length, ...
    'UFluid', 0.0, ...
    'trace', false, ...
    'verbose', false);

Config.LoadModels = load_model_presets('continuum_arm');
Const.Gamma_g = p.Results.gravity;
Const.U_fluid = 0.0;
Const.F1 = p.Results.tipForce;

% A simple single-mode bend initialization useful for shape demos.
Const.q = zeros(Const.dim_base,1);
if Const.dim_base >= 6
    Const.q(1) = p.Results.initialBendAmplitude;
    Const.q(6) = 0.5*p.Results.initialBendAmplitude;
else
    Const.q(1) = p.Results.initialBendAmplitude;
end
Const.q_dot = zeros(Const.dim_base,1);
Const.q_dot_dot = zeros(Const.dim_base,1);

[Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0);
Const.Kee = Kee;
Const.Dee = Dee;
end
