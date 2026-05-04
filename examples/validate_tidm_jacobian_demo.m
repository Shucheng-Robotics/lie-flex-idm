%VALIDATE_TIDM_JACOBIAN_DEMO Automated TIDM-vs-finite-difference check.
%
% Run from the repository root:
%   startup_flexid
%   run examples/validate_tidm_jacobian_demo.m

startup_flexid

[Const, Config] = beam_release_parameters('dt', 0.01, 'tFinal', 0.02, 'UFluid', 2.0);
Config.LoadModels = load_model_presets('fluid_transport');
[Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0); %#ok<ASGLU>

Beta = 1/4;
Gamma = 1/2;
a = Gamma/(Beta*Config.dt);
b = 1/(Beta*Config.dt^2);
time = Config.dt;

% Use a small but nonzero modal state to exercise the nonlinear terms.
Const.q = Const.q + 1e-3 * (1:Const.dim_base)';
Const.q_dot = 1e-3 * cos((1:Const.dim_base)');
Const.q_dot_dot = 1e-3 * sin((1:Const.dim_base)');

result = validate_tidm_jacobian_fd( ...
    Const.q_0, Const.r_0, Const.q_0, Const.r_0, Const.eta_0, Const.eta_dot_0, ...
    a, b, time, Const, Config, ...
    'epsilon', 1e-6, 'tolerance', 1e-2, 'verbose', true);

if ~result.passed
    warning('TIDM finite-difference validation did not pass. Inspect result.J_tidm and result.J_fd.');
end
