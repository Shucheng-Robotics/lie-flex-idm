function result = test_tidm_jacobian_fd()
%TEST_TIDM_JACOBIAN_FD Optional heavier finite-difference validation for TIDM.
%   This test is not run by run_all_tests unless RUN_EXPENSIVE_TESTS=1.
startup_flexid;
[Const, Config] = beam_release_parameters('dt',0.01,'tFinal',0.02,'UFluid',2.0);
Config.LoadModels = load_model_presets('fluid_transport');
[Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0); %#ok<ASGLU>
Const.q = Const.q + 1e-4*(1:Const.dim_base)';
Const.q_dot = 1e-4*cos((1:Const.dim_base)');
Const.q_dot_dot = 1e-4*sin((1:Const.dim_base)');
Beta = 1/4; Gamma = 1/2;
a = Gamma/(Beta*Config.dt);
b = 1/(Beta*Config.dt^2);
result = validate_tidm_jacobian_fd(Const.q_0, Const.r_0, Const.q_0, Const.r_0, ...
    Const.eta_0, Const.eta_dot_0, a, b, Config.dt, Const, Config, ...
    'epsilon', 1e-6, 'tolerance', 1e-2, 'verbose', true);
assert(result.passed, 'TIDM finite-difference validation failed.');
end
