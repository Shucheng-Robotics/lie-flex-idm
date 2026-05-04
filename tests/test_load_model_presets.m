function test_load_model_presets()
%TEST_LOAD_MODEL_PRESETS Validate configurable external-load presets.
startup_flexid;
loads = load_model_presets('vacuum');
assert(~loads.gravity.enabled, 'vacuum preset should disable gravity.');
assert(~loads.internalFluid.enabled, 'vacuum preset should disable internal fluid.');
loads = load_model_presets('continuum_arm');
assert(loads.gravity.enabled, 'continuum_arm preset should enable gravity.');
assert(~loads.internalFluid.enabled, 'continuum_arm preset should disable internal fluid.');
[Const, Config] = continuum_arm_parameters('tFinal',0.02);
assert(isfield(Config, 'LoadModels'), 'continuum_arm_parameters should configure load models.');
assert(Const.dim_base == 15, 'continuum arm default should keep 15 modal coordinates.');
end
