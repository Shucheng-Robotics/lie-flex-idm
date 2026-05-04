function test_class_api_smoke()
%TEST_CLASS_API_SMOKE Check class wrappers construct and expose expected methods.
startup_flexid;
rod = FlexibleCosseratRod.fromBeamRelease('dt',0.01,'tFinal',0.02);
assert(isa(rod, 'FlexibleCosseratRod'), 'Expected FlexibleCosseratRod instance.');
integrator = NewmarkTIDMIntegrator(rod);
[a,b] = integrator.tangentCoefficients();
assert(a > 0 && b > 0, 'Newmark tangent coefficients must be positive.');
rod = rod.withLoadPreset('vacuum');
assert(~rod.Config.LoadModels.internalFluid.enabled, 'withLoadPreset did not update Config.LoadModels.');
end
