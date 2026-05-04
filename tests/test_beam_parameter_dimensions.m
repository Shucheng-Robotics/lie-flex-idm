function test_beam_parameter_dimensions()
%TEST_BEAM_PARAMETER_DIMENSIONS Validate dimensions of default beam configuration.
startup_flexid;
[Const, Config] = beam_release_parameters('dt',0.01,'tFinal',0.02);
[Const, Kee, Dee] = compute_elastic_gains(Const, Config, 0); %#ok<ASGLU>
assert(Const.dim_base == 15, 'Default model should use 15 reduced coordinates.');
assert(all(size(Kee) == [Const.dim_base Const.dim_base]), 'Kee size mismatch.');
assert(all(size(Dee) == [Const.dim_base Const.dim_base]), 'Dee size mismatch.');
assert(all(size(Const.M_cal) == [6 6]), 'M_cal must be 6x6.');
assert(numel(Config.time) == Config.Nt, 'Time vector length mismatch.');
end
