function run_all_tests()
%RUN_ALL_TESTS Lightweight smoke tests for FlexIDM.
startup_flexid;
test_lie_group_identities;
test_robotics_wrappers;
test_beam_parameter_dimensions;
test_load_model_presets;
test_class_api_smoke;

if strcmp(getenv('RUN_EXPENSIVE_TESTS'), '1')
    test_tidm_jacobian_fd;
else
    fprintf('Skipping expensive TIDM finite-difference validation. Set RUN_EXPENSIVE_TESTS=1 to enable it.\n');
end

fprintf('All FlexIDM smoke tests passed.\n');
end
