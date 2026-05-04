function test_robotics_wrappers()
%TEST_ROBOTICS_WRAPPERS Validate user-facing robotics Lie-group helper wrappers.
startup_flexid;
xi = [0.1; -0.2; 0.05; 0.3; 0.1; -0.4];
g = flexid_expSE3(xi);
xi_back = flexid_logSE3(g);
assert(all(size(g) == [4 4]), 'flexid_expSE3 must return a 4x4 transform.');
assert(norm(flexid_vee6(flexid_hat6(xi)) - xi) < 1e-12, 'hat6/vee6 mismatch.');
assert(norm(xi_back - xi) < 1e-8, 'SE(3) exp/log round trip mismatch.');
Ad = flexid_adjointSE3(g);
assert(all(size(Ad) == [6 6]), 'Adjoint must be 6x6.');
end
