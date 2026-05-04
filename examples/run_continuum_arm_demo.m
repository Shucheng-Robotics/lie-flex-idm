%RUN_CONTINUUM_ARM_DEMO Continuum robot / flexible manipulator example.
%
% This example packages the Cosserat-rod IDM/TIDM kernels as a continuum-arm
% model with gravity and a terminal wrench, rather than the original
% fluid-conveying-pipe benchmark.
%
% Run from the repository root:
%   startup_flexid
%   run examples/run_continuum_arm_demo.m

startup_flexid

rod = FlexibleCosseratRod.continuumArm( ...
    'length', 0.6, ...
    'dt', 0.01, ...
    'tFinal', 0.2, ...
    'gravity', 9.81, ...
    'tipForce', [0;0;0;0;0;-0.5], ...
    'initialBendAmplitude', 0.06);

% Compute inverse dynamics for the current continuum-arm state.
[F0, Q_a] = rod.inverseDynamics(0.0);
fprintf('Continuum arm root wrench norm: %.6e\n', norm(F0));
fprintf('Continuum arm generalized force norm: %.6e\n', norm(Q_a));

% Compute TIDM/Newmark tangent coefficients and analytical Jacobian.
integrator = NewmarkTIDMIntegrator(rod);
[a,b] = integrator.tangentCoefficients();
[~,~,J] = rod.tangentInverseDynamics(a,b,rod.Config.dt);
fprintf('TIDM Jacobian size: %d x %d, Frobenius norm %.6e\n', size(J,1), size(J,2), norm(J,'fro'));

% Reconstruct and plot the centerline for portfolio visualization.
[X, state] = rod.reconstructShape(0.0);
centerline = state(:,5:7);
figure('Name','Continuum arm centerline');
plot3(centerline(:,1), centerline(:,2), centerline(:,3), 'LineWidth', 2);
grid on; axis equal;
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
title('Cosserat-rod continuum arm shape');
