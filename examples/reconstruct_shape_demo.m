%RECONSTRUCT_SHAPE_DEMO Reconstruct the centerline from modal coordinates.
startup_flexid;
[Const, Config] = beam_release_parameters('dt', 0.01, 'tFinal', 0.1);
[Const, ~, ~] = compute_elastic_gains(Const, Config, 0);
CI = [Const.q_0; Const.r_0; Const.eta_0];
[X, Y] = ode45(@(x,y) Forward_eta(x,y,0,Const,Config), Config.X, CI, Config.option);
centerline = Y(:,5:7);
figure;
plot3(centerline(:,1), centerline(:,2), centerline(:,3), 'LineWidth', 1.5);
grid on; axis equal;
xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
title('Cosserat rod centerline reconstructed from Lie-group kinematics');
