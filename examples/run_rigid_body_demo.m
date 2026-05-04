%RUN_RIGID_BODY_DEMO Simple rigid-body external-force example.
startup_flexid;
theta_func = @(t) 0.1*sin(t);
theta_dot_func = @(t) 0.1*cos(t);
theta_ddot_func = @(t) -0.1*sin(t);
y0 = zeros(13,1); y0(4) = 1;
[t,y] = ode45(@(t,y) rigid_body_dynamics_with_external_force(t,y,theta_func,theta_dot_func,theta_ddot_func), [0 1], y0); %#ok<ASGLU>
plot(t, y(:,1:3)); grid on;
xlabel('time [s]'); ylabel('position');
title('Rigid-body dynamics utility demo');
