function dydt = rigid_body_dynamics_with_external_force(t, y, theta_func, theta_dot_func, theta_ddot_func)
    % 状态变量
    rA = y(1:3); vA = y(4:6); omegaA = y(7:9); % 刚体A
    rB = y(10:12); vB = y(13:15); % 刚体B

    % 计算 theta, theta_dot 和 theta_ddot
    theta = theta_func(t);
    theta_dot = theta_dot_func(t);
    theta_ddot = theta_ddot_func(t);

    % 刚体B的角速度和角加速度
    omegaB = [theta_dot; 0; 0]; % 角速度
    alphaB = [theta_ddot; 0; 0]; % 角加速度

    % 刚体B在旋转框架中的速度修正
    vB_correction = cross(omegaB, rB);

    % 计算刚体B的加速度（惯性力）
    aB_correction = cross(alphaB, rB) + cross(omegaB, cross(omegaB, rB));

    % 外力和惯性力计算
    F_ext_B = -0.1 * vB + aB_correction; % 示例受力

    % 动力学方程
    dydt = zeros(15, 1);
    dydt(1:3) = vA; % 刚体A的位置变化
    dydt(4:6) = F_ext_B; % 刚体A的加速度（简化处理）
    dydt(7:9) = [0; 0; 0]; % 刚体A的角速度变化（固定为零）
    dydt(10:12) = vB + vB_correction; % 刚体B的位置变化
    dydt(13:15) = F_ext_B; % 刚体B的加速度
end
