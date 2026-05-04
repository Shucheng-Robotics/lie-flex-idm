% 定义旋转角规律
theta_func = @(t) pi / 4 * sin(2 * pi * t);          % 角度
theta_dot_func = @(t) pi / 4 * 2 * pi * cos(2 * pi * t); % 角速度
theta_ddot_func = @(t) -pi / 4 * (2 * pi)^2 * sin(2 * pi * t); % 角加速度

% 初始条件
y0 = [
    0, 0, 0, ... % 刚体A初始位置
    0, 0, 0, ... % 刚体A初始速度
    0, 0, 0, ... % 刚体A初始角速度
    1, 0, 0, ... % 刚体B初始位置
    0, 0, 0      % 刚体B初始速度
]';

% 时间范围
Tspan = [0, 10];

% 求解动力学方程
[t, y] = ode45(@(t, y) rigid_body_dynamics_with_external_force(t, y, theta_func, theta_dot_func, theta_ddot_func), Tspan, y0);

% 提取刚体B的位置和角度
rB = y(:, 10:12); % 刚体B的位置

% 绘图初始化
figure;
hold on;
grid on;
xlabel('X');
ylabel('Y');
zlabel('Z');
title('刚体B的运动轨迹与姿态');
view(3);
axis equal;

% 绘制轨迹
plot3(rB(:, 1), rB(:, 2), rB(:, 3), 'k--', 'LineWidth', 1.5); % 轨迹线
scatter3(rB(1, 1), rB(1, 2), rB(1, 3), 100, 'g', 'filled', 'DisplayName', '初始位置'); % 初始点
scatter3(rB(end, 1), rB(end, 2), rB(end, 3), 100, 'r', 'filled', 'DisplayName', '最终位置'); % 终止点

% 动态绘制
h_body = plot3(0, 0, 0, 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b'); % 刚体位置
h_quiver_x = quiver3(0, 0, 0, 0, 0, 0, 'r', 'LineWidth', 2); % X方向
h_quiver_y = quiver3(0, 0, 0, 0, 0, 0, 'g', 'LineWidth', 2); % Y方向
h_quiver_z = quiver3(0, 0, 0, 0, 0, 0, 'b', 'LineWidth', 2); % Z方向

% 动态可视化
for i = 1:length(t)
    % 当前时刻的位置和旋转角度
    position = rB(i, :);
    theta = theta_func(t(i));
    
    % 计算旋转矩阵
    R_B = [1, 0, 0; ...
           0, cos(theta), -sin(theta); ...
           0, sin(theta), cos(theta)];
    
    % 提取方向向量
    dir_x = R_B(:, 1); % x方向
    dir_y = R_B(:, 2); % y方向
    dir_z = R_B(:, 3); % z方向

    % 更新位置
    set(h_body, 'XData', position(1), 'YData', position(2), 'ZData', position(3));

    % 更新方向向量
    set(h_quiver_x, 'XData', position(1), 'YData', position(2), 'ZData', position(3), ...
                    'UData', dir_x(1), 'VData', dir_x(2), 'WData', dir_x(3));
    set(h_quiver_y, 'XData', position(1), 'YData', position(2), 'ZData', position(3), ...
                    'UData', dir_y(1), 'VData', dir_y(2), 'WData', dir_y(3));
    set(h_quiver_z, 'XData', position(1), 'YData', position(2), 'ZData', position(3), ...
                    'UData', dir_z(1), 'VData', dir_z(2), 'WData', dir_z(3));

    % 动态绘制
    pause(0.05);
    drawnow;
end

legend('轨迹', '初始位置', '最终位置');
hold off;
