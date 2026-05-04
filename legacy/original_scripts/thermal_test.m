% 初始化 GIF 文件名称
gif_filename = 'beam_vibration.gif';

% 时间步进
for n = 1:Nt
    % 时间
    t = n * dt;

    % 计算外部环境温度
    T_left = T_env_min + (T_env_max - T_env_min) * 0.5 * (1 + sin(omega * t)); % 左端环境温度
    T_right = T_env_min + (T_env_max - T_env_min) * 0.5 * (1 + sin(omega * t + pi)); % 右端环境温度

    % 更新边界条件的梯度形式
    A_T(1, :) = 0; A_T(1, 1:2) = [-1/dx, 1/dx]; % 左端梯度边界条件
    A_T(end, :) = 0; A_T(end, end-1:end) = [-1/dx, 1/dx]; % 右端梯度边界条件

    % 热传导方程更新
    b_T = T + dt * arrayfun(@(xi) q(xi, t), x)'; % 热源项
    b_T(1) = T_left; % 左端梯度条件
    b_T(end) = T_right; % 右端梯度条件
    T = A_T \ b_T; % 求解温度分布

    % 热应力引起的分布力
    f = -E * alpha_T * gradient(T, dx); % f = -E * alpha_T * dT/dx

    % 振动方程的更新
    for i = 2:Nx
        w_new(i) = (2 * w(i) - w_old(i) + dt^2 * ( ...
                    D * (w(i+1) - 2*w(i) + w(i-1)) / dx^4 + ...
                    f(i) / (rho * A) - c * (w(i) - w_old(i)) / dt)) / ...
                    (1 + c * dt);
    end

    % 边界条件：两端简支
    w_new(1) = 0; 
    w_new(end) = 0;

    % 更新状态
    w_old = w;
    w = w_new;

    % 可视化
    if mod(n, 10) == 0
        % 绘制图像
        subplot(2, 1, 1);
        plot(x, T, 'r', 'LineWidth', 2);
        title(['温度分布 (时间: ' num2str(t, '%.2f') ' s)']);
        xlabel('x (m)'); ylabel('T (K)');
        grid on;

        subplot(2, 1, 2);
        plot(x, w, 'b', 'LineWidth', 2);
        title('挠度分布');
        xlabel('x (m)'); ylabel('w (m)');
        grid on;

        % 捕获图像帧
        frame = getframe(gcf);
        img = frame2im(frame);
        [img_ind, cmap] = rgb2ind(img, 256); % 转换为索引格式

        % 写入 GIF 文件
        if n == 10
            imwrite(img_ind, cmap, gif_filename, 'gif', 'LoopCount', Inf, 'DelayTime', 0.1);
        else
            imwrite(img_ind, cmap, gif_filename, 'gif', 'WriteMode', 'append', 'DelayTime', 0.1);
        end
    end
end
