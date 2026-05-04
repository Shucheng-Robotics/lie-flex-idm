% 参数设置
L = 1;                  % 板的长度 (m)
t_end = 10;            % 模拟时间 (s)
alpha = 0.01;           % 热扩散系数 (m^2/s)
Nz = 500;                % 空间网格数
Nt = 100000;              % 时间步数
dz = L / (Nz - 1);      % 空间步长
dt = t_end / Nt;        % 时间步长
T_ambient = 300;        % 环境温度 (K)
h1 = 5;                 % 左边界梯度系数
h2 = 3;                 % 右边界梯度系数

% 稳定性条件
assert(alpha * dt / dz^2 <= 0.5, '数值方法不稳定，请减少时间步长或增大空间步长！');

% 初始化温度场
% T = T_ambient + 10 * sin(pi * linspace(0, L, Nz))';  % 初始温度为正弦分布
T = T_ambient + 5*sin(pi * linspace(0, L, Nz))';
T_new = T;                  % 存储更新后的温度

% 时间循环
for n = 1:Nt
    % 内部点的温度更新 (显式有限差分)
    for i = 2:Nz-1
        T_new(i) = T(i) + alpha * dt / dz^2 * (T(i+1) - 2*T(i) + T(i-1));
    end
    
    % 左边界：非线性梯度条件
    T_new(1) = T(2) - dz * h1 * (T(1).^4 - T_ambient.^4);
    
    % 右边界：非线性梯度条件
    T_new(Nz) = T(Nz-1) + dz * h2 * (T(Nz).^4 - T_ambient.^4);
    
    % 更新温度场
    T = T_new;
    
    % 每隔 200 步显示一次温度分布
    if mod(n, 200) == 0
        plot(linspace(0, L, Nz), T, 'LineWidth', 1.5);
        xlabel('位置 z (m)');
        ylabel('温度 T (K)');
        title(['时间 t = ', num2str(n * dt, '%.2f'), ' s']);
        grid on;
        drawnow;
    end
end
