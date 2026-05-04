function plot_manta_with_orientation(node_pos, euler_angles)
    % 输入：
    % node_pos: 1x3 向量，表示节点位置 [x, y, z]
    % euler_angles: 1x3 向量，表示欧拉角 [alpha, beta, gamma] (单位：度)

    % manta 参数
    manta_length = 6;       % manta 总长度
    manta_radius_x = 2;     % manta 横向半径（宽度）
    manta_radius_y = 1;     % manta 纵向半径（高度）
    sphere_length = 1.5;  % 前后椭球头长度
    resolution = 100;     % 分辨率，越高越光滑

    % 前部椭圆球头
    [Xs_front, Ys_front, Zs_front] = sphere(resolution);
    Xs_front = Xs_front * manta_radius_x; % 横向保持一致
    Ys_front = Ys_front * manta_radius_y; % 纵向保持一致
    Zs_front = Zs_front * sphere_length - (manta_length / 2 - sphere_length); % 调整位置

    % 中间部分（稍扁的圆柱体）
    [Xc, Yc, Zc] = cylinder([manta_radius_x, manta_radius_x], resolution);
%         [Xc, Yc, Zc] = cylinder([0, 0], resolution);
    Yc = Yc * manta_radius_y / manta_radius_x; % 横向调整为椭圆截面
    Zc = Zc * (manta_length - 2 * sphere_length) - (manta_length - sphere_length) / 2; % 长度调整

%     % 后部椭圆球头
    [Xs_rear, Ys_rear, Zs_rear] = sphere(resolution);
%     [Xs_rear, Ys_rear, Zs_rear] = sphere(resolution);
    Xs_rear = Xs_rear * manta_radius_x; % 横向保持一致
    Ys_rear = Ys_rear * manta_radius_y; % 纵向保持一致
    Zs_rear = -Zs_rear * sphere_length + (manta_length / 2 - sphere_length); % 调整位置

%     合并各部分并平滑过渡
    % 前椭球和中段过渡
    X1 = [Xs_front; Xc(1, :)];
    Y1 = [Ys_front; Yc(1, :)];
    Z1 = [Zs_front; Zc(1, :)];

    % 后椭球和中段过渡
    X2 = [Xc(2, :); Xs_rear];
    Y2 = [Yc(2, :); Ys_rear];
    Z2 = [Zc(2, :); Zs_rear];

    % 将欧拉角转换为旋转矩阵
    R = eul2rotm(deg2rad(euler_angles), 'ZYX');

    % 旋转并平移整体
    coords1 = [X1(:), Y1(:), Z1(:)]';
    coords2 = [Xc(:), Yc(:), Zc(:)]';
    coords3 = [X2(:), Y2(:), Z2(:)]';
    
    T1 = [1, 0, 0;  
     0, 0, -1;  
     0, 1, 0]; 
  

    T2 = [0, -1, 0;  
     1, 0, 0;  
     0, 0, 1]; 

% 更新后的旋转矩阵

    
    rotated_coords1 = R * T2 * T1 * coords1;
    rotated_coords2 = R * T2 * T1 * coords2;
    rotated_coords3 = R * T2 * T1 * coords3;

    X1_rot = reshape(rotated_coords1(1, :), size(X1)) + node_pos(1);
    Y1_rot = reshape(rotated_coords1(2, :), size(Y1)) + node_pos(2);
    Z1_rot = reshape(rotated_coords1(3, :), size(Z1)) + node_pos(3);

    X2_rot = reshape(rotated_coords2(1, :), size(Xc)) + node_pos(1);
    Y2_rot = reshape(rotated_coords2(2, :), size(Yc)) + node_pos(2);
    Z2_rot = reshape(rotated_coords2(3, :), size(Zc)) + node_pos(3);
% 
    X3_rot = reshape(rotated_coords3(1, :), size(X2)) + node_pos(1);
    Y3_rot = reshape(rotated_coords3(2, :), size(Y2)) + node_pos(2);
    Z3_rot = reshape(rotated_coords3(3, :), size(Z2)) + node_pos(3);


figure;
surf(X1_rot, Y1_rot, Z1_rot, ...
    'FaceColor', [0.8, 0.6, 0], ... % 深黄色
    'EdgeColor', 'none', ...
    'FaceAlpha', 1); % 降低透明度
hold on;
surf(X2_rot, Y2_rot, Z2_rot, ...
    'FaceColor', [0.8, 0.6, 0], ... % 深黄色
    'EdgeColor', 'none', ...
    'FaceAlpha', 1);
surf(X3_rot, Y3_rot, Z3_rot, ...
    'FaceColor', [0.8, 0.6, 0], ... % 深黄色
    'EdgeColor', 'none', ...
    'FaceAlpha', 1);

% 添加光照
lighting gouraud;         % 平滑光照效果
material shiny;           % 增加反光效果
camlight headlight;       % 设置主光源
camlight right;           % 增加辅助光源
axis equal;
grid on;
xlabel('X');
ylabel('Y');
zlabel('Z');
title('MANTA');



    % 绘制姿态坐标系
    axis_length = 3; % 坐标轴长度
    origin = node_pos'; % 坐标系原点
    x_axis = R * [axis_length; 0; 0] + origin; % X轴
    y_axis = R * [0; axis_length; 0] + origin; % Y轴
    z_axis = R * [0; 0; axis_length] + origin; % Z轴

    % 绘制坐标轴
    quiver3(origin(1), origin(2), origin(3), ...
        x_axis(1) - origin(1), x_axis(2) - origin(2), x_axis(3) - origin(3), ...
        'r', 'LineWidth', 2, 'MaxHeadSize', 1.5, 'DisplayName', 'X-axis');
    quiver3(origin(1), origin(2), origin(3), ...
        y_axis(1) - origin(1), y_axis(2) - origin(2), y_axis(3) - origin(3), ...
        'g', 'LineWidth', 2, 'MaxHeadSize', 1.5, 'DisplayName', 'Y-axis');
    quiver3(origin(1), origin(2), origin(3), ...
        z_axis(1) - origin(1), z_axis(2) - origin(2), z_axis(3) - origin(3), ...
        'b', 'LineWidth', 2, 'MaxHeadSize', 1.5, 'DisplayName', 'Z-axis');


end

function R = eul2rotm(eul, seq)
    % 欧拉角转换为旋转矩阵
    % 输入：
    % eul: 1x3 向量 [alpha, beta, gamma] (弧度)
    % seq: 欧拉角的顺序 ('ZYX', 'XYZ', etc.)
    R = eye(3);
    for i = 1:3
        angle = eul(i);
        axis = seq(3-i+1); % 顺序反转
        switch axis
            case 'X'
                Ri = [1, 0, 0; 0, cos(angle), -sin(angle); 0, sin(angle), cos(angle)];
            case 'Y'
                Ri = [cos(angle), 0, sin(angle); 0, 1, 0; -sin(angle), 0, cos(angle)];
            case 'Z'
                Ri = [cos(angle), -sin(angle), 0; sin(angle), cos(angle), 0; 0, 0, 1];
        end
        R = Ri * R;
    end
end
