% x_data=dlmread('/data_of_end_tip/data_test_1/data_time_Xt_end1_20.0.txt');
% y_data=dlmread('/data_of_end_tip/data_test_1/data_time_Xt_end2_20.0.txt');
x_data=dlmread('data_of_end_tip/data_test_Chaos/data_time_Xt_end1_8.txt');
y_data=dlmread('data_of_end_tip/data_test_Chaos/data_time_Xt_end2_8.txt');

[row_count, ~] = size(x_data);
icount = row_count-1;
width = 1000;  
height =1000; 

%颜色渐变
colors = linspace(0, 1, row_count);
figure;
colormap('jet');
caxis([0, 0.5]);
c = colorbar;
%散点图
scatter(x_data, y_data, 2, colors,'filled');
colorbar;
hold on;
%散点连线图
for i = 1:icount
    plot(x_data(i:i+1), y_data(i:i+1), 'LineWidth', 2, 'Color', [colors(i), 0, 1 - colors(i)]);
end

hold off;
FontName = 'Times New Roman';
FontWeight = 'bold';
% 
% text(-0.4,0.12,'U(t)=15sin(t)','FontSize',12,'FontWeight','bold');
ax = gca; % 获取当前坐标轴对象
ax.LineWidth = 2.5; % 设置坐标轴标尺的线宽为 2
ax.FontSize = 18;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'bold';
title(' ', 'FontName', 'Times New Roman'); % 添加标题
xlabel('X', 'FontName', 'SimSun'); % 添加 x 轴标签
ylabel('Y', 'FontName', 'SimSun'); % 添加 y 轴标签
% plot(x_data_25, y_data_25, 'LineStyle', '-', 'Color', 'blue', 'LineWidth', 1);
% xlim = [0, 0.25];
% hold on;