% 读取数据
datax = load('data_time_Xt_Xall_12_ini4.txt');
datay = load('data_time_Xt_Yall_12_ini4.txt');
dataz = load('data_time_Xt_Zall_12_ini4.txt');

% 设置每列的行数
numRows = 42;
totalRows = length(datax);
numCols = ceil(totalRows / numRows);

% 初始化矩阵
[X_ini4, Y_ini4, Z_ini4] = deal(zeros(numRows, numCols));

% 填充矩阵（优化为向量化操作）
for col = 1:numCols
    idx = (1:numRows) + (col-1)*numRows;
    validIdx = idx <= totalRows;
    X_ini4(1:sum(validIdx), col) = datax(idx(validIdx));
    Y_ini4(1:sum(validIdx), col) = datay(idx(validIdx));
    Z_ini4(1:sum(validIdx), col) = dataz(idx(validIdx));
end

% 预创建图形对象（关键优化）
hFig = figure('visible','off', 'Units','inches', 'Position',[1 1 10 10]);
hAx = axes(hFig);
hold(hAx, 'on');

% 预创建线条对象（避免重复创建）
hLine1 = plot(hAx, NaN, NaN, 'LineWidth',2, 'Color','blue');
hLine2 = plot(hAx, NaN, NaN, 'LineWidth',2, 'Color','red');

% 设置坐标轴属性（包括四周边框）
set(hAx, 'Box', 'on', 'LineWidth', 2, 'FontSize', 22);
xlim(hAx, [-1 1]);
ylim(hAx, [-1 1]);
grid(hAx, 'on');

% 预生成保存路径（避免重复字符串操作）
saveDir = 'D:\1-Projects\IMT projects\Garden pipe\code from Vincent\1.1-simple_model-Dyn_Essai_release_Beam_Andrea-6.3\data_of_end_tip\data_of_paper_u4\picture\0_u12_ini4\';

filePattern = '%.3f.png';

% 主循环（优化绘图更新逻辑）
for i = 1:numCols
    % 更新线条数据
    set(hLine1, 'XData', X_ini4(:,i), 'YData', Y_ini4(:,i));
    set(hLine2, 'XData', X_ini4(:,i), 'YData', Z_ini4(:,i));
    
    % 生成时间标签
    time = i*0.005;
    
    % 高效保存（指定分辨率并禁用预览）
    % 生成文件名（关键修正）
    fileName = sprintf('%.3f.png', time);  % 使用sprintf替代num2str
    fullPath = fullfile(saveDir, fileName);
    
    % 保存图像
    print(hFig, fullPath, '-dpng', '-r150');
    
end

% 清理资源
close(hFig);