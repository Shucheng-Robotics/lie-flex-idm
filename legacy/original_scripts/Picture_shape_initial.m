% 读取数据
datax = load('data_time_Xt_Xall_12_ini4.txt');
datay = load('data_time_Xt_Yall_12_ini4.txt');
dataz = load('data_time_Xt_Zall_12_ini4.txt');
% 设置每列的行数
numRows = 42;
% 计算总行数和需要的列数
totalRows = length(datax);
numCols = ceil(totalRows / numRows);
% 初始化矩阵
X_ini4 = zeros(numRows, numCols);
Y_ini4 = zeros(numRows, numCols);
Z_ini4 = zeros(numRows, numCols);
% 填充矩阵
for col = 1:numCols
    startIdx = (col - 1) * numRows + 1;
    endIdx = min(col * numRows, totalRows);
    X_ini4(1:endIdx - startIdx + 1, col) = datax(startIdx:endIdx);
    Y_ini4(1:endIdx - startIdx + 1, col) = datay(startIdx:endIdx);
    Z_ini4(1:endIdx - startIdx + 1, col) = dataz(startIdx:endIdx);
end

for i=1200:1260
%     width = 10;  % ��ȣ�������Ϊ��λ��
%     height = 10;
%    
%     set(gcf, 'Units', 'inches', 'Position', [1, 1, width, height]);
%     plot(Z_ini4(:,i), X_ini4(:,i),Y_ini4(:,i),'LineWidth',2,'color','blue');

plot(X_ini4(:,i), Y_ini4(:,i),'LineWidth',2,'color','blue');
    
    hold on;
plot(X_ini4(:,i), Z_ini4(:,i),'LineWidth',2,'color','red');
%     plot(X_ini4(:,i), Z_ini4(:,i),'LineWidth',2,'color','red');
    set(gca, 'LineWidth', 2);
%     set(gca, 'FontWeight', 'bold');  % 加粗坐标轴刻度字体
    set(gca, 'FontSize', 22);  % 设置坐标轴字体大小
time = i*0.005;
xlim([-1, 1]);
ylim([-1, 1]);
%     zticks(-1:0.2:0);                
    grid on;
%     saveas(gcf,['D:\1-Projects\IMT projects\Garden pipe\code from Vincent\1.1-simple_model-Dyn_Essai_release_Beam_Andrea-6.3\data_of_end_tip\data_of_paper_u4\picture\0_u8_ini4\',num2str(time,'%.3f'),'.png'])
%     plot3(Z_ini4(end,3*i+100), X_ini4(end,3*i+100),Y_ini4(end,3*i+100),'--','LineWidth',2,'color','red');
end


