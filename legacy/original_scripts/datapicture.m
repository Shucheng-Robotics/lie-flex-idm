% 定义初始的文件标识符和文件编号范围
initials = {'12_ini1', '12_ini2', '12_ini3'};  % 初始编号
data_fields = {'Xend', 'Yend', 'Zend'};  % 数据字段名称

% 创建一个结构体来存储数据
data = struct();

% 循环遍历不同的编号和字段
for i = 1:length(initials)
    for j = 1:length(data_fields)
        % 创建文件名
        filename = sprintf('data_time_Xt_%s_%s.txt', data_fields{j}, initials{i});
        
        % 使用readtable函数读取数据
        data_field_name = sprintf('data_%s_%s', data_fields{j}, initials{i});  % 动态生成字段名
        data.(data_field_name) = readtable(filename);  % 将数据存储到结构体中
        
        % 提取Var1列并动态命名变量名
        extracted_data_name = sprintf('%s_%s', data_fields{j}, initials{i});
        eval([extracted_data_name ' = data.' data_field_name '.Var1;']);  % 提取Var1列并存储到新的变量中
    end
end

% 批量提取第100到300行的数据
for i = 1:length(initials)
    % 动态生成变量名
    x_data_name = sprintf('data_X_%s', initials{i});
    z_data_name = sprintf('data_Z_%s', initials{i});
    
    % 提取第100到300行的数据
    eval(['x' num2str(i) ' = ' x_data_name '(100:300);']);
    eval(['y' num2str(i) ' = ' z_data_name '(100:300);']);
end

% 显示部分结果来验证
disp(x1);
disp(y1);
disp(x2);
disp(y2);
disp(x3);
disp(y3);
