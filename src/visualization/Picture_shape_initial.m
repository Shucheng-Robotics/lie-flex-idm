function Picture_shape_initial(dataDir, frameRange, varargin)
%PICTURE_SHAPE_INITIAL Plot selected centerline frames from saved text data.
%   Picture_shape_initial(dataDir, 1200:1260) reads the X/Y/Z sample files
%   from dataDir and overlays the requested frame indices.

p = inputParser;
p.addParameter('numRows', 42, @(x) isnumeric(x) && isscalar(x));
p.addParameter('dt', 0.005, @(x) isnumeric(x) && isscalar(x));
p.parse(varargin{:});

if nargin < 1 || isempty(dataDir)
    dataDir = pwd;
end
if nargin < 2 || isempty(frameRange)
    frameRange = 1:10;
end

datax = load(fullfile(dataDir, 'data_time_Xt_Xall_12_ini4.txt'));
datay = load(fullfile(dataDir, 'data_time_Xt_Yall_12_ini4.txt'));
dataz = load(fullfile(dataDir, 'data_time_Xt_Zall_12_ini4.txt'));
numRows = p.Results.numRows;
totalRows = length(datax);
numCols = ceil(totalRows / numRows);
[X_ini4, Y_ini4, Z_ini4] = deal(zeros(numRows, numCols));
for col = 1:numCols
    idx = (1:numRows) + (col-1)*numRows;
    validIdx = idx <= totalRows;
    X_ini4(1:sum(validIdx), col) = datax(idx(validIdx));
    Y_ini4(1:sum(validIdx), col) = datay(idx(validIdx));
    Z_ini4(1:sum(validIdx), col) = dataz(idx(validIdx));
end

figure; hold on;
for i = frameRange
    if i < 1 || i > numCols
        continue;
    end
    plot(X_ini4(:,i), Y_ini4(:,i), 'LineWidth', 2, 'Color', 'blue');
    plot(X_ini4(:,i), Z_ini4(:,i), 'LineWidth', 2, 'Color', 'red');
end
set(gca, 'LineWidth', 2, 'FontSize', 22);
xlim([-1, 1]); ylim([-1, 1]); grid on;
xlabel('x/L'); ylabel('y/L or z/L');
title('Selected flexible-body shape frames');
end
