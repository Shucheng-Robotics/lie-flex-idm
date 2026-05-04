function frames = Picture_shape_all_dofs(dataDir, saveDir, varargin)
%PICTURE_SHAPE_ALL_DOFS Render saved centerline samples into PNG frames.
%   frames = Picture_shape_all_dofs(dataDir, saveDir) reads
%   data_time_Xt_Xall_12_ini4.txt, data_time_Xt_Yall_12_ini4.txt and
%   data_time_Xt_Zall_12_ini4.txt from dataDir and writes frames to saveDir.
%
%   This function replaces the original script version that used hard-coded
%   local Windows paths.

p = inputParser;
p.addParameter('numRows', 42, @(x) isnumeric(x) && isscalar(x));
p.addParameter('dt', 0.005, @(x) isnumeric(x) && isscalar(x));
p.parse(varargin{:});

if nargin < 1 || isempty(dataDir)
    dataDir = pwd;
end
if nargin < 2 || isempty(saveDir)
    saveDir = fullfile(pwd, 'figures');
end
if ~exist(saveDir, 'dir')
    mkdir(saveDir);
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

hFig = figure('visible','off', 'Units','inches', 'Position',[1 1 10 10]);
hAx = axes(hFig); hold(hAx, 'on');
hLine1 = plot(hAx, NaN, NaN, 'LineWidth',2, 'Color','blue');
hLine2 = plot(hAx, NaN, NaN, 'LineWidth',2, 'Color','red');
set(hAx, 'Box', 'on', 'LineWidth', 2, 'FontSize', 22);
xlim(hAx, [-1 1]); ylim(hAx, [-1 1]); grid(hAx, 'on');

frames = strings(numCols,1);
for i = 1:numCols
    set(hLine1, 'XData', X_ini4(:,i), 'YData', Y_ini4(:,i));
    set(hLine2, 'XData', X_ini4(:,i), 'YData', Z_ini4(:,i));
    time = i * p.Results.dt;
    frames(i) = string(fullfile(saveDir, sprintf('%.3f.png', time)));
    print(hFig, frames(i), '-dpng', '-r150');
end
close(hFig);
end
