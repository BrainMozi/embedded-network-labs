function selected = task1_demo_case(caseId)
%TASK1_DEMO_CASE Apply a preset to the open Task 1 Live3D model. Never runs it.
%   task1_demo_case            shows the seven demo presets
%   task1_demo_case('b00_t08') applies a specified preset
%   task1_demo_case('ref')     restores the original reference parameters
%   task1_demo_case('catalog') returns the seven presets without opening a model

pairs = [0 0; 0 1; 1 0; 1 1; 0.50 0.50; 0 0.40; 0.60 0.70];
ids = {'b00_t00','b00_t20','b20_t00','b20_t20','b10_t10','b00_t08','b12_t14'};
labels = {'两车激进：碰撞', 'A 激进、B 保守：A 超过 B', ...
          'A 保守、B 激进：换道成功但 A 到得晚', '两车保守：B 未换道', ...
          '两车适中：合规完赛', '横向回撤后再次尝试', '综合最优'};
cases = struct('id',ids,'label',labels,'beta',num2cell(pairs(:,1).'), ...
               'theta',num2cell(pairs(:,2).'));
selected = [];
if nargin == 1
    if ~(ischar(caseId) && isrow(caseId)) && ~(isstring(caseId) && isscalar(caseId))
        error('Task1:DemoCaseId','工况编号须为单个字符串。');
    end
    key = char(caseId);
    if strcmpi(key,'catalog')
        selected = cases;
        return
    elseif strcmpi(key,'ref')
        cases(end+1) = struct('id','ref','label','恢复参考组','beta',0.65,'theta',0.46);
    end
    idx = find(strcmpi(key,{cases.id}),1);
    if isempty(idx)
        error('Task1:DemoCaseId','未知工况：%s。',key);
    end
end

model = 'Task1_CoopLaneChange_cs';
expectedFile = fullfile(fileparts(fileparts(mfilename('fullpath'))), ...
    'experiments','Task1_Live3D','Task1_CoopLaneChange',[model '.slx']);
if ~bdIsLoaded(model) || ~strcmpi(replace(get_param(model,'FileName'),'/','\'),expectedFile)
    error('Task1:DemoWrongModel','请打开 Task1_Live3D 目录中的模型；不在同名的数值批跑模型上设值。');
end
if ~strcmp(get_param(model,'SimulationStatus'),'stopped')
    error('Task1:DemoModelRunning','请先停止仿真，再切换工况。');
end

if nargin == 0
    items = arrayfun(@(p) sprintf('%s  |  A = %.2f，B = %.2f',p.label,p.beta,p.theta), ...
                     cases,'UniformOutput',false);
    [idx,confirmed] = listdlg('Name','任务一 · 3D 展示工况', ...
        'PromptString','选工况；确认后只写参数，再由你点绿色 Run。', ...
        'SelectionMode','single','ListString',items,'ListSize',[440 185], ...
        'InitialValue',7,'OKString','应用参数','CancelString','取消');
    if ~confirmed
        return
    end
end

% Recheck after the dialog in case the model was closed or started meanwhile.
if ~bdIsLoaded(model) || ~strcmpi(replace(get_param(model,'FileName'),'/','\'),expectedFile) || ...
        ~strcmp(get_param(model,'SimulationStatus'),'stopped')
    error('Task1:DemoModelUnavailable','展示模型须处于打开且停止的状态。');
end
blocks = {[model '/CarA/Strategy_Value'], [model '/CarB/Strategy_Value']};
previous = cellfun(@(b) get_param(b,'Value'),blocks,'UniformOutput',false);
wasDirty = get_param(model,'Dirty');
choice = cases(idx);
next = {sprintf('%.15g',choice.beta),sprintf('%.15g',choice.theta)};
try
    for k = 1:2
        set_param(blocks{k},'Value',next{k});
    end
    applied = cellfun(@(b) get_param(b,'Value'),blocks,'UniformOutput',false);
    assert(isequal(next,applied),'Task1:DemoReadback','策略参数回读不一致。');
catch original
    for k = 1:2
        try
            set_param(blocks{k},'Value',previous{k});
        catch restoreError
            original = addCause(original,restoreError);
        end
    end
    if isequal(cellfun(@(b) get_param(b,'Value'),blocks,'UniformOutput',false),previous)
        set_param(model,'Dirty',wasDirty);
    end
    rethrow(original)
end
selected = choice;
fprintf('%s [%s]：A 避让系数 beta=%.2f，B 换道阈值 theta=%.2f。已应用，尚未运行。\n', ...
        choice.label,choice.id,choice.beta,choice.theta);
end
