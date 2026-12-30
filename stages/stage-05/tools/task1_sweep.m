function task1_sweep(expDir,outDir)
%TASK1_SWEEP 任务一正式参数扫描 runner（仅运行级参数覆盖，不保存模型）。
%   task1_sweep(expDir,outDir)
%
%   前提：同一 MATLAB 已执行 prescan_startup；当前目录/expDir 为已核验的
%   独立 ASCII 无 3D 实验副本，包含 Task1_CoopLaneChange_cs.slx。
%   模型以 Normal 模式、FastRestart off 运行，StopTime=30；每组通过
%   Simulink.SimulationInput 仅覆盖 CarA/CarB 的 Strategy_Value 及故障开关，
%   不写回原模型文件。
%
%   顺序：REF(beta=0.65,theta=0.46) 后按 b00_t00..b20_t20（i 外层、j 内层）
%   共 441 组。正常结果原子落盘到 outDir/cases/<caseId>.mat，变量精确为
%   a,b (N x 38 double，两车逐拍 trace)、beta,theta,wall_s (double 标量)。
%   联仿异常（异常报错、trace 不可信、数据故障、无法解释的提前停止）
%   不写正常 MAT，写入 outDir/failed/<caseId>.txt 并追加到 sweep_log.txt。
%   碰撞、B 超期、30 s 未完赛等策略结果仍属有效结果，正常保存。
%   已有完整可读 case 逐组核查后跳过；损坏文件移到 failed 保留诊断后重跑。
%   扫完若失败数非零则抛错，已成功的 case 保留供续跑。

if nargin~=2
    error('Task1:SweepArgs','Usage: task1_sweep(expDir,outDir)');
end
expDir=char(expDir);
outDir=char(outDir);
model='Task1_CoopLaneChange_cs';
modelFile=fullfile(expDir,[model '.slx']);
assert(isfolder(expDir),'Task1:SweepExpDir','Experiment directory not found: %s',expDir);
assert(isfile(modelFile),'Task1:SweepModelMissing','Compilation sheet not found: %s',modelFile);
if ~isfolder(outDir), mkdir(outDir); end
casesDir=fullfile(outDir,'cases');
failedDir=fullfile(outDir,'failed');
if ~isfolder(casesDir), mkdir(casesDir); end
if ~isfolder(failedDir), mkdir(failedDir); end
logFile=fullfile(outDir,'sweep_log.txt');
hbFile=fullfile(outDir,'heartbeat.txt');

% 只使用 expDir 中的模型；若同名模型已从别处加载，拒绝绑定，不关闭他人模型。
if bdIsLoaded(model)
    loadedFile=get_param(model,'FileName');
    assert(strcmpi(normalizePath(loadedFile),normalizePath(modelFile)), ...
        'Task1:SweepSameNameModel', ...
        'A same-named model is already loaded from %s; expected %s. Close it first.', ...
        loadedFile,modelFile);
else
    load_system(modelFile);
end
loadedFile=get_param(model,'FileName');
assert(strcmpi(normalizePath(loadedFile),normalizePath(modelFile)), ...
    'Task1:SweepWrongModel','Loaded model path mismatch: %s',loadedFile);

% 运行模式与参数边界：仅内存设置，不 save_system。
if ~strcmpi(get_param(model,'SimulationMode'),'normal')
    set_param(model,'SimulationMode','normal');
end
if ~strcmpi(get_param(model,'FastRestart'),'off')
    set_param(model,'FastRestart','off');
end
assert(strcmpi(get_param(model,'SimulationMode'),'normal'),'Task1:SweepMode','Model must run in Normal mode.');
assert(strcmpi(get_param(model,'FastRestart'),'off'),'Task1:SweepFastRestart','FastRestart must be off.');

requiredBlocks={[model '/CarA/Strategy_Value'],[model '/CarB/Strategy_Value'], ...
    [model '/CarA/Diagnostic_Time'],[model '/CarB/Diagnostic_Time'], ...
    [model '/CarA/Diagnostic_Magnitude'],[model '/CarB/Diagnostic_Magnitude']};
for k=1:numel(requiredBlocks)
    assert(getSimulinkBlockHandle(requiredBlocks{k})~=-1, ...
        'Task1:SweepBlockMissing','Required block missing: %s',requiredBlocks{k});
end
hasDropA=getSimulinkBlockHandle([model '/CarA/Packet_Drop_From_Test'])~=-1;
hasDropB=getSimulinkBlockHandle([model '/CarB/Packet_Drop_From_Test'])~=-1;

% REF 单列，随后 441 组网格（beta 外层，theta 内层）。
caseIds={'ref'};
betas=0.65;
thetas=0.46;
for i=0:20
    for j=0:20
        caseIds{end+1}=sprintf('b%02d_t%02d',i,j); %#ok<AGROW>
        betas(end+1)=i/20; %#ok<AGROW>
        thetas(end+1)=j/20; %#ok<AGROW>
    end
end
total=numel(caseIds);
assert(total==442,'Task1:SweepGrid','Expected 442 cases, got %d.',total);

sweepTic=tic;
doneCount=0; okRun=0; skipped=0; failedCount=0;
logLine(logFile,'SWEEP_BEGIN total=%d expDir=%s model=%s pid=%d',total,expDir,modelFile,feature('getpid'));
writeHeartbeat(hbFile,'starting','',0,total,0,0,0,0,0,0);

for idx=1:total
    caseId=caseIds{idx};
    beta=betas(idx);
    theta=thetas(idx);
    finalPath=fullfile(casesDir,[caseId '.mat']);

    if isfile(finalPath)
        [okExisting,whyExisting]=checkExistingCase(finalPath,beta,theta);
        if okExisting
            skipped=skipped+1;
            doneCount=doneCount+1;
            logLine(logFile,'SKIP %s idx=%d/%d beta=%.17g theta=%.17g existing complete', ...
                caseId,idx,total,beta,theta);
            writeHeartbeat(hbFile,'idle',caseId,idx,total,doneCount,okRun,skipped,failedCount,toc(sweepTic),0);
            continue;
        end
        stamp=datestr(now,'yyyymmdd_HHMMSSFFF');
        diagPath=fullfile(failedDir,sprintf('%s_corrupt_%s.mat',caseId,stamp));
        try
            [moved,~]=movefile(finalPath,diagPath,'f');
            if ~moved
                copyfile(finalPath,diagPath,'f');
                delete(finalPath);
            end
        catch MEcorrupt
            warning('Task1:SweepCorruptKeep','Could not preserve corrupt case %s: %s',finalPath,MEcorrupt.message);
        end
        logLine(logFile,'CORRUPT %s idx=%d/%d beta=%.17g theta=%.17g reason=%s moved_to=%s', ...
            caseId,idx,total,beta,theta,whyExisting,diagPath);
    end

    caseTic=tic;
    writeHeartbeat(hbFile,'running',caseId,idx,total,doneCount,okRun,skipped,failedCount,toc(sweepTic),0);
    logLine(logFile,'START %s idx=%d/%d beta=%.17g theta=%.17g',caseId,idx,total,beta,theta);
    wall_s=NaN;
    try
        in=buildCaseInput(model,beta,theta,hasDropA,hasDropB);
        r=sim(in);
        wall_s=double(toc(caseTic));

        errMsg='';
        try
            errMsg=r.ErrorMessage;
        catch
            errMsg='';
        end
        if ~isempty(errMsg)
            error('Task1:SweepSimError','Simulink returned an error message: %s',char(errMsg));
        end

        traceA=getSimTrace(r,'task1TraceA');
        traceB=getSimTrace(r,'task1TraceB');
        a=rowsFromTrace(traceA,'A');
        b=rowsFromTrace(traceB,'B');

        why=traceTrustProblem(a,b);
        if ~isempty(why)
            error('Task1:SweepTraceInvalid','%s',why);
        end
        [outValid,outInfo]=classifyOutcome(a,b);
        if ~outValid
            error('Task1:SweepStopCause', ...
                'Stop at t=%.3f lacks finish/collision/30s/data-fault evidence (x_A=%.3f x_B=%.3f).', ...
                outInfo.tEnd,a(end,2),b(end,2));
        end

        saveCaseAtomic(casesDir,caseId,a,b,beta,theta,wall_s);
        okRun=okRun+1;
        logLine(logFile,['OK %s idx=%d/%d beta=%.17g theta=%.17g wall_s=%.3f ' ...
            'stop=%s collision=%d both250=%d b_completed=%d b_overdue=%d t_end=%.3f samples=%d'], ...
            caseId,idx,total,beta,theta,wall_s,outInfo.stopReason,outInfo.collision, ...
            outInfo.bothReached250,outInfo.bCompleted,outInfo.bOverdue,outInfo.tEnd,outInfo.samples);
    catch ME
        if isnan(wall_s), wall_s=double(toc(caseTic)); end
        failedCount=failedCount+1;
        failedPath=fullfile(failedDir,[caseId '.txt']);
        try
            writeFailure(failedPath,caseId,beta,theta,ME,wall_s,expDir);
        catch MEwrite
            warning('Task1:SweepFailureRecord','Could not write failure record %s: %s',failedPath,MEwrite.message);
        end
        logLine(logFile,'FAIL %s idx=%d/%d beta=%.17g theta=%.17g wall_s=%.3f id=%s msg=%s record=%s', ...
            caseId,idx,total,beta,theta,wall_s,ME.identifier,oneLine(ME.message),failedPath);
    end

    doneCount=doneCount+1;
    writeHeartbeat(hbFile,'idle',caseId,idx,total,doneCount,okRun,skipped,failedCount, ...
        toc(sweepTic),double(toc(caseTic)));
end

writeHeartbeat(hbFile,'finished','',total,total,doneCount,okRun,skipped,failedCount,toc(sweepTic),0);
logLine(logFile,'SWEEP_END total=%d ok=%d skipped=%d failed=%d elapsed_s=%.1f', ...
    total,okRun,skipped,failedCount,toc(sweepTic));
fprintf('TASK1_SWEEP_DONE total=%d ok=%d skipped=%d failed=%d outDir=%s\n', ...
    total,okRun,skipped,failedCount,outDir);
if failedCount>0
    error('Task1:SweepFailures', ...
        '%d case(s) failed; completed cases kept in %s for resume. See %s.', ...
        failedCount,casesDir,failedDir);
end
end

function in=buildCaseInput(model,beta,theta,hasDropA,hasDropB)
in=Simulink.SimulationInput(model);
in=in.setModelParameter('SimulationMode','normal');
in=in.setModelParameter('StopTime','30');
in=in.setBlockParameter([model '/CarA/Strategy_Value'],'Value',sprintf('%.17g',beta));
in=in.setBlockParameter([model '/CarB/Strategy_Value'],'Value',sprintf('%.17g',theta));
in=in.setBlockParameter([model '/CarA/Diagnostic_Time'],'Value','-1');
in=in.setBlockParameter([model '/CarB/Diagnostic_Time'],'Value','-1');
in=in.setBlockParameter([model '/CarA/Diagnostic_Magnitude'],'Value','0');
in=in.setBlockParameter([model '/CarB/Diagnostic_Magnitude'],'Value','0');
if hasDropA
    in=in.setBlockParameter([model '/CarA/Packet_Drop_From_Test'],'Value','-1');
end
if hasDropB
    in=in.setBlockParameter([model '/CarB/Packet_Drop_From_Test'],'Value','-1');
end
end

function tr=getSimTrace(r,name)
try
    tr=r.(name);
catch
    error('Task1:SweepTraceMissing','Simulation output has no %s.',name);
end
if isempty(tr)
    error('Task1:SweepTraceMissing','Simulation output %s is empty.',name);
end
end

function v=rowsFromTrace(trace,label)
if isa(trace,'timeseries')
    t=trace.Time(:);
    raw=squeeze(trace.Data);
elseif isstruct(trace) && isfield(trace,'Time') && isfield(trace,'Data')
    t=trace.Time(:);
    raw=squeeze(trace.Data);
else
    error('Task1:SweepLogShape','%s trace is not a timeseries with Time/Data.',label);
end
if size(raw,1)==numel(t) && size(raw,2)==38
    v=raw;
elseif size(raw,1)==38 && size(raw,2)==numel(t)
    v=raw.';
else
    error('Task1:SweepLogShape','%s expected 38 trace fields, got %s for %d samples.', ...
        label,mat2str(size(raw)),numel(t));
end
v=double(v);
if ~all(abs(v(:,1)-t)<1e-7)
    error('Task1:SweepLogTime','%s trace data and sample times disagree.',label);
end
end

function why=traceTrustProblem(a,b)
% 返回空串表示 trace 可信；否则返回联仿异常原因（不得冒充策略结果）。
why='';
if ~(isa(a,'double') && isa(b,'double'))
    why='trace arrays are not double.';
    return;
end
if ndims(a)~=2 || ndims(b)~=2 || size(a,2)~=38 || size(b,2)~=38
    why=sprintf('expected N x 38 traces, got %s and %s.',mat2str(size(a)),mat2str(size(b)));
    return;
end
N=size(a,1);
if N<1 || size(b,1)~=N
    why=sprintf('sample counts differ or empty: %d vs %d.',N,size(b,1));
    return;
end
t=a(:,1);
if any(~isfinite(t)) || any(~isfinite(b(:,1)))
    why='non-finite sample time.';
    return;
end
if max(abs(t-b(:,1)))>1e-7
    why=sprintf('A/B sample times differ by %.6g s.',max(abs(t-b(:,1))));
    return;
end
if t(1)<-1e-9 || t(end)>30+1e-6
    why=sprintf('time outside [0,30]: %.6g..%.6g.',t(1),t(end));
    return;
end
if N>=2
    dt=diff(t);
    if any(dt<=0)
        why='sample time is not strictly increasing.';
        return;
    end
    if any(abs(dt-0.05)>1e-6)
        why=sprintf('sample step deviates from 0.05 s (min %.6g max %.6g).',min(dt),max(dt));
        return;
    end
end
req=[1:7,16:38];
if any(any(~isfinite(a(:,req)))) || any(any(~isfinite(b(:,req))))
    why='required trace columns contain non-finite values.';
    return;
end
if any(~ismember(a(:,16),[0 1])) || any(~ismember(a(:,17),[0 1])) || ...
        any(~ismember(b(:,16),[0 1])) || any(~ismember(b(:,17),[0 1]))
    why='peerValid/active columns are not binary.';
    return;
end
va=a(:,16)>0.5; vb=b(:,16)>0.5;
aa=a(:,17)>0.5; ab=b(:,17)>0.5;
if any(va) && any(any(~isfinite(a(va,8:13))))
    why='A peer fields non-finite on valid rows.';
    return;
end
if any(vb) && any(any(~isfinite(b(vb,8:13))))
    why='B peer fields non-finite on valid rows.';
    return;
end
if ~any(aa) || ~any(ab)
    why='no active samples (startup data never became valid).';
    return;
end
if any(aa~=ab)
    why='A/B active flags are not aligned.';
    return;
end
firstAct=find(aa,1,'first');
if any(~aa(firstAct:end))
    kBad=find(~aa(firstAct:end),1,'first')+firstAct-1;
    why=sprintf('active flag dropped at t=%.3f (data fault stop).',t(kBad));
    return;
end
badLate=find(t>=0.40-1e-9 & ~aa,1,'first');
if ~isempty(badLate)
    why=sprintf('data invalid at t=%.3f (>=0.40 s startup/link fault).',t(badLate));
    return;
end
if any(~va(aa)) || any(~vb(ab))
    why='peerValid is false on an active row.';
    return;
end
txA=a(aa,14); txB=b(ab,14); rxA=a(va,15); rxB=b(vb,15);
seqAll=[txA;txB;rxA;rxB];
if any(~isfinite(seqAll)) || any(abs(seqAll-round(seqAll))>1e-9) || any(seqAll<0)
    why='invalid sequence numbers.';
    return;
end
if any(diff(txA)<0) || any(diff(txB)<0) || any(diff(rxA)<0) || any(diff(rxB)<0)
    why='sequence numbers are not monotonic.';
    return;
end
if numel(unique(txA))~=numel(txA) || numel(unique(txB))~=numel(txB)
    why='duplicate transmitted sequence numbers on active rows.';
    return;
end

% 报文逐字段匹配与单向延迟非负（与单组报告口径一致）。
maxSeq=max(seqAll);
if maxSeq>1e6
    why='sequence number out of range.';
    return;
end
lookupA=zeros(1,maxSeq+2);
lookupB=zeros(1,maxSeq+2);
for i=1:N
    s=a(i,14);
    if isfinite(s)
        si=round(s)+1;
        if si>=1 && si<=numel(lookupA) && lookupA(si)==0, lookupA(si)=i; end
    end
    s=b(i,14);
    if isfinite(s)
        si=round(s)+1;
        if si>=1 && si<=numel(lookupB) && lookupB(si)==0, lookupB(si)=i; end
    end
end
jv=find(vb);
for k=1:numel(jv)
    j=jv(k);
    si=round(b(j,15))+1;
    if si<1 || si>numel(lookupA) || lookupA(si)==0
        why=sprintf('A->B source sequence %g missing at t=%.3f.',b(j,15),t(j));
        return;
    end
    i=lookupA(si);
    if t(j)-t(i)<-1e-9
        why=sprintf('A->B negative latency at t=%.3f.',t(j));
        return;
    end
    err=max(abs(b(j,8:13)-a(i,2:7)));
    if err>1e-4
        why=sprintf('A->B peer state mismatch %.3g at t=%.3f.',err,t(j));
        return;
    end
end
iv=find(va);
for k=1:numel(iv)
    j=iv(k);
    si=round(a(j,15))+1;
    if si<1 || si>numel(lookupB) || lookupB(si)==0
        why=sprintf('B->A source sequence %g missing at t=%.3f.',a(j,15),t(j));
        return;
    end
    i=lookupB(si);
    if t(j)-t(i)<-1e-9
        why=sprintf('B->A negative latency at t=%.3f.',t(j));
        return;
    end
    err=max(abs(a(j,8:13)-b(i,2:7)));
    if err>1e-4
        why=sprintf('B->A peer state mismatch %.3g at t=%.3f.',err,t(j));
        return;
    end
end

% 写入命令与 PreScan 实际回读逐拍一致性（同 task1_verify_single 口径）。
writtenA=[a(:,25),a(:,26)+3.75,a(:,28),a(:,33)];
writtenB=[b(:,25)+20,b(:,26),b(:,28),b(:,33)];
actualA=[a(:,2:3),a(:,36:37)];
actualB=[b(:,2:3),b(:,36:37)];
errA=max(abs(actualA-writtenA),[],1);
errB=max(abs(actualB-writtenB),[],1);
if any(errA>1e-5) || any(errB>1e-5)
    why=sprintf('write/read mismatch A=%s B=%s.',mat2str(errA,4),mat2str(errB,4));
    return;
end
if any(a(:,38)~=0) || any(b(:,38)~=0)
    why='perturbation flag is nonzero in an unperturbed sweep case.';
    return;
end
if any(abs(a(:,24)-round(a(:,24)))>1e-9) || any(a(:,24)<0) || any(a(:,24)>3) || ...
        any(abs(b(:,24)-round(b(:,24)))>1e-9) || any(b(:,24)<0) || any(b(:,24)>3)
    why='invalid B mode value in trace.';
    return;
end
end

function [valid,info]=classifyOutcome(a,b)
% 策略异常（碰撞、超期、未到 250 m）都是有效结果；只有无证据的提前停止才不可信。
t=a(:,1);
tEnd=t(end);
N=size(a,1);
collision=false;
for k=1:N
    if rectOverlap(a(k,2),a(k,3),a(k,37),b(k,2),b(k,3),b(k,37))
        collision=true;
        break;
    end
end
bothReached=a(end,2)>=250 && b(end,2)>=250;
modeB=b(:,24);
bCompleted=any(modeB==1);
bOverdue=any(modeB==2 | modeB==3);
if collision
    stopReason='collision';
    valid=true;
elseif bothReached
    stopReason='finish';
    valid=true;
elseif tEnd>=30-1e-6
    stopReason='timeout_30s';
    valid=true;
else
    stopReason='unexplained_early_stop';
    valid=false;
end
info=struct('stopReason',stopReason,'collision',double(collision), ...
    'bothReached250',double(bothReached),'bCompleted',double(bCompleted), ...
    'bOverdue',double(bOverdue),'tEnd',tEnd,'samples',N);
end

function yes=rectOverlap(xa,ya,ha,xb,yb,hb)
% 与 task1_logic/task1_rect_overlap.m 相同的带朝向矩形分离轴判定。
longA=[cos(ha);sin(ha)];
latA=[-sin(ha);cos(ha)];
longB=[cos(hb);sin(hb)];
latB=[-sin(hb);cos(hb)];
axes=[longA latA longB latB];
d=[xb-xa;yb-ya];
yes=true;
for k=1:4
    n=axes(:,k);
    extent=2.4*(abs(n'*longA)+abs(n'*longB))+0.9*(abs(n'*latA)+abs(n'*latB));
    if abs(n'*d)>extent+1e-10
        yes=false;
        return;
    end
end
end

function [ok,why]=checkExistingCase(path,beta,theta)
ok=false;
why='';
try
    S=load(path);
catch ME
    why=['unreadable MAT: ' ME.message];
    return;
end
req={'a','b','beta','theta','wall_s'};
fn=fieldnames(S);
for k=1:numel(req)
    if ~isfield(S,req{k})
        why=['missing variable ' req{k}];
        return;
    end
end
extra=setdiff(fn,req);
if ~isempty(extra)
    why=['unexpected variables: ' strjoin(extra,',')];
    return;
end
if ~isa(S.beta,'double') || ~isscalar(S.beta) || ~isfinite(S.beta) || abs(S.beta-beta)>1e-12
    why='beta mismatch or invalid.';
    return;
end
if ~isa(S.theta,'double') || ~isscalar(S.theta) || ~isfinite(S.theta) || abs(S.theta-theta)>1e-12
    why='theta mismatch or invalid.';
    return;
end
if ~isa(S.wall_s,'double') || ~isscalar(S.wall_s) || ~isfinite(S.wall_s) || S.wall_s<0
    why='wall_s invalid.';
    return;
end
if ~isa(S.a,'double') || ~isa(S.b,'double')
    why='a/b are not double.';
    return;
end
why=traceTrustProblem(S.a,S.b);
if ~isempty(why)
    return;
end
[valid,~]=classifyOutcome(S.a,S.b);
if ~valid
    why='existing case has an unexplained stop.';
    return;
end
ok=true;
end

function saveCaseAtomic(casesDir,caseId,a,b,beta,theta,wall_s)
finalPath=fullfile(casesDir,[caseId '.mat']);
tmpPath=fullfile(casesDir,sprintf('.%s.tmp.mat',caseId));
try
    save(tmpPath,'a','b','beta','theta','wall_s','-v7');
    [moved,msg]=movefile(tmpPath,finalPath,'f');
    if ~moved
        error('Task1:SweepSave','Cannot move %s to %s: %s',tmpPath,finalPath,msg);
    end
catch ME
    if isfile(tmpPath)
        try
            delete(tmpPath);
        catch
        end
    end
    rethrow(ME);
end
end

function writeFailure(path,caseId,beta,theta,ME,wall_s,expDir)
fid=fopen(path,'wt','n','UTF-8');
if fid==-1
    error('Task1:SweepFailureWrite','Cannot open %s.',path);
end
try
    fprintf(fid,'case_id=%s\n',caseId);
    fprintf(fid,'beta=%.17g\ntheta=%.17g\n',beta,theta);
    fprintf(fid,'time=%s\n',datestr(now,'yyyy-mm-dd HH:MM:SS.FFF'));
    fprintf(fid,'wall_s=%.6f\n',wall_s);
    fprintf(fid,'classification=cosim_anomaly\n');
    fprintf(fid,'expDir=%s\n',expDir);
    fprintf(fid,'error_identifier=%s\n',ME.identifier);
    fprintf(fid,'error_message=%s\n',ME.message);
    fprintf(fid,'error_report:\n%s\n',getReport(ME,'extended','hyperlinks','off'));
catch MEw
    fclose(fid);
    rethrow(MEw);
end
fclose(fid);
end

function logLine(logFile,fmt,varargin)
msg=sprintf(fmt,varargin{:});
fid=fopen(logFile,'at','n','UTF-8');
if fid==-1
    warning('Task1:SweepLog','Cannot open log %s.',logFile);
    return;
end
fprintf(fid,'%s %s\n',datestr(now,'yyyy-mm-dd HH:MM:SS.FFF'),msg);
fclose(fid);
end

function writeHeartbeat(hbFile,state,caseId,idx,total,done,okRun,skipped,failed,elapsed,caseElapsed)
tmp=[hbFile '.tmp'];
fid=fopen(tmp,'wt','n','UTF-8');
if fid==-1
    warning('Task1:SweepHeartbeat','Cannot write heartbeat %s.',hbFile);
    return;
end
try
    fprintf(fid,'timestamp=%s\n',datestr(now,'yyyy-mm-dd HH:MM:SS.FFF'));
    fprintf(fid,'epoch_s=%.3f\n',posixtime(datetime('now')));
    fprintf(fid,'pid=%d\n',feature('getpid'));
    fprintf(fid,'state=%s\n',state);
    fprintf(fid,'case=%s\n',caseId);
    fprintf(fid,'index=%d\n',idx);
    fprintf(fid,'total=%d\n',total);
    fprintf(fid,'done=%d\n',done);
    fprintf(fid,'ok=%d\n',okRun);
    fprintf(fid,'skipped=%d\n',skipped);
    fprintf(fid,'failed=%d\n',failed);
    fprintf(fid,'elapsed_s=%.3f\n',elapsed);
    fprintf(fid,'case_elapsed_s=%.3f\n',caseElapsed);
catch MEhb
    fclose(fid);
    warning('Task1:SweepHeartbeat','Cannot write heartbeat %s: %s',hbFile,MEhb.message);
    return;
end
fclose(fid);
try
    movefile(tmp,hbFile,'f');
catch
    warning('Task1:SweepHeartbeat','Cannot replace heartbeat %s.',hbFile);
end
end

function s=oneLine(s)
s=strrep(char(s),sprintf('\r'),' ');
s=strrep(s,sprintf('\n'),' ');
end

function p=normalizePath(p)
p=strrep(char(p),'\','/');
while numel(p)>1 && p(end)=='/'
    p=p(1:end-1);
end
end
