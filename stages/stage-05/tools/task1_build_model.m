function task1_build_model(sceneDir,beta,theta)
% Wire the accepted native PreScan actor loop and ideal Simulink packet link.
% Use on a generated, unwired Compilation Sheet, not the accepted model.
if nargin<2, beta=0.65; end
if nargin<3, theta=0.46; end
validateattributes(beta,{'double'},{'scalar','>=',0,'<=',1});
validateattributes(theta,{'double'},{'scalar','>=',0,'<=',1});
model='Task1_CoopLaneChange_cs';
modelFile=fullfile(sceneDir,[model '.slx']);
assert(isfile(modelFile),'Task1:CompilationMissing','Build and Regenerate in PreScan first.');
load_system(modelFile);
loadedPath=strrep(get_param(model,'FileName'),'\','/');
requestedPath=strrep(modelFile,'\','/');
assert(strcmpi(loadedPath,requestedPath),'Task1:WrongModelLoaded','Use the absolute experiment path and close any same-named model first.');
assert(isempty(find_system(model,'SearchDepth',1,'Name','Task1_Trace_A')), 'Task1:AlreadyWired','This model already has task1 wiring; use an unwired generated sheet.');
hasNative=~isempty(find_system(model,'SearchDepth',1,'RegExp','on','Name','^V2X_(Rx|Tx)'));
assert(~hasNative,'Task1:TransportMismatch','Use the accepted scene without native V2X transceivers.');
backup=fullfile(sceneDir,[model '.native-before-wiring.slx.bak']);
if ~isfile(backup), copyfile(modelFile,backup); end
codeRoot=fileparts(fileparts(mfilename('fullpath')));
logicDest=fullfile(sceneDir,'task1_logic');
if ~isfolder(logicDest), mkdir(logicDest); end
for f=dir(fullfile(codeRoot,'task1_logic','*.m'))'
    copyfile(fullfile(f.folder,f.name),fullfile(logicDest,f.name),'f');
end
addpath(logicDest,'-begin');
% Local PreScan deployment; car-to-car packets are carried by Simulink.
set_param([model '/Controller'],'ControllerOptions','''federate_deploy=0''');
set_param(model,'SimulationMode','normal','SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','0.05','StopTime','30','ReturnWorkspaceOutputs','on');
prior=get_param(model,'InitFcn');
if ~contains(prior,'%TASK1_LOGIC_PATH')
    add=sprintf('\n%%TASK1_LOGIC_PATH\naddpath(fullfile(fileparts(get_param(bdroot,''FileName'')),''task1_logic''),''-begin'');');
    set_param(model,'InitFcn',[prior add]);
end

wireCar(model,'CarA',1,beta);
wireCar(model,'CarB',2,theta);
% Deliberately named ideal packet channel, not a PreScan V2X emulation claim.
add_block('simulink/Discrete/Unit Delay',[model '/Ideal_V2V_A_to_B'], ...
    'SampleTime','0.05','InitialCondition','zeros(12,1)','Position',[1000 615 1090 645]);
add_block('simulink/Discrete/Unit Delay',[model '/Ideal_V2V_B_to_A'], ...
    'SampleTime','0.05','InitialCondition','zeros(12,1)','Position',[1000 390 1090 420]);
connect(model,'CarA',2,'Ideal_V2V_A_to_B',1);
connect(model,'Ideal_V2V_A_to_B',1,'CarB',2);
connect(model,'CarB',2,'Ideal_V2V_B_to_A',1);
connect(model,'Ideal_V2V_B_to_A',1,'CarA',2);
for k=1:2
    letters='AB'; side=letters(k); car=['Car' side];
    ensure(model,['SELF_' car],1,car,1);
    ensure(model,car,1,['STATE_' car '_bus'],1);
    ensure([model '/SELF_' car],'Sensor',1,['SELF_' car],1);
    ensure([model '/STATE_' car '_bus'],['STATE_' car '_bus'],1,'Actuator',1);
    assertInput(model,car,1,['SELF_' car],1);
    assertInput(model,['STATE_' car '_bus'],1,car,1);
    if k==1, rx='Ideal_V2V_B_to_A'; tx='Ideal_V2V_A_to_B';
    else, rx='Ideal_V2V_A_to_B'; tx='Ideal_V2V_B_to_A'; end
    assertInput(model,car,2,rx,1); assertInput(model,tx,1,car,2);
    tows=add_block('simulink/Sinks/To Workspace',[model '/Task1_Trace_' side], ...
        'VariableName',['task1Trace' side],'SaveFormat','Timeseries','Position',[1330 310+205*k 1470 335+205*k]);
    connect(model,car,3,get_param(tows,'Name'),1);
end
add_block('simulink/Logic and Bit Operations/Logical Operator',[model '/Either_Data_Fault'], ...
    'Operator','OR','Inputs','2','Position',[1320 870 1385 940]);
add_block('simulink/Sinks/Stop Simulation',[model '/Stop_On_Missing_Real_Data'], 'Position',[1455 890 1525 925]);
connect(model,'CarA',4,'Either_Data_Fault',1); connect(model,'CarB',4,'Either_Data_Fault',2);
connect(model,'Either_Data_Fault',1,'Stop_On_Missing_Real_Data',1);
task1_finish_gate(model);
save_system(model);
open_system(model);
fprintf('TASK1_WIRED: native PreScan Self/state; ideal Simulink packet transport.\n');
end

function wireCar(model,car,role,strategy)
parent=[model '/' car];
dyn=[parent '/Dynamics_Empty'];
assert(strcmp(get_param([dyn '/MuxState'],'positioningmode'),'on'),'Task1:PositionMode','Native positioning mode must be on.');
mux=get_param([dyn '/MuxState'],'PortHandles');
for j=1:9
    oldLine=get_param(mux.Inport(j),'Line');
    if oldLine~=-1, delete_line(oldLine); end
    ground=[dyn '/Ground_' num2str(j)];
    if getSimulinkBlockHandle(ground)~=-1, delete_block(ground); end
end
ensure(dyn,'MuxState',1,'State',1);
ensure(parent,['SELF_' car],1,'SELF_Demux',1);
ensure(parent,'Dynamics_Empty',1,['STATE_' car],1);
ensure(parent,['STATE_' car],1,['STATE_' car '_rc'],1);
ensure(parent,['STATE_' car '_rc'],1,['STATE_' car '_bus'],1);
add_block('simulink/Sources/In1',[dyn '/Online_State_9'],'PortDimensions','9','Position',[230 110 260 128]);
add_block('simulink/Signal Routing/Demux',[dyn '/Position_Velocity_Angles'],'Outputs','9','Position',[320 25 330 243]);
connect(dyn,'Online_State_9',1,'Position_Velocity_Angles',1);
for j=1:9, connect(dyn,'Position_Velocity_Angles',j,'MuxState',j); end

add_block('simulink/Sources/Digital Clock',[parent '/Sample_Time_20_Hz'], ...
    'SampleTime','0.05','Position',[350 380 440 411]);
chart(parent,'Measured_Self', ...
    'function [s,ok] = f(x,y,speed,yawDeg,t,role)\n[s,ok] = task1_read_self(x,y,speed,yawDeg,t,role);\nend', ...
    [570 335 750 475]);
param(parent,'Vehicle_Role',num2str(role),[365 432 440 458]);
param(parent,'Strategy_Value',sprintf('%.17g',strategy),[815 590 880 615]);
param(parent,'Diagnostic_Time','-1',[815 625 880 650]);
param(parent,'Diagnostic_Magnitude','0',[815 660 880 685]);
for j=1:4
    from=[1 2 10 6];
    connect(parent,'SELF_Demux',from(j),'Measured_Self',j);
end
connect(parent,'Sample_Time_20_Hz',1,'Measured_Self',5);
connect(parent,'Vehicle_Role',1,'Measured_Self',6);

chart(parent,'V2X_Encode_Observed_State', ...
    'function [fields,ids,seq] = f(s,ok,t,role,intent)\n[fields,ids,seq] = task1_pack(s,ok,t,role,intent);\nend', ...
    [570 540 750 695]);
connect(parent,'Measured_Self',1,'V2X_Encode_Observed_State',1);
connect(parent,'Measured_Self',2,'V2X_Encode_Observed_State',2);
connect(parent,'Sample_Time_20_Hz',1,'V2X_Encode_Observed_State',3);
connect(parent,'Vehicle_Role',1,'V2X_Encode_Observed_State',4);
add_block('simulink/Discrete/Unit Delay',[parent '/Previous_Intent'],'SampleTime','0.05','InitialCondition','0','Position',[1010 730 1070 765]);
connect(parent,'Previous_Intent',1,'V2X_Encode_Observed_State',5);
chart(parent,'Assemble_Ideal_V2V_Packet', ...
    'function packet=f(fields,ids)\npacket=[fields;double(ids)];\nend', [840 500 1005 555]);
connect(parent,'V2X_Encode_Observed_State',1,'Assemble_Ideal_V2V_Packet',1);
connect(parent,'V2X_Encode_Observed_State',2,'Assemble_Ideal_V2V_Packet',2);
add_block('simulink/Sinks/Out1',[parent '/Ideal_V2V_Tx_Packet'],'Port','2','Position',[1060 505 1100 530]);
add_block('simulink/Sources/In1',[parent '/Ideal_V2V_Rx_Packet'],'Port','2','PortDimensions','12','Position',[370 815 420 840]);
connect(parent,'Assemble_Ideal_V2V_Packet',1,'Ideal_V2V_Tx_Packet',1);
chart(parent,'V2X_Decode_Peer_State', ...
    'function [peer,valid,seq] = f(rx,t,role)\n[peer,valid,seq] = task1_decode_ideal(rx,t,role);\nend', ...
    [570 805 750 910]);
connect(parent,'Ideal_V2V_Rx_Packet',1,'V2X_Decode_Peer_State',1);
connect(parent,'Sample_Time_20_Hz',1,'V2X_Decode_Peer_State',2);
connect(parent,'Vehicle_Role',1,'V2X_Decode_Peer_State',3);
chart(parent,'Online_Planning_and_Dynamics', ...
    ['function [command,diag,intent,fault] = f(self,peer,ok,peerOk,t,role,strategy,ptest,pmag)\n' ...
     '[command,diag,intent,fault] = task1_online(self,peer,ok,peerOk,t,role,strategy,ptest,pmag);\nend'], ...
    [1110 425 1400 665]);
inputs={'Measured_Self',1;'V2X_Decode_Peer_State',1;'Measured_Self',2; ...
        'V2X_Decode_Peer_State',2;'Sample_Time_20_Hz',1;'Vehicle_Role',1;'Strategy_Value',1; ...
        'Diagnostic_Time',1;'Diagnostic_Magnitude',1};
for j=1:size(inputs,1), connect(parent,inputs{j,1},inputs{j,2},'Online_Planning_and_Dynamics',j); end
connect(parent,'Online_Planning_and_Dynamics',3,'Previous_Intent',1);
ini=24; if role==2, ini=19; end
add_block('simulink/Discrete/Unit Delay',[parent '/Actuator_State_at_Next_Tick'],'SampleTime','0.05', ...
    'InitialCondition',sprintf('[0;0;0;%g;0;0;0;0;0]',ini),'Position',[1480 500 1570 545]);
connect(parent,'Online_Planning_and_Dynamics',1,'Actuator_State_at_Next_Tick',1);
connect(parent,'Actuator_State_at_Next_Tick',1,'Dynamics_Empty',1);

chart(parent,'Evidence_From_Actual_Readback', ...
    ['function trace = f(t,self,peer,txseq,rxseq,valid,diag,cmd,x,y,speed,yaw)\n' ...
     'trace = [t;self;peer;txseq;rxseq;double(valid);diag(1:8);cmd;x;y;speed;yaw*pi/180;diag(9)];\nend'], ...
    [1510 675 1740 940]);
list={'Sample_Time_20_Hz',1;'Measured_Self',1;'V2X_Decode_Peer_State',1; ...
      'V2X_Encode_Observed_State',3;'V2X_Decode_Peer_State',3;'V2X_Decode_Peer_State',2; ...
      'Online_Planning_and_Dynamics',2;'Actuator_State_at_Next_Tick',1; ...
      'SELF_Demux',1;'SELF_Demux',2;'SELF_Demux',10;'SELF_Demux',6};
for j=1:size(list,1), connect(parent,list{j,1},list{j,2},'Evidence_From_Actual_Readback',j); end
add_block('simulink/Sinks/Out1',[parent '/Measured_Trace'],'Port','3','Position',[1810 815 1855 840]);
add_block('simulink/Sinks/Out1',[parent '/Connection_Fault'],'Port','4','Position',[1810 875 1855 900]);
connect(parent,'Evidence_From_Actual_Readback',1,'Measured_Trace',1);
connect(parent,'Online_Planning_and_Dynamics',4,'Connection_Fault',1);
end

function param(parent,name,val,pos)
add_block('simulink/Sources/Constant',[parent '/' name],'Value',val,'Position',pos);
end

function chart(parent,name,source,pos)
path=[parent '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',pos);
r=sfroot;
block=r.find('-isa','Stateflow.EMChart','Path',path);
assert(isscalar(block),'Task1:Chart','Could not identify MATLAB Function %s',path);
block.Script=sprintf(source);
end

function connect(parent,src,sp,dst,dp)
a=get_param([parent '/' src],'PortHandles'); b=get_param([parent '/' dst],'PortHandles');
assert(numel(a.Outport)>=sp && numel(b.Inport)>=dp,'Task1:PortMissing','%s: %s/%d -> %s/%d',parent,src,sp,dst,dp);
add_line(parent,a.Outport(sp),b.Inport(dp),'autorouting','on');
end

function ensure(parent,src,sp,dst,dp)
b=get_param([parent '/' dst],'PortHandles');
assert(numel(b.Inport)>=dp,'Task1:NativePortMissing','Expected %s/%d',dst,dp);
if get_param(b.Inport(dp),'Line')==-1
    connect(parent,src,sp,dst,dp);
else
    assertInput(parent,dst,dp,src,sp);
end
end

function assertInput(parent,dst,dp,src,sp)
a=get_param([parent '/' src],'PortHandles'); b=get_param([parent '/' dst],'PortHandles');
assert(numel(a.Outport)>=sp && numel(b.Inport)>=dp,'Task1:NativePortMissing','Missing native %s or %s',src,dst);
line=get_param(b.Inport(dp),'Line');
assert(line~=-1 && get_param(line,'SrcPortHandle')==a.Outport(sp),'Task1:NativeLink','Unexpected native link %s -> %s',src,dst);
end
