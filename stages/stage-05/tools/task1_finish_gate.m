function task1_finish_gate(model)
% Terminate after both measured vehicle centers pass 250 m, on measured
% collision, or on the separately wired data fault. Plotting is not feedback.
for k=1:2
    cars={'CarA','CarB'}; parent=[model '/' cars{k}];
    demux=get_param([parent '/SELF_Demux'],'PortHandles');
    for j=[3 4 5 7 8 9 11 12]
        if get_param(demux.Outport(j),'Line')==-1
            name=sprintf('Unused_Native_Self_%d',j);
            add_block('simulink/Sinks/Terminator',[parent '/' name], ...
                'Position',[510 330+24*j 530 345+24*j]);
            h=get_param([parent '/' name],'PortHandles');
            add_line(parent,demux.Outport(j),h.Inport(1),'autorouting','on');
        end
    end
    gate=[parent '/Packet_Drop_From_Test'];
    if getSimulinkBlockHandle(gate)==-1
        add_block('simulink/Sources/Constant',gate,'Value','-1','Position',[350 710 440 735]);
        fn=[parent '/V2X_Encode_Observed_State'];
        sf=sfroot; f=sf.find('-isa','Stateflow.EMChart','Path',fn);
        f.Script=sprintf(['function [fields,ids,seq] = f(s,ok,t,role,intent,dropFrom)\n' ...
           '[fields,ids,seq] = task1_pack(s,ok && (dropFrom < 0 || t < dropFrom),t,role,intent);\nend']);
        a=get_param(gate,'PortHandles'); b=get_param(fn,'PortHandles');
        add_line(parent,a.Outport(1),b.Inport(6),'autorouting','on');
    end
end
name='Measured_End_Conditions'; path=[model '/' name];
if getSimulinkBlockHandle(path)~=-1, return; end
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',[1120 990 1310 1100]);
sf=sfroot; fn=sf.find('-isa','Stateflow.EMChart','Path',path);
fn.Script=sprintf(['function done=f(a,b)\n' ...
   'done = ((a(2)>=250)&&(b(2)>=250)) || task1_rect_overlap(a(2),a(3),a(37),b(2),b(3),b(37));\nend']);
set_param([model '/Either_Data_Fault'],'Inputs','3');
port=get_param(path,'PortHandles');
A=get_param([model '/CarA'],'PortHandles'); B=get_param([model '/CarB'],'PortHandles');
D=get_param([model '/Either_Data_Fault'],'PortHandles');
add_line(model,A.Outport(3),port.Inport(1),'autorouting','on');
add_line(model,B.Outport(3),port.Inport(2),'autorouting','on');
add_line(model,port.Outport(1),D.Inport(3),'autorouting','on');
set_param([model '/Stop_On_Missing_Real_Data'],'Name','Stop_On_Measured_Event_or_Data_Fault');
end
