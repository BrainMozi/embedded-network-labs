function [command,diag,intent,fault] = task1_online(self,peer,ok,peerOk,t,role,strategy,ptest,pmag)
%#codegen
% Advance from actual own readback and the native V2X peer frame.
persistent m activeEver
if isempty(m), m=0.0; activeEver=false; end
isB=role==2;
x0=0; y0=3.75; v0=24;
if isB, x0=20; y0=0; v0=19; end
command=[0;0;0;v0;0;0;0;0;0];
diag=zeros(9,1); diag(4)=v0; diag(5)=y0; intent=0.0;
active=ok && peerOk && t>=0.10-1e-9;
fault=(activeEver||t>=0.40-1e-9) && ~active;
if ~active, return; end
activeEver=true; diag(1)=1;
if isB
    m=task1ModeUpdate(self,m);
    [state,~,ctrl,info]=task1B(self,peer,strategy,m);
    diag(6)=info.R; diag(7)=info.P; diag(8)=m;
    intent=info.decisionTargetLane;
else
    [state,ctrl]=task1A(self,peer,strategy);
    % B's decision risk is the single authoritative metric; A does not
    % publish a separately time-shifted estimate into the experiment score.
end
diag(2:5)=ctrl;
if ptest>=0 && abs(t-ptest)<0.025 && abs(pmag)>0
    state(3)=max(0,state(3)+pmag);
    diag(9)=1;
end
heading=atan2(state(4),state(3));
% Generated MuxState Positioning Mode expects position and angles relative
% to the initial actor pose. Velocity is expressed in the body frame.
command=[state(1)-x0;state(2)-y0;0;hypot(state(3),state(4));0;0;0;0;heading];
end
