function [self,ok] = task1_read_self(x,y,speed,yawDeg,t,role)
%#codegen
% PreScan SELF_Demux returns global position, speed and Euler yaw in degrees.
% Actual acceleration is the difference between consecutive readback speeds.
persistent prevV prevT prevA
if isempty(prevT)
    v0=24; if role==2, v0=19; end
    prevV=[v0;0]; prevT=-0.05; prevA=zeros(2,1);
end
yaw=yawDeg*pi/180;
v=[speed*cos(yaw);speed*sin(yaw)];
ok=isfinite(x)&&isfinite(y)&&isfinite(speed)&&isfinite(yaw)&&speed>=0&&speed<=40&&x>=-10&&x<=800&&y>=-20&&y<=25;
if ok && t>prevT+1e-9
    if t>=0.05-1e-9
        prevA=(v-prevV)/(t-prevT);
    end
    prevV=v; prevT=t;
end
self=[x;y-1.875;v;prevA];
end
