function [peer,valid,seq] = task1_decode_ideal(rx,t,role)
%#codegen
% Decode one explicitly simulated V2V frame, not a native PreScan V2X bus.
peer=zeros(6,1); valid=false; seq=0;
q=rx(10); age=t-rx(7);
if rx(8)==1001 && rx(9)==3-role && rx(11)==1 && q>0 && ...
        age>=-1e-7 && age<=0.1500001 && all(isfinite(rx(1:6))) && ...
        abs(rx(7)-(q-1)*0.05)<=1e-7
    peer=rx(1:6); seq=q; valid=true;
end
end
