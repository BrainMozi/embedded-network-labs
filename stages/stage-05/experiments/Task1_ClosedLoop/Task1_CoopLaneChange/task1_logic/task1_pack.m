function [continuous,discrete,seq] = task1_pack(state,valid,t,role,intent)
%#codegen
% Native Generic DATA.signal_1..7 and integer fields.
seq=floor(t/0.05+0.5)+1;
continuous=[state;t];
discrete=int32([1001;role;seq;double(valid);intent]);
end
