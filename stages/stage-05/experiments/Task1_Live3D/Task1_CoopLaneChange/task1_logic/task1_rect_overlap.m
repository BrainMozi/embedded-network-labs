function yes = task1_rect_overlap(xa,ya,ha,xb,yb,hb)
%#codegen
% IEEE-double separating-axis test for the agreed rectangular vehicle bodies.
longA=[cos(ha);sin(ha)]; latA=[-sin(ha);cos(ha)];
longB=[cos(hb);sin(hb)]; latB=[-sin(hb);cos(hb)];
axes=[longA latA longB latB];
d=[xb-xa;yb-ya]; yes=true;
for k=1:4
    n=axes(:,k);
    extent=2.4*(abs(n'*longA)+abs(n'*longB))+0.9*(abs(n'*latA)+abs(n'*latB));
    if abs(n'*d)>extent+1e-10, yes=false; return; end
end
end
