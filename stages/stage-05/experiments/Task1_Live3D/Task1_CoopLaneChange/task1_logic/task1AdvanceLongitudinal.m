function [xNext, vNext, aEnd, targetReached] = task1AdvanceLongitudinal(x, v, aCmd, vTarget)
%TASK1ADVANCELONGITUDINAL 固定 0.05 s 步长的纵向分段恒加速度推进。
%   x, v     : 当前纵向位置、速度。
%   aCmd     : 本拍纵向加速度指令（已限幅）。
%   vTarget  : 本拍目标速度（>= 0）。
%   xNext, vNext : 步末位置、速度。
%   aEnd     : 步末实际纵向加速度；若步内到达目标速度，余下时间保持速度，aEnd=0。
%   targetReached : 步内（含恰在步末）到达目标速度时为 1，否则为 0。
%
%   规则：按分段恒加速度推进；到达目标速度后余下时间保持该速度，
%   不越过目标、不倒车。

dt = 0.05;
tol = 1e-12;

dv = vTarget - v;

% 已在目标速度，或指令不指向目标速度：保持当前速度，不越过目标。
if dv == 0 || aCmd == 0 || aCmd * dv <= 0
    xNext = x + v * dt;
    vNext = v;
    aEnd = 0;
    targetReached = 0;
    return;
end

tHit = dv / aCmd;  % 指令与 dv 同号，tHit > 0

if tHit <= dt + tol
    tAcc = min(max(tHit, 0.0), dt);
    % 先恒加速度到目标速度，再以目标速度走完余下步长。
    xNext = x + v * tAcc + 0.5 * aCmd * tAcc^2 + vTarget * (dt - tAcc);
    vNext = vTarget;
    aEnd = 0;
    targetReached = 1;
else
    xNext = x + v * dt + 0.5 * aCmd * dt^2;
    vNext = v + aCmd * dt;
    aEnd = aCmd;
    targetReached = 0;
end
end
