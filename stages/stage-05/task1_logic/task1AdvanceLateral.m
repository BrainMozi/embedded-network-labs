function [yNext, vyNext, ayEnd, capHold] = task1AdvanceLateral(y, vy, ayCmd)
%TASK1ADVANCELATERAL 固定 0.05 s 步长的横向分段恒加速度推进。
%   y, vy   : 当前横向位置、横向速度。
%   ayCmd   : 本拍横向加速度指令（已限幅）。
%   yNext, vyNext : 步末横向位置、速度。
%   ayEnd   : 步末实际横向加速度；若步内达到横向速度上限并保持，ayEnd=0。
%   capHold : 步内触发横向速度上限保持时为 1，否则为 0。
%
%   规则：按加速度积分；达到横向速度上限（绝对值 1.5 m/s）后，
%   本步余下时间不再向超限方向加速。反方向减速不受该上限阻断。

dt = 0.05;
vyMax = 1.5;
tol = 1e-12;

if ayCmd == 0
    yNext = y + vy * dt;
    vyNext = vy;
    ayEnd = 0;
    capHold = 0;
    return;
end

s = sign(ayCmd);
vCap = s * vyMax;

% 已经在上限且指令仍向外：本步不再向超限方向加速。
if vy * s >= vyMax
    yNext = y + vy * dt;
    vyNext = vy;
    ayEnd = 0;
    capHold = 1;
    return;
end

tCap = (vCap - vy) / ayCmd;  % 在 vy*s < vyMax 且 ayCmd 同向时为正

if tCap <= dt + tol
    tAcc = min(max(tCap, 0.0), dt);
    % 先恒加速度到上限，再以该上限速度走完余下步长。
    yNext = y + vy * tAcc + 0.5 * ayCmd * tAcc^2 + vCap * (dt - tAcc);
    vyNext = vCap;
    ayEnd = 0;
    capHold = 1;
else
    yNext = y + vy * dt + 0.5 * ayCmd * dt^2;
    vyNext = vy + ayCmd * dt;
    ayEnd = ayCmd;
    capHold = 0;
end
end
