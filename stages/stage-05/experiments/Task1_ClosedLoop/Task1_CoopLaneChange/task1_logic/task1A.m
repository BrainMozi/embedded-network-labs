function [nextState, cmd, info] = task1A(xA, xB, beta)
%TASK1A 任务一 A 车单拍策略与纵向动力学（固定 0.05 s）。
%   xA, xB : 6x1 列向量 [x; y; vx; vy; ax; ay]，单位 m, m/s, m/s^2。
%            xA 是本车状态，xB 是本拍已观测到的 B 车状态。
%   beta   : A 的避让系数（0..1）。
%   nextState : 6x1，集成后下一拍状态 [x; y; vx; vy; ax; ay]。
%   cmd       : 4x1 [aLongCmd; aLatCmd; vTarget; yTarget]。
%   info      : 固定字段标量结构体，含 R、目标、间距和避让诊断。
%
%   已确认规则：
%   - A 始终在目标车道中心（y=3.75 m），不横移；本函数不横向积分，
%     保持输入 y，输出 vy=0、ay=0，调用方须保持 xA(2)=3.75。
%   - B 车心在 A 前方，且 B 在换道窗口 [20,200] m 或车身占用 A 所在
%     目标车道时启用避让；否则目标为自由巡航 25 m/s。
%   - 避让时 g 为 B 车尾到 A 车头的有符号纵向净距：
%       dref = 4 + 1.0*vB
%       vgap = clip[vB + (g-dref)/2.0, 0, 25]
%       vA*  = (1-beta)*25 + beta*vgap
%   - 纵向加速度指令 clip[(vA*-vA)/0.8, -3.0, +2.0]。
%   - A 只读当前拍已观测的 B 状态，不读取 B 同拍刚生成的命令/意图。
%   - R 由 task1Danger 只按当前状态计算；本函数不做事件连续根判定。

L = 4.8;
W = 1.8;
laneW = 3.75;
laneMid = 1.875;
tol = 1e-12;
yTarget = laneMid + laneW / 2.0;  % 3.75 m

R = task1Danger(xA, xB);

% B 的车心位置与车身横向占用判断。
bAhead = xB(1) > xA(1);
bInWindow = (xB(1) >= 20) && (xB(1) <= 200);
bOccupiesALane = (xB(2) + W / 2.0 > laneMid + tol) && ...
                 (xB(2) - W / 2.0 < laneMid + laneW - tol);
avoidActive = bAhead && (bInWindow || bOccupiesALane);

% B 车尾到 A 车头的有符号纵向净距（保留负值）。
g = xB(1) - xA(1) - L;

if avoidActive
    vB = xB(3);
    dref = 4.0 + 1.0 * vB;
    vgap = clipValue(vB + (g - dref) / 2.0, 0.0, 25.0);
    vTarget = (1.0 - beta) * 25.0 + beta * vgap;
else
    dref = 0.0;
    vgap = 0.0;
    vTarget = 25.0;
end

aLongCmd = clipValue((vTarget - xA(3)) / 0.8, -3.0, 2.0);
aLatCmd = 0.0;

[xNext, vxNext, axEnd, targetReached] = ...
    task1AdvanceLongitudinal(xA(1), xA(3), aLongCmd, vTarget);

nextState = [xNext; xA(2); vxNext; 0.0; axEnd; 0.0];
cmd = [aLongCmd; aLatCmd; vTarget; yTarget];

info = struct( ...
    'R', R, ...
    'bAhead', double(bAhead), ...
    'avoidActive', double(avoidActive), ...
    'bInWindow', double(bInWindow), ...
    'bOccupiesALane', double(bOccupiesALane), ...
    'gapSigned', g, ...
    'dref', dref, ...
    'vgap', vgap, ...
    'vTarget', vTarget, ...
    'aLongCmd', aLongCmd, ...
    'aLatCmd', aLatCmd, ...
    'yTarget', yTarget, ...
    'speedTargetReached', targetReached);
end

function y = clipValue(x, lo, hi)
y = min(max(x, lo), hi);
end
