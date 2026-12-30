function [nextState, modeNext, cmd, info] = task1B(xB, xA, theta, mode)
%TASK1B 任务一 B 车单拍策略、mode 更新与纵横向动力学（固定 0.05 s）。
%   xB, xA : 6x1 列向量 [x; y; vx; vy; ax; ay]，单位 m, m/s, m/s^2。
%            xB 是本车状态，xA 是本拍已观测到的 A 车状态。
%   theta  : B 的换道阈值（0..1）。
%   mode   : 0 未完成，1 已完成，2 超期回原道，3 超期稳定目标道。
%   nextState : 6x1，集成后下一拍状态 [x; y; vx; vy; ax; ay]。
%   modeNext  : 不可逆更新后的 mode（0/1/2/3）。
%   cmd       : 4x1 [aLongCmd; aLatCmd; vTarget; yTarget]。
%   info      : 固定字段标量结构体，含 R、阈值决策、撤回、间距和事件诊断。
%
%   已确认规则：
%   - 窗口 [20,200] m 内且未完成：u=(xB-20)/180，P=0.5u+0.5(1-R)；
%     P>theta 选目标车道中心 3.75 m，否则选原车道中心 0 m。
%     P<=theta 时保留当前位置/速度，可撤回，无额外风险门槛。
%   - 窗口前保持原车道；完成后锁定目标车道，不再比较阈值或撤回。
%   - 超期后按截止时车心所在侧永久锁定稳定目标；恰在 y=1.875 m
%     取原车道（mode 2），y>1.875 m 取目标车道（mode 3）。
%   - B 纵向三规则：
%     1) A 在 B 后方、B 在窗口内且未完成：
%        g=B车尾-A车头，dref=4+1.0*vA，
%        vB*=clip[max(20, vA+(dref-g)/2],0,23.5)。
%     2) A 在 B 前方，且本拍横向目标为目标道或车身已占用目标道：
%        g=A车尾-B车头，vB*=clip[vA+(g-(4+1.0*vA))/2,0,20]。
%     3) 其他（含两车心纵向相同）：vB*=20。
%   - B 横向加速度 clip[2.5*(yTarget-y)-3.2*vy,-2,+2]；
%     达到 |vy|=1.5 m/s 后本步余下时间不再向超限方向加速。
%   - 纵向加速度 clip[(vB*-vB)/0.8,-3.0,+1.5]。
%   - 所有决策/动力学使用当前拍状态和当前实际加速度算 R；
%     不使用未来轨迹，不读取 A 的同拍命令。
%   - 连续根（20/200 m、碰撞、标线、250 m 计时）由上层编排处理；
%     本函数给出端点 mode 更新，并报告是否在本步跨过 20/200 m。

L = 4.8;
W = 1.8;
laneW = 3.75;
laneMid = 1.875;
tol = 1e-12;
yOrig = 0.0;
yTargetLane = laneMid + laneW / 2.0;  % 3.75 m

% 唯一实时危险指数，仅用当前状态。
R = task1Danger(xA, xB);

% 先在当前状态点做不可逆 mode 更新，使已到截止/已完成的当拍即用锁定目标。
modeEff = task1ModeUpdate(xB, mode);

inWindow = (xB(1) >= 20) && (xB(1) <= 200);
thresholdActive = (modeEff == 0) && inWindow;

u = 0.0;
P = 0.0;
if thresholdActive
    u = (xB(1) - 20.0) / 180.0;
    P = 0.5 * u + 0.5 * (1.0 - R);
end

% 横向目标与阈值决策。
if modeEff == 1 || modeEff == 3
    yTarget = yTargetLane;
    decisionTargetLane = 1.0;
elseif modeEff == 2
    yTarget = yOrig;
    decisionTargetLane = 0.0;
else
    % modeEff == 0
    if thresholdActive
        if P > theta
            yTarget = yTargetLane;
            decisionTargetLane = 1.0;
        else
            yTarget = yOrig;
            decisionTargetLane = 0.0;
        end
    else
        % 窗口前保持原车道。
        yTarget = yOrig;
        decisionTargetLane = 0.0;
    end
end

% 撤回诊断：窗口内阈值不再选目标道，且当前已有向目标道的位置/速度。
withdraw = double(thresholdActive && (P <= theta) && ...
                  ((xB(2) > 0.0) || (xB(4) > 0.0)));

% 车身是否已占用目标车道（与目标车道横向区间有内部重叠）。
bodyOccupiesTargetLane = (xB(2) + W / 2.0 > laneMid + tol) && ...
                         (xB(2) - W / 2.0 < laneMid + laneW - tol);

% 纵向目标：规则 1 优先，其次规则 2，否则规则 3。
if (modeEff == 0) && inWindow && (xA(1) < xB(1))
    longRule = 1.0;
    g = xB(1) - xA(1) - L;          % B 车尾到 A 车头
    dref = 4.0 + 1.0 * xA(3);
    vTarget = clipValue(max(20.0, xA(3) + (dref - g) / 2.0), 0.0, 23.5);
elseif (xA(1) > xB(1)) && ((yTarget > laneMid) || bodyOccupiesTargetLane)
    longRule = 2.0;
    g = xA(1) - xB(1) - L;          % A 车尾到 B 车头
    dref = 4.0 + 1.0 * xA(3);
    vTarget = clipValue(xA(3) + (g - dref) / 2.0, 0.0, 20.0);
else
    longRule = 3.0;
    g = 0.0;
    dref = 0.0;
    vTarget = 20.0;
end

aLongCmd = clipValue((vTarget - xB(3)) / 0.8, -3.0, 1.5);
aLatCmd = clipValue(2.5 * (yTarget - xB(2)) - 3.2 * xB(4), -2.0, 2.0);

[xNext, vxNext, axEnd, lonTargetReached] = ...
    task1AdvanceLongitudinal(xB(1), xB(3), aLongCmd, vTarget);
[yNext, vyNext, ayEnd, latCapHold] = ...
    task1AdvanceLateral(xB(2), xB(4), aLatCmd);

nextState = [xNext; yNext; vxNext; vyNext; axEnd; ayEnd];
modeNext = task1ModeUpdate(nextState, modeEff);

completedNow = double((mode == 0) && (modeNext == 1));
overdueNow = double((mode == 0) && (modeNext >= 2));
crossedWindowEntry = double((xB(1) < 20) && (xNext >= 20));
crossedCutoff = double((xB(1) < 200) && (xNext >= 200));

cmd = [aLongCmd; aLatCmd; vTarget; yTarget];

info = struct( ...
    'R', R, ...
    'u', u, ...
    'P', P, ...
    'modeEffective', modeEff, ...
    'inWindow', double(inWindow), ...
    'thresholdActive', double(thresholdActive), ...
    'decisionTargetLane', decisionTargetLane, ...
    'withdraw', withdraw, ...
    'bodyOccupiesTargetLane', double(bodyOccupiesTargetLane), ...
    'longRule', longRule, ...
    'gapSigned', g, ...
    'dref', dref, ...
    'vTarget', vTarget, ...
    'aLongCmd', aLongCmd, ...
    'aLatCmd', aLatCmd, ...
    'yTarget', yTarget, ...
    'speedTargetReached', lonTargetReached, ...
    'latCapHold', latCapHold, ...
    'completedNow', completedNow, ...
    'overdueNow', overdueNow, ...
    'crossedWindowEntry', crossedWindowEntry, ...
    'crossedCutoff', crossedCutoff);
end

function y = clipValue(x, lo, hi)
y = min(max(x, lo), hi);
end
