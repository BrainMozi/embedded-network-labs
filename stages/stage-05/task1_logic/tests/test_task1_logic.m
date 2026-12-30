function tests = test_task1_logic
%TEST_TASK1_LOGIC 任务一策略/动力学纯函数单元测试（不启动 Simulink/PreScan）。
%   运行：在 MATLAB 中 runtests('task1_logic/tests/test_task1_logic.m')
%   本测试只调用纯函数，不启动 GUI、不启动命令行仿真、不读写模型/场景。

tests = functiontests(localfunctions);
end

function setupOnce(testCase) %#ok<INUSD>
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'));
end

function testDangerKnownValueAndSymmetry(testCase)
A = state6(0, 3.75, 24, 0, 0, 0);
B = state6(20, 0, 19, 0, 0, 0);

[R, d] = task1Danger(A, B);
verifyEqual(testCase, d.gx, 15.2, 'AbsTol', 1e-12);
verifyEqual(testCase, d.gy, 1.95, 'AbsTol', 1e-12);
verifyEqual(testCase, d.cx, 5.0, 'AbsTol', 1e-12);
verifyEqual(testCase, d.qx, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, d.cy, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, d.qy, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, d.Dx, 12.411074927779067, 'AbsTol', 1e-12);
verifyEqual(testCase, d.Dy, 0.9, 'AbsTol', 1e-12);
verifyEqual(testCase, R, 0.09870719513131446, 'AbsTol', 1e-12);

% 交换 A/B 后，相对位置/速度同时反号，R 不变。
Rswap = task1Danger(B, A);
verifyEqual(testCase, Rswap, R, 'AbsTol', 1e-12);
end

function testDangerProjectionOverlapAndDirection(testCase)
% 纵向投影恰好相接时 gx=0，风险指数中纵向项为 1。
A = state6(0, 3.75, 0, 0, 0, 0);
Btouch = state6(4.8, 3.75, 0, 0, 0, 0);
[Rtouch, dtouch] = task1Danger(A, Btouch);
verifyEqual(testCase, dtouch.gx, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, dtouch.gy, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, Rtouch, 1.0, 'AbsTol', 1e-12);

Bgap = state6(4.81, 3.75, 0, 0, 0, 0);
[Rgap, dgap] = task1Danger(A, Bgap);
verifyEqual(testCase, dgap.gx, 0.01, 'AbsTol', 1e-12);
verifyEqual(testCase, Rgap, exp(-0.01 / 8.0), 'AbsTol', 1e-12);

% 横向投影恰好相接时 gy=0，横向项为 1。
Bside = state6(10, 3.75 + 1.8, 0, 0, 0, 0);
[Rside, dside] = task1Danger(A, Bside);
verifyEqual(testCase, dside.gy, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, Rside, exp(-5.2 / 8.0), 'AbsTol', 1e-12);

% 接近为正、远离为负；同间距下接近的 D 更大、R 更高。
Aapp = state6(0, 3.75, 10, 0, 0, 0);
Bapp = state6(10, 3.75, 5, 0, 0, 0);
[Rain, din] = task1Danger(Aapp, Bapp);
Brec = state6(10, 3.75, 15, 0, 0, 0);
[Rrec, drec] = task1Danger(Aapp, Brec);
verifyEqual(testCase, din.cx, 5.0, 'AbsTol', 1e-12);
verifyEqual(testCase, drec.cx, -5.0, 'AbsTol', 1e-12);
verifyGreaterThan(testCase, Rain, Rrec);
end

function testLongitudinalAdvanceTargetHold(testCase)
% 步内到达目标速度：先恒加速，再以目标速度走完余下步长。
[x, v, aEnd, reached] = task1AdvanceLongitudinal(0, 10, 2, 10.05);
verifyEqual(testCase, x, 0.501875, 'AbsTol', 1e-12);
verifyEqual(testCase, v, 10.05, 'AbsTol', 1e-12);
verifyEqual(testCase, aEnd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, reached, 1.0);

% 未到达目标速度：整步恒加速度。
[x, v, aEnd, reached] = task1AdvanceLongitudinal(0, 10, 1, 25);
verifyEqual(testCase, x, 0.50125, 'AbsTol', 1e-12);
verifyEqual(testCase, v, 10.05, 'AbsTol', 1e-12);
verifyEqual(testCase, aEnd, 1.0, 'AbsTol', 1e-12);
verifyEqual(testCase, reached, 0.0);

% 恰在步末到达目标速度也算到达，且不越过目标。
[x, v, aEnd, reached] = task1AdvanceLongitudinal(0, 10, 2, 10.1);
verifyEqual(testCase, x, 0.5025, 'AbsTol', 1e-12);
verifyEqual(testCase, v, 10.1, 'AbsTol', 1e-12);
verifyEqual(testCase, aEnd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, reached, 1.0);

% 减到 0 后保持，不倒车。
[x, v, aEnd, reached] = task1AdvanceLongitudinal(0, 0.01, -3, 0);
verifyEqual(testCase, x, 1.6666666666666667e-5, 'AbsTol', 1e-15);
verifyEqual(testCase, v, 0.0, 'AbsTol', 1e-15);
verifyEqual(testCase, aEnd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, reached, 1.0);
end

function testLateralAdvanceCapHold(testCase)
% 步内达到 +1.5 m/s 上限后保持，余下时间不再加速。
[y, vy, ayEnd, capHold] = task1AdvanceLateral(0, 1.49, 2);
verifyEqual(testCase, y, 0.074975, 'AbsTol', 1e-12);
verifyEqual(testCase, vy, 1.5, 'AbsTol', 1e-12);
verifyEqual(testCase, ayEnd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, capHold, 1.0);

% 未达到上限：整步恒加速度。
[y, vy, ayEnd, capHold] = task1AdvanceLateral(0, 0, 2);
verifyEqual(testCase, y, 0.0025, 'AbsTol', 1e-12);
verifyEqual(testCase, vy, 0.1, 'AbsTol', 1e-12);
verifyEqual(testCase, ayEnd, 2.0, 'AbsTol', 1e-12);
verifyEqual(testCase, capHold, 0.0);

% 已在上限但指令向内减速：允许减速，不被上限阻断。
[y, vy, ayEnd, capHold] = task1AdvanceLateral(0, 1.5, -2);
verifyEqual(testCase, y, 0.0725, 'AbsTol', 1e-12);
verifyEqual(testCase, vy, 1.4, 'AbsTol', 1e-12);
verifyEqual(testCase, ayEnd, -2.0, 'AbsTol', 1e-12);
verifyEqual(testCase, capHold, 0.0);

% 已在上限且指令向外：本步不加速。
[y, vy, ayEnd, capHold] = task1AdvanceLateral(0, 1.5, 2);
verifyEqual(testCase, y, 0.075, 'AbsTol', 1e-12);
verifyEqual(testCase, vy, 1.5, 'AbsTol', 1e-12);
verifyEqual(testCase, ayEnd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, capHold, 1.0);

% 恰在步末到达上限。
[y, vy, ayEnd, capHold] = task1AdvanceLateral(0, 1.4, 2);
verifyEqual(testCase, y, 0.0725, 'AbsTol', 1e-12);
verifyEqual(testCase, vy, 1.5, 'AbsTol', 1e-12);
verifyEqual(testCase, ayEnd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, capHold, 1.0);

% 负方向上限同理。
[y, vy, ayEnd, capHold] = task1AdvanceLateral(0, -1.49, -2);
verifyEqual(testCase, y, -0.074975, 'AbsTol', 1e-12);
verifyEqual(testCase, vy, -1.5, 'AbsTol', 1e-12);
verifyEqual(testCase, ayEnd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, capHold, 1.0);
end

function testModeUpdateCompletionAndCutoff(testCase)
% 窗口内完成条件。
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.75, 20, 0, 0, 0), 0), 1.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.65, 20, 0, 0, 0), 0), 1.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.85, 20, 0, 0, 0), 0), 1.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.649, 20, 0, 0, 0), 0), 0.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.851, 20, 0, 0, 0), 0), 0.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.75, 20, 0.15, 0, 0), 0), 1.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.75, 20, -0.15, 0, 0), 0), 1.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.75, 20, 0.151, 0, 0), 0), 0.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.75, 20, -0.151, 0, 0), 0), 0.0);

% 仅车身在目标车道内但车心不满足 <=0.10 m，不算完成。
verifyEqual(testCase, task1ModeUpdate(state6(100, 2.775, 20, 0, 0, 0), 0), 0.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 4.725, 20, 0, 0, 0), 0), 0.0);

% 窗口边界：窗口前不完成，20 m 起可完成；200 m 同时满足算按时。
verifyEqual(testCase, task1ModeUpdate(state6(19.99, 3.75, 20, 0, 0, 0), 0), 0.0);
verifyEqual(testCase, task1ModeUpdate(state6(20.0, 3.75, 20, 0, 0, 0), 0), 1.0);
verifyEqual(testCase, task1ModeUpdate(state6(200.0, 3.75, 20, 0, 0, 0), 0), 1.0);

% 200 m 未完成：恰在 y=1.875 取原道（2），大于取目标道（3）。
verifyEqual(testCase, task1ModeUpdate(state6(200.0, 0, 20, 0, 0, 0), 0), 2.0);
verifyEqual(testCase, task1ModeUpdate(state6(200.0, 1.875, 20, 0, 0, 0), 0), 2.0);
verifyEqual(testCase, task1ModeUpdate(state6(200.0, 1.8751, 20, 0, 0, 0), 0), 3.0);
verifyEqual(testCase, task1ModeUpdate(state6(200.0001, 3.75, 20, 0, 0, 0), 0), 3.0);

% mode 1/2/3 不可逆。
verifyEqual(testCase, task1ModeUpdate(state6(200.0, 0, 20, 0, 0, 0), 1), 1.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 3.75, 20, 0, 0, 0), 2), 2.0);
verifyEqual(testCase, task1ModeUpdate(state6(100, 0, 20, 0, 0, 0), 3), 3.0);

verifyError(testCase, @() task1ModeUpdate(state6(100, 0, 20, 0, 0, 0), 4), ...
    'task1:invalidMode');
end

function testAInitialAvoidanceAndLimits(testCase)
A = state6(0, 3.75, 24, 0, 0, 0);
B = state6(20, 0, 19, 0, 0, 0);

[next, cmd, info] = task1A(A, B, 0.5);
verifyEqual(testCase, info.R, 0.09870719513131446, 'AbsTol', 1e-12);
verifyEqual(testCase, info.bAhead, 1.0);
verifyEqual(testCase, info.avoidActive, 1.0);
verifyEqual(testCase, info.bInWindow, 1.0);
verifyEqual(testCase, info.bOccupiesALane, 0.0);
verifyEqual(testCase, info.gapSigned, 15.2, 'AbsTol', 1e-12);
verifyEqual(testCase, info.dref, 23.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.vgap, 15.1, 'AbsTol', 1e-12);
verifyEqual(testCase, info.vTarget, 20.05, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, -3.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.yTarget, 3.75, 'AbsTol', 1e-12);
verifyEqual(testCase, info.speedTargetReached, 0.0);
verifyEqual(testCase, cmd, [-3.0; 0.0; 20.05; 3.75], 'AbsTol', 1e-12);
verifyEqual(testCase, next, [1.19625; 3.75; 23.85; 0; -3.0; 0], 'AbsTol', 1e-12);

% beta=0：自由巡航目标 25，加速度未触及 +2 限幅。
[next, cmd, info] = task1A(A, B, 0.0);
verifyEqual(testCase, info.avoidActive, 1.0);
verifyEqual(testCase, info.vTarget, 25.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, 1.25, 'AbsTol', 1e-12);
verifyEqual(testCase, cmd(1), 1.25, 'AbsTol', 1e-12);
verifyEqual(testCase, next, [1.2015625; 3.75; 24.0625; 0; 1.25; 0], 'AbsTol', 1e-12);

% beta=1：完全采用 vgap，负加速度被 -3 限幅。
[next, cmd, info] = task1A(A, B, 1.0);
verifyEqual(testCase, info.vTarget, 15.1, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, -3.0, 'AbsTol', 1e-12);
verifyEqual(testCase, cmd, [-3.0; 0.0; 15.1; 3.75], 'AbsTol', 1e-12);
verifyEqual(testCase, next, [1.19625; 3.75; 23.85; 0; -3.0; 0], 'AbsTol', 1e-12);
end

function testA_CruiseAndLaneOccupancy(testCase)
% B 在后方：即使处于窗口内，A 也不避让。
A = state6(25, 3.75, 25, 0, 0, 0);
B = state6(20, 0, 19, 0, 0, 0);
[next, cmd, info] = task1A(A, B, 0.5);
verifyEqual(testCase, info.avoidActive, 0.0);
verifyEqual(testCase, info.vTarget, 25.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, cmd, [0.0; 0.0; 25.0; 3.75], 'AbsTol', 1e-12);
verifyEqual(testCase, next, [26.25; 3.75; 25.0; 0; 0; 0], 'AbsTol', 1e-12);

% B 在 200 m 后、车身不占 A 车道：自由巡航。
A = state6(200, 3.75, 25, 0, 0, 0);
B = state6(210, 0, 20, 0, 0, 0);
[~, ~, info] = task1A(A, B, 0.5);
verifyEqual(testCase, info.bInWindow, 0.0);
verifyEqual(testCase, info.bOccupiesALane, 0.0);
verifyEqual(testCase, info.avoidActive, 0.0);
verifyEqual(testCase, info.vTarget, 25.0, 'AbsTol', 1e-12);

% B 在 200 m 后但车身已占 A 车道：仍避让。
B = state6(210, 2.0, 20, 0, 0, 0);
[~, ~, info] = task1A(A, B, 0.5);
verifyEqual(testCase, info.bInWindow, 0.0);
verifyEqual(testCase, info.bOccupiesALane, 1.0);
verifyEqual(testCase, info.avoidActive, 1.0);
verifyEqual(testCase, info.gapSigned, 5.2, 'AbsTol', 1e-12);
verifyEqual(testCase, info.dref, 24.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.vgap, 10.6, 'AbsTol', 1e-12);
verifyEqual(testCase, info.vTarget, 17.8, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, -3.0, 'AbsTol', 1e-12);

% 车身横向恰好贴到目标车道边界不算占用；刚越过才算。
B = state6(210, 0.975, 20, 0, 0, 0);
[~, ~, info] = task1A(A, B, 0.5);
verifyEqual(testCase, info.bOccupiesALane, 0.0);
B = state6(210, 0.976, 20, 0, 0, 0);
[~, ~, info] = task1A(A, B, 0.5);
verifyEqual(testCase, info.bOccupiesALane, 1.0);
end

function testB_InitialDecisionAndLongitudinalRule1(testCase)
A = state6(0, 3.75, 24, 0, 0, 0);
B = state6(20, 0, 19, 0, 0, 0);

% theta=0.4：P=0.450646... > theta，选目标道。
[next, modeNext, cmd, info] = task1B(B, A, 0.4, 0);
verifyEqual(testCase, info.R, 0.09870719513131446, 'AbsTol', 1e-12);
verifyEqual(testCase, info.u, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.P, 0.4506464024343428, 'AbsTol', 1e-12);
verifyEqual(testCase, info.modeEffective, 0.0);
verifyEqual(testCase, info.inWindow, 1.0);
verifyEqual(testCase, info.thresholdActive, 1.0);
verifyEqual(testCase, info.decisionTargetLane, 1.0);
verifyEqual(testCase, info.withdraw, 0.0);
verifyEqual(testCase, info.bodyOccupiesTargetLane, 0.0);
verifyEqual(testCase, info.longRule, 1.0);
verifyEqual(testCase, info.gapSigned, 15.2, 'AbsTol', 1e-12);
verifyEqual(testCase, info.dref, 28.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.vTarget, 23.5, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, 1.5, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, 2.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.yTarget, 3.75, 'AbsTol', 1e-12);
verifyEqual(testCase, info.speedTargetReached, 0.0);
verifyEqual(testCase, info.latCapHold, 0.0);
verifyEqual(testCase, info.completedNow, 0.0);
verifyEqual(testCase, info.overdueNow, 0.0);
verifyEqual(testCase, info.crossedWindowEntry, 0.0);
verifyEqual(testCase, info.crossedCutoff, 0.0);
verifyEqual(testCase, modeNext, 0.0);
verifyEqual(testCase, cmd, [1.5; 2.0; 23.5; 3.75], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [20.951875; 0.0025; 19.075; 0.1; 1.5; 2.0], 'AbsTol', 1e-12);

% theta=0.5：P<=theta，选原道；换向不重置当前位置/速度。
[next, modeNext, cmd, info] = task1B(B, A, 0.5, 0);
verifyEqual(testCase, info.decisionTargetLane, 0.0);
verifyEqual(testCase, info.withdraw, 0.0);
verifyEqual(testCase, info.yTarget, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, modeNext, 0.0);
verifyEqual(testCase, cmd, [1.5; 0.0; 23.5; 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [20.951875; 0.0; 19.075; 0.0; 1.5; 0.0], 'AbsTol', 1e-12);

% 严格 P>theta：theta 恰等于 P 时仍选原道。
[~, ~, ~, infoEq] = task1B(B, A, 0.5, 0);
[~, ~, ~, infoStrict] = task1B(B, A, infoEq.P, 0);
verifyEqual(testCase, infoStrict.P, infoEq.P, 'AbsTol', 0);
verifyEqual(testCase, infoStrict.decisionTargetLane, 0.0);
end

function testB_RetreatKeepsStateAndLongitudinalRule1(testCase)
A = state6(50, 3.75, 25, 0, 0, 0);
B = state6(100, 1.0, 20, 0.5, 0, 0);

[next, modeNext, cmd, info] = task1B(B, A, 1.0, 0);
verifyEqual(testCase, info.thresholdActive, 1.0);
verifyEqual(testCase, info.decisionTargetLane, 0.0);
verifyEqual(testCase, info.withdraw, 1.0);
verifyEqual(testCase, info.yTarget, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.bodyOccupiesTargetLane, 1.0);
verifyEqual(testCase, info.longRule, 1.0);
verifyEqual(testCase, info.gapSigned, 45.2, 'AbsTol', 1e-12);
verifyEqual(testCase, info.dref, 29.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.vTarget, 20.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, -2.0, 'AbsTol', 1e-12);
verifyEqual(testCase, modeNext, 0.0);
verifyEqual(testCase, cmd, [0.0; -2.0; 20.0; 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [101.0; 1.0225; 20.0; 0.4; 0.0; -2.0], 'AbsTol', 1e-12);
end

function testB_CompletionLocksTargetAndMode(testCase)
A = state6(50, 3.75, 25, 0, 0, 0);
B = state6(100, 3.75, 20, 0, 0, 0);

[next, modeNext, cmd, info] = task1B(B, A, 1.0, 0);
verifyEqual(testCase, info.modeEffective, 1.0);
verifyEqual(testCase, info.thresholdActive, 0.0);
verifyEqual(testCase, info.decisionTargetLane, 1.0);
verifyEqual(testCase, info.withdraw, 0.0);
verifyEqual(testCase, info.yTarget, 3.75, 'AbsTol', 1e-12);
verifyEqual(testCase, info.longRule, 3.0);
verifyEqual(testCase, info.vTarget, 20.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.completedNow, 1.0);
verifyEqual(testCase, modeNext, 1.0);
verifyEqual(testCase, cmd, [0.0; 0.0; 20.0; 3.75], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [101.0; 3.75; 20.0; 0.0; 0.0; 0.0], 'AbsTol', 1e-12);

% 已完成后即使 A 在前方，仍按目标道跟车规则 2，且 mode 不再变。
A = state6(120, 3.75, 22, 0, 0, 0);
B = state6(100, 3.75, 20, 0, 0, 0);
[next, modeNext, cmd, info] = task1B(B, A, 1.0, 1);
verifyEqual(testCase, info.modeEffective, 1.0);
verifyEqual(testCase, info.longRule, 2.0);
verifyEqual(testCase, info.vTarget, 16.6, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, -3.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, modeNext, 1.0);
verifyEqual(testCase, cmd, [-3.0; 0.0; 16.6; 3.75], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [100.99625; 3.75; 19.85; 0.0; -3.0; 0.0], 'AbsTol', 1e-12);
end

function testB_OverdueMidlineAndTargetSide(testCase)
A = state6(150, 3.75, 25, 0, 0, 0);

% 超期且恰在 y=1.875 m：取原道，mode=2，锁定不再变。
B = state6(200.1, 1.875, 20, 0, 0, 0);
[next, modeNext, cmd, info] = task1B(B, A, 0.5, 0);
verifyEqual(testCase, info.modeEffective, 2.0);
verifyEqual(testCase, info.thresholdActive, 0.0);
verifyEqual(testCase, info.decisionTargetLane, 0.0);
verifyEqual(testCase, info.yTarget, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.longRule, 3.0);
verifyEqual(testCase, info.vTarget, 20.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, -2.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.overdueNow, 1.0);
verifyEqual(testCase, modeNext, 2.0);
verifyEqual(testCase, cmd, [0.0; -2.0; 20.0; 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [201.1; 1.8725; 20.0; -0.1; 0.0; -2.0], 'AbsTol', 1e-12);

% 超期且在目标道一侧：取目标道，mode=3，锁定不再变。
B = state6(200.1, 2.0, 20, 0, 0, 0);
[next, modeNext, cmd, info] = task1B(B, A, 0.5, 0);
verifyEqual(testCase, info.modeEffective, 3.0);
verifyEqual(testCase, info.decisionTargetLane, 1.0);
verifyEqual(testCase, info.yTarget, 3.75, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, 2.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.overdueNow, 1.0);
verifyEqual(testCase, modeNext, 3.0);
verifyEqual(testCase, cmd, [0.0; 2.0; 20.0; 3.75], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [201.1; 2.0025; 20.0; 0.1; 0.0; 2.0], 'AbsTol', 1e-12);

% mode=2 不可逆：即使后来回到目标道一侧也不重新变 mode。
B = state6(100, 3.75, 20, 0, 0, 0);
[next, modeNext, ~, info] = task1B(B, A, 0.5, 2);
verifyEqual(testCase, info.modeEffective, 2.0);
verifyEqual(testCase, modeNext, 2.0);
verifyEqual(testCase, info.yTarget, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, next(2), 3.7475, 'AbsTol', 1e-12);
end

function testB_LongitudinalRule2AndRule3(testCase)
% 规则 2：A 在前、B 本拍选目标道。
A = state6(120, 3.75, 22, 0, 0, 0);
B = state6(100, 0.5, 20, 0, 0, 0);
[next, modeNext, cmd, info] = task1B(B, A, 0.4, 0);
verifyEqual(testCase, info.decisionTargetLane, 1.0);
verifyEqual(testCase, info.bodyOccupiesTargetLane, 0.0);
verifyEqual(testCase, info.longRule, 2.0);
verifyEqual(testCase, info.gapSigned, 15.2, 'AbsTol', 1e-12);
verifyEqual(testCase, info.dref, 26.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.vTarget, 16.6, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, -3.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, 2.0, 'AbsTol', 1e-12);
verifyEqual(testCase, modeNext, 0.0);
verifyEqual(testCase, cmd, [-3.0; 2.0; 16.6; 3.75], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [100.99625; 0.5025; 19.85; 0.1; -3.0; 2.0], 'AbsTol', 1e-12);

% 本拍选原道且车身未占目标道：不触发规则 2，转为规则 3 巡航 20。
[next, ~, cmd, info] = task1B(B, A, 1.0, 0);
verifyEqual(testCase, info.decisionTargetLane, 0.0);
verifyEqual(testCase, info.longRule, 3.0);
verifyEqual(testCase, info.vTarget, 20.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, -1.25, 'AbsTol', 1e-12);
verifyEqual(testCase, cmd, [0.0; -1.25; 20.0; 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [101.0; 0.4984375; 20.0; -0.0625; 0.0; -1.25], 'AbsTol', 1e-12);

% 本拍选原道但车身已占目标道：仍触发规则 2。
B = state6(100, 1.5, 20, 0, 0, 0);
[next, ~, cmd, info] = task1B(B, A, 1.0, 0);
verifyEqual(testCase, info.decisionTargetLane, 0.0);
verifyEqual(testCase, info.bodyOccupiesTargetLane, 1.0);
verifyEqual(testCase, info.longRule, 2.0);
verifyEqual(testCase, info.vTarget, 16.6, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, -3.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, -2.0, 'AbsTol', 1e-12);
verifyEqual(testCase, cmd, [-3.0; -2.0; 16.6; 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [100.99625; 1.4975; 19.85; -0.1; -3.0; -2.0], 'AbsTol', 1e-12);

% mode=2 超期回原道，但车身仍占目标道且 A 在前：规则 2 仍生效。
[next, modeNext, ~, info] = task1B(B, A, 0.4, 2);
verifyEqual(testCase, info.modeEffective, 2.0);
verifyEqual(testCase, info.yTarget, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.bodyOccupiesTargetLane, 1.0);
verifyEqual(testCase, info.longRule, 2.0);
verifyEqual(testCase, info.vTarget, 16.6, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, -3.0, 'AbsTol', 1e-12);
verifyEqual(testCase, modeNext, 2.0);
verifyEqual(testCase, next(1), 100.99625, 'AbsTol', 1e-12);

% 两车心纵向相同：不属于规则 1/2，规则 3 巡航 20。
Aeq = state6(100, 3.75, 25, 0, 0, 0);
Beq = state6(100, 0, 20, 0, 0, 0);
[next, ~, cmd, info] = task1B(Beq, Aeq, 0.5, 0);
verifyEqual(testCase, info.longRule, 3.0);
verifyEqual(testCase, info.vTarget, 20.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, next(1), 101.0, 'AbsTol', 1e-12);
verifyEqual(testCase, next(3), 20.0, 'AbsTol', 1e-12);
verifyEqual(testCase, cmd(1), 0.0, 'AbsTol', 1e-12);
end

function testB_WindowBoundaryFlagsAndConservativeEndpoint(testCase)
% 窗口前：保持原道，不用阈值；步内跨过 20 m 由上层处理。
A = state6(0, 3.75, 24, 0, 0, 0);
B = state6(19.9, 0, 19, 0, 0, 0);
[next, modeNext, cmd, info] = task1B(B, A, 0.1, 0);
verifyEqual(testCase, info.thresholdActive, 0.0);
verifyEqual(testCase, info.decisionTargetLane, 0.0);
verifyEqual(testCase, info.yTarget, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLatCmd, 0.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.longRule, 3.0);
verifyEqual(testCase, info.vTarget, 20.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, 1.25, 'AbsTol', 1e-12);
verifyEqual(testCase, info.crossedWindowEntry, 1.0);
verifyEqual(testCase, info.crossedCutoff, 0.0);
verifyEqual(testCase, modeNext, 0.0);
verifyEqual(testCase, cmd, [1.25; 0.0; 20.0; 0.0], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [20.8515625; 0.0; 19.0625; 0.0; 1.25; 0.0], 'AbsTol', 1e-12);

% 步内跨过 200 m：报告 crossedCutoff；端点未完成则保守按超期分类。
A = state6(150, 3.75, 25, 0, 0, 0);
B = state6(199.9, 0, 23.5, 0, 0, 0);
[next, modeNext, cmd, info] = task1B(B, A, 0.5, 0);
verifyEqual(testCase, info.modeEffective, 0.0);
verifyEqual(testCase, info.thresholdActive, 1.0);
verifyEqual(testCase, info.longRule, 1.0);
verifyEqual(testCase, info.vTarget, 20.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.aLongCmd, -3.0, 'AbsTol', 1e-12);
verifyEqual(testCase, info.crossedCutoff, 1.0);
verifyEqual(testCase, info.overdueNow, 1.0);
verifyEqual(testCase, modeNext, 2.0);
verifyEqual(testCase, cmd, [-3.0; 2.0; 20.0; 3.75], 'AbsTol', 1e-12);
verifyEqual(testCase, next, ...
    [201.07125; 0.0025; 23.35; 0.1; -3.0; 2.0], 'AbsTol', 1e-12);
end

function s = state6(x, y, vx, vy, ax, ay)
s = [x; y; vx; vy; ax; ay];
end
