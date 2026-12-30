function modeNext = task1ModeUpdate(xB, mode)
%TASK1MODEUPDATE B 的不可逆 mode 更新（在给定状态点上判定）。
%   xB   : B 的 6x1 状态 [x; y; vx; vy; ax; ay]。
%   mode : 0 未完成，1 已完成，2 超期回原道，3 超期稳定目标道。
%   modeNext : 更新后的 mode；1/2/3 一旦进入不再改变。
%
%   完成条件：车身完全在目标车道内，且车心距目标车道中心 <= 0.10 m，
%   且 |vy| <= 0.15 m/s。窗口 [20, 200] m 内满足条件算完成；
%   恰在 x=200 m 同时满足算按时。x>200 m 才满足不算完成。
%   到 x=200 m 仍未完成：车心 y>1.875 m 取目标道中心（mode 3），
%   否则取原道中心（mode 2，y=1.875 m 恰在线上也取原道）。
%   本函数只更新 mode，不改写位置和速度；连续根由上层编排处理。

W = 1.8;
laneW = 3.75;
tol = 1e-12;
laneMid = 1.875;
yTarget = laneMid + laneW / 2.0;

if mode == 1 || mode == 2 || mode == 3
    modeNext = mode;
    return;
end

if mode ~= 0
    error('task1:invalidMode', 'mode must be 0, 1, 2, or 3');
end

x = xB(1);
y = xB(2);
vy = xB(4);

bodyFullyInTarget = (y - W / 2.0 >= laneMid - tol) && ...
                    (y + W / 2.0 <= laneMid + laneW + tol);
centerClose = abs(y - yTarget) <= 0.10 + tol;
speedSmall = abs(vy) <= 0.15 + tol;
completed = bodyFullyInTarget && centerClose && speedSmall;

if x >= 20 - tol && x <= 200 + tol && completed
    modeNext = 1;
elseif x >= 200 - tol
    if y > laneMid + tol
        modeNext = 3;
    else
        modeNext = 2;
    end
else
    modeNext = 0;
end
end
