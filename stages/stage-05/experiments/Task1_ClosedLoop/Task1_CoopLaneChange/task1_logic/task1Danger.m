function [R, info] = task1Danger(xA, xB)
%TASK1DANGER 任务一唯一实时危险指数（只使用当前拍状态，不读未来轨迹）。
%   xA, xB : 6x1 列向量 [x; y; vx; vy; ax; ay]，单位 m, m/s, m/s^2。
%   R      : 当前拍危险指数。
%   info   : 固定字段标量结构体，记录两轴投影净距、接近量和 D。
%
%   车辆几何：长 4.8 m，宽 1.8 m；坐标 y 以 B 原车道中心为 0。

L = 4.8;
W = 1.8;

dx = xB(1) - xA(1);
dy = xB(2) - xA(2);
dvx = xB(3) - xA(3);
dvy = xB(4) - xA(4);
dax = xB(5) - xA(5);
day = xB(6) - xA(6);

% 车身在轴上的投影净距；投影重叠（含恰好相接）时为 0。
gx = max(0, abs(dx) - L);
gy = max(0, abs(dy) - W);

% 以 B 减 A 为相对分量；接近为正，远离为负。
cx = -sign(dx) * dvx;
qx = -sign(dx) * dax;
cy = -sign(dy) * dvy;
qy = -sign(dy) * day;

Dx = 8.0 * (1.0 + 0.65 * tanh(cx / 4.0) + 0.20 * tanh(qx / 2.0));
Dy = 0.9 * (1.0 + 0.65 * tanh(cy / 0.8) + 0.20 * tanh(qy / 1.0));

R = exp(-gx / Dx) * (0.25 + 0.75 * exp(-gy / Dy));

info = struct( ...
    'gx', gx, ...
    'gy', gy, ...
    'cx', cx, ...
    'qx', qx, ...
    'cy', cy, ...
    'qy', qy, ...
    'Dx', Dx, ...
    'Dy', Dy);
end
