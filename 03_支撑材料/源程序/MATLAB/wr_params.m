function P = wr_params()
%WR_PARAMS 六轴弧焊机器人（自主设计）几何与运动参数，单位 m / rad
% 标准 D-H：A_i = Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i), theta_i = q_i + off_i
P.a     = [0.150 0.610 0.120 0     0     0    ];
P.alpha = deg2rad([-90 0 -90 90 -90 0]);
P.d     = [0.450 0     0     0.640 0     0.100];
P.off   = deg2rad([0 -90 0 0 0 0]);
P.qmin  = deg2rad([-170 -90 -165 -180 -135 -220]);
P.qmax  = deg2rad([ 170 150   80  180  135  220]);
P.vmax  = deg2rad([210 200 210 400 400 600]);          % 关节最大速度
% 焊枪：枪体沿法兰 z 轴 260 mm，弯颈 22 deg，颈长 120 mm
bend = deg2rad(22);
P.Ttool = [roty(bend) [0.120*sin(bend);0;0.260+0.120*cos(bend)]; 0 0 0 1];
P.qhome = deg2rad([0 0 0 0 90 0]);
end
function R = roty(t)
R = [cos(t) 0 sin(t); 0 1 0; -sin(t) 0 cos(t)];
end
