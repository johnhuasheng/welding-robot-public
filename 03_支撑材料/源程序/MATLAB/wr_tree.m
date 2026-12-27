function rbt = wr_tree(P, M)
%WR_TREE 由 D-H 参数建立 rigidBodyTree。body_i 坐标系 = 坐标系{i-1} 绕 z 转 theta_i
% M（可选）：M(i).mass, M(i).com(1x3, body 系), M(i).I(1x6, [Ixx Iyy Izz Iyz Ixz Ixy] 关于 body 原点)
rbt = rigidBodyTree('DataFormat','column','MaxNumBodies',10);
rbt.Gravity = [0 0 -9.81];
parent = 'base'; Tprev = eye(4);
for i = 1:6
    b = rigidBody(sprintf('link%d',i));
    j = rigidBodyJoint(sprintf('j%d',i),'revolute');
    j.JointAxis = [0 0 1];
    j.PositionLimits = [P.qmin(i) P.qmax(i)];
    setFixedTransform(j, Tprev*rz(P.off(i)));
    b.Joint = j;
    if nargin > 1 && ~isempty(M)
        b.Mass = M(i).mass; b.CenterOfMass = M(i).com; b.Inertia = M(i).I;
    else
        b.Mass = 0; b.Inertia = zeros(1,6);
    end
    addBody(rbt, b, parent); parent = b.Name;
    Tprev = tz(P.d(i))*tx(P.a(i))*rx(P.alpha(i));
end
f = rigidBody('flange'); f.Mass = 0; f.Inertia = zeros(1,6); setFixedTransform(f.Joint, Tprev); addBody(rbt, f, parent);
t = rigidBody('tcp');    t.Mass = 0; t.Inertia = zeros(1,6); setFixedTransform(t.Joint, P.Ttool); addBody(rbt, t, 'flange');  % 虚拟坐标系，无质量
end
function T = rz(t), T = [cos(t) -sin(t) 0 0; sin(t) cos(t) 0 0; 0 0 1 0; 0 0 0 1]; end
function T = rx(t), T = [1 0 0 0; 0 cos(t) -sin(t) 0; 0 sin(t) cos(t) 0; 0 0 0 1]; end
function T = tz(d), T = eye(4); T(3,4) = d; end
function T = tx(a), T = eye(4); T(1,4) = a; end
