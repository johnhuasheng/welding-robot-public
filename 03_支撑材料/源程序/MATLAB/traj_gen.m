function TR = traj_gen(P, opt)
%TRAJ_GEN 焊接作业轨迹：原点 -> 关节空间五次多项式接近 -> 直线下枪 -> 直线+圆弧焊缝(带停留摆动) -> 抬枪 -> 回原点
if nargin < 2, opt = struct(); end
def = struct('dt',0.002,'v',0.010,'A',0.002,'f',1.0,'td',0.10,'weave',true, ...
             'push',deg2rad(10),'zw',0.200,'Lline',0.240,'R',0.080,'Tj',3.0,'Ta',1.5,'off',0.030,'Lb',0.020);
fn = fieldnames(def); for k=1:numel(fn), if ~isfield(opt,fn{k}), opt.(fn{k}) = def.(fn{k}); end, end
dt = opt.dt;
% ---------- 焊缝几何：平板上直线 AB + 半圆弧 BD（顺时针）
A = [0.850 -0.200 opt.zw]; B = A + [0 opt.Lline 0]; C = B + [opt.R 0 0];
Larc = pi*opt.R; Ltot = opt.Lline + Larc; n = [0 0 1];
seam = @(s) seam_pt(s, A, B, C, opt.R, opt.Lline);
% ---------- 焊接段弧长-时间及摆动横向位移
if opt.weave
    Tm = (1/opt.f - 2*opt.td)/2;               % 单次摆动运动时间
    Nh = ceil(Ltot/(opt.v/(2*opt.f)));          % 半周期数
    ds = Ltot/Nh;
    t = []; s = []; y = [];
    % 起始：中心 -> +A（同时前进 ds/2）
    [tt,ss,yy] = move(0, 0, 0, ds/2, opt.A, Tm/2*1.0, dt); t=[t tt]; s=[s ss]; y=[y yy];
    side = 1; sNow = ds/2;
    for h = 1:Nh
        % 停留：前进停止
        tt = t(end)+dt:dt:t(end)+opt.td; t=[t tt]; s=[s sNow*ones(size(tt))]; y=[y side*opt.A*ones(size(tt))];
        if h < Nh
            [tt,ss,yy] = move(t(end), sNow, side*opt.A, ds, -side*opt.A, Tm, dt);
            sNow = sNow + ds; side = -side;
        else  % 最后：回到中心
            [tt,ss,yy] = move(t(end), sNow, side*opt.A, Ltot - sNow, 0, Tm/2, dt);
            sNow = Ltot;
        end
        t=[t tt]; s=[s ss]; y=[y yy];
    end
else
    Tw = Ltot/opt.v; tt = 0:dt:Tw + 2*0.5; % 加减速 0.5 s 的五次多项式速度规划（近似匀速）
    [s, ~] = smooth_ramp(tt, Ltot, 0.5, Tw+0.5); t = tt; y = zeros(size(t));
end
Tweld = t(end);
% ---------- 焊枪方位角：直线-圆弧衔接处曲率按五次多项式在 Lb 长度内过渡（只影响姿态）
sg = linspace(0, Ltot, 20001);
kap = (sg > opt.Lline)/opt.R;
if opt.Lb > 0
    xb = (sg - (opt.Lline - opt.Lb/2))/opt.Lb;
    kap = quintic01(xb)/opt.R;
end
psi = pi/2 - cumtrapz(sg, kap);                  % 方位角（直线段切向 +y 对应 90 deg）
% ---------- 焊接段 TCP 位姿
Nw = numel(t); Tw_all = zeros(4,4,Nw); pd = zeros(Nw,3); pseam = zeros(Nw,3); hdev = zeros(Nw,1);
for k = 1:Nw
    [p, tg] = seam(s(k));
    b = cross(n, tg); b = b/norm(b);
    pc = p + y(k)*b;
    ps = interp1(sg, psi, s(k)); h = [cos(ps) sin(ps) 0];
    Tw_all(:,:,k) = torch_frame(pc, h, n, opt.push);
    hdev(k) = acos(min(1,dot(h,tg)));
    pd(k,:) = pc; pseam(k,:) = p;
end
% ---------- 接近/离开段（沿焊枪轴线 30 mm 直线）
T_start = Tw_all(:,:,1); T_end = Tw_all(:,:,end);
T_pre  = T_start; T_pre(1:3,4)  = T_start(1:3,4) - opt.off*T_start(1:3,3);
T_post = T_end;   T_post(1:3,4) = T_end(1:3,4)   - opt.off*T_end(1:3,3);
ta = 0:dt:opt.Ta; sa = quintic01(ta/opt.Ta);
Tap = zeros(4,4,numel(ta)); Tre = Tap;
for k = 1:numel(ta)
    Tap(:,:,k) = T_pre;  Tap(1:3,4,k) = T_pre(1:3,4)  + sa(k)*(T_start(1:3,4)-T_pre(1:3,4));
    Tre(:,:,k) = T_end;  Tre(1:3,4,k) = T_end(1:3,4)  + sa(k)*(T_post(1:3,4)-T_end(1:3,4));
end
% ---------- 逆解（以法兰位姿求解）
Tinv = inv(P.Ttool);
qh = P.qhome(:);
[qpre, ok] = wr_ik_near(T_pre*Tinv, P, deg2rad([0 30 10 0 50 0])'); assert(ok,'预备点不可达');
tj = 0:dt:opt.Tj; sj = quintic01(tj/opt.Tj);
Qj1 = qh + (qpre-qh)*sj;                                       % 关节空间五次多项式
cart = cat(3, Tap(:,:,2:end), Tw_all(:,:,2:end), Tre(:,:,2:end));
seg  = [ones(1,numel(ta)-1)*2, ones(1,Nw-1)*3, ones(1,numel(ta)-1)*4];
Qc = zeros(6,size(cart,3)); qprev = qpre; okall = true;
for k = 1:size(cart,3)
    [qk, ok] = wr_ik_near(cart(:,:,k)*Tinv, P, qprev); okall = okall && ok;
    Qc(:,k) = qk; qprev = qk;
end
assert(okall, '焊接轨迹存在不可达点');
qend = Qc(:,end);
Qj2 = qend + (qh-qend)*sj;
Q = [Qj1, Qc, Qj2(:,2:end)];
SEG = [ones(1,numel(tj)), seg, 5*ones(1,numel(tj)-1)];
N = size(Q,2); TT = (0:N-1)*dt;
Qd = gradient_t(Q, dt); Qdd = gradient_t(Qd, dt);
% 期望 TCP 位置
Pd = zeros(N,3);
for k = 1:N, Tk = wr_fk(Q(:,k).',P)*P.Ttool; Pd(k,:) = Tk(1:3,4).'; end
TR = struct('t',TT,'q',Q,'qd',Qd,'qdd',Qdd,'seg',SEG,'pd',Pd, ...
    'weld_t',t,'weld_s',s,'weld_y',y,'weld_p',pd,'weld_seam',pseam,'Tweld',Tweld,'Ltot',Ltot, ...
    'A',A,'B',B,'C',C,'opt',opt,'hdev',hdev,'T_start',T_start,'T_pre',T_pre);
end
% ===================== 子函数 =====================
function [p, tg] = seam_pt(s, A, B, C, R, Ll)
if s <= Ll
    p = A + [0 s 0]; tg = [0 1 0];
else
    phi = pi - (s-Ll)/R;                 % 顺时针，自 180 deg 减小
    p = C + R*[cos(phi) sin(phi) 0]; tg = [sin(phi) -cos(phi) 0];
end
end
function T = torch_frame(p, tg, n, push)
% 焊枪轴线 z：指向工件并向焊接方向倾斜 push（推焊角）
z = -n*cos(push) + tg*sin(push); z = z/norm(z);
x = tg - dot(tg,z)*z; x = x/norm(x);
y = cross(z,x);
T = [x(:) y(:) z(:) p(:); 0 0 0 1];
end
function [tt,ss,yy] = move(t0, s0, y0, dsv, y1, Tm, dt)
tt = t0+dt:dt:t0+Tm; u = quintic01((tt-t0)/Tm);
ss = s0 + dsv*u; yy = y0 + (y1-y0)*u;
end
function u = quintic01(x)
x = min(max(x,0),1); u = 10*x.^3 - 15*x.^4 + 6*x.^5;
end
function [s, v] = smooth_ramp(t, L, Tacc, Tend)
vc = L/(Tend - Tacc); s = zeros(size(t)); v = s;
for k=1:numel(t)
    if t(k) < Tacc, x=t(k)/Tacc; s(k) = vc*Tacc*(x.^4 - 0.5*x.^5)*1; % 近似
    elseif t(k) < Tend, s(k) = vc*(t(k)-Tacc/2);
    else, s(k) = L; end
end
end
function D = gradient_t(X, dt)
D = zeros(size(X)); D(:,2:end-1) = (X(:,3:end)-X(:,1:end-2))/(2*dt);
D(:,1) = (X(:,2)-X(:,1))/dt; D(:,end) = (X(:,end)-X(:,end-1))/dt;
end
