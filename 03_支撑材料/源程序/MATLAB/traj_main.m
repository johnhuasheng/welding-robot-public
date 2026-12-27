%TRAJ_MAIN 焊接轨迹规划仿真与指标统计
clear; P = wr_params(); out = fullfile('..','..','03_支撑材料','仿真数据');
fid = fopen(fullfile(out,'traj_log.txt'),'w','n','UTF-8'); lg = @(varargin) fprintf(fid, varargin{:});
TR = traj_gen(P);
save(fullfile(out,'traj_weld.mat'),'TR');
lg('焊缝：直线 %.0f mm + 半圆弧 R%.0f mm，总长 %.1f mm；平均焊速 %.1f mm/s；摆幅 %.1f mm，频率 %.1f Hz，两侧停留 %.2f s\n', ...
   1000*TR.opt.Lline, 1000*TR.opt.R, 1000*TR.Ltot, 1000*TR.opt.v, 1000*TR.opt.A, TR.opt.f, TR.opt.td);
lg('总作业时间 %.2f s，其中焊接段 %.2f s；采样周期 %.0f ms，共 %d 点\n', TR.t(end), TR.Tweld, 1000*TR.opt.dt, numel(TR.t));
lg('直线-圆弧衔接处姿态过渡长度 %.0f mm，焊枪方位与焊缝切向最大偏角 %.2f deg\n', 1000*TR.opt.Lb, rad2deg(max(TR.hdev)));
% 实际 TCP 与理论摆动轨迹的偏差（逆解-正解闭环）
w = TR.seg==3; Pw = TR.pd(w,:); Pref = TR.weld_p(2:end,:);
lg('焊接段：由关节角正解得到的 TCP 与规划点最大偏差 %.3e mm\n', 1000*max(vecnorm(Pw-Pref,2,2)));
% TCP 速度
vt = vecnorm(gradient(TR.weld_p.').',2,2)/TR.opt.dt;
lg('焊接段 TCP 合成速度：最大 %.1f mm/s，平均 %.1f mm/s；沿焊缝平均前进速度 %.2f mm/s\n', 1000*max(vt), 1000*mean(vt), 1000*TR.Ltot/TR.Tweld);
% 关节速度/加速度峰值
for j=1:6
    lg('J%d：角度范围 %.1f ~ %.1f deg，|速度|max %.1f deg/s（限值 %.0f，占 %.1f%%），|加速度|max %.1f deg/s^2\n', j, ...
       rad2deg(min(TR.q(j,:))), rad2deg(max(TR.q(j,:))), rad2deg(max(abs(TR.qd(j,:)))), rad2deg(P.vmax(j)), ...
       100*max(abs(TR.qd(j,:)))/P.vmax(j), rad2deg(max(abs(TR.qdd(j,:)))));
end
% 可操作度（法兰，几何雅可比）
rbt = wr_tree(P); idx = find(w); idx = idx(1:25:end); mu = zeros(numel(idx),1); kap = mu;
for k=1:numel(idx)
    J = geometricJacobian(rbt, TR.q(:,idx(k)), 'tcp'); mu(k) = sqrt(det(J*J.')); kap(k) = cond(J);
end
% 工作空间内的参考最大值
rng(1); mus = zeros(3000,1);
for k=1:3000
    q = P.qmin + rand(1,6).*(P.qmax-P.qmin); J = geometricJacobian(rbt,q(:),'tcp'); mus(k)=sqrt(det(J*J.'));
end
lg('焊接段可操作度 w：%.4f ~ %.4f；随机位形 w 的95%%分位数 %.4f；焊接段雅可比条件数最大 %.1f\n', min(mu), max(mu), prctile(mus,95), max(kap));
% 对比：直线段只做关节空间插补时的 TCP 偏离
Tinv = inv(P.Ttool);
TA = TR.T_start; TB = TA; TB(1:3,4) = TR.B(:);  % 不摆动的直线 A->B，姿态相同
qa = wr_ik_near(TA*Tinv,P,TR.q(:,find(w,1))); qb = wr_ik_near(TB*Tinv,P,qa);
u = linspace(0,1,401); dev = zeros(size(u));
for k=1:numel(u)
    T = wr_fk((qa + (qb-qa)*u(k)).',P)*P.Ttool; p = T(1:3,4).';
    d = p - TR.A; dev(k) = norm(d - dot(d,[0 1 0])*[0 1 0]);
end
lg('对比：直线 AB 仅用关节空间线性插补时，TCP 偏离直线最大 %.2f mm（笛卡尔插补时为 %.1e mm）\n', 1000*max(dev), 1000*max(vecnorm(Pw-Pref,2,2)));
fclose(fid);
% CSV 输出（每 5 点取 1 点）
k = 1:5:numel(TR.t);
writematrix([TR.t(k).' rad2deg(TR.q(:,k)).' rad2deg(TR.qd(:,k)).' rad2deg(TR.qdd(:,k)).' TR.seg(k).' 1000*TR.pd(k,:)], fullfile(out,'traj_joint.csv'));
writematrix([TR.weld_t.' 1000*TR.weld_s.' 1000*TR.weld_y.' 1000*TR.weld_p 1000*TR.weld_seam], fullfile(out,'traj_weld_tcp.csv'));
writematrix([u.' 1000*dev.'], fullfile(out,'jointspace_line_dev.csv'));
type(fullfile(out,'traj_log.txt'));
