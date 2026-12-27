%DYN_MAIN 关节力矩计算、电机/减速器选型校核
clear; P = wr_params(); out = fullfile('..','..','03_支撑材料','仿真数据');
js = fullfile('..','SolidWorks','mass_properties.json');
fid = fopen(fullfile(out,'dyn_log.txt'),'w','n','UTF-8'); lg = @(varargin) fprintf(fid, varargin{:});
[Mact, info] = wr_massprops(P, js);                                    % 实际焊枪
rp = 0.05; hp = 0.30; mp_ = 8;                         % 额定负载按 8 kg 圆柱体（R50 x 300 mm）计惯量
Icp = diag([mp_*(3*rp^2+hp^2)/12, mp_*(3*rp^2+hp^2)/12, mp_*rp^2/2]);
pay = struct('mass', mp_, 'com_flange', [0.03 0 0.20], 'Ic', Icp);   % 质心距法兰 200 mm，偏心 30 mm
[Mrat, inforat] = wr_massprops(P, js, pay);
% 额定工况：以 8 kg 负载替代焊枪，故从连杆6中扣除焊枪零件
S = jsondecode(fileread(js)); St = S(strcmp({S.name},'T1_焊枪'));
lg('焊枪（含防碰撞传感器）质量 %.2f kg，额定负载工况中以 8 kg 集中负载替代\n', St.mass);
tmp = fullfile(tempdir,'mp_noTorch.json'); fid2=fopen(tmp,'w','n','UTF-8'); fprintf(fid2,'%s',jsonencode(S(~strcmp({S.name},'T1_焊枪')))); fclose(fid2);
[Mrat, inforat] = wr_massprops(P, tmp, pay);
for i=1:6, lg('连杆%d 质量 %.2f kg（%s）\n', i, info(i).mass, info(i).parts); end
lg('运动部分总质量 %.1f kg；额定负载工况下连杆6合成质量 %.2f kg\n', sum([info.mass]), inforat(6).mass);
rbtA = wr_tree(P, Mact); rbtR = wr_tree(P, Mrat);
save(fullfile(out,'robot_models.mat'),'Mact','Mrat','info');
% ---------- 1. 焊接作业轨迹上的关节力矩（实际焊枪）
load(fullfile(out,'traj_weld.mat'),'TR');
N = numel(TR.t); tau = zeros(6,N);
for k=1:N, tau(:,k) = inverseDynamics(rbtA, TR.q(:,k), TR.qd(:,k), TR.qdd(:,k)); end
for j=1:6, lg('焊接作业轨迹 J%d：力矩 %.1f ~ %.1f N·m，RMS %.1f N·m\n', j, min(tau(j,:)), max(tau(j,:)), rms(tau(j,:))); end
k = 1:5:N; writematrix([TR.t(k).' tau(:,k).' TR.seg(k).'], fullfile(out,'tau_weld.csv'));
% ---------- 2. 选型工况：额定负载 8 kg，最大速度点到点运动（五次多项式，峰值速度=关节限速）
qA = deg2rad([-60 -40 -30 -120 -90 -150]); qB = deg2rad([60 80 40 120 90 150]);   % 大范围运动
dq = qB - qA; T = max(1.875*abs(dq)./P.vmax);                                     % 由最慢关节定时
Th = 1.0; dtc = 2e-3;                                                             % 两端停留 1 s
tm = 0:dtc:T; u = tm/T;
s = 10*u.^3-15*u.^4+6*u.^5; sd = (30*u.^2-60*u.^3+30*u.^4)/T; sdd = (60*u-180*u.^2+120*u.^3)/T^2;
Qc = [qA(:)+dq(:)*s, repmat(qB(:),1,round(Th/dtc)), qB(:)-dq(:)*s, repmat(qA(:),1,round(Th/dtc))];
Vc = [dq(:)*sd, zeros(6,round(Th/dtc)), -dq(:)*sd, zeros(6,round(Th/dtc))];
Ac = [dq(:)*sdd, zeros(6,round(Th/dtc)), -dq(:)*sdd, zeros(6,round(Th/dtc))];
t = (0:size(Qc,2)-1)*dtc; tp = zeros(6,numel(t)); vp = Vc;
for k=1:numel(t), tp(:,k) = inverseDynamics(rbtR, Qc(:,k), Vc(:,k), Ac(:,k)); end
lg('选型工况：额定负载 8 kg（质心距法兰 200 mm、偏心 30 mm），往返点到点运动单程 %.2f s，两端各停留 %.1f s，循环周期 %.2f s\n', T, Th, t(end));
% 静态最不利重力矩（网格搜索）
g2 = deg2rad(-90:5:150); g3 = deg2rad(-165:5:80); g5 = deg2rad(-135:15:135); Gmax = zeros(1,6);
for a=g2, for b=g3, for c=g5
    G = gravityTorque(rbtR, [0 a b 0 c 0].'); Gmax = max(Gmax, abs(G.'));
end, end, end
% 电机库（额定转速 3000 r/min，最高 5000 r/min，峰值转矩 = 3 倍额定）
Pm = [100 200 400 750 1000 1500 2000 3000]; Tn = Pm/(3000*2*pi/60); Tpk = 3*Tn;
ratio = [121 141 101 50 50 30]; eta = [0.80 0.80 0.80 0.75 0.75 0.75];
names = {'RV','RV','RV','谐波','谐波','谐波'};
SEL = zeros(6,12);
for j=1:6
    tpk = max(max(abs(tp(j,:))), Gmax(j));
    trms = sqrt(mean(tp(j,:).^2));
    nmax = max(abs(vp(j,:)))*ratio(j)*60/(2*pi);
    Tm_pk = tpk/(ratio(j)*eta(j)); Tm_rms = trms/(ratio(j)*eta(j));
    idx = find(Tn >= Tm_rms*1.2 & Tpk >= Tm_pk*1.2, 1);
    if isempty(idx), lg('J%d 无合适电机：电机侧 RMS %.2f / 峰值 %.2f N·m\n', j, Tm_rms, Tm_pk); idx = numel(Pm); end
    SEL(j,:) = [j rad2deg(P.vmax(j)) Gmax(j) tpk trms ratio(j) eta(j) nmax Tm_pk Pm(idx) Tn(idx) Tpk(idx)/Tm_pk];
    lg('J%d：最不利静力矩 %.1f，点到点峰值力矩 %.1f，RMS %.1f N·m；%s 减速比 %d，电机最高转速 %.0f r/min，电机侧峰值转矩 %.2f N·m → 选 %d W（额定 %.2f / 峰值 %.2f N·m），峰值转矩安全系数 %.2f\n', ...
        j, Gmax(j), max(abs(tp(j,:))), trms, names{j}, ratio(j), nmax, Tm_pk, Pm(idx), Tn(idx), Tpk(idx), Tpk(idx)/Tm_pk);
end
writematrix(SEL, fullfile(out,'motor_selection.csv'));
writematrix([t.' tp.'], fullfile(out,'tau_ptp_rated.csv'));
fclose(fid); type(fullfile(out,'dyn_log.txt'));
