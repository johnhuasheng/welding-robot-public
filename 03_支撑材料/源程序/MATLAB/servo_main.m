%SERVO_MAIN 关节伺服控制仿真：PID 与计算力矩法（CTC）对比，名义模型与参数偏差两种工况
clear; P = wr_params(); out = fullfile('..','..','03_支撑材料','仿真数据');
js = fullfile('..','SolidWorks','mass_properties.json');
load(fullfile(out,'traj_weld.mat'),'TR');
Mn = wr_massprops(P, js);                                     % 名义模型（与控制器一致）
Mp = wr_massprops(P, js, struct('mass',2,'com_flange',[0 0 0.20],'Ic',zeros(3)));   % 末端多 2 kg
for i=1:6, Mp(i).mass = 1.15*Mp(i).mass; Mp(i).I = 1.15*Mp(i).I; end               % 质量、惯量 +15%
rbt_ctrl = wr_tree(P, Mn); rbtN = wr_tree(P, Mn); rbtP = wr_tree(P, Mp);
nBodies = rbt_ctrl.NumBodies;
SEL = readmatrix(fullfile(out,'motor_selection.csv'));
tauMax = SEL(:,12).*SEL(:,9).*SEL(:,6).*SEL(:,7);                % 电机峰值转矩 x 减速比 x 效率
ref_q = [TR.t.' TR.q.']; ref_qd = [TR.t.' TR.qd.']; ref_qdd = [TR.t.' TR.qdd.'];
q0 = TR.q(:,1); qd0 = zeros(6,1); Ts = 1e-3; Tend = TR.t(end); dec = 2;
wn = 40; zeta = 1;
KpC = wn^2*ones(6,1); KdC = 2*zeta*wn*ones(6,1); KiC = zeros(6,1);   % 基本 CTC 不含积分项
Mq = massMatrix(rbt_ctrl, TR.q(:,find(TR.seg==3,1)));  Mj = diag(Mq);
KpP = Mj*wn^2; KdP = Mj*2*zeta*wn; KiP = KpP*wn/10;
mdl = 'wr_servo'; servo_build(mdl);
set_param([mdl '/Inverse Dynamics'],'SimulateUsing','Interpreted execution');
set_param([mdl '/Forward Dynamics'],'SimulateUsing','Interpreted execution');
cases = {'PID','名义'; 'CTC','名义'; 'PID','偏差'; 'CTC','偏差'};
fid = fopen(fullfile(out,'servo_log.txt'),'w','n','UTF-8'); lg = @(varargin) fprintf(fid, varargin{:});
lg('控制器：CTC 采用 Kp=wn^2, Kd=2*zeta*wn（wn=%d rad/s, zeta=%.1f）；PID 按焊接起点名义惯量对角元整定，带宽相同，Ki=Kp*wn/10\n', wn, zeta);
lg('PID 增益 Kp = %s\n', mat2str(round(KpP.',1)));
lg('力矩限幅 tauMax (N·m) = %s\n', mat2str(round(tauMax.',1)));
lg('参数偏差工况：被控对象连杆质量与惯量 +15%%，末端附加 2 kg；控制器仍用名义模型\n');
lg('求解器 ode4，步长 %.0f ms，仿真时长 %.2f s\n', 1000*Ts, Tend);
RES = struct();
for c = 1:size(cases,1)
    useCTC = double(strcmp(cases{c,1},'CTC'));
    if strcmp(cases{c,2},'名义'), rbt_plant = rbtN; else, rbt_plant = rbtP; end
    tic; so = sim(mdl); tsim = toc;
    t = so.sim_t(:); q = so.sim_q; tau = so.sim_tau;
    if size(q,1) ~= numel(t), q = q.'; end
    if size(tau,1) ~= numel(t), tau = tau.'; end
    qr = interp1(TR.t, TR.q.', t); seg = interp1(TR.t, TR.seg, t, 'nearest');
    eq = rad2deg(q - qr);
    % TCP 误差
    ep = zeros(numel(t),1); pr = interp1(TR.t, TR.pd, t);
    for k=1:numel(t), T = wr_fk(q(k,:),P)*P.Ttool; ep(k) = norm(T(1:3,4).' - pr(k,:)); end
    w = seg==3;
    lg('%s / %s：仿真用时 %.1f s；焊接段 TCP 误差 最大 %.4f mm，RMS %.4f mm；全程 TCP 误差最大 %.4f mm；关节误差最大 %s deg；力矩饱和比例 %.2f%%\n', ...
        cases{c,1}, cases{c,2}, tsim, 1000*max(ep(w)), 1000*rms(ep(w)), 1000*max(ep), mat2str(round(max(abs(eq)),4)), ...
        100*mean(any(abs(tau) >= tauMax.'-1e-6,2)));
    RES(c).name = [cases{c,1} '_' cases{c,2}]; RES(c).t = t; RES(c).ep = ep; RES(c).eq = eq; RES(c).tau = tau;
    writematrix([t 1000*ep eq tau], fullfile(out, sprintf('servo_%s_%s.csv', cases{c,1}, cases{c,2})));
end
fclose(fid);
save(fullfile(out,'servo_results.mat'),'RES','-v7.3');
% 模型截图
set_param(mdl,'ZoomFactor','FitSystem');
print(['-s' mdl], '-dpng', '-r200', fullfile(out,'simulink_model.png'));
save_system(mdl); close_system(mdl);
type(fullfile(out,'servo_log.txt'));
