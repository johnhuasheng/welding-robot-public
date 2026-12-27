%SERVO_CTCI 补充工况：外环带积分项的计算力矩法（CTC-I），检验其对模型参数偏差的鲁棒性
% 外环 a = qdd_ref + Kd*ed + Kp*e + Ki*∫e，按 (s+wn)^3 配置：Kd=3wn, Kp=3wn^2, Ki=wn^3
clear; P = wr_params(); out = fullfile('..','..','03_支撑材料','仿真数据');
js = fullfile('..','SolidWorks','mass_properties.json');
load(fullfile(out,'traj_weld.mat'),'TR');
Mn = wr_massprops(P, js);
Mp = wr_massprops(P, js, struct('mass',2,'com_flange',[0 0 0.20],'Ic',zeros(3)));
for i=1:6, Mp(i).mass = 1.15*Mp(i).mass; Mp(i).I = 1.15*Mp(i).I; end
rbt_ctrl = wr_tree(P, Mn); rbtN = wr_tree(P, Mn); rbtP = wr_tree(P, Mp);
nBodies = rbt_ctrl.NumBodies;
SEL = readmatrix(fullfile(out,'motor_selection.csv'));
tauMax = SEL(:,12).*SEL(:,9).*SEL(:,6).*SEL(:,7);
ref_q = [TR.t.' TR.q.']; ref_qd = [TR.t.' TR.qd.']; ref_qdd = [TR.t.' TR.qdd.'];
q0 = TR.q(:,1); qd0 = zeros(6,1); Ts = 1e-3; Tend = TR.t(end); dec = 2;
wn = 40;
KdC = 3*wn*ones(6,1); KpC = 3*wn^2*ones(6,1); KiC = wn^3*ones(6,1);
KpP = zeros(6,1); KdP = KpP; KiP = KpP; useCTC = 1;
mdl = 'wr_servo'; servo_build(mdl);
set_param([mdl '/Inverse Dynamics'],'SimulateUsing','Interpreted execution');
set_param([mdl '/Forward Dynamics'],'SimulateUsing','Interpreted execution');
cases = {'名义', rbtN; '偏差', rbtP};
fid = fopen(fullfile(out,'servo_log.txt'),'a','n','UTF-8'); lg = @(varargin) fprintf(fid, varargin{:});
lg('补充工况 CTC-I：外环加积分项，按 (s+wn)^3 配置 Kd=3wn=%d, Kp=3wn^2=%d, Ki=wn^3=%d（wn=%d rad/s）\n', 3*wn, 3*wn^2, wn^3, wn);
for c = 1:size(cases,1)
    rbt_plant = cases{c,2};
    tic; so = sim(mdl); tsim = toc;
    t = so.sim_t(:); q = so.sim_q; tau = so.sim_tau;
    if size(q,1) ~= numel(t), q = q.'; end
    if size(tau,1) ~= numel(t), tau = tau.'; end
    qr = interp1(TR.t, TR.q.', t); seg = interp1(TR.t, TR.seg, t, 'nearest');
    eq = rad2deg(q - qr);
    ep = zeros(numel(t),1); pr = interp1(TR.t, TR.pd, t);
    for k=1:numel(t), T = wr_fk(q(k,:),P)*P.Ttool; ep(k) = norm(T(1:3,4).' - pr(k,:)); end
    w = seg==3;
    lg('CTC-I / %s：仿真用时 %.1f s；焊接段 TCP 误差 最大 %.4f mm，RMS %.4f mm；全程 TCP 误差最大 %.4f mm；关节误差最大 %s deg；力矩饱和比例 %.2f%%\n', ...
        cases{c,1}, tsim, 1000*max(ep(w)), 1000*rms(ep(w)), 1000*max(ep), mat2str(round(max(abs(eq)),4)), ...
        100*mean(any(abs(tau) >= tauMax.'-1e-6,2)));
    writematrix([t 1000*ep eq tau], fullfile(out, sprintf('servo_CTCI_%s.csv', cases{c,1})));
end
fclose(fid);
set_param(mdl,'ZoomFactor','FitSystem');
print(['-s' mdl], '-dpng', '-r200', fullfile(out,'simulink_model.png'));
save_system(mdl); close_system(mdl);
type(fullfile(out,'servo_log.txt'));
