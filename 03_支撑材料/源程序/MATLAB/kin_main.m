%KIN_MAIN 正/逆运动学验证与工作空间分析
clear; rng(2026);
P = wr_params(); out = fullfile('..','..','03_支撑材料','仿真数据'); if ~exist(out,'dir'), mkdir(out); end
fid = fopen(fullfile(out,'kin_log.txt'),'w','n','UTF-8');
lg = @(varargin) fprintf(fid, varargin{:});
rbt = wr_tree(P);
% ---- 1. 零位与主要尺寸
[T0,Ts0] = wr_fk(zeros(1,6),P);
lg('零位法兰位置 (mm): %.1f %.1f %.1f\n', 1000*T0(1:3,4));
lg('零位腕心位置 (mm): %.1f %.1f %.1f\n', 1000*Ts0(1:3,4,5));
lg('腕点最大工作半径（理论）a1+a2+sqrt(a3^2+d4^2) = %.1f mm\n', 1000*(P.a(1)+P.a(2)+hypot(P.a(3),P.d(4))));
% ---- 2. 自编正解与 RST 正解对比
e_fk = 0;
for k = 1:500
    q = P.qmin + rand(1,6).*(P.qmax-P.qmin);
    T1 = wr_fk(q,P); T2 = getTransform(rbt, q(:), 'flange');
    e_fk = max(e_fk, norm(T1-T2,'fro'));
end
lg('自编D-H正解与RST getTransform 最大差值 (Frobenius): %.3e\n', e_fk);
% ---- 3. 解析逆解验证
N = 1000; ep = zeros(N,1); eo = zeros(N,1); nsol = zeros(N,1); eq = zeros(N,1); t_an = 0;
for k = 1:N
    q = P.qmin + rand(1,6).*(P.qmax-P.qmin);
    T = wr_fk(q,P);
    tic; Q = wr_ik(T,P); t_an = t_an + toc;
    nsol(k) = size(Q,2);
    perr = zeros(1,size(Q,2)); oerr = perr; dq = perr;
    for m = 1:size(Q,2)
        Tm = wr_fk(Q(:,m).',P);
        perr(m) = norm(Tm(1:3,4)-T(1:3,4));
        oerr(m) = norm(Tm(1:3,1:3)-T(1:3,1:3),'fro');
        d = Q(:,m).'-q; d = atan2(sin(d),cos(d)); dq(m) = norm(d);
    end
    ep(k) = max(perr); eo(k) = max(oerr); eq(k) = min(dq);
end
lg('解析逆解：%d 个随机位姿，每个位姿解的数目 最小/最大 = %d/%d\n', N, min(nsol), max(nsol));
lg('  全部解回代位置误差最大 %.3e mm，姿态误差最大 %.3e\n', 1000*max(ep), max(eo));
lg('  原关节角被找回（最小关节差<1e-6 rad）的比例 %.1f %%\n', 100*mean(eq<1e-6));
lg('  平均单次求解时间 %.3f ms\n', 1000*t_an/N);
% ---- 4. 与 RST 数值逆解对比
ik = inverseKinematics('RigidBodyTree',rbt); w = [1 1 1 1 1 1];
Nn = 100; en = zeros(Nn,1); tn = 0;
for k = 1:Nn
    q = P.qmin + rand(1,6).*(P.qmax-P.qmin);
    T = wr_fk(q,P);
    tic; [qs,info] = ik('flange', T, w, P.qhome(:)); tn = tn + toc;
    Tm = wr_fk(qs.',P); en(k) = norm(Tm(1:3,4)-T(1:3,4));
end
lg('RST 数值逆解（BFGS，初值=原点姿态）%d 次：平均 %.2f ms，位置误差中位数 %.3e mm，最大 %.3e mm\n', Nn, 1000*tn/Nn, 1000*median(en), 1000*max(en));
% ---- 5. 工作空间（蒙特卡洛，腕点）
Nw = 50000; qs = P.qmin(1:3) + rand(Nw,3).*(P.qmax(1:3)-P.qmin(1:3));
W = zeros(Nw,3);
for k = 1:Nw
    [~,Ts] = wr_fk([qs(k,:) 0 0 0],P); W(k,:) = Ts(1:3,4,5).';
end
rr = hypot(W(:,1),W(:,2)); R3 = vecnorm(W - [0 0 P.d(1)],2,2);
lg('工作空间：腕点水平半径最大 %.1f mm；z 范围 %.1f ~ %.1f mm\n', 1000*max(rr), 1000*min(W(:,3)), 1000*max(W(:,3)));
writematrix([qs W], fullfile(out,'workspace_wrist.csv'));
% 侧视剖面（q1=0）的包络点：q2,q3 网格
[g2,g3] = meshgrid(linspace(P.qmin(2),P.qmax(2),241), linspace(P.qmin(3),P.qmax(3),241));
S = zeros(numel(g2),2);
for k = 1:numel(g2)
    [~,Ts] = wr_fk([0 g2(k) g3(k) 0 0 0],P); S(k,:) = Ts([1 3],4,5).';
end
writematrix(S, fullfile(out,'workspace_section_xz.csv'));
fclose(fid);
type(fullfile(out,'kin_log.txt'));
