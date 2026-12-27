function [q, ok] = wr_ik_near(T, P, qref)
%WR_IK_NEAR 在关节限位内选取与参考关节角最近的逆解（处理 2*pi 周期）
Q = wr_ik(T, P); ok = false; q = qref(:); best = inf;
for k = 1:size(Q,2)
    qk = Q(:,k);
    for j = [4 6]                                % 腕部关节可取 +-2pi 等价角
        cand = qk(j) + 2*pi*(-1:1);
        [~,ii] = min(abs(cand - qref(j))); qk(j) = cand(ii);
    end
    if any(qk < P.qmin(:)-1e-9) || any(qk > P.qmax(:)+1e-9), continue; end
    dist = sum((qk - qref(:)).^2 .* [1 1 1 0.5 0.5 0.3]');
    if dist < best, best = dist; q = qk; ok = true; end
end
end
