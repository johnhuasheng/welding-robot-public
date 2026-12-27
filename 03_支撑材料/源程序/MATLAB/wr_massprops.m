function [M, info] = wr_massprops(P, jsonfile, extra)
%WR_MASSPROPS 读取 SolidWorks 导出的零件质量属性，按连杆合并并换算到 rigidBodyTree 的 body 坐标系
% extra（可选）：在连杆6上附加负载 struct('mass',m,'com_flange',[x y z]) —— 位置为法兰坐标系
S = jsondecode(fileread(jsonfile));
[~,F0] = wr_fk(zeros(1,6),P); Fprev = cat(3, eye(4), F0);   % Fprev(:,:,i) = 坐标系{i-1}
M = struct('mass',{},'com',{},'I',{}); info = struct('link',{},'mass',{},'parts',{});
for i = 1:6
    sel = S([S.link]==i); m = 0; c = zeros(3,1); names = {};
    for k=1:numel(sel), m = m + sel(k).mass; c = c + sel(k).mass*sel(k).com(:); names{end+1}=sel(k).name; end %#ok<AGROW>
    pts = sel; 
    if i==6 && nargin>2 && ~isempty(extra)
        Tfl = F0(:,:,6); pe = Tfl*[extra.com_flange(:);1];
        Icw = Tfl(1:3,1:3)*extra.Ic*Tfl(1:3,1:3).'; Icw = diag(diag(Icw)) - (Icw - diag(diag(Icw)));  % 与 SolidWorks 约定一致（后面统一取负）
        pts(end+1).mass = extra.mass; pts(end).com = pe(1:3).'; pts(end).Ic = reshape(Icw.',1,9); pts(end).name='额定负载';
        m = m + extra.mass; c = c + extra.mass*pe(1:3); names{end+1}='额定负载';
    end
    c = c/m; Ic = zeros(3);
    for k=1:numel(pts)
        r = pts(k).com(:) - c; Ik = reshape(pts(k).Ic,3,3).';
        Ik = diag(diag(Ik)) - (Ik - diag(diag(Ik)));   % SolidWorks 输出的惯性积为 +∫xy dm，张量非对角元取负
        Ic = Ic + Ik + pts(k).mass*(r.'*r*eye(3) - r*r.');
    end
    % body_i 坐标系（零位）：坐标系{i-1} 绕 z 转 off_i
    B = Fprev(:,:,i) * [rotz_(P.off(i)) zeros(3,1); 0 0 0 1];
    R = B(1:3,1:3); cb = R.'*(c - B(1:3,4)); Icb = R.'*Ic*R;
    Io = Icb + m*(cb.'*cb*eye(3) - cb*cb.');
    M(i).mass = m; M(i).com = cb.'; M(i).I = [Io(1,1) Io(2,2) Io(3,3) Io(2,3) Io(1,3) Io(1,2)];
    info(i).link = i; info(i).mass = m; info(i).parts = strjoin(names,'+');
end
end
function R = rotz_(t), R = [cos(t) -sin(t) 0; sin(t) cos(t) 0; 0 0 1]; end
