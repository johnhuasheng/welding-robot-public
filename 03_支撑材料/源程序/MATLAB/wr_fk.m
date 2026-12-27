function [T, Ts] = wr_fk(q, P)
%WR_FK 正运动学，返回法兰位姿 T 与各连杆坐标系 Ts(:,:,1..6)
T = eye(4); Ts = zeros(4,4,6);
for i = 1:6
    th = q(i) + P.off(i);
    ct = cos(th); st = sin(th); ca = cos(P.alpha(i)); sa = sin(P.alpha(i));
    A = [ct -st*ca  st*sa P.a(i)*ct;
         st  ct*ca -ct*sa P.a(i)*st;
         0   sa     ca    P.d(i);
         0   0      0     1];
    T = T*A; Ts(:,:,i) = T;
end
end
