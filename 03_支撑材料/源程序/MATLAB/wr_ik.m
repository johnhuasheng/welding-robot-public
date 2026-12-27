function Q = wr_ik(T, P)
%WR_IK 解析逆运动学（球腕，Pieper 准则），输入法兰位姿 T，输出最多 8 组解 Q(6,k)
a1=P.a(1); a2=P.a(2); a3=P.a(3); d1=P.d(1); d4=P.d(4); d6=P.d(6);
R = T(1:3,1:3); p = T(1:3,4);
pw = p - d6*R(:,3);                         % 腕心
L = hypot(a3,d4); beta = atan2(d4,a3);
Q = zeros(6,0);
for s1 = [0 1]
    th1 = atan2(pw(2),pw(1)) + s1*pi;
    r = cos(th1)*pw(1) + sin(th1)*pw(2) - a1;
    s = pw(3) - d1;
    K = (r^2 + s^2 - a2^2 - L^2)/(2*a2);
    if abs(K) > L, continue; end
    for s3 = [1 -1]
        th3 = s3*acos(K/L) - beta;
        A = a2 + a3*cos(th3) - d4*sin(th3);
        B = a3*sin(th3) + d4*cos(th3);
        c2 = (A*r - B*s)/(A^2+B^2);  sn2 = -(B*r + A*s)/(A^2+B^2);
        th2 = atan2(sn2,c2);
        q123 = [th1 th2 th3] - P.off(1:3);
        [~,Ts] = wr_fk([q123 0 0 0], P);
        R03 = Ts(1:3,1:3,3);
        R36 = R03.'*R;
        % R36(:,3) = [-c4 s5, -s4 s5, c5];  R36(3,:) = [s5 c6, -s5 s6, c5]
        for s5 = [1 -1]
            th5 = atan2(s5*hypot(R36(1,3),R36(2,3)), R36(3,3));
            if abs(sin(th5)) < 1e-9            % 腕部奇异：取 th4 = 0
                th4 = 0; th6 = atan2(R36(2,1),R36(1,1));
            elseif s5 > 0
                th4 = atan2(-R36(2,3),-R36(1,3)); th6 = atan2(-R36(3,2),R36(3,1));
            else
                th4 = atan2( R36(2,3), R36(1,3)); th6 = atan2( R36(3,2),-R36(3,1));
            end
            q = [q123 th4 th5 th6] - [0 0 0 P.off(4:6)];
            q = atan2(sin(q),cos(q));
            Q(:,end+1) = q(:); %#ok<AGROW>
        end
    end
end
end
