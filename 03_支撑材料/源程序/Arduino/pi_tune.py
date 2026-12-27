"""过程文件：送丝速度 PI 参数的离线核验。
IMC 整定：Kp = T/(K(λ+L))，Ki = Kp/T，取 K=1.178 (r/min)/PWM，T=0.224 s，λ=0.1 s，
L=0.03 s（辨识数据拟合的等效滞后，含测速窗口的影响），得 Kp≈1.46、Ki≈6.5。
本脚本用离散模型核验阶跃响应：电机本体的纯滞后取 0.02 s，40 ms 计数差测速窗口另行模拟（win=2，每格 20 ms）。"""
import numpy as np
K,tau,L=1.178,0.224,0.02; CPR=1320; dt=1e-4; Ts=0.02
def run(Kp,Ki,ff,win=2,T=3.0,steps=((0.2,63.7),(1.5,95.5))):
    n=int(T/dt); w=0; ang=0; u=0; buf=[0]*int(L/dt+1); I=0; cnt_hist=[0]*(win+1); out=[]
    nTs=int(Ts/dt); r=0
    for k in range(n):
        t=k*dt
        if k%nTs==0:
            r=0
            for ts,v in steps:
                if t>=ts: r=v
            c=int(ang*CPR); cnt_hist=cnt_hist[1:]+[c]
            meas=(cnt_hist[-1]-cnt_hist[0])/CPR/(win*Ts)*60
            e=r-meas; uu=ff*r/K+Kp*e+I
            if 0<uu<255 or (uu>=255 and e<0) or (uu<=0 and e>0): I+=Ki*e*Ts
            u=min(255,max(0,ff*r/K+Kp*e+I)); u=int(u)
            out.append((t,r,meas,u,w))
        buf.append(u); ue=buf.pop(0)
        w+= dt*(K*ue-w)/tau; ang+=w/60*dt
    return np.array(out)
def metr(o,ts=1.5,r0=63.7,r1=95.5):
    m=o[:,0]>=ts; t=o[m,0]-ts; w=o[m,4]
    os=(w.max()-r1)/(r1-r0)*100
    band=0.05*(r1-r0)
    bad=np.where(abs(w-r1)>band)[0]; tsr=t[bad[-1]] if len(bad) else 0
    rip=np.std(o[(o[:,0]>2.5),3])
    return os,tsr,rip
for Kp,Ki,ff in [(1.46,6.5,0),(1.46,6.5,1),(1.0,4.5,1),(0.8,3.6,1),(2.0,9,0),(1.2,5.4,0.5)]:
    o=run(Kp,Ki,ff); print(Kp,Ki,ff,'OS%% %.1f ts %.3f s  pwm std %.2f'%metr(o))
