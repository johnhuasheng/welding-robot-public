# Velxio 送丝机电路仿真说明

- 平台：velxio.dev 在线仿真器（Arduino Uno，avr-gcc 编译，SPICE 电路网络 12 个节点）
- 元件：Arduino Uno、L298N 双 H 桥驱动模块、带霍尔编码器的减速直流电机（PPR 11，减速比 30:1，输出轴每转 1320 计数）、12 V 铅酸电池、电位器（A5）、按钮（D4，焊枪开关）
- 接线：ENA→D5（PWM），IN1→D7，IN2→D8，编码器 A→D2，B→D3（两路外部中断，四倍频计数），OUT1/OUT2→电机，电池 12 V→L298N 12V，各地线共地；D13 板载 LED 指示保护气阀

| 文件 | 内容 |
|---|---|
| velxio_ident_raw.csv | 开环辨识：PWM 0→255→0→128→0 阶跃，10 ms 采样输出轴转速（程序 04/Arduino/wire_feeder_ident） |
| velxio_feeder_closedloop.csv | 闭环送丝 + 起弧/收弧时序：20 ms 一行，t_ms, state(0 空闲 1 提前送气 2 慢送丝 3 焊接 4 填弧坑 5 回烧 6 滞后断气), 给定速度, 实测速度 (m/min), PWM, 气阀（程序 04/Arduino/wire_feeder） |
| feeder_metrics.txt | 由上表计算的性能指标 |
| 截图 *.png | Velxio 中的电路与运行截图 |

辨识结果（最小二乘拟合一阶加纯滞后模型）：PWM 255 时稳态 299.3 r/min，PWM 128 时 150.4 r/min，增益 K≈1.178 (r/min)/PWM；时间常数 T≈0.224 s（两次阶跃拟合分别为 0.2237 s、0.2231 s，断电滑行拟合 0.233 s），等效滞后约 0.03 s（含 10 ms 测速窗口）。
PI 参数按 IMC 法整定（期望闭环时间常数 λ=0.1 s）：Kp=T/[K(λ+L)]≈1.46 PWM/(r/min)，Ti=T，Ki=Kp/Ti≈6.5。

串口数据由 Velxio 串口监视器读出后原样保存，未做修改。

注：重复运行时，同一时刻的测速值可能相差约 1 个计数（0.1 m/min 量级），这是仿真器事件调度与测速窗口对齐不同造成的；论文中的数据取自第一次完整运行，即 velxio_feeder_closedloop.csv。
