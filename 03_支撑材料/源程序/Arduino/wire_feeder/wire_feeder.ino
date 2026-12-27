// 弧焊送丝机控制器：送丝速度 PI 闭环 + 起弧/收弧时序状态机
// 硬件：Arduino Uno + L298N（ENA=D5, IN1=D7, IN2=D8）+ 霍尔编码器减速电机（A=D2, B=D3，CPR=1320）
//       焊枪开关 D4（按下为低）、送丝速度电位器 A5、D13 指示保护气电磁阀
// 被控对象由开环辨识得到：K=1.178 (r/min)/PWM，T=0.224 s；PI 按 IMC 整定（lambda=0.1 s）
const uint8_t ENA = 5, IN1 = 7, IN2 = 8, BTN = 4, GAS = 13, POT = A5;
const float CPR = 1320.0, KPLANT = 1.178;
const float KP = 1.46, KI = 6.5, TS = 0.02;        // 控制周期 20 ms
const float RPM_PER_MMIN = 1000.0 / (PI * 30.0);    // 送丝轮直径 30 mm：1 m/min = 10.61 r/min
const bool DEMO = true;                              // 演示模式：程序自动给出焊枪开关动作，便于复现
enum St { IDLE, PRE_FLOW, RUN_IN, WELD, CRATER, BURN_BACK, POST_FLOW };
volatile long cnt = 0;
long cHist[3] = {0, 0, 0};
float integ = 0;
St st = IDLE; unsigned long tSt = 0;

void isrA() { uint8_t p = PIND; bool a = p & _BV(2), b = p & _BV(3); cnt += (a != b) ? 1 : -1; }
void isrB() { uint8_t p = PIND; bool a = p & _BV(2), b = p & _BV(3); cnt += (a == b) ? 1 : -1; }

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(GAS, OUTPUT);
  pinMode(BTN, INPUT_PULLUP); pinMode(2, INPUT_PULLUP); pinMode(3, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), isrA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(3), isrB, CHANGE);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  Serial.begin(115200);
  Serial.println(F("t_ms,state,ref_mmin,v_mmin,pwm,gas"));
}

bool trigger(unsigned long t) {
  if (DEMO) return t >= 500 && t < 4500;             // 0.5 s 按下焊枪开关，4.5 s 松开
  return digitalRead(BTN) == LOW;
}

float weldSet(unsigned long t) {
  if (DEMO) return (t - tSt < 1500) ? 6.0 : 9.0;    // 焊接中途把送丝速度由 6 m/min 调到 9 m/min
  return 2.0 + 10.0 * analogRead(POT) / 1023.0;      // 电位器给定 2~12 m/min
}

void go(St s, unsigned long t) { st = s; tSt = t; }

void loop() {
  static unsigned long tPrev = 0;
  unsigned long t = millis();
  if (t - tPrev < 20) return;
  tPrev = t;
  noInterrupts(); long c = cnt; interrupts();
  cHist[0] = cHist[1]; cHist[1] = cHist[2]; cHist[2] = c;
  float rpm = (cHist[2] - cHist[0]) / CPR / (2 * TS) * 60.0;   // 40 ms 滑动窗口测速
  bool trg = trigger(t); unsigned long dt = t - tSt;
  switch (st) {                                                 // 起弧/收弧时序
    case IDLE:      if (trg) go(PRE_FLOW, t); break;
    case PRE_FLOW:  if (dt >= 300) go(RUN_IN, t); break;        // 提前送气 300 ms
    case RUN_IN:    if (dt >= 500) go(WELD, t); break;          // 慢送丝引弧 500 ms
    case WELD:      if (!trg) go(CRATER, t); break;
    case CRATER:    if (dt >= 400) go(BURN_BACK, t); break;     // 填弧坑 400 ms
    case BURN_BACK: if (dt >= 150) go(POST_FLOW, t); break;     // 停丝回烧 150 ms
    case POST_FLOW: if (dt >= 800) go(IDLE, t); break;          // 滞后断气 800 ms
  }
  float vref = 0;
  if (st == RUN_IN) vref = 2.0;
  else if (st == WELD) vref = weldSet(t);
  else if (st == CRATER) vref = 3.0;
  bool gas = (st != IDLE);
  digitalWrite(GAS, gas);
  float rref = vref * RPM_PER_MMIN;
  int pwm = 0;
  if (rref > 0) {
    float e = rref - rpm;
    float u = KP * e + integ;
    if ((u < 255 || e < 0) && (u > 0 || e > 0)) integ += KI * e * TS;   // 条件积分抗饱和
    u = KP * e + integ;
    pwm = constrain((int)(u + 0.5), 0, 255);
  } else {
    integ = 0;
  }
  analogWrite(ENA, pwm);
  if (t <= 7000) {
    Serial.print(t); Serial.print(','); Serial.print((int)st); Serial.print(',');
    Serial.print(vref, 1); Serial.print(','); Serial.print(rpm / RPM_PER_MMIN, 2); Serial.print(',');
    Serial.print(pwm); Serial.print(','); Serial.println(gas ? 1 : 0);
  }
}
