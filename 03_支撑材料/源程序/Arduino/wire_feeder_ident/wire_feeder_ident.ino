// 送丝电机开环辨识：PWM 阶跃 0 -> 255 -> 0 -> 128 -> 0，记录输出轴转速
// 硬件：Arduino Uno + L298N（ENA=D5, IN1=D7, IN2=D8）+ 霍尔编码器减速电机（A=D2, B=D3）
const uint8_t ENA = 5, IN1 = 7, IN2 = 8;
const float CPR = 11.0 * 4.0 * 30.0;      // 每输出轴转计数 = PPR x 4 x 减速比 = 1320
volatile long cnt = 0;

void isrA() { uint8_t p = PIND; bool a = p & _BV(2), b = p & _BV(3); cnt += (a != b) ? 1 : -1; }
void isrB() { uint8_t p = PIND; bool a = p & _BV(2), b = p & _BV(3); cnt += (a == b) ? 1 : -1; }

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(2, INPUT_PULLUP); pinMode(3, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(2), isrA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(3), isrB, CHANGE);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  Serial.begin(115200);
  Serial.println(F("t_ms,pwm,rpm"));
}

uint8_t pwmAt(unsigned long t) {
  if (t < 200) return 0;
  if (t < 1700) return 255;
  if (t < 2700) return 0;
  if (t < 4200) return 128;
  return 0;
}

void loop() {
  static unsigned long tPrev = 0; static long cPrev = 0;
  unsigned long t = millis();
  if (t - tPrev >= 10) {
    noInterrupts(); long c = cnt; interrupts();
    float rpm = (c - cPrev) / CPR / ((t - tPrev) / 1000.0) * 60.0;
    cPrev = c; tPrev = t;
    uint8_t u = pwmAt(t);
    analogWrite(ENA, u);
    if (t <= 5000) { Serial.print(t); Serial.print(','); Serial.print(u); Serial.print(','); Serial.println(rpm, 1); }
  }
}
