// 学习用：双电机遥操作（力反馈），适配灯哥开源 FOC V3 Plus，M0 和 M1 两个电机
//
// 两个电机之间像连了一根虚拟弹簧 + 阻尼：
//   误差 e = M1 角度 - M0 角度，速度差 ev = M1 速度 - M0 速度
//   I = kp·e + kd·ev                     （安，弹簧 + 阻尼）
//   M0 的 Iq = +I（被拉向 M1），M1 的 Iq = -I（被拉向 M0），力大小相等、方向相反
//   再用 10_estimated_current 测的公式换成电压：Uq = R·Iq + Ke·自己的转速
// 所以掰 M0，M1 会跟着转；捏住 M1 不让动，M0 那边就会感觉到被拽住
//
// 这个例程不用灯哥的库，两个电机写在同一个文件里：
//   M0：PWM 32/33/25，编码器 I2C SDA 19 / SCL 18（Wire）
//   M1：PWM 26/27/14，编码器 I2C SDA 23 / SCL 5（Wire1）
//   两个驱动共用使能脚 GPIO12
//
// 串口 115200 命令（输入后按回车）：
//   kp=0.3     弹簧硬度（安/弧度），误差 30° 时约 0.15A
//   kd=0.004   阻尼（安/(弧度/秒)）
//   emf=1      1 = 补反电动势（更“透明”），0 = 不补（多一份阻尼，更粘手）
//   z          重新对齐：把两个电机现在的位置当作“对齐”
//   s          打印状态
//   push=0.05  测试用：给 M0 额外加 0.05A 推 300ms，看 M1 跟不跟，打印过程
//
// 图书馆安静模式：每个电机电流最多 ±0.15A，电压最多 ±2V
//
// 实测（kp=0.3 kd=0.004 emf=1，每秒约 1000 多轮）：静止时两边误差 < 0.3°，电流约 0.001A，不抖
//   push=0.06：M0 被推着转了一圈多，M1 一路跟着，落后约 5～6°，弹簧电流约 0.03A（推力一半传给了 M1）
//   推力撤掉后 20ms 内误差回到 < 1°，两个电机一起滑行停下
// 坑：M1 编码器的 I2C 偶尔会读失败（实测 8 秒内 15 次），原来的 while 等待会让程序永远卡住，
//   两个电机都变得没力。现在读失败就沿用上次角度，连续失败 20 次才松手

#include <Arduino.h>
#include <Wire.h>

const int ENABLE_PIN = 12;
const float VBUS = 12;
const int PP = 7;
const float R = 8.26;                    // 欧（10_estimated_current 实测）
const float KE = 0.262f / (2 * PI);      // 伏/(弧度/秒)
const float MAX_I = 0.15, MAX_V = 2.0;

float kp = 0.3, kd = 0.004;
bool emf_comp = true;

struct Motor {
  int pa, pb, pc;
  TwoWire *wire;
  int dir;
  float zero_el = 0;
  float prev_raw = 0;
  long turns = 0;
  float angle = 0, vel = 0, prev_angle = 0;    // 弧度，弧度/秒
  float el = 0;

  unsigned long i2c_errors = 0;   // 读编码器失败的总次数
  int bad_in_row = 0;             // 连续失败次数
  float missed_dt = 0;

  // AS5600 一次读两个字节，0～2π。读失败返回 -1
  // 原来的写法是 while (available() < 2); 一旦 I2C 出错就永远卡在这里，
  // 控制循环停了，PWM 停在最后的值，电机就“没力”了。所以要检查返回值
  float readRaw() {
    wire->beginTransmission(0x36);
    wire->write(0x0C);
    if (wire->endTransmission(false) != 0) return -1;
    if (wire->requestFrom(0x36, 2) != 2 || wire->available() < 2) return -1;
    int hi = wire->read(), lo = wire->read();
    return (((hi << 8) | lo) & 0x0FFF) * (2 * PI / 4096);
  }

  void update(float dt) {
    float raw = readRaw();
    if (raw < 0) {                // 这次没读到：沿用上次的角度
      i2c_errors++; bad_in_row++; missed_dt += dt;   // 这段时间记下来，下次算速度时补上
      return;
    }
    bad_in_row = 0;
    dt += missed_dt; missed_dt = 0;
    float d = raw - prev_raw;
    if (d > 0.8f * 2 * PI) turns--;
    if (d < -0.8f * 2 * PI) turns++;
    prev_raw = raw;
    angle = turns * 2 * PI + raw;
    if (dt > 0) vel += dt / (0.005f + dt) * ((angle - prev_angle) / dt - vel);   // 5ms 低通
    prev_angle = angle;
    float e = fmodf(dir * PP * raw - zero_el, 2 * PI);
    el = e < 0 ? e + 2 * PI : e;
  }

  void setDQ(float Ud, float Uq, float th) {
    float c = cosf(th), s = sinf(th);
    float Ua = Ud * c - Uq * s, Ub = Ud * s + Uq * c;          // 帕克逆变换
    float a = Ua, b = (sqrtf(3) * Ub - Ua) / 2, cc = (-Ua - sqrtf(3) * Ub) / 2;   // 克拉克逆变换
    ledcWrite(pa, constrain((a + VBUS / 2) / VBUS, 0.0f, 1.0f) * 255);
    ledcWrite(pb, constrain((b + VBUS / 2) / VBUS, 0.0f, 1.0f) * 255);
    ledcWrite(pc, constrain((cc + VBUS / 2) / VBUS, 0.0f, 1.0f) * 255);
  }

  void begin() {
    ledcAttach(pa, 30000, 8);
    ledcAttach(pb, 30000, 8);
    ledcAttach(pc, 30000, 8);
  }

  // 把电流换成电压：Uq = R·Iq + Ke·转速
  void setCurrent(float iq) {
    float uq = R * iq + (emf_comp ? KE * vel : 0);
    setDQ(0, constrain(uq, -MAX_V, MAX_V), el);
  }
};

Motor m0{32, 33, 25, &Wire, 1};
Motor m1{26, 27, 14, &Wire1, 1};
float offset = 0;                // 对齐时 M1 和 M0 的角度差
unsigned long prev_us = 0;

// push 测试的记录：每 5ms 一个点，共 80 个 = 400ms
const int LOG_N = 80;
float lg_a0[LOG_N], lg_a1[LOG_N], lg_i[LOG_N];
int log_i = LOG_N, print_step = -1;
unsigned long log_next_us = 0, push_until_us = 0;
float push_i = 0;
float last_I = 0;

void alignBoth() {
  // 两个电机同时：在电角度 0° 方向加 3V，转子被吸过去，记下这时的电角度当零点
  m0.setDQ(3, 0, 0);
  m1.setDQ(3, 0, 0);
  delay(1500);
  m0.zero_el = 0; m1.zero_el = 0;
  m0.update(0); m1.update(0);
  m0.zero_el = m0.el; m1.zero_el = m1.el;
  m0.setDQ(0, 0, 0);
  m1.setDQ(0, 0, 0);
  Serial.printf("零点电角度：M0 %.2f  M1 %.2f\n", m0.zero_el, m1.zero_el);
}

void syncZero() {
  offset = m1.angle - m0.angle;
  Serial.printf(">>> 已对齐（M1 - M0 = %.1f°）\n", offset * 180 / PI);
}

void printStatus() {
  Serial.printf("M0 %.1f°  M1 %.1f°  误差 %.2f°  电流 %.3fA  kp=%.3f kd=%.4f emf=%d  编码器读失败 M0 %lu 次 M1 %lu 次\n",
                m0.angle * 180 / PI, (m1.angle - offset) * 180 / PI,
                (m1.angle - offset - m0.angle) * 180 / PI, last_I, kp, kd, emf_comp, m0.i2c_errors, m1.i2c_errors);
}

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.startsWith("kp=")) { kp = line.substring(3).toFloat(); Serial.printf("kp = %.3f\n", kp); }
      else if (line.startsWith("kd=")) { kd = line.substring(3).toFloat(); Serial.printf("kd = %.4f\n", kd); }
      else if (line.startsWith("emf=")) { emf_comp = line.substring(4).toInt() != 0; Serial.printf("补反电动势 = %d\n", emf_comp); }
      else if (line == "z") syncZero();
      else if (line == "s") printStatus();
      else if (line.startsWith("push=")) {
        push_i = constrain(line.substring(5).toFloat(), -MAX_I, MAX_I);
        push_until_us = micros() + 300000;
        log_i = 0; log_next_us = micros(); print_step = -1;
      }
      line = "";
    } else {
      line += c;
    }
  }
}

void printLogStep() {
  if (print_step < 0 || Serial.availableForWrite() < 100) return;
  if (print_step == 0) {
    Serial.printf("push %.3fA 300ms（kp=%.3f kd=%.4f emf=%d），每 20ms 一行：\n", push_i, kp, kd, emf_comp);
  } else {
    int i = (print_step - 1) * 4;
    if (i >= LOG_N) { print_step = -1; return; }
    Serial.printf("  %3dms  M0 %7.1f°  M1 %7.1f°  误差 %6.1f°  弹簧电流 %6.3fA\n",
                  i * 5, lg_a0[i], lg_a1[i], lg_a1[i] - lg_a0[i], lg_i[i]);
  }
  print_step++;
}

void setup() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  pinMode(ENABLE_PIN, OUTPUT);
  m0.begin(); m1.begin();
  Wire.begin(19, 18, 400000UL);
  Wire1.begin(23, 5, 400000UL);
  Wire.setTimeOut(5);                    // I2C 最多等 5ms，出错就放弃这一次
  Wire1.setTimeOut(5);
  delay(500);
  digitalWrite(ENABLE_PIN, HIGH);
  m0.prev_raw = m0.readRaw(); m1.prev_raw = m1.readRaw();
  alignBoth();
  delay(300);
  for (int i = 0; i < 20; i++) { m0.update(0); m1.update(0); }   // 让角度和圈数稳定
  m0.prev_angle = m0.angle; m1.prev_angle = m1.angle;
  m0.vel = m1.vel = 0;
  syncZero();
  prev_us = micros();
}

void loop() {
  unsigned long now = micros();
  float dt = (now - prev_us) * 1e-6f;
  prev_us = now;
  m0.update(dt);
  m1.update(dt);

  // 虚拟弹簧 + 阻尼
  float e = (m1.angle - offset) - m0.angle;
  float ev = m1.vel - m0.vel;
  float I = constrain(kp * e + kd * ev, -MAX_I, MAX_I);
  last_I = I;
  float extra = (long)(push_until_us - now) > 0 ? push_i : 0;   // push 测试
  // 某个编码器连续 20 次读不到：角度不可信，两边都松手，等它恢复
  static bool sensor_lost = false;
  if (m0.bad_in_row > 20 || m1.bad_in_row > 20) {
    if (!sensor_lost) Serial.printf(">>> 编码器读不到（M0 连续 %d 次，M1 连续 %d 次），先松手\n", m0.bad_in_row, m1.bad_in_row);
    sensor_lost = true;
    I = 0; extra = 0;
  } else if (sensor_lost) {
    sensor_lost = false;
    Serial.println(">>> 编码器恢复");
  }
  m0.setCurrent(constrain(I + extra, -MAX_I, MAX_I));
  m1.setCurrent(-I);

  if (log_i < LOG_N && (long)(now - log_next_us) >= 0) {
    lg_a0[log_i] = m0.angle * 180 / PI;
    lg_a1[log_i] = (m1.angle - offset) * 180 / PI;
    lg_i[log_i] = I;
    log_i++;
    log_next_us += 5000;
    if (log_i == LOG_N) print_step = 0;
  }
  readCommand();
  printLogStep();
}
