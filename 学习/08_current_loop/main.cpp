// 学习用：电流闭环（FOC 电流环），适配灯哥开源 FOC V3 Plus，用 M1 口
//
// 每一轮 loop()：
//   1. 读电角度 θ 和 A、B 两相电流，Ic = -Ia - Ib
//   2. 克拉克 + 帕克变换，得到 Id、Iq，再轻轻低通滤波（ADC 噪声大）
//   3. 两个 PI：Ud = PI(Id目标 - Id)，Uq = PI(Iq目标 - Iq)
//   4. setDQ(Ud, Uq, θ) 输出三相电压
// 平时 Id 目标 = 0（d 轴电流不产生力矩，白白发热），Iq 目标 = 你给的电流（力矩 ∝ Iq）
//
// 串口 115200 命令（输入后按回车）：
//   q=0.05   Iq 目标 0.05A（会转起来：空载时没有负载顶着，会一直加速到电压上限）
//   d=0.1    Id 目标 0.1A、Iq 目标 0：转子被吸住不动，最适合看电流环的阶跃响应
//   0        两个目标都回到 0
//   kp=3     电流环 Kp（伏/安），两个环共用
//   ki=3000  电流环 Ki（伏/(安·秒)），改时积分清零
// 每次给 q= 或 d= 都会记录接下来 50ms 的电流和电压（每 1ms 一行），然后打印
// 平时每 500ms 打印一行平均值
//
// 图书馆安静模式：电流最多 ±0.15A，电压最多 1.5V，转速超过 3 圈/秒自动把目标电流归零
//
// 实测（M1，Kp=3 Ki=3000，每秒约 1400 轮）：d=0.1 约 2ms 到 0.1A，5ms 内稳住，误差 < 0.001A
// d=-0.1 会失控：磁场和磁铁反着，转子想翻半圈，可控制器跟着转子把磁场也转走，
// 只要角度有一点误差就一直追着转，最后加速到电压上限（约 7 圈/秒）。所以加了超速保护

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;   // M1 电机实测是 1
int Motor_PP = 7;     // 电机极对数
const int ENABLE_PIN = 12;
const float MAX_V = 1.5;         // 电压上限（伏）
const float MAX_I = 0.15;        // 电流目标上限（安）

// 电流采样（同 07_current_sense，M1 口）
const int PIN_IA = 35;
const int PIN_IB = 34;
const float AMPS_PER_VOLT = 1.0f / (0.01f * 50);
const float SIGN = -1;
float offset_a = 0, offset_b = 0;

// 电流环
float kp = 3;                    // 伏/安
float ki = 3000;                 // 伏/(安·秒)
const float I_TF = 0.001;        // 电流低通滤波时间常数 1ms
float id_target = 0, iq_target = 0;
float id_f = 0, iq_f = 0;        // 滤波后的 Id、Iq
float int_d = 0, int_q = 0;      // 积分项（伏）
float Ud = 0, Uq = 0;
unsigned long prev_us = 0;
float vel_rps = 0, prev_ang = 0;     // 速度（圈/秒），只用来做超速保护
const float SPEED_LIMIT = 3.0;       // 圈/秒

// 阶跃记录：50 个点，每 1ms 一个
const int LOG_N = 50;
float log_id[LOG_N], log_iq[LOG_N], log_ud[LOG_N], log_uq[LOG_N];
int log_i = LOG_N;
unsigned long log_next_us = 0;
int print_step = -1;             // -1 不打印；0 表头；1..LOG_N 数据行

// 500ms 平均
unsigned long win_start_ms = 0;
int n = 0;
double s_id = 0, s_iq = 0, s_ud = 0, s_uq = 0;
float win_start_angle = 0;

float readVolts(int pin) { return analogReadMilliVolts(pin) / 1000.0f; }

void calibrateOffsets() {
  const int N = 1000;
  double a = 0, b = 0;
  for (int i = 0; i < N; i++) {
    a += readVolts(PIN_IA);
    b += readVolts(PIN_IB);
    delay(1);
  }
  offset_a = a / N;
  offset_b = b / N;
  Serial.printf("零电流偏置：A 相 %.4fV  B 相 %.4fV\n", offset_a, offset_b);
}

void startLog() { log_i = 0; log_next_us = micros(); print_step = -1; }

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.startsWith("q=")) {
        iq_target = constrain(line.substring(2).toFloat(), -MAX_I, MAX_I); id_target = 0;
        Serial.printf(">>> Iq 目标 %.3fA，Id 目标 0\n", iq_target);
        startLog();
      } else if (line.startsWith("d=")) {
        id_target = constrain(line.substring(2).toFloat(), -MAX_I, MAX_I); iq_target = 0;
        Serial.printf(">>> Id 目标 %.3fA，Iq 目标 0\n", id_target);
        startLog();
      } else if (line.startsWith("kp=")) {
        kp = line.substring(3).toFloat(); Serial.printf("Kp = %.2f\n", kp);
      } else if (line.startsWith("ki=")) {
        ki = line.substring(3).toFloat(); int_d = int_q = 0;
        Serial.printf("Ki = %.0f（积分已清零）\n", ki);
      } else if (line.length() > 0) {
        id_target = iq_target = 0;
        Serial.println(">>> 目标电流归零");
      }
      line = "";
    } else {
      line += c;
    }
  }
}

void printLogStep() {
  if (print_step < 0 || Serial.availableForWrite() < 120) return;
  if (print_step == 0) {
    Serial.printf("阶跃响应 Kp=%.2f Ki=%.0f  目标 Id=%.3f Iq=%.3f A：\n", kp, ki, id_target, iq_target);
  } else {
    int i = print_step - 1;
    Serial.printf("  %2dms  Id=%6.3f Iq=%6.3f A   Ud=%5.2f Uq=%5.2f V\n",
                  i, log_id[i], log_iq[i], log_ud[i], log_uq[i]);
    if (print_step == LOG_N) { print_step = -1; return; }
  }
  print_step++;
}

void setup() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  pinMode(ENABLE_PIN, OUTPUT);
  analogReadResolution(12);
  DFOC_Vbus(12);
  digitalWrite(ENABLE_PIN, HIGH);
  setTorque(0, 0);                        // 三相电压相同，没有电流，在这个状态下校准零点
  delay(200);
  calibrateOffsets();
  DFOC_alignSensor(Motor_PP, Sensor_DIR);
  win_start_ms = millis();
  win_start_angle = DFOC_M0_Angle();
  prev_ang = win_start_angle;
  prev_us = micros();
}

void loop() {
  unsigned long now = micros();
  float dt = (now - prev_us) * 1e-6f;
  prev_us = now;

  // 1. 角度和电流
  float el = _electricalAngle();
  float ang = DFOC_M0_Angle();            // 每轮都读，圈数才不会数错
  if (dt > 0) vel_rps += dt / (0.01f + dt) * ((ang - prev_ang) / dt / (2 * PI) - vel_rps);
  prev_ang = ang;
  // 超速保护：空载时给一点 Iq 就会一直加速，超过 SPEED_LIMIT 就把目标电流清零
  if (fabs(vel_rps) > SPEED_LIMIT && (id_target != 0 || iq_target != 0)) {
    id_target = iq_target = 0;
    Serial.printf(">>> 超速保护：%.1f 圈/秒，目标电流已归零\n", vel_rps);
  }
  float ia = SIGN * (readVolts(PIN_IA) - offset_a) * AMPS_PER_VOLT;
  float ib = SIGN * (readVolts(PIN_IB) - offset_b) * AMPS_PER_VOLT;

  // 2. 克拉克 + 帕克，再低通滤波
  float i_alpha = ia;
  float i_beta = (ia + 2 * ib) / sqrtf(3);
  float ct = cosf(el), st = sinf(el);
  float id = i_alpha * ct + i_beta * st;
  float iq = -i_alpha * st + i_beta * ct;
  float a = dt / (I_TF + dt);
  id_f += a * (id - id_f);
  iq_f += a * (iq - iq_f);

  // 3. 两个 PI（积分限幅防止饱和时越积越大）
  float ed = id_target - id_f, eq = iq_target - iq_f;
  int_d = constrain(int_d + ki * ed * dt, -MAX_V, MAX_V);
  int_q = constrain(int_q + ki * eq * dt, -MAX_V, MAX_V);
  Ud = constrain(kp * ed + int_d, -MAX_V, MAX_V);
  Uq = constrain(kp * eq + int_q, -MAX_V, MAX_V);

  // 4. 输出
  setDQ(Ud, Uq, el);

  // 记录和打印（都不阻塞）
  if (log_i < LOG_N && (long)(now - log_next_us) >= 0) {
    log_id[log_i] = id_f; log_iq[log_i] = iq_f; log_ud[log_i] = Ud; log_uq[log_i] = Uq;
    log_i++;
    log_next_us += 1000;
    if (log_i == LOG_N) print_step = 0;
  }
  n++; s_id += id_f; s_iq += iq_f; s_ud += Ud; s_uq += Uq;
  readCommand();
  printLogStep();

  if (print_step < 0 && log_i >= LOG_N && millis() - win_start_ms >= 500 && Serial.availableForWrite() >= 200) {
    float angle = DFOC_M0_Angle();
    float t = (millis() - win_start_ms) / 1000.0f;
    float rps = (angle - win_start_angle) / (2 * PI) / t;
    Serial.printf("目标 Id=%.3f Iq=%.3f  实际 Id=%6.3f Iq=%6.3f A  Ud=%5.2f Uq=%5.2f V  速度 %.2f 圈/秒  每秒 %d 轮\n",
                  id_target, iq_target, s_id / n, s_iq / n, s_ud / n, s_uq / n, rps, (int)(n / t));
    n = 0; s_id = s_iq = s_ud = s_uq = 0;
    win_start_ms = millis();
    win_start_angle = angle;
  }
}
