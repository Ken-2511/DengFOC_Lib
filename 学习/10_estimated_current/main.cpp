// 学习用：估算电流模式（不用电流环，用公式把“想要的电流”换算成电压），用 M1 口
//
//   Uq = R · Iq目标 + Ke · 转速
//   R  ：线圈电阻（欧），电流流过线圈要的电压
//   Ke ：反电动势常数（伏/(圈/秒)），电机转起来自己“顶回来”的电压，转得越快越大
// 电流传感器在这里只用来：1. 测出 R 和 Ke；2. 检验公式准不准。控制本身不用它
//
// 串口 115200 命令（输入后按回车）：
//   id       自动测 R 和 Ke（大约 8 秒，电机会被吸住一会儿，然后慢慢转几圈）
//   q=0.03   估算电流模式：按公式给 Iq = 0.03A 对应的电压，同时打印实测 Iq 对比
//   n=0.03   对照组：只用 Uq = R · Iq，不补反电动势，转快了电流会掉下来
//   0        停下
//   r=8.3    手动设 R；ke=0.3 手动设 Ke
// q= 和 n= 跑 1.5 秒或超过 3 圈/秒时自动停，每 5ms 记一行，停下后打印
//
// 图书馆安静模式：电压最多 2V，电流目标最多 0.1A
//
// M1 实测：R = 8.26Ω（0.5V 到 2V 四组都在 7.8～8.4Ω），Ke = 0.262 伏/(圈/秒)（三组 0.256～0.269）
//   n=0.04（不补反电动势）：实测 Iq 平均只有 0.015A 左右，转速卡在 0.5～1 圈/秒被齿槽拖着走
//   q=0.04（补反电动势）：60ms 内从 0 加速到 2.8 圈/秒，Uq 从 0.33V 涨到 1.07V，实测 Iq 一直在 0.03～0.04A
//   静止时 q=0.03：实测 Iq 平均约 0.034A

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;
int Motor_PP = 7;
const int ENABLE_PIN = 12;
const float MAX_V = 2.0;
const float MAX_I = 0.1;
const float SPEED_LIMIT = 3.0;

// 电流采样（同 07_current_sense，M1 口）
const int PIN_IA = 35;
const int PIN_IB = 34;
const float AMPS_PER_VOLT = 1.0f / (0.01f * 50);
const float SIGN = -1;
float offset_a = 0, offset_b = 0;

// 模型参数
float R = 8.3;                   // 欧
float Ke = 0;                    // 伏/(圈/秒)，先跑 id 测出来

// 速度
float vel_rps = 0, prev_ang = 0;
unsigned long prev_us = 0;

// 模式
enum Mode { IDLE, IDENT, EST, NAIVE };
Mode mode = IDLE;
float iq_cmd = 0;
unsigned long run_start_ms = 0;

// 5ms 统计窗口，存起来，停下后再慢慢打印（不阻塞控制）
const int ROW_MS = 5, MAX_ROWS = 300;
unsigned long win_ms = 0;
int wn = 0;
double w_iq = 0, w_vel = 0, w_uq = 0;
int rows = 0, print_row = -1, stride = 1;
unsigned short row_t[MAX_ROWS];
float row_vel[MAX_ROWS], row_uq[MAX_ROWS], row_iq[MAX_ROWS];

void printRowStep(float target) {
  if (print_row < 0 || Serial.availableForWrite() < 100) return;
  if (print_row >= rows) { print_row = -1; return; }
  int i = print_row;
  Serial.printf("  %4ums  转速 %5.2f 圈/秒  Uq %5.2fV  目标 Iq %.3f  实测 Iq %6.3f A\n",
                row_t[i], row_vel[i], row_uq[i], target, row_iq[i]);
  print_row += (i < 10) ? 1 : stride;     // 前 50ms 每行都打，之后挑着打
}

// 自动辨识的步骤
struct Step { char axis; float volts; int ms; int avg_from_ms; };
const Step steps[] = {
  {'d', 0.5, 600, 300}, {'d', 1.0, 600, 300}, {'d', 1.5, 600, 300}, {'d', 2.0, 600, 300},
  {'d', 0.0, 300, 300},
  {'q', 0.3, 1500, 800}, {'q', 0.6, 1500, 800}, {'q', 0.9, 1500, 800}, {'q', -0.6, 2000, 1300},
  {'q', 0.0, 1000, 1000},
};
const int N_STEPS = sizeof(steps) / sizeof(steps[0]);
int step_i = 0;
unsigned long step_start_ms = 0;
double a_id = 0, a_iq = 0, a_vel = 0; int a_n = 0;
float res_i[N_STEPS], res_vel[N_STEPS];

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

void finishIdent() {
  // R：d 轴几组 (电压, 电流)，过原点的最小二乘：R = Σ(U·I) / Σ(I²)
  double ui = 0, ii = 0;
  Serial.println("---- 测电阻（d 轴，转子被吸住不动）----");
  for (int i = 0; i < N_STEPS; i++) {
    if (steps[i].axis != 'd' || steps[i].volts == 0) continue;
    Serial.printf("  Ud=%.1fV  Id=%.4fA  → %.2fΩ\n", steps[i].volts, res_i[i], steps[i].volts / res_i[i]);
    ui += steps[i].volts * res_i[i]; ii += res_i[i] * res_i[i];
  }
  R = ui / ii;
  Serial.printf("  R = %.2fΩ\n", R);

  // Ke：q 轴匀速转，Uq = R·Iq + Ke·转速，所以 Ke = (Uq - R·Iq) / 转速
  double ew = 0, ww = 0;
  Serial.println("---- 测反电动势常数（q 轴，空载匀速转）----");
  for (int i = 0; i < N_STEPS; i++) {
    if (steps[i].axis != 'q' || steps[i].volts == 0) continue;
    float emf = steps[i].volts - R * res_i[i];
    Serial.printf("  Uq=%+.1fV  转速=%+.2f 圈/秒  Iq=%+.4fA  电阻上的电压=%+.3fV  反电动势=%+.3fV\n",
                  steps[i].volts, res_vel[i], res_i[i], R * res_i[i], emf);
    ew += emf * res_vel[i]; ww += res_vel[i] * res_vel[i];
  }
  Ke = ew / ww;
  Serial.printf("  Ke = %.4f 伏/(圈/秒)\n", Ke);
  Serial.printf("结果：Uq = %.2f × Iq + %.4f × 转速\n", R, Ke);
  mode = IDLE;
}

void startRun(Mode m, float i) {
  mode = m; iq_cmd = constrain(i, -MAX_I, MAX_I);
  run_start_ms = win_ms = millis(); wn = 0; w_iq = w_vel = w_uq = 0; rows = 0; print_row = -1;
  Serial.printf("%s  目标 Iq=%.3fA  (R=%.2f Ke=%.4f)\n",
                m == EST ? ">>> 估算电流模式：Uq = R·Iq + Ke·转速" : ">>> 对照组：Uq = R·Iq（不补反电动势）",
                iq_cmd, R, Ke);
}

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line == "id") {
        mode = IDENT; step_i = 0; step_start_ms = millis(); a_id = a_iq = a_vel = 0; a_n = 0;
        Serial.println(">>> 开始测 R 和 Ke，大约 9 秒");
      } else if (line.startsWith("q=")) {
        startRun(EST, line.substring(2).toFloat());
      } else if (line.startsWith("n=")) {
        startRun(NAIVE, line.substring(2).toFloat());
      } else if (line.startsWith("r=")) {
        R = line.substring(2).toFloat(); Serial.printf("R = %.2fΩ\n", R);
      } else if (line.startsWith("ke=")) {
        Ke = line.substring(3).toFloat(); Serial.printf("Ke = %.4f\n", Ke);
      } else if (line.length() > 0) {
        mode = IDLE; Serial.println(">>> 停下");
      }
      line = "";
    } else {
      line += c;
    }
  }
}

void setup() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  pinMode(ENABLE_PIN, OUTPUT);
  analogReadResolution(12);
  DFOC_Vbus(12);
  digitalWrite(ENABLE_PIN, HIGH);
  setTorque(0, 0);
  delay(200);
  calibrateOffsets();
  DFOC_alignSensor(Motor_PP, Sensor_DIR);
  prev_ang = DFOC_M0_Angle();
  prev_us = micros();
}

void loop() {
  unsigned long now = micros();
  float dt = (now - prev_us) * 1e-6f;
  prev_us = now;

  // 角度、速度、电流（电流只用来测量和对比）
  float el = _electricalAngle();
  float ang = DFOC_M0_Angle();
  if (dt > 0) vel_rps += dt / (0.003f + dt) * ((ang - prev_ang) / dt / (2 * PI) - vel_rps);
  prev_ang = ang;
  float ia = SIGN * (readVolts(PIN_IA) - offset_a) * AMPS_PER_VOLT;
  float ib = SIGN * (readVolts(PIN_IB) - offset_b) * AMPS_PER_VOLT;
  float i_alpha = ia, i_beta = (ia + 2 * ib) / sqrtf(3);
  float ct = cosf(el), st = sinf(el);
  float id = i_alpha * ct + i_beta * st;
  float iq = -i_alpha * st + i_beta * ct;

  float Ud = 0, Uq = 0;
  unsigned long ms = millis();

  if (mode == IDENT) {
    const Step &s = steps[step_i];
    if (s.axis == 'd') Ud = s.volts; else Uq = s.volts;
    unsigned long t = ms - step_start_ms;
    if (t >= (unsigned long)s.avg_from_ms) { a_id += id; a_iq += iq; a_vel += vel_rps; a_n++; }
    if (t >= (unsigned long)s.ms) {
      res_i[step_i] = a_n ? (s.axis == 'd' ? a_id : a_iq) / a_n : 0;
      res_vel[step_i] = a_n ? a_vel / a_n : 0;
      a_id = a_iq = a_vel = 0; a_n = 0;
      step_i++; step_start_ms = ms;
      if (step_i >= N_STEPS) finishIdent();
    }
  } else if (mode == EST || mode == NAIVE) {
    Uq = R * iq_cmd + (mode == EST ? Ke * vel_rps : 0);   // 这一行就是整个“映射函数”
    w_iq += iq; w_vel += vel_rps; w_uq += Uq; wn++;
    if (ms - win_ms >= ROW_MS && rows < MAX_ROWS) {     // 每 5ms 存一行平均值，停下后再打印
      row_t[rows] = ms - run_start_ms; row_vel[rows] = w_vel / wn;
      row_uq[rows] = w_uq / wn; row_iq[rows] = w_iq / wn; rows++;
      win_ms = ms; wn = 0; w_iq = w_vel = w_uq = 0;
    }
    if (fabs(vel_rps) > SPEED_LIMIT || ms - run_start_ms >= 1500) {
      Serial.printf(">>> 停下（%s），共 %d 行，挑着打印：\n", fabs(vel_rps) > SPEED_LIMIT ? "超过 3 圈/秒" : "1.5 秒到了", rows);
      mode = IDLE;
      print_row = 0; stride = rows / 30 + 1;
    }
  }

  Ud = constrain(Ud, -MAX_V, MAX_V);
  Uq = constrain(Uq, -MAX_V, MAX_V);
  setDQ(Ud, Uq, el);
  readCommand();
  printRowStep(iq_cmd);
}
