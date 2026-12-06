// 学习用：速度环套在电流环外面，适配灯哥开源 FOC V3 Plus，用 M1 口
//
//   外环（速度 PI）：Iq目标 = vkp·(目标速度 - 实际速度) + 积分项      输出的是电流（力矩）
//   内环（电流 PI）：Uq = PI(Iq目标 - Iq)，Ud = PI(0 - Id)              输出的是电压
// 和 05_velocity 的区别：05 里速度环直接输出电压，这里输出的是电流，
// 所以速度环的 Kp 单位从“伏/(圈/秒)”变成了“安/(圈/秒)”
//
// 串口 115200 命令（输入后按回车）：
//   v=1      速度模式：跟 1 圈/秒（最多 ±2）1 秒后自动把目标速度设成 0，
//            打印前 100ms 的速度和 Iq（每 2ms 一行，共 50 行）
//   vkp=0.12 速度环 Kp（安/(圈/秒)）
//   vki=1    速度环 Ki（安/圈），改时积分清零
//   q=0.03   直接给 Iq 目标（退出速度模式）
//   0        全部归零，退出速度模式
//   vtf=3    速度低通滤波时间常数（毫秒）
//   s        打印当前状态
// 每次 v= 跑完还会打印 200ms～1000ms 的速度 RMS 误差，用来比较参数好坏
//
// 实测调参（M1，v=1，RMS 误差）：vtf=10ms 时 vkp 0.03→0.82，0.1→0.42，vkp≥0.2 以 40Hz 来回振荡；
//   vtf 改成 3ms 后 vkp=0.12、vki=1 最好，约 0.18。滤波越慢，速度环看到的速度越“旧”，越容易振荡
//
// 图书馆安静模式：电流最多 ±0.15A，电压最多 1.5V，转速超过 3 圈/秒自动归零

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;   // M1 电机实测是 1
int Motor_PP = 7;     // 电机极对数
const int ENABLE_PIN = 12;
const float MAX_V = 1.5;         // 电压上限（伏）
const float MAX_I = 0.15;        // 电流目标上限（安）
const float SPEED_CAP = 2.0;     // v= 最多能给多少，圈/秒
const float SPEED_LIMIT = 3.0;   // 超速保护，圈/秒

// 电流采样（同 07_current_sense，M1 口）
const int PIN_IA = 35;
const int PIN_IB = 34;
const float AMPS_PER_VOLT = 1.0f / (0.01f * 50);
const float SIGN = -1;
float offset_a = 0, offset_b = 0;

// 内环：电流 PI（08_current_loop 调好的值）
const float kp = 3, ki = 3000;
const float I_TF = 0.001;
float id_target = 0, iq_target = 0;
float id_f = 0, iq_f = 0;
float int_d = 0, int_q = 0;
float Ud = 0, Uq = 0;

// 外环：速度 PI
bool vel_mode = false;
float vel_cmd = 0;               // 目标速度，圈/秒
float vkp = 0.12;                // 安/(圈/秒)
float vki = 1;                   // 安/圈
float int_v = 0;                 // 积分项（安）
float vel_tf = 0.003;           // 速度低通滤波时间常数（秒），vtf= 可改
double s_err2 = 0; int n_err = 0;  // 200ms～1000ms 的速度误差平方和，用来算 RMS 误差
float vel_rps = 0, prev_ang = 0;
unsigned long prev_us = 0;

// 速度阶跃：跟 1 秒后停下，记录前 100ms，每 2ms 一个点
const unsigned long VEL_RUN_US = 1000000;
const int LOG_N = 50;
const unsigned long LOG_DT_US = 2000;
float log_v[LOG_N], log_it[LOG_N], log_iq[LOG_N];
int log_i = LOG_N;
unsigned long log_next_us = 0, vel_start_us = 0;
bool vel_running = false;
float step_cmd = 0;
int print_step = -1;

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

void stopAll() {
  vel_mode = false; vel_running = false; vel_cmd = 0; int_v = 0;
  id_target = iq_target = 0;
}

void printStatus() {
  Serial.printf("%s 目标速度=%.2f 实际速度=%.2f 圈/秒  Iq目标=%.3f Iq=%.3f Id=%.3f A  Uq=%.2f Ud=%.2f V  vkp=%.3f vki=%.2f\n",
                vel_mode ? "[速度模式]" : "[电流模式]", vel_cmd, vel_rps, iq_target, iq_f, id_f, Uq, Ud, vkp, vki);
}

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.startsWith("v=")) {
        vel_mode = true;
        vel_cmd = step_cmd = constrain(line.substring(2).toFloat(), -SPEED_CAP, SPEED_CAP);
        vel_start_us = micros(); vel_running = true;
        log_i = 0; log_next_us = vel_start_us; print_step = -1;
        s_err2 = 0; n_err = 0;
      } else if (line.startsWith("vtf=")) {
        vel_tf = line.substring(4).toFloat() / 1000; Serial.printf("速度滤波 %.1fms\n", vel_tf * 1000);
      } else if (line.startsWith("vkp=")) {
        vkp = line.substring(4).toFloat(); Serial.printf("vkp = %.3f\n", vkp);
      } else if (line.startsWith("vki=")) {
        vki = line.substring(4).toFloat(); int_v = 0;
        Serial.printf("vki = %.2f（积分已清零）\n", vki);
      } else if (line.startsWith("q=")) {
        stopAll();
        iq_target = constrain(line.substring(2).toFloat(), -MAX_I, MAX_I);
        Serial.printf(">>> 电流模式 Iq 目标 %.3fA\n", iq_target);
      } else if (line == "s") {
        printStatus();
      } else if (line.length() > 0) {
        stopAll();
        Serial.println(">>> 全部归零");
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
    Serial.printf("速度阶跃 vkp=%.3f vki=%.2f  目标 %.2f 圈/秒，前 100ms：\n", vkp, vki, step_cmd);
  } else {
    int i = print_step - 1;
    Serial.printf("  %3dms 速度 %6.3f 圈/秒   Iq目标 %6.3f  Iq %6.3f A\n", i * 2, log_v[i], log_it[i], log_iq[i]);
    if (print_step == LOG_N) {
      Serial.printf("200ms～1000ms 速度 RMS 误差：%.3f 圈/秒（越小越稳）\n", n_err ? sqrt(s_err2 / n_err) : 0.0);
      print_step = -1; return;
    }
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

  // 角度和速度
  float el = _electricalAngle();
  float ang = DFOC_M0_Angle();
  if (dt > 0) vel_rps += dt / (vel_tf + dt) * ((ang - prev_ang) / dt / (2 * PI) - vel_rps);
  prev_ang = ang;
  if (fabs(vel_rps) > SPEED_LIMIT && (vel_mode || iq_target != 0)) {
    stopAll();
    Serial.printf(">>> 超速保护：%.1f 圈/秒，已归零\n", vel_rps);
  }

  // 外环：速度 PI，输出 Iq 目标
  if (vel_mode) {
    float verr = vel_cmd - vel_rps;
    int_v = constrain(int_v + vki * verr * dt, -MAX_I, MAX_I);
    iq_target = constrain(vkp * verr + int_v, -MAX_I, MAX_I);
    id_target = 0;
  }

  // 内环：读电流，克拉克 + 帕克，滤波，两个 PI
  float ia = SIGN * (readVolts(PIN_IA) - offset_a) * AMPS_PER_VOLT;
  float ib = SIGN * (readVolts(PIN_IB) - offset_b) * AMPS_PER_VOLT;
  float i_alpha = ia, i_beta = (ia + 2 * ib) / sqrtf(3);
  float ct = cosf(el), st = sinf(el);
  float id = i_alpha * ct + i_beta * st;
  float iq = -i_alpha * st + i_beta * ct;
  float a = dt / (I_TF + dt);
  id_f += a * (id - id_f);
  iq_f += a * (iq - iq_f);
  float ed = id_target - id_f, eq = iq_target - iq_f;
  int_d = constrain(int_d + ki * ed * dt, -MAX_V, MAX_V);
  int_q = constrain(int_q + ki * eq * dt, -MAX_V, MAX_V);
  Ud = constrain(kp * ed + int_d, -MAX_V, MAX_V);
  Uq = constrain(kp * eq + int_q, -MAX_V, MAX_V);
  setDQ(Ud, Uq, el);

  // 记录、停下、打印（都不阻塞）
  if (vel_mode && log_i < LOG_N && (long)(now - log_next_us) >= 0) {
    log_v[log_i] = vel_rps; log_it[log_i] = iq_target; log_iq[log_i] = iq_f;
    log_i++;
    log_next_us += LOG_DT_US;
  }
  // RMS 误差：每 10ms 用角度差算一次速度（和 vtf 无关，改滤波不会把抖动“藏起来”）
  static unsigned long err_next_us = 0;
  static float err_prev_ang = 0;
  long t_run = (long)(now - vel_start_us);
  if (vel_running && t_run >= 190000 && (long)(now - err_next_us) >= 0) {
    if (t_run >= 200000) {
      float e = vel_cmd - (ang - err_prev_ang) / 0.01f / (2 * PI);
      s_err2 += e * e; n_err++;
      err_next_us += 10000;
    } else {
      err_next_us = now + 10000;
    }
    err_prev_ang = ang;
  }
  if (vel_running && (long)(now - vel_start_us) >= (long)VEL_RUN_US) {
    vel_running = false;
    vel_cmd = 0;                          // 仍在速度模式，目标速度 0，会刹住并停在原地附近
    print_step = 0;
  }
  readCommand();
  printLogStep();
}
