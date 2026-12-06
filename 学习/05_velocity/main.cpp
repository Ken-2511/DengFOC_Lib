// 学习用：速度闭环（PI），基于 DengFOC V0.1，适配灯哥开源 FOC V3 Plus
//   误差 = 目标速度 - 实际速度
//   Uq   = Kp * 误差 + 积分项
//   只管转速，不管转到哪个角度
//
// 图书馆安静模式：目标速度最多 ±2 圈/秒，Uq 最多 ±3V
//
// 串口 115200 命令（输入后按回车）：
//   1        目标速度（圈/秒），会打印 1.5 秒内的速度响应
//   kp=0.5   改 Kp（伏/(圈/秒)）
//   ki=5     改 Ki（伏/圈），0 就是纯 P；改 Ki 时积分清零
//   s        打印当前状态

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;   // 你的 M0 电机实测是 1
int Motor_PP = 7;     // 电机极对数
const int ENABLE_PIN = 12;

const float MAX_SPEED = 2.0;     // 圈/秒，安静起见限速
const float MAX_UQ = 3.0;        // 伏，安静起见限压（setTorque 本身上限是 6V）

float Kp = 2;       // 实测：1 圈/秒时波动约 ±0.15，Kp=0.5 时约 ±0.35
float Ki = 20;      // 实测：平均速度误差约 1.6%；Ki=0 时只能转到目标的 42%
float target_rps = 0;            // 目标速度，圈/秒

float integral_v = 0;            // 积分项，单位伏
float vel_rps = 0;               // 滤波后的速度，圈/秒
const float VEL_TF = 0.01;       // 速度低通时间常数 10ms，和 V0.2 库一样
float prev_angle = 0;            // 弧度
unsigned long prev_us = 0;
float Uq = 0;

// 速度响应记录：每 50ms 一个点，共 30 个点 = 1.5 秒
const int LOG_N = 30;
float log_vel[LOG_N];
float log_uq[LOG_N];
int log_i = LOG_N;
unsigned long log_next_us = 0;

void printLog() {
  Serial.printf("速度响应 Kp=%.2f Ki=%.1f  目标 %.2f 圈/秒\n", Kp, Ki, target_rps);
  for (int i = 0; i < LOG_N; i++) {
    if (i % 2 == 0) Serial.printf("  %4dms 速度 %5.2f  Uq %5.2fV\n", i * 50, log_vel[i], log_uq[i]);
  }
  float avg = 0;
  for (int i = LOG_N - 6; i < LOG_N; i++) avg += log_vel[i];
  avg /= 6;
  Serial.printf("最后 0.3 秒平均速度：%.3f 圈/秒  误差：%.3f  积分项：%.2fV\n", avg, target_rps - avg, integral_v);
}

void printStatus() {
  Serial.printf("目标=%.2f 速度=%.3f 误差=%.3f 圈/秒  积分项=%.2fV Uq=%.2fV\n",
                target_rps, vel_rps, target_rps - vel_rps, integral_v, Uq);
}

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.startsWith("kp=")) {
        Kp = line.substring(3).toFloat(); Serial.printf("Kp = %.2f\n", Kp);
      } else if (line.startsWith("ki=")) {
        Ki = line.substring(3).toFloat(); integral_v = 0;
        Serial.printf("Ki = %.1f（积分已清零）\n", Ki);
      } else if (line == "s") {
        printStatus();
      } else if (line.length() > 0) {
        target_rps = constrain(line.toFloat(), -MAX_SPEED, MAX_SPEED);
        log_i = 0;
        log_next_us = micros();
      }
      line = "";
    } else {
      line += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, HIGH);
  DFOC_Vbus(12);
  DFOC_alignSensor(Motor_PP, Sensor_DIR);
  prev_angle = DFOC_M0_Angle();
  prev_us = micros();
}

void loop() {
  // 1. 测速：角度差 / 时间，再低通滤波
  float angle = DFOC_M0_Angle();
  unsigned long now = micros();
  float dt = (now - prev_us) * 1e-6f;
  if (dt > 0) {
    float raw_rps = (angle - prev_angle) / dt / (2 * PI);
    vel_rps += dt / (VEL_TF + dt) * (raw_rps - vel_rps);
  }
  prev_angle = angle;
  prev_us = now;

  // 2. PI 控制
  float error = target_rps - vel_rps;
  integral_v += Ki * error * dt;
  integral_v = constrain(integral_v, -MAX_UQ, MAX_UQ);   // 积分限幅
  Uq = constrain(Kp * error + integral_v, -MAX_UQ, MAX_UQ);
  setTorque(Uq, _electricalAngle());
  readCommand();

  // 3. 记录速度响应
  if (log_i < LOG_N && (long)(now - log_next_us) >= 0) {
    log_vel[log_i] = vel_rps;
    log_uq[log_i] = Uq;
    log_i++;
    log_next_us += 50000;
    if (log_i == LOG_N) printLog();
  }
}
