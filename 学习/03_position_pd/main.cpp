// 学习用：位置闭环 PD 控制，基于 DengFOC V0.1，适配灯哥开源 FOC V3 Plus
//   Uq = Kp * 误差 - Kd * 速度
//   P 像弹簧：离目标越远，拉力越大
//   D 像阻尼器：转得越快，刹车越重，用来压住冲过头
//
// 串口 115200 命令（输入后按回车）：
//   90       目标角度（度），会打印 0.4 秒内的阶跃响应
//   kp=0.5   改 Kp（伏/度）
//   kd=0.003 改 Kd（伏/(度/秒)），0 就是纯 P

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;   // 你的 M0 电机实测是 1
int Motor_PP = 7;     // 电机极对数
const int ENABLE_PIN = 12;

float Kp = 0.5;     // 实测：比 0.133 硬，配合 D 不会晃
float Kd = 0.002;   // 实测：0.002~0.003 最好，0.005 以上开始高频抖动
float target_deg = 0;

// 速度估计：角度差 / 时间差，再过一个一阶低通滤波，去掉编码器量化带来的毛刺
float vel_dps = 0;               // 滤波后的速度，单位 度/秒
const float VEL_TF = 0.005;      // 低通时间常数（秒）
float prev_angle = 0;
unsigned long prev_us = 0;

// 阶跃响应记录：每 5ms 记一个点，共 80 个点 = 0.4 秒
const int LOG_N = 80;
float log_angle[LOG_N];
int log_i = LOG_N;               // LOG_N 表示没在记录
unsigned long log_next_us = 0;
float log_start = 0;

void startLog() {
  log_i = 0;
  log_next_us = micros();
  log_start = DFOC_M0_Angle() * 180 / PI;
}

void printLog() {
  Serial.printf("阶跃响应 Kp=%.3f Kd=%.4f  从 %.1f° 到 %.1f°\n", Kp, Kd, log_start, target_deg);
  float peak_over = 0;
  float dir = target_deg >= log_start ? 1 : -1;
  for (int i = 0; i < LOG_N; i++) {
    float over = (log_angle[i] - target_deg) * dir;   // 正数表示冲过头
    if (over > peak_over) peak_over = over;
    if (i % 4 == 0) Serial.printf("  %3dms %7.1f°\n", i * 5, log_angle[i]);
  }
  Serial.printf("最大冲过头：%.1f°  0.4 秒时误差：%.1f°\n", peak_over, target_deg - log_angle[LOG_N - 1]);
}

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.startsWith("kp=")) {
        Kp = line.substring(3).toFloat();
        Serial.printf("Kp = %.3f\n", Kp);
      } else if (line.startsWith("kd=")) {
        Kd = line.substring(3).toFloat();
        Serial.printf("Kd = %.4f\n", Kd);
      } else if (line.length() > 0) {
        target_deg = line.toFloat();
        startLog();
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
  target_deg = DFOC_M0_Angle() * 180 / PI;
  prev_angle = target_deg;
  prev_us = micros();
}

void loop() {
  float angle_deg = DFOC_M0_Angle() * 180 / PI;

  // 1. 估计速度
  unsigned long now = micros();
  float dt = (now - prev_us) * 1e-6f;
  if (dt > 0) {
    float raw_vel = (angle_deg - prev_angle) / dt;
    float alpha = dt / (VEL_TF + dt);
    vel_dps += alpha * (raw_vel - vel_dps);
  }
  prev_angle = angle_deg;
  prev_us = now;

  // 2. PD 控制
  float error_deg = target_deg - angle_deg;
  float Uq = Kp * error_deg - Kd * vel_dps;
  setTorque(Uq, _electricalAngle());
  readCommand();

  // 3. 记录阶跃响应
  if (log_i < LOG_N && (long)(now - log_next_us) >= 0) {
    log_angle[log_i++] = angle_deg;
    log_next_us += 5000;
    if (log_i == LOG_N) printLog();
  }
}
