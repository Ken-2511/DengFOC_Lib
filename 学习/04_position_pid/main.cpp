// 学习用：位置闭环 PID 控制，基于 DengFOC V0.1，适配灯哥开源 FOC V3 Plus
//   Uq = Kp * 误差 + 积分项 - Kd * 速度 + 假负载
//   P 像弹簧：离目标越远，拉力越大
//   D 像阻尼器：转得越快，刹车越重
//   I 像一只慢慢加力的手：只要还有误差，就一点点累积力矩，直到误差为 0
//
// 串口 115200 命令（输入后按回车）：
//   60        目标角度（度），会打印 1 秒内的阶跃响应
//   kp=0.5    改 Kp（伏/度）
//   kd=0.002  改 Kd（伏/(度/秒)）
//   ki=2      改 Ki（伏/(度·秒)），0 就是 PD
//   load=1    加一个恒定的假负载（伏），模拟挂了重物，0 是去掉
//   s         打印当前状态

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;   // 你的 M0 电机实测是 1
int Motor_PP = 7;     // 电机极对数
const int ENABLE_PIN = 12;

float Kp = 0.5;
float Kd = 0.002;
float Ki = 5;       // 实测：1V 假负载下 1 秒内误差 0.06°，冲过头 3.7°
float load_v = 0;                // 假负载：直接叠加到 Uq 上，像重力一样一直往一个方向拉
float target_deg = 0;

float integral_v = 0;            // 积分项，单位直接是伏
const float I_LIMIT = 3.0;       // 积分限幅（抗积分饱和）：最多累积到 ±3V

float vel_dps = 0;
const float VEL_TF = 0.005;
float prev_angle = 0;
unsigned long prev_us = 0;

float angle_deg = 0;
float Uq = 0;

// 阶跃响应记录：每 10ms 一个点，共 100 个点 = 1 秒
const int LOG_N = 100;
float log_angle[LOG_N];
int log_i = LOG_N;
unsigned long log_next_us = 0;
float log_start = 0;

void startLog() {
  log_i = 0;
  log_next_us = micros();
  log_start = angle_deg;
}

void printLog() {
  Serial.printf("阶跃响应 Kp=%.3f Ki=%.2f Kd=%.4f 负载=%.1fV  从 %.1f° 到 %.1f°\n",
                Kp, Ki, Kd, load_v, log_start, target_deg);
  float peak_over = 0;
  float dir = target_deg >= log_start ? 1 : -1;
  for (int i = 0; i < LOG_N; i++) {
    float over = (log_angle[i] - target_deg) * dir;
    if (over > peak_over) peak_over = over;
    if (i % 10 == 0) Serial.printf("  %4dms %7.1f°\n", i * 10, log_angle[i]);
  }
  Serial.printf("最大冲过头：%.1f°  1 秒时误差：%.2f°  积分项：%.2fV\n",
                peak_over, target_deg - log_angle[LOG_N - 1], integral_v);
}

void printStatus() {
  Serial.printf("目标=%.1f° 角度=%.2f° 误差=%.2f° 积分项=%.2fV Uq=%.2fV 负载=%.1fV\n",
                target_deg, angle_deg, target_deg - angle_deg, integral_v, Uq, load_v);
}

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.startsWith("kp=")) {
        Kp = line.substring(3).toFloat(); Serial.printf("Kp = %.3f\n", Kp);
      } else if (line.startsWith("kd=")) {
        Kd = line.substring(3).toFloat(); Serial.printf("Kd = %.4f\n", Kd);
      } else if (line.startsWith("ki=")) {
        Ki = line.substring(3).toFloat();
        integral_v = 0;                       // 改 Ki 时清零积分，方便对比
        Serial.printf("Ki = %.2f（积分已清零）\n", Ki);
      } else if (line.startsWith("load=")) {
        load_v = line.substring(5).toFloat(); Serial.printf("假负载 = %.1fV\n", load_v);
      } else if (line == "s") {
        printStatus();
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
  angle_deg = DFOC_M0_Angle() * 180 / PI;
  target_deg = angle_deg;
  prev_angle = angle_deg;
  prev_us = micros();
}

void loop() {
  angle_deg = DFOC_M0_Angle() * 180 / PI;

  // 1. 估计速度
  unsigned long now = micros();
  float dt = (now - prev_us) * 1e-6f;
  if (dt > 0) {
    float raw_vel = (angle_deg - prev_angle) / dt;
    vel_dps += dt / (VEL_TF + dt) * (raw_vel - vel_dps);
  }
  prev_angle = angle_deg;
  prev_us = now;

  // 2. PID 控制
  float error_deg = target_deg - angle_deg;
  integral_v += Ki * error_deg * dt;                              // I：误差对时间累积
  integral_v = constrain(integral_v, -I_LIMIT, I_LIMIT);          // 限幅，防止积分越积越大
  Uq = Kp * error_deg + integral_v - Kd * vel_dps + load_v;
  setTorque(Uq, _electricalAngle());
  readCommand();

  // 3. 记录阶跃响应
  if (log_i < LOG_N && (long)(now - log_next_us) >= 0) {
    log_angle[log_i++] = angle_deg;
    log_next_us += 10000;
    if (log_i == LOG_N) printLog();
  }
}
