// 学习用：位置闭环（力位闭环），基于 DengFOC V0.1，适配灯哥开源 FOC V3 Plus
// 核心只有一行：Uq = Kp * (目标角度 - 当前角度)
// 离目标越远力矩越大，到了目标力矩为 0，像一根弹簧
// 串口 115200，输入目标角度（单位：度）加回车，例如 90 或 -180
// 输入 kp=0.2 这样的命令可以在线改 Kp（弹簧硬度）

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;   // 你的 M0 电机实测是 1
int Motor_PP = 7;     // 电机极对数
const int ENABLE_PIN = 12;

float Kp = 0.133;     // 单位：伏/度。误差 45° 时 Uq = 6V，正好到上限
float target_deg = 0;

void setup() {
  Serial.begin(115200);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, HIGH);
  DFOC_Vbus(12);
  DFOC_alignSensor(Motor_PP, Sensor_DIR);
  target_deg = DFOC_M0_Angle() * 180 / PI;  // 开机时把当前位置当作目标，避免猛地一转
}

// ===== 编码器跳变实验 =====
extern bool use_burst_read;      // 在 AS5600.cpp 里定义
float prev_angle_deg = 0;
bool has_prev = false;
unsigned long jump_count = 0;    // 相邻两次读数差超过 JUMP_DEG 的次数
float max_jump = 0;              // 本统计周期内最大的单次跳变
unsigned long loop_count = 0;
const float JUMP_DEG = 8.0;      // 手掰的速度下，相邻两次循环之间远小于这个值

// 读串口：数字是目标角度；kp=数字 改 Kp；burst=1 / burst=0 切换编码器读法；reset 清零计数
void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.startsWith("kp=")) {
        Kp = line.substring(3).toFloat();
        Serial.print("Kp = "); Serial.println(Kp, 3);
      } else if (line.startsWith("burst=")) {
        use_burst_read = line.substring(6).toInt() != 0;
        jump_count = 0; max_jump = 0;
        Serial.println(use_burst_read ? ">>> 改用一次读两个字节，计数已清零" : ">>> 改用原来分两次读，计数已清零");
      } else if (line == "reset") {
        jump_count = 0; max_jump = 0;
        Serial.println(">>> 计数已清零");
      } else if (line.length() > 0) {
        target_deg = line.toFloat();
        Serial.print("目标角度 = "); Serial.println(target_deg);
      }
      line = "";
    } else {
      line += c;
    }
  }
}

unsigned long last_print = 0;

void loop() {
  float angle_deg = DFOC_M0_Angle() * 180 / PI;  // 带圈数的累计角度
  float error_deg = target_deg - angle_deg;
  float Uq = Kp * error_deg;                      // 位置闭环：P 控制
  setTorque(Uq, _electricalAngle());              // setTorque 内部会把 Uq 限制在 ±6V
  readCommand();

  // 统计相邻两次读数的跳变
  if (has_prev) {
    float d = fabs(angle_deg - prev_angle_deg);
    if (d > JUMP_DEG) jump_count++;
    if (d > max_jump) max_jump = d;
  }
  prev_angle_deg = angle_deg;
  has_prev = true;
  loop_count++;

  // 每秒打印一次统计
  if (millis() - last_print >= 1000) {
    last_print = millis();
    Serial.print(use_burst_read ? "[一次读] " : "[分两次读] ");
    Serial.print("角度="); Serial.print(angle_deg, 1);
    Serial.print(" 每秒循环="); Serial.print(loop_count);
    Serial.print(" 跳变次数="); Serial.print(jump_count);
    Serial.print(" 最大单次变化="); Serial.println(max_jump, 1);
    loop_count = 0;
    max_jump = 0;
  }
}
