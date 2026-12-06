// 学习用：串级控制 = 外环位置 P + 内环速度 PI，基于 DengFOC V0.1，适配灯哥开源 FOC V3 Plus
//   外环（位置）：目标速度 = pkp * (目标角度 - 当前角度)，再限制在 ±vmax
//   内环（速度）：Uq = vkp * (目标速度 - 实际速度) + 积分项
//   调参顺序：先调内环（vkp、vki），再调外环（pkp）
//
// 图书馆安静模式：vmax 最多 2 圈/秒，Uq 最多 ±3V
//
// 串口 115200 命令（输入后按回车）：
//   360       串级模式：目标角度（度），会打印 3 秒内的过程
//   v=1       速度模式：绕过外环，内环跟 1 圈/秒（最多 ±2）1 秒后自动停下，
//             打印前 100ms 的速度（每 2ms 一行，共 50 行），用来先调内环
//   pkp=0.02  外环 Kp（(圈/秒)/度），误差 50° 时要 1 圈/秒
//   vkp=2     内环 Kp（伏/(圈/秒)）
//   vki=20    内环 Ki（伏/圈），改时积分清零
//   vmax=1    最高转速（圈/秒），也就是外环输出的限幅
//   s         打印当前状态

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;   // 你的 M0 电机实测是 1
int Motor_PP = 7;     // 电机极对数
const int ENABLE_PIN = 12;

const float SPEED_CAP = 2.0;     // vmax 最多能设到多少，圈/秒
const float MAX_UQ = 3.0;        // 伏

// 外环
float pkp = 0.02;
float vmax = 1.0;
float target_deg = 0;

// 模式：false = 串级（外环算目标速度），true = 速度模式（目标速度直接由 v= 给）
bool vel_mode = false;
float vel_cmd = 0;               // 速度模式下的目标速度，圈/秒

// 内环（沿用 05_velocity 调好的值）
float vkp = 2;
float vki = 20;
float integral_v = 0;

float vel_rps = 0;
const float VEL_TF = 0.01;
float prev_angle = 0;            // 弧度
unsigned long prev_us = 0;

float angle_deg = 0;
float target_rps = 0;
float Uq = 0;

// 过程记录：每 100ms 一个点，共 30 个点 = 3 秒
const int LOG_N = 30;
float log_ang[LOG_N], log_tv[LOG_N], log_v[LOG_N];
int log_i = LOG_N;
unsigned long log_next_us = 0;
float log_start = 0;
unsigned long max_gap_us = 0;    // 记录期间控制循环两次之间的最长间隔

// 不阻塞地打印：串口一次只能发很少的字节，一口气 printf 一大段会让 loop() 卡住
// 一百多毫秒，这期间磁场不转，电机就会停住。所以每次 loop 最多打印一行，
// 而且只在串口发送缓冲区有空位时才打印。
int print_step = -1;             // -1 不打印；0 表头；1..LOG_N 数据行；LOG_N+1 总结

void printLogStep() {
  if (print_step < 0 || Serial.availableForWrite() < 120) return;
  if (print_step == 0) {
    Serial.printf("串级模式 pkp=%.3f vmax=%.2f vkp=%.2f vki=%.1f  从 %.1f° 到 %.1f°\n",
                  pkp, vmax, vkp, vki, log_start, target_deg);
  } else if (print_step <= LOG_N) {
    int i = print_step - 1;
    Serial.printf("  %4dms 角度 %7.1f°  目标速度 %5.2f  实际速度 %5.2f 圈/秒\n",
                  i * 100, log_ang[i], log_tv[i], log_v[i]);
  } else {
    float peak_over = 0, dir = target_deg >= log_start ? 1 : -1;
    for (int i = 0; i < LOG_N; i++) {
      float over = (log_ang[i] - target_deg) * dir;
      if (over > peak_over) peak_over = over;
    }
    Serial.printf("最大冲过头：%.1f°  3 秒时误差：%.2f°  控制循环最长间隔：%.2fms\n",
                  peak_over, target_deg - log_ang[LOG_N - 1], max_gap_us / 1000.0f);
    print_step = -1;
    return;
  }
  print_step++;
}

// 速度模式的阶跃测试：跟踪目标速度 1 秒后自动停下，记录前 100ms，每 2ms 一个点
const unsigned long VEL_RUN_US = 1000000;   // 跟踪 1 秒
const int VLOG_N = 50;                      // 50 个点
const unsigned long VLOG_DT_US = 2000;      // 每 2ms 一个
float vlog[VLOG_N];
int vlog_i = VLOG_N;
unsigned long vlog_next_us = 0;
unsigned long vel_start_us = 0;
bool vel_running = false;
float vel_step_cmd = 0;          // 这次阶跃的目标速度（停下后 vel_cmd 会变成 0，表头用这个）
int vprint_step = -1;            // -1 不打印；0 表头；1..VLOG_N 数据行

void printVelLogStep() {
  if (vprint_step < 0 || Serial.availableForWrite() < 120) return;
  if (vprint_step == 0) {
    Serial.printf("速度阶跃 vkp=%.2f vki=%.1f  目标 %.2f 圈/秒，前 100ms：\n", vkp, vki, vel_step_cmd);
  } else {
    int i = vprint_step - 1;
    Serial.printf("  %3dms %6.3f 圈/秒\n", i * 2, vlog[i]);
    if (vprint_step == VLOG_N) { vprint_step = -1; return; }
  }
  vprint_step++;
}

void printStatus() {
  Serial.printf("%s 目标=%.1f° 角度=%.2f° 误差=%.2f°  目标速度=%.2f 实际速度=%.2f 圈/秒  积分项=%.2fV Uq=%.2fV\n",
                vel_mode ? "[速度模式]" : "[串级模式]",
                target_deg, angle_deg, target_deg - angle_deg, target_rps, vel_rps, integral_v, Uq);
}

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.startsWith("pkp=")) {
        pkp = line.substring(4).toFloat(); Serial.printf("外环 pkp = %.3f\n", pkp);
      } else if (line.startsWith("vkp=")) {
        vkp = line.substring(4).toFloat(); Serial.printf("内环 vkp = %.2f\n", vkp);
      } else if (line.startsWith("vki=")) {
        vki = line.substring(4).toFloat(); integral_v = 0;
        Serial.printf("内环 vki = %.1f（积分已清零）\n", vki);
      } else if (line.startsWith("vmax=")) {
        vmax = constrain(line.substring(5).toFloat(), 0.0f, SPEED_CAP);
        Serial.printf("最高转速 vmax = %.2f 圈/秒\n", vmax);
      } else if (line.startsWith("v=")) {
        vel_mode = true;
        vel_cmd = constrain(line.substring(2).toFloat(), -SPEED_CAP, SPEED_CAP);
        vel_step_cmd = vel_cmd;
        vel_start_us = micros();
        vel_running = true;
        vlog_i = 0; vlog_next_us = vel_start_us;
        log_i = LOG_N;                    // 不用串级模式的 3 秒记录
      } else if (line == "s") {
        printStatus();
      } else if (line.length() > 0) {
        vel_mode = false;                 // 裸数字：回到串级模式
        target_deg = line.toFloat();
        log_i = 0; log_next_us = micros(); log_start = angle_deg; max_gap_us = 0;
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
  angle_deg = prev_angle * 180 / PI;
  target_deg = angle_deg;
  prev_us = micros();
}

void loop() {
  // 测角度和速度
  float angle = DFOC_M0_Angle();
  angle_deg = angle * 180 / PI;
  unsigned long now = micros();
  float dt = (now - prev_us) * 1e-6f;
  if (dt > 0) {
    float raw_rps = (angle - prev_angle) / dt / (2 * PI);
    vel_rps += dt / (VEL_TF + dt) * (raw_rps - vel_rps);
  }
  prev_angle = angle;
  if ((now - prev_us) > max_gap_us) max_gap_us = now - prev_us;   // 从上次输入命令起的最长间隔，包括打印期间
  prev_us = now;

  // 外环：位置 P，输出目标速度，限幅 = 最高转速
  // 速度模式下跳过外环，目标速度直接用 v= 给的值
  if (vel_mode) target_rps = vel_cmd;
  else          target_rps = constrain(pkp * (target_deg - angle_deg), -vmax, vmax);

  // 内环：速度 PI，输出电压
  float verr = target_rps - vel_rps;
  integral_v = constrain(integral_v + vki * verr * dt, -MAX_UQ, MAX_UQ);
  Uq = constrain(vkp * verr + integral_v, -MAX_UQ, MAX_UQ);
  setTorque(Uq, _electricalAngle());
  readCommand();
  printLogStep();
  printVelLogStep();

  // 速度阶跃：记录前 100ms，跑满 1 秒后停下并开始打印
  if (vel_mode && vlog_i < VLOG_N && (long)(now - vlog_next_us) >= 0) {
    vlog[vlog_i++] = vel_rps;
    vlog_next_us += VLOG_DT_US;
  }
  // 用有符号比较：now 是在 readCommand 之前读的，可能比 vel_start_us 还早一点
  if (vel_mode && vel_running && (long)(now - vel_start_us) >= (long)VEL_RUN_US) {
    vel_running = false;
    vel_cmd = 0;                          // 停下来（速度模式，目标速度 0）
    vprint_step = 0;
  }

  // 记录过程
  if (log_i < LOG_N && (long)(now - log_next_us) >= 0) {
    log_ang[log_i] = angle_deg; log_tv[log_i] = target_rps; log_v[log_i] = vel_rps;
    log_i++;
    log_next_us += 100000;
    if (log_i == LOG_N) print_step = 0;   // 记录完了，交给 printLogStep 慢慢打印
  }
}
