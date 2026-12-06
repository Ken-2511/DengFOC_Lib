// 学习用：电流测量（只测量，不做电流闭环），适配灯哥开源 FOC V3 Plus
//
// 硬件：A、B 两相各串一个 10mΩ 采样电阻，INA240 放大 50 倍（这里用 M1 口）
//       → 1A 对应 0.5V，ESP32 ADC 读取（M1：A 相 GPIO35，B 相 GPIO34）
// 步骤：
//   1. 零电流偏置校准：驱动打开、三相电压相同（没有电流）时每相读 1000 次取平均，作为零点
//   2. Ia、Ib 由 ADC 算出，Ic = -Ia - Ib
//   3. 克拉克变换：Iα = Ia，Iβ = (Ia + 2·Ib) / √3
//   4. 帕克变换：  Id = Iα·cosθ + Iβ·sinθ，Iq = −Iα·sinθ + Iβ·cosθ（θ 为电角度）
//
// 串口 115200 命令（输入后按回车）：
//   1        电压力矩模式，Uq = 1V（跟着转子转，产生力矩）
//   fix=2    固定磁场模式：在电角度 0° 方向加 2V，转子被吸住不动，
//   fix=2@120  同上，但磁场方向是电角度 120°（0° 对着 A 相，120° 对着 B 相，240° 对着 C 相）
//            这时电流全部在 d 轴上，Id ≈ 电压 / 线圈电阻
//   0        回到 Uq = 0
// 每 250ms 打印一行平均值（平均能压掉 ADC 噪声），以及 Iq 的噪声大小
//
// M1 实测（12V，2V 固定磁场）：被对着的那相 +0.24A，另外两相各 -0.12A，Iq≈0
//   → 线圈电阻约 2V / 0.24A ≈ 8.3Ω
// 空转 Uq=1V：约 3.2 圈/秒，Iq 只有约 0.017A（反电动势几乎抵消了 1V）

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;   // M1 电机实测也是 1
int Motor_PP = 7;     // 电机极对数
const int ENABLE_PIN = 12;
const float MAX_V = 3.0;         // 安静起见，最多 3V

// 电流采样参数（和灯哥 v0.3 库 InlineCurrent.cpp 一致）
// 用 M1 口：A 相 GPIO35，B 相 GPIO34（M0 口是 39 / 36，其中 39 那路坏了）
const int PIN_IA = 35;
const int PIN_IB = 34;
const float AMPS_PER_VOLT = 1.0f / (0.01f * 50);   // 1 / (采样电阻 × 放大倍数) = 2 A/V
const float SIGN = -1;           // 采样方向：实测磁场对着哪相，哪相读数为正，说明 -1 是对的

float offset_a = 0, offset_b = 0;   // 零电流时的 ADC 电压（伏）

// 模式
bool fixed_mode = false;
float cmd_v = 0;                 // 电压力矩模式的 Uq，或固定磁场模式的电压
float fix_dir_deg = 0;           // 固定磁场的方向（电角度，度）

// 250ms 统计窗口
unsigned long win_start_ms = 0;
int n = 0;
double s_ia = 0, s_ib = 0, s_id = 0, s_iq = 0, s_iq2 = 0, s_va = 0, s_vb = 0;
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
  Serial.printf("零电流偏置：A 相 %.4fV  B 相 %.4fV（理想值约 1.65V）\n", offset_a, offset_b);
}

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.startsWith("fix=")) {
        fixed_mode = true;
        cmd_v = constrain(line.substring(4).toFloat(), -MAX_V, MAX_V);
        int at = line.indexOf('@');
        fix_dir_deg = at > 0 ? line.substring(at + 1).toFloat() : 0;
        Serial.printf(">>> 固定磁场模式 %.2fV\n", cmd_v);
      } else if (line.length() > 0) {
        fixed_mode = false;
        cmd_v = constrain(line.toFloat(), -MAX_V, MAX_V);
        Serial.printf(">>> 电压力矩模式 Uq=%.2fV\n", cmd_v);
      }
      line = "";
    } else {
      line += c;
    }
  }
}

void setup() {
  Serial.setTxBufferSize(1024);           // 加大发送缓冲区，一行状态能一次放进去
  Serial.begin(115200);
  pinMode(ENABLE_PIN, OUTPUT);
  // 校准时让驱动打开、三相都输出 Vbus/2（Uq=0）：三相电压相同，没有电流，
  // 但 PWM 照常开关。实测 A 相在驱动关闭和打开时零点差了 70mV，所以要在这个状态下校准
  analogReadResolution(12);
  DFOC_Vbus(12);                          // PWM 初始化 + 编码器初始化
  digitalWrite(ENABLE_PIN, HIGH);
  setTorque(0, 0);                        // 三相都是 Vbus/2，没有电流
  delay(200);
  calibrateOffsets();
  DFOC_alignSensor(Motor_PP, Sensor_DIR);
  win_start_ms = millis();
  win_start_angle = DFOC_M0_Angle();
}

void loop() {
  float el = _electricalAngle();
  DFOC_M0_Angle();                        // 每轮都读带圈数的角度，圈数才不会数错

  // 输出电压
  // setTorque 会把电压放在“给定角度 + 90°”的方向，所以要减 90°
  if (fixed_mode) setTorque(cmd_v, (fix_dir_deg - 90) * PI / 180);
  else            setTorque(cmd_v, el);       // 电压力矩：跟着转子，领先 90°

  // 读电流
  float va = readVolts(PIN_IA), vb = readVolts(PIN_IB);
  float ia = SIGN * (va - offset_a) * AMPS_PER_VOLT;
  float ib = SIGN * (vb - offset_b) * AMPS_PER_VOLT;

  // 克拉克 + 帕克
  float i_alpha = ia;
  float i_beta = (ia + 2 * ib) / sqrtf(3);
  float ct = cosf(el), st = sinf(el);
  float id = i_alpha * ct + i_beta * st;
  float iq = -i_alpha * st + i_beta * ct;

  s_va += va; s_vb += vb;
  n++; s_ia += ia; s_ib += ib; s_id += id; s_iq += iq; s_iq2 += iq * iq;
  readCommand();

  // 每 250ms 打印一行（串口忙就推迟，不阻塞控制）
  if (millis() - win_start_ms >= 250 && Serial.availableForWrite() >= 300) {
    float angle = DFOC_M0_Angle();
    float dt = (millis() - win_start_ms) / 1000.0f;
    float rps = (angle - win_start_angle) / (2 * PI) / dt;
    float m_ia = s_ia / n, m_ib = s_ib / n, m_iq = s_iq / n;
    float iq_std = sqrt(max(0.0, s_iq2 / n - (double)m_iq * m_iq));
    Serial.printf("%s %.2fV  Ia=%6.3f Ib=%6.3f Ic=%6.3f  Id=%6.3f Iq=%6.3f A  单次Iq噪声=%.3fA  速度=%.2f圈/秒  (%d次平均)\n",
                  fixed_mode ? "[固定]" : "[力矩]", cmd_v, m_ia, m_ib, -m_ia - m_ib, s_id / n, m_iq, iq_std, rps, n);
    Serial.printf("      ADC 原始电压 A=%.4fV B=%.4fV\n", s_va / n, s_vb / n);
    n = 0; s_ia = s_ib = s_id = s_iq = s_iq2 = s_va = s_vb = 0;
    win_start_ms = millis();
    win_start_angle = angle;
  }
}
