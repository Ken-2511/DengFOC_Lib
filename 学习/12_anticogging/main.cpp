// 学习用：齿槽转矩补偿（anticogging），适配灯哥开源 FOC V3 Plus，用 M1 口
//
// 思路：
//   1. 标定：用位置环让电机非常慢地正转一圈、再反转一圈，记下每个角度“要多大电流才能跟住”
//      正转时 = 齿槽力 + 摩擦，反转时 = 齿槽力 - 摩擦，两者平均就只剩齿槽力
//   2. 补偿：之后每一轮按当前编码器读数查表，把这个电流加上去，正好抵消齿槽力
// 表按编码器原始读数分格：4096 个读数每 4 个一格，共 1024 格（每格 0.35°）
// 12 槽 14 极的齿槽力每圈重复 84 次（每 4.3° 一次），每个周期约 12 格
// 标定结果存在 ESP32 的 flash 里，重启后自动读出来，不用每次都标定
//
// 串口 115200 命令（输入后按回车）：
//   cal        标定（约 25 秒，电机会慢慢正转一圈多、再反转一圈多）
//   ac=1       打开补偿（默认，有表的话）；ac=0 关掉
//   emf=1      补反电动势（默认）；emf=0 不补
//   g=1        补偿力度倍数，可以试 0.5、1.2 看手感
//   kick=0.05  测试用：推 0.05A、80ms 然后松手，看能滑多远
//   s          打印状态
// 平时不加任何控制力，只有补偿：你用手转，看看齿槽的“咔咔”感还在不在
//
//   ver        检验：开着补偿再慢慢扫一圈，看位置环还要额外出多少力
//   dump       打印整张表
// 电流最多 ±0.15A，电压最多 ±2V
//
// M1 实测：随角度变化的力 RMS 0.0102A（最大 +0.029 最小 -0.024），摩擦约 0.012A
//   ver 检验：补偿后只剩 RMS 0.0009A，减少了约 91%（g=0 对照组还是 0.0102A）
//   表的频谱：每圈 14 次和 28 次各占约 35%（跟电角度有关的力矩波动），
//   12/24/36 次约 26%（定子 12 个槽），教科书说的 84 次只占 1%
//   kick 测试（推一下看滑多远）差别不大：208° 对 220°，因为滑行距离主要由摩擦决定

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>

const int ENABLE_PIN = 12;
const float VBUS = 12;
const int PP = 7;
const int DIR = 1;
const float R = 8.26;                    // 欧（10_estimated_current 实测）
const float KE = 0.262f / (2 * PI);      // 伏/(弧度/秒)
const float MAX_I = 0.15, MAX_V = 2.0;
const int PA = 26, PB = 27, PC = 14;     // M1 口

// ---------- 编码器（M1：SDA 23 / SCL 5），读失败不卡死 ----------
int raw_count = 0;                       // 0～4095
float zero_el = 0, el = 0;
float angle = 0, prev_angle = 0, vel = 0;   // 弧度、弧度/秒（带圈数）
int prev_count = 0;
long turns = 0;
unsigned long i2c_errors = 0;
float missed_dt = 0;

int readCount() {
  Wire.beginTransmission(0x36);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(0x36, 2) != 2 || Wire.available() < 2) return -1;
  int hi = Wire.read(), lo = Wire.read();
  return ((hi << 8) | lo) & 0x0FFF;
}

void updateSensor(float dt) {
  int c = readCount();
  if (c < 0) { i2c_errors++; missed_dt += dt; return; }
  dt += missed_dt; missed_dt = 0;
  int d = c - prev_count;
  if (d > 3000) turns--;
  if (d < -3000) turns++;
  prev_count = c;
  raw_count = c;
  angle = turns * 2 * PI + c * (2 * PI / 4096);
  if (dt > 0) vel += dt / (0.005f + dt) * ((angle - prev_angle) / dt - vel);
  prev_angle = angle;
  float e = fmodf(DIR * PP * c * (2 * PI / 4096) - zero_el, 2 * PI);
  el = e < 0 ? e + 2 * PI : e;
}

// ---------- 输出 ----------
void setDQ(float Ud, float Uq, float th) {
  float c = cosf(th), s = sinf(th);
  float Ua = Ud * c - Uq * s, Ub = Ud * s + Uq * c;
  float a = Ua, b = (sqrtf(3) * Ub - Ua) / 2, cc = (-Ua - sqrtf(3) * Ub) / 2;
  ledcWrite(PA, constrain((a + VBUS / 2) / VBUS, 0.0f, 1.0f) * 255);
  ledcWrite(PB, constrain((b + VBUS / 2) / VBUS, 0.0f, 1.0f) * 255);
  ledcWrite(PC, constrain((cc + VBUS / 2) / VBUS, 0.0f, 1.0f) * 255);
}

bool emf_comp = true;
void setCurrent(float iq) {
  iq = constrain(iq, -MAX_I, MAX_I);
  float uq = R * iq + (emf_comp ? KE * vel : 0);
  setDQ(0, constrain(uq, -MAX_V, MAX_V), el);
}

// ---------- 齿槽表 ----------
const int BINS = 1024;                   // 每格 4 个编码器读数
float table[BINS];
bool have_table = false;
bool ac_on = true;
float gain = 1.0;
Preferences prefs;

float cogAt(int count) { return table[count / 4]; }

// ---------- 标定 ----------
// 位置环（单位：安）：I = kp·误差 + 积分 + kd·速度误差
const float CAL_KP = 1.5, CAL_KI = 40, CAL_KD = 0.01;
const float CAL_SPEED = 0.08f * 2 * PI;  // 0.08 圈/秒
const float LEAD = 30 * PI / 180;        // 每个方向先走 30° 不记录，让积分稳下来
bool calibrating = false;
bool verifying = false;                 // true = 检验模式：边补偿边扫，只记录位置环自己出的力
int cal_phase = 0;                       // 0 正转，1 反转
float cal_target = 0, cal_start = 0, cal_int = 0;
float *f_sum = nullptr, *b_sum = nullptr;
unsigned short *f_n = nullptr, *b_n = nullptr;

void startCal() {
  if (!f_sum) {
    f_sum = new float[BINS]; b_sum = new float[BINS];
    f_n = new unsigned short[BINS]; b_n = new unsigned short[BINS];
  }
  for (int i = 0; i < BINS; i++) { f_sum[i] = b_sum[i] = 0; f_n[i] = b_n[i] = 0; }
  calibrating = true; cal_phase = 0;
  cal_target = cal_start = angle; cal_int = 0;
  Serial.println(">>> 开始标定：慢慢正转 390°，再反转 390°，大约 28 秒");
}

void fillAndSave() {
  int filled = 0;
  float fric_sum = 0; int fric_n = 0;
  for (int i = 0; i < BINS; i++) {
    if (f_n[i] && b_n[i]) {
      float f = f_sum[i] / f_n[i], b = b_sum[i] / b_n[i];
      table[i] = (f + b) / 2;             // 平均掉摩擦
      fric_sum += (f - b) / 2; fric_n++;
      filled++;
    } else {
      table[i] = NAN;
    }
  }
  // 空格子用左右最近的有效格线性插值（一般不会有）
  for (int i = 0; i < BINS; i++) {
    if (!isnan(table[i])) continue;
    int l = i, r = i;
    while (isnan(table[(l + BINS) % BINS]) && i - l < BINS) l--;
    while (isnan(table[r % BINS]) && r - i < BINS) r++;
    float tl = table[(l + BINS) % BINS], tr = table[r % BINS];
    table[i] = isnan(tl) ? 0 : tl + (tr - tl) * (i - l) / (float)(r - l);
  }
  // 去掉平均值（平均值不是齿槽力，是零点误差之类的偏置）
  double mean = 0;
  for (int i = 0; i < BINS; i++) mean += table[i];
  mean /= BINS;
  float mx = -1, mn = 1; double rms = 0;
  for (int i = 0; i < BINS; i++) {
    table[i] -= mean;
    mx = max(mx, table[i]); mn = min(mn, table[i]); rms += table[i] * table[i];
  }
  rms = sqrt(rms / BINS);
  have_table = true;
  prefs.putBytes("table", table, sizeof(table));
  Serial.printf(">>> 标定完成：%d/%d 格有数据，已存入 flash\n", filled, BINS);
  Serial.printf("    齿槽电流 最大 %+.4fA 最小 %+.4fA RMS %.4fA；摩擦约 %.4fA；偏置 %+.4fA\n",
                mx, mn, rms, fric_n ? fric_sum / fric_n : 0, (float)mean);
  Serial.println("    0°～13° 的一段（每格 0.35°，应能看到约 4.3° 一个周期）：");
  for (int i = 0; i < 37; i++) {
    int n = (int)(fabs(table[i]) / 0.002f);
    char bar[40]; int k = 0;
    for (; k < n && k < 38; k++) bar[k] = '#';
    bar[k] = 0;
    Serial.printf("    %5.2f° %+.4fA %s%s\n", i * 360.0f / BINS, table[i], table[i] >= 0 ? "+" : "-", bar);
    delay(2);                             // 标定刚结束，电机不受控也没关系
  }
}

// 检验结果：补偿开着时，位置环还需要额外出多少随角度变化的力（越小说明补得越干净）
void reportVerify() {
  double mean = 0, t_rms = 0; int n = 0;
  static float res[BINS];
  for (int i = 0; i < BINS; i++) {
    if (f_n[i] && b_n[i]) { res[i] = (f_sum[i] / f_n[i] + b_sum[i] / b_n[i]) / 2; mean += res[i]; n++; }
    else res[i] = NAN;
    t_rms += table[i] * table[i];
  }
  mean /= max(n, 1);
  double rms = 0; float mx = -1, mn = 1;
  for (int i = 0; i < BINS; i++) {
    if (isnan(res[i])) continue;
    float r = res[i] - mean;
    rms += r * r; mx = max(mx, r); mn = min(mn, r);
  }
  Serial.printf(">>> 检验（g=%.2f）：补偿前齿槽电流 RMS %.4fA，补偿后剩下 RMS %.4fA（最大 %+.4f 最小 %+.4f）\n",
                gain, sqrt(t_rms / BINS), sqrt(rms / max(n, 1)), mx, mn);
}

void calStep(float dt) {
  float dirn = cal_phase == 0 ? 1 : -1;
  cal_target += dirn * CAL_SPEED * dt;
  float e = cal_target - angle;
  cal_int = constrain(cal_int + CAL_KI * e * dt, -0.12f, 0.12f);
  float I = CAL_KP * e + cal_int + CAL_KD * (dirn * CAL_SPEED - vel);
  setCurrent(I + (verifying && have_table ? gain * cogAt(raw_count) : 0));

  float travelled = fabs(cal_target - cal_start);
  if (travelled > LEAD && missed_dt == 0) {   // 这一轮读到了编码器才记录
    int bin = raw_count / 4;
    if (cal_phase == 0) { f_sum[bin] += I; f_n[bin]++; }
    else                { b_sum[bin] += I; b_n[bin]++; }
  }
  if (travelled > 2 * PI + LEAD) {
    if (cal_phase == 0) { cal_phase = 1; cal_start = cal_target; Serial.println(">>> 正转完成，开始反转"); }
    else { calibrating = false; setCurrent(0); if (verifying) reportVerify(); else fillAndSave(); verifying = false; }
  }
}

// ---------- kick 测试 ----------
unsigned long kick_until_us = 0, kick_start_ms = 0;
float kick_i = 0, kick_start_angle = 0;
bool kick_watch = false;
unsigned long still_since_ms = 0;

void printStatus() {
  Serial.printf("角度 %.1f°  速度 %.2f 圈/秒  补偿 %s（%s）g=%.2f  emf=%d  当前补偿电流 %+.4fA  编码器读失败 %lu 次\n",
                angle * 180 / PI, vel / (2 * PI), ac_on ? "开" : "关", have_table ? "有表" : "没表，先 cal",
                gain, emf_comp, have_table ? cogAt(raw_count) : 0.0f, i2c_errors);
}

void readCommand() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line == "cal") startCal();
      else if (line.startsWith("ac=")) { ac_on = line.substring(3).toInt() != 0; Serial.printf("补偿 = %d\n", ac_on); }
      else if (line.startsWith("emf=")) { emf_comp = line.substring(4).toInt() != 0; Serial.printf("补反电动势 = %d\n", emf_comp); }
      else if (line.startsWith("g=")) { gain = line.substring(2).toFloat(); Serial.printf("补偿倍数 = %.2f\n", gain); }
      else if (line.startsWith("kick=")) {
        kick_i = constrain(line.substring(5).toFloat(), -MAX_I, MAX_I);
        kick_until_us = micros() + 80000;
        kick_start_ms = millis(); kick_start_angle = angle; kick_watch = true; still_since_ms = 0;
      }
      else if (line == "s") printStatus();
      else if (line == "dump") {              // 打印整张表（给电脑分析用）
        for (int i = 0; i < BINS; i++) { Serial.printf("T %d %.5f\n", i, table[i]); if (i % 16 == 15) delay(15); }
      }
      else if (line == "ver") {               // 检验：开着补偿再扫一遍，看位置环还要补多少
        verifying = true; startCal();
      }
      line = "";
    } else {
      line += c;
    }
  }
}

unsigned long prev_us = 0;

void setup() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  pinMode(ENABLE_PIN, OUTPUT);
  ledcAttach(PA, 30000, 8); ledcAttach(PB, 30000, 8); ledcAttach(PC, 30000, 8);
  Wire.begin(23, 5, 400000UL);
  Wire.setTimeOut(5);
  delay(300);
  digitalWrite(ENABLE_PIN, HIGH);

  // 对齐：在电角度 0° 加 3V，转子被吸过去，记下零点
  setDQ(3, 0, 0);
  delay(1500);
  int c = -1;
  for (int i = 0; i < 10 && c < 0; i++) c = readCount();
  zero_el = fmodf(DIR * PP * c * (2 * PI / 4096), 2 * PI);
  setDQ(0, 0, 0);
  prev_count = c; angle = prev_angle = c * (2 * PI / 4096);
  Serial.printf("零点电角度 %.2f\n", zero_el);

  prefs.begin("cogging", false);
  if (prefs.getBytesLength("table") == sizeof(table)) {
    prefs.getBytes("table", table, sizeof(table));
    have_table = true;
    Serial.println("已从 flash 读出齿槽表，补偿已打开（ac=0 可关掉）");
  } else {
    Serial.println("还没有齿槽表，输入 cal 标定");
  }
  prev_us = micros();
}

void loop() {
  unsigned long now = micros();
  float dt = (now - prev_us) * 1e-6f;
  prev_us = now;
  updateSensor(dt);

  if (calibrating) {
    calStep(dt);
  } else {
    float I = (ac_on && have_table) ? gain * cogAt(raw_count) : 0;
    if ((long)(kick_until_us - now) > 0) I += kick_i;
    setCurrent(I);

    // kick 之后：等它停下（速度 < 0.02 圈/秒持续 200ms），报告滑了多远
    if (kick_watch && (long)(now - kick_until_us) > 0) {
      if (fabs(vel) < 0.02f * 2 * PI) {
        if (!still_since_ms) still_since_ms = millis();
        if (millis() - still_since_ms > 200) {
          Serial.printf(">>> kick %.3fA（补偿 %s）：滑了 %.1f°，用时 %lums\n", kick_i, ac_on && have_table ? "开" : "关",
                        (angle - kick_start_angle) * 180 / PI, still_since_ms - kick_start_ms);
          kick_watch = false;
        }
      } else {
        still_since_ms = 0;
      }
    }
  }
  readCommand();
}
