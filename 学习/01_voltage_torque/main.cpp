// 学习用：DengFOC V0.1 电压力矩环，适配灯哥开源 FOC V3 Plus
// 和原例程的区别：
//   1. 拉高 GPIO 12（驱动芯片使能脚），V3 Plus 需要它
//   2. 供电电压改成 12V
// 电机接 M0 口（PWM 32/33/25，AS5600 I2C SDA=19 SCL=18）
// 串口 115200，输入一个数字加回车，就是 Uq 电压（例如 1 或 -1）

#include <Arduino.h>
#include "DengFOC.h"

int Sensor_DIR = 1;   // 传感器方向。原例程是 -1，你的 M0 电机实测要用 1，否则会转一点就卡住
int Motor_PP = 7;     // 电机极对数
const int ENABLE_PIN = 12;

void setup() {
  Serial.begin(115200);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, HIGH);
  DFOC_Vbus(12);
  Serial.print("对齐前角度(度)："); Serial.println(DFOC_M0_Angle() * 180 / PI);
  DFOC_alignSensor(Motor_PP, Sensor_DIR);
  Serial.print("对齐后角度(度)："); Serial.println(DFOC_M0_Angle() * 180 / PI);
}

unsigned long last_print = 0;

void loop() {
  setTorque(serial_motor_target(), _electricalAngle());
  serialReceiveUserCommand();

  // 每 200ms 打印一次角度，方便判断电机有没有转
  if (millis() - last_print > 200) {
    last_print = millis();
    Serial.print("Uq="); Serial.print(serial_motor_target());
    Serial.print(" 角度(度)="); Serial.println(DFOC_M0_Angle() * 180 / PI);
  }
}
