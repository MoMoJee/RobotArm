/*
 * 舵机诊断测试程序
 * 用于测试单个舵机的PWM信号是否正确
 * 
 * 使用方法：
 * 1. 上传此程序到ESP32
 * 2. 打开串口监视器（115200波特率）
 * 3. 观察舵机是否能准确移动到各个角度
 */

#include <ESP32Servo.h>

// 测试引脚（根据你的接线修改）
#define TEST_PIN 18

// 创建舵机对象
Servo testServo;

// 函数声明
void testAngle(int angle, int expectedPulse);

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("===================================");
  Serial.println("  ESP32舵机PWM诊断测试");
  Serial.println("===================================");
  Serial.println();
  
  // 分配定时器
  ESP32PWM::allocateTimer(0);
  
  // 设置PWM频率为50Hz（20ms周期）
  testServo.setPeriodHertz(50);
  
  // 连接舵机（脉宽范围500-2500us）
  // 500us = 0度, 1500us = 90度, 2500us = 180度
  testServo.attach(TEST_PIN, 500, 2500);
  
  Serial.print("舵机已连接到GPIO ");
  Serial.println(TEST_PIN);
  Serial.println("PWM频率: 50Hz (20ms周期)");
  Serial.println("脉宽范围: 500-2500us");
  Serial.println();
  
  // 测试各个角度
  Serial.println("开始测试...");
  Serial.println();
  
  // 测试0度
  testAngle(0, 500);
  delay(2000);
  
  // 测试45度
  testAngle(45, 1000);
  delay(2000);
  
  // 测试90度
  testAngle(90, 1500);
  delay(2000);
  
  // 测试135度
  testAngle(135, 2000);
  delay(2000);
  
  // 测试180度
  testAngle(180, 2500);
  delay(2000);
  
  // 回到90度
  testAngle(90, 1500);
  
  Serial.println();
  Serial.println("===================================");
  Serial.println("测试完成！");
  Serial.println("===================================");
  Serial.println();
  Serial.println("如果舵机能准确移动到每个角度，说明PWM配置正确。");
  Serial.println("如果舵机不动或乱动，请检查：");
  Serial.println("  1. 舵机电源是否充足（建议外部5V 2A供电）");
  Serial.print("  2. 信号线是否连接到GPIO ");
  Serial.println(TEST_PIN);
  Serial.println("  3. 舵机和ESP32是否共地（GND相连）");
  Serial.println("  4. 舵机本身是否损坏");
  Serial.println();
  Serial.println("现在可以通过串口发送角度值（0-180）进行手动测试");
}

void loop() {
  // 等待串口输入
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    
    int angle = input.toInt();
    
    if (angle >= 0 && angle <= 180) {
      // 计算预期脉宽
      int expectedPulse = map(angle, 0, 180, 500, 2500);
      testAngle(angle, expectedPulse);
    } else {
      Serial.println("请输入0-180之间的角度");
    }
  }
}

void testAngle(int angle, int expectedPulse) {
  Serial.print("测试角度: ");
  Serial.print(angle);
  Serial.print("度 | 预期脉宽: ");
  Serial.print(expectedPulse);
  Serial.print("us");
  
  // 移动舵机
  testServo.write(angle);
  delay(100);  // 等待信号稳定
  
  // 读取实际脉宽
  int actualPulse = testServo.readMicroseconds();
  
  Serial.print(" | 实际脉宽: ");
  Serial.print(actualPulse);
  Serial.print("us");
  
  // 检查误差
  int error = abs(actualPulse - expectedPulse);
  if (error <= 10) {
    Serial.println(" [OK]");
  } else {
    Serial.print(" [WARNING] 误差: ");
    Serial.print(error);
    Serial.println("us");
  }
}
