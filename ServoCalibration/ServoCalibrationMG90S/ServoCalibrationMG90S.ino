/*
 * MG90S 舵机校准程序
 * 通过串口输入角度值（0-180）来控制舵机旋转
 * 
 * 接线说明：
 * 舵机信号线 -> GPIO 19（可自行修改SERVO_PIN）
 * 舵机电源线 -> 外部5V电源正极（MG90S功率小，也可用ESP32的5V引脚）
 * 舵机地线   -> GND（与ESP32共地）
 * 
 * 使用方法：
 * 打开串口监视器，波特率115200
 * 输入0-180之间的角度值，按回车发送
 */

#include <ESP32Servo.h>

// 定义舵机引脚
#define SERVO_PIN 19

// 创建舵机对象
Servo myServo;

// 当前角度
int currentAngle = 90;

void setup() {
  // 初始化串口
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("===================================");
  Serial.println("  MG90S 舵机校准程序");
  Serial.println("===================================");
  Serial.println("请输入角度值（0-180）并按回车");
  Serial.println();
  
  // 配置舵机
  // ESP32允许设置PWM频率，MG90S通常使用50Hz
  // 脉宽范围：500-2500微秒对应0-180度
  // MG90S是小型舵机，可以使用更精确的脉宽范围
  myServo.attach(SERVO_PIN, 544, 2400);
  
  // 初始化到中间位置
  myServo.write(currentAngle);
  Serial.print("舵机已初始化到中心位置: ");
  Serial.print(currentAngle);
  Serial.println("°");
  Serial.println();
}

void loop() {
  // 检查串口是否有数据
  if (Serial.available() > 0) {
    // 读取输入的角度值
    String input = Serial.readStringUntil('\n');
    input.trim(); // 去除空格和换行符
    
    // 将字符串转换为整数
    int targetAngle = input.toInt();
    
    // 验证角度范围
    if (targetAngle >= 0 && targetAngle <= 180) {
      currentAngle = targetAngle;
      myServo.write(currentAngle);
      
      Serial.print("✓ 舵机已旋转到: ");
      Serial.print(currentAngle);
      Serial.println("°");
    } else {
      Serial.println("✗ 错误：角度必须在0-180之间");
    }
    
    Serial.println();
  }
}

// 可选：添加平滑移动功能（取消注释下面的函数并在loop中使用）
/*
void smoothMove(int targetAngle, int delayTime) {
  if (targetAngle < 0) targetAngle = 0;
  if (targetAngle > 180) targetAngle = 180;
  
  int step = (targetAngle > currentAngle) ? 1 : -1;
  
  while (currentAngle != targetAngle) {
    currentAngle += step;
    myServo.write(currentAngle);
    delay(delayTime);
  }
  
  Serial.print("✓ 平滑移动到: ");
  Serial.print(currentAngle);
  Serial.println("°");
}
*/
