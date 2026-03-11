/*
 * 机械臂五向摇杆控制程序
 * 
 * 硬件配置：
 * - 4个舵机（底座、大臂、小臂、夹爪）
 * - 2个五向导航按键
 * 
 * 控制方式：
 * 摇杆1（底座+大臂）：
 *   左右：底座旋转
 *   上下：大臂俯仰
 * 
 * 摇杆2（小臂+夹爪）：
 *   上下：小臂俯仰
 *   左右：夹爪开合
 */

#include <ESP32Servo.h>

// ==================== 引脚定义 ====================
// 舵机引脚
#define BASE_PIN    9   // 底座旋转
#define UPPER_PIN   10   // 大臂俯仰
#define LOWER_PIN   11   // 小臂俯仰
#define GRIPPER_PIN 12   // 末端夹爪

// 摇杆1引脚（控制底座+大臂）
#define JOY1_UP     4   // 摇杆1向上
#define JOY1_DOWN   5   // 摇杆1向下
#define JOY1_LEFT   6   // 摇杆1向左
#define JOY1_RIGHT  7   // 摇杆1向右
#define JOY1_MID    1   // 摇杆1按下（保留）

// 摇杆2引脚（控制小臂+夹爪）
#define JOY2_UP     15   // 摇杆2向上
#define JOY2_DOWN   16   // 摇杆2向下
#define JOY2_LEFT   17   // 摇杆2向左
#define JOY2_RIGHT  18   // 摇杆2向右
#define JOY2_MID    2    // 摇杆2按下（保留）

// ==================== 舵机配置 ====================
#define SERVO_BASE    0
#define SERVO_UPPER   1
#define SERVO_LOWER   2
#define SERVO_GRIPPER 3
#define SERVO_COUNT   4

#define SERVO_FREQ 50

// 舵机对象
Servo servos[SERVO_COUNT];
const int servoPins[SERVO_COUNT] = {BASE_PIN, UPPER_PIN, LOWER_PIN, GRIPPER_PIN};
const char* servoNames[SERVO_COUNT] = {"底座", "大臂", "小臂", "夹爪"};

// 当前角度
int currentAngles[SERVO_COUNT] = {90, 30, 150, 120};  // 初始角度

// ==================== 限位配置 ====================
// 底座限位（从calibration_data.json）
const int BASE_MIN = 0;
const int BASE_MAX = 180;

// 大臂限位
const int UPPER_MIN = 14;
const int UPPER_MAX = 91;

// 小臂安全角度（当大臂移动时）
const int LOWER_SAFE_ANGLE = 150;

// 夹爪限位
const int GRIPPER_MIN = 104;
const int GRIPPER_MAX = 147;

// 小臂限位数据表（根据大臂角度）
// 格式：{大臂角度, 小臂最小, 小臂最大}
struct LowerLimitEntry {
  int upperAngle;
  int lowerMin;
  int lowerMax;
};

const LowerLimitEntry lowerLimitMap[] = {
  {14, 142, 180},
  {20, 135, 180},
  {40, 135, 180},
  {60, 110, 170},
  {70, 118, 180},
  {90, 105, 155}
};
const int lowerLimitMapSize = 6;

// ==================== 运动参数 ====================
// 舵机移动速度（每次循环的角度变化量）
const int BASE_SPEED = 2;      // 底座速度
const int UPPER_SPEED = 1;     // 大臂速度
const int LOWER_SPEED = 1;     // 小臂速度
const int GRIPPER_SPEED = 2;   // 夹爪速度

// 控制方向反转（true=反转，false=正常）
const bool BASE_REVERSE = false;     // 底座左右反转
const bool UPPER_REVERSE = false;    // 大臂上下反转
const bool LOWER_REVERSE = false;    // 小臂上下反转
const bool GRIPPER_REVERSE = false;  // 夹爪左右反转

// 按键去抖延时（毫秒）
const int DEBOUNCE_DELAY = 20;

// 移动更新间隔（毫秒）
const int MOVE_INTERVAL = 50;

// ==================== 运动状态 ====================
enum OperationType {
  OP_NONE = 0,
  OP_BASE_LEFT,
  OP_BASE_RIGHT,
  OP_UPPER_UP,
  OP_UPPER_DOWN,
  OP_LOWER_UP,
  OP_LOWER_DOWN,
  OP_GRIPPER_OPEN,
  OP_GRIPPER_CLOSE
};

OperationType currentOperation = OP_NONE;
unsigned long lastMoveTime = 0;

// ==================== 初始化 ====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("===================================");
  Serial.println("  机械臂五向摇杆控制系统");
  Serial.println("===================================");
  Serial.println();
  
  // 初始化摇杆引脚
  setupJoysticks();
  
  // 初始化舵机
  setupServos();
  
  Serial.println();
  Serial.println("系统就绪，等待操作...");
  Serial.println("===================================");
}

void setupJoysticks() {
  Serial.println("初始化摇杆输入...");
  
  // 摇杆1
  pinMode(JOY1_UP, INPUT_PULLUP);
  pinMode(JOY1_DOWN, INPUT_PULLUP);
  pinMode(JOY1_LEFT, INPUT_PULLUP);
  pinMode(JOY1_RIGHT, INPUT_PULLUP);
  pinMode(JOY1_MID, INPUT_PULLUP);
  
  // 摇杆2
  pinMode(JOY2_UP, INPUT_PULLUP);
  pinMode(JOY2_DOWN, INPUT_PULLUP);
  pinMode(JOY2_LEFT, INPUT_PULLUP);
  pinMode(JOY2_RIGHT, INPUT_PULLUP);
  pinMode(JOY2_MID, INPUT_PULLUP);
  
  Serial.println("  摇杆1: GPIO 32,33,25,26");
  Serial.println("  摇杆2: GPIO 14,12,13,15");
}

void setupServos() {
  Serial.println("初始化舵机...");
  
  // 分配定时器
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  
  // 初始化底座、大臂、小臂 (MG996)
  for (int i = 0; i < 3; i++) {
    servos[i].setPeriodHertz(SERVO_FREQ);
    servos[i].attach(servoPins[i], 500, 2500);
    servos[i].write(currentAngles[i]);
    
    Serial.print("  ");
    Serial.print(servoNames[i]);
    Serial.print(": ");
    Serial.print(currentAngles[i]);
    Serial.println("°");
    
    delay(300);
  }
  
  // 初始化夹爪 (MG90S)
  servos[SERVO_GRIPPER].setPeriodHertz(SERVO_FREQ);
  servos[SERVO_GRIPPER].attach(servoPins[SERVO_GRIPPER], 544, 2400);
  servos[SERVO_GRIPPER].write(currentAngles[SERVO_GRIPPER]);
  
  Serial.print("  ");
  Serial.print(servoNames[SERVO_GRIPPER]);
  Serial.print(": ");
  Serial.print(currentAngles[SERVO_GRIPPER]);
  Serial.println("°");
  
  delay(300);
}

// ==================== 主循环 ====================
void loop() {
  unsigned long currentTime = millis();
  
  // 读取当前按键状态
  OperationType requestedOp = readJoysticks();
  
  // 如果有新操作请求
  if (requestedOp != OP_NONE) {
    // 如果当前没有操作，或者是相同操作继续
    if (currentOperation == OP_NONE || currentOperation == requestedOp) {
      currentOperation = requestedOp;
      
      // 执行移动（带时间间隔）
      if (currentTime - lastMoveTime >= MOVE_INTERVAL) {
        executeOperation(currentOperation);
        lastMoveTime = currentTime;
      }
    }
    // 否则有其他操作正在进行，忽略新请求
  } else {
    // 没有按键按下，清除当前操作
    currentOperation = OP_NONE;
  }
  
  delay(10);  // 主循环延时
}

// ==================== 按键读取 ====================
OperationType readJoysticks() {
  // 注意：五向按键是低电平有效（按下为LOW）
  
  // 优先级：摇杆1 > 摇杆2
  // 同一摇杆内：上下 > 左右
  
  // 摇杆1 - 大臂上下
  if (digitalRead(JOY1_UP) == LOW) {
    return UPPER_REVERSE ? OP_UPPER_DOWN : OP_UPPER_UP;
  }
  if (digitalRead(JOY1_DOWN) == LOW) {
    return UPPER_REVERSE ? OP_UPPER_UP : OP_UPPER_DOWN;
  }
  
  // 摇杆1 - 底座左右
  if (digitalRead(JOY1_LEFT) == LOW) {
    return BASE_REVERSE ? OP_BASE_RIGHT : OP_BASE_LEFT;
  }
  if (digitalRead(JOY1_RIGHT) == LOW) {
    return BASE_REVERSE ? OP_BASE_LEFT : OP_BASE_RIGHT;
  }
  
  // 摇杆2 - 小臂上下
  if (digitalRead(JOY2_UP) == LOW) {
    return LOWER_REVERSE ? OP_LOWER_DOWN : OP_LOWER_UP;
  }
  if (digitalRead(JOY2_DOWN) == LOW) {
    return LOWER_REVERSE ? OP_LOWER_UP : OP_LOWER_DOWN;
  }
  
  // 摇杆2 - 夹爪左右
  if (digitalRead(JOY2_LEFT) == LOW) {
    return GRIPPER_REVERSE ? OP_GRIPPER_OPEN : OP_GRIPPER_CLOSE;
  }
  if (digitalRead(JOY2_RIGHT) == LOW) {
    return GRIPPER_REVERSE ? OP_GRIPPER_CLOSE : OP_GRIPPER_OPEN;
  }
  
  return OP_NONE;
}

// ==================== 操作执行 ====================
void executeOperation(OperationType op) {
  int targetAngle;
  int servoId;
  int speed;
  
  switch (op) {
    case OP_BASE_LEFT:
      servoId = SERVO_BASE;
      speed = BASE_SPEED;
      targetAngle = currentAngles[servoId] - speed;
      targetAngle = constrain(targetAngle, BASE_MIN, BASE_MAX);
      if (moveServo(servoId, targetAngle)) {
        Serial.print("底座左转: ");
        Serial.println(currentAngles[servoId]);
      }
      break;
      
    case OP_BASE_RIGHT:
      servoId = SERVO_BASE;
      speed = BASE_SPEED;
      targetAngle = currentAngles[servoId] + speed;
      targetAngle = constrain(targetAngle, BASE_MIN, BASE_MAX);
      if (moveServo(servoId, targetAngle)) {
        Serial.print("底座右转: ");
        Serial.println(currentAngles[servoId]);
      }
      break;
      
    case OP_UPPER_UP:
      servoId = SERVO_UPPER;
      speed = UPPER_SPEED;
      targetAngle = currentAngles[servoId] + speed;
      targetAngle = constrain(targetAngle, UPPER_MIN, UPPER_MAX);
      if (moveUpperArm(targetAngle)) {
        Serial.print("大臂上升: ");
        Serial.println(currentAngles[servoId]);
      }
      break;
      
    case OP_UPPER_DOWN:
      servoId = SERVO_UPPER;
      speed = UPPER_SPEED;
      targetAngle = currentAngles[servoId] - speed;
      targetAngle = constrain(targetAngle, UPPER_MIN, UPPER_MAX);
      if (moveUpperArm(targetAngle)) {
        Serial.print("大臂下降: ");
        Serial.println(currentAngles[servoId]);
      }
      break;
      
    case OP_LOWER_UP:
      servoId = SERVO_LOWER;
      speed = LOWER_SPEED;
      targetAngle = currentAngles[servoId] - speed;  // 注意：小臂向上角度减小
      if (moveLowerArm(targetAngle)) {
        Serial.print("小臂上升: ");
        Serial.println(currentAngles[servoId]);
      }
      break;
      
    case OP_LOWER_DOWN:
      servoId = SERVO_LOWER;
      speed = LOWER_SPEED;
      targetAngle = currentAngles[servoId] + speed;  // 注意：小臂向下角度增大
      if (moveLowerArm(targetAngle)) {
        Serial.print("小臂下降: ");
        Serial.println(currentAngles[servoId]);
      }
      break;
      
    case OP_GRIPPER_CLOSE:
      servoId = SERVO_GRIPPER;
      speed = GRIPPER_SPEED;
      targetAngle = currentAngles[servoId] - speed;
      targetAngle = constrain(targetAngle, GRIPPER_MIN, GRIPPER_MAX);
      if (moveServo(servoId, targetAngle)) {
        Serial.print("夹爪收紧: ");
        Serial.println(currentAngles[servoId]);
      }
      break;
      
    case OP_GRIPPER_OPEN:
      servoId = SERVO_GRIPPER;
      speed = GRIPPER_SPEED;
      targetAngle = currentAngles[servoId] + speed;
      targetAngle = constrain(targetAngle, GRIPPER_MIN, GRIPPER_MAX);
      if (moveServo(servoId, targetAngle)) {
        Serial.print("夹爪放松: ");
        Serial.println(currentAngles[servoId]);
      }
      break;
      
    default:
      break;
  }
}

// ==================== 舵机移动函数 ====================

// 基础移动函数（不带限位检查）
bool moveServo(int servoId, int angle) {
  if (angle != currentAngles[servoId]) {
    currentAngles[servoId] = angle;
    servos[servoId].write(angle);
    return true;
  }
  return false;
}

// 大臂移动（需要考虑小臂位置）
bool moveUpperArm(int targetAngle) {
  // 检查是否在允许范围内
  if (targetAngle < UPPER_MIN || targetAngle > UPPER_MAX) {
    return false;
  }
  
  // 如果大臂要移动，先检查小臂是否在安全位置
  int currentUpper = currentAngles[SERVO_UPPER];
  int currentLower = currentAngles[SERVO_LOWER];
  
  // 如果大臂角度变化较大，确保小臂在安全角度
  if (abs(targetAngle - currentUpper) > 5) {
    if (currentLower != LOWER_SAFE_ANGLE) {
      Serial.print("警告: 移动大臂前，小臂需要在安全位置(");
      Serial.print(LOWER_SAFE_ANGLE);
      Serial.println("°)");
      return false;
    }
  }
  
  // 执行移动
  return moveServo(SERVO_UPPER, targetAngle);
}

// 小臂移动（需要考虑大臂位置）
bool moveLowerArm(int targetAngle) {
  int currentUpper = currentAngles[SERVO_UPPER];
  
  // 获取当前大臂角度对应的小臂限位
  int lowerMin, lowerMax;
  if (!getLowerLimits(currentUpper, lowerMin, lowerMax)) {
    // 如果没有找到限位数据，使用保守的默认值
    Serial.println("警告: 未找到小臂限位数据，使用默认限制");
    lowerMin = 105;
    lowerMax = 180;
  }
  
  // 检查目标角度是否在限位内
  if (targetAngle < lowerMin || targetAngle > lowerMax) {
    if (targetAngle < lowerMin) {
      Serial.print("小臂已达下限(");
      Serial.print(lowerMin);
      Serial.println("°)");
    } else {
      Serial.print("小臂已达上限(");
      Serial.print(lowerMax);
      Serial.println("°)");
    }
    return false;
  }
  
  // 执行移动
  return moveServo(SERVO_LOWER, targetAngle);
}

// 获取小臂限位（根据大臂角度）
bool getLowerLimits(int upperAngle, int &lowerMin, int &lowerMax) {
  // 查找精确匹配
  for (int i = 0; i < lowerLimitMapSize; i++) {
    if (lowerLimitMap[i].upperAngle == upperAngle) {
      lowerMin = lowerLimitMap[i].lowerMin;
      lowerMax = lowerLimitMap[i].lowerMax;
      return true;
    }
  }
  
  // 如果没有精确匹配，进行线性插值
  // 找到相邻的两个数据点
  for (int i = 0; i < lowerLimitMapSize - 1; i++) {
    int angle1 = lowerLimitMap[i].upperAngle;
    int angle2 = lowerLimitMap[i + 1].upperAngle;
    
    if (upperAngle > angle1 && upperAngle < angle2) {
      // 线性插值
      float ratio = (float)(upperAngle - angle1) / (angle2 - angle1);
      
      int min1 = lowerLimitMap[i].lowerMin;
      int min2 = lowerLimitMap[i + 1].lowerMin;
      lowerMin = min1 + (int)(ratio * (min2 - min1));
      
      int max1 = lowerLimitMap[i].lowerMax;
      int max2 = lowerLimitMap[i + 1].lowerMax;
      lowerMax = max1 + (int)(ratio * (max2 - max1));
      
      return true;
    }
  }
  
  // 如果超出范围，使用边界值
  if (upperAngle <= lowerLimitMap[0].upperAngle) {
    lowerMin = lowerLimitMap[0].lowerMin;
    lowerMax = lowerLimitMap[0].lowerMax;
    return true;
  }
  
  if (upperAngle >= lowerLimitMap[lowerLimitMapSize - 1].upperAngle) {
    lowerMin = lowerLimitMap[lowerLimitMapSize - 1].lowerMin;
    lowerMax = lowerLimitMap[lowerLimitMapSize - 1].lowerMax;
    return true;
  }
  
  return false;
}
