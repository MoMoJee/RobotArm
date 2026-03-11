/*
 * 机械臂舵机校准程序 - ESP32 BLE端
 * 通过低功耗蓝牙接收Python命令控制4个舵机
 * 
 * 舵机配置：
 * 1. 底座旋转 (BASE)    - MG996, GPIO 18, 范围0-180, 初始90度
 * 2. 大臂俯仰 (UPPER)   - MG996, GPIO 19, 范围14-91, 初始30度
 * 3. 小臂俯仰 (LOWER)   - MG996, GPIO 21, 范围待校准, 初始130度
 * 4. 末端夹爪 (GRIPPER) - MG90S, GPIO 22, 范围104-147, 初始120度
 * 
 * BLE命令格式：
 * SET,<servo_id>,<angle>  - 设置舵机角度 (servo_id: 0=底座, 1=大臂, 2=小臂, 3=夹爪)
 * GET,<servo_id>          - 获取当前角度
 * GETALL                  - 获取所有舵机角度
 * INIT                    - 所有舵机回到初始位置
 */

#include <ESP32Servo.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ==================== 引脚定义 ====================
// 使用ESP32推荐的PWM引脚（避免冲突）
#define BASE_PIN    18   // 底座旋转
#define UPPER_PIN   19   // 大臂俯仰
#define LOWER_PIN   20   // 小臂俯仰
#define GRIPPER_PIN 21   // 末端夹爪

// PWM配置
#define SERVO_FREQ 50   // 标准舵机频率 50Hz (20ms周期)

// ==================== 舵机参数 ====================
// 舵机索引
#define SERVO_BASE    0
#define SERVO_UPPER   1
#define SERVO_LOWER   2
#define SERVO_GRIPPER 3
#define SERVO_COUNT   4

// 舵机名称
const char* servoNames[SERVO_COUNT] = {"底座", "大臂", "小臂", "夹爪"};

// 初始角度
const int initialAngles[SERVO_COUNT] = {90, 30, 130, 120};

// 当前角度
int currentAngles[SERVO_COUNT];

// 舵机对象数组
Servo servos[SERVO_COUNT];

// 舵机引脚数组
const int servoPins[SERVO_COUNT] = {BASE_PIN, UPPER_PIN, LOWER_PIN, GRIPPER_PIN};

// MG996脉宽范围 (底座、大臂、小臂)
const int MG996_MIN_PULSE = 500;
const int MG996_MAX_PULSE = 2500;

// MG90S脉宽范围 (夹爪)
const int MG90S_MIN_PULSE = 544;
const int MG90S_MAX_PULSE = 2400;

// ==================== BLE配置 ====================
#define SERVICE_UUID        "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

BLEServer* pServer = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool deviceConnected = false;
bool oldDeviceConnected = false;
String receivedCommand = "";
bool commandReady = false;

// ==================== BLE回调类 ====================
class MyServerCallbacks: public BLEServerCallbacks {
    void onConnect(BLEServer* pServer) {
      deviceConnected = true;
      Serial.println("BLE客户端已连接");
    };

    void onDisconnect(BLEServer* pServer) {
      deviceConnected = false;
      Serial.println("BLE客户端已断开");
    }
};

class MyCharacteristicCallbacks: public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *pCharacteristic) {
      String value = pCharacteristic->getValue().c_str();
      if (value.length() > 0) {
        receivedCommand = value;
        commandReady = true;
        Serial.print("收到命令: ");
        Serial.println(receivedCommand);
      }
    }
};

// ==================== 初始化函数 ====================
void setupServos() {
  // ESP32Servo库允许最多16个舵机
  // 设置PWM频率为50Hz（标准舵机频率）
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);
  
  Serial.println("正在初始化舵机...");
  
  // 初始化底座、大臂、小臂 (MG996)
  for (int i = 0; i < 3; i++) {
    // 设置PWM频率，然后attach引脚
    servos[i].setPeriodHertz(SERVO_FREQ);  // 50Hz
    servos[i].attach(servoPins[i], MG996_MIN_PULSE, MG996_MAX_PULSE);
    
    // 设置初始角度
    currentAngles[i] = initialAngles[i];
    servos[i].write(currentAngles[i]);
    
    Serial.print("  ");
    Serial.print(servoNames[i]);
    Serial.print(" (GPIO ");
    Serial.print(servoPins[i]);
    Serial.print("): ");
    Serial.print(currentAngles[i]);
    Serial.println("°");
    
    delay(300);  // 等待舵机到位
  }
  
  // 初始化夹爪 (MG90S)
  servos[SERVO_GRIPPER].setPeriodHertz(SERVO_FREQ);  // 50Hz
  servos[SERVO_GRIPPER].attach(servoPins[SERVO_GRIPPER], MG90S_MIN_PULSE, MG90S_MAX_PULSE);
  currentAngles[SERVO_GRIPPER] = initialAngles[SERVO_GRIPPER];
  servos[SERVO_GRIPPER].write(currentAngles[SERVO_GRIPPER]);
  
  Serial.print("  ");
  Serial.print(servoNames[SERVO_GRIPPER]);
  Serial.print(" (GPIO ");
  Serial.print(servoPins[SERVO_GRIPPER]);
  Serial.print("): ");
  Serial.print(currentAngles[SERVO_GRIPPER]);
  Serial.println("°");
  
  delay(300);
  
  Serial.println("所有舵机已初始化");
  printAllAngles();
}


void setupBLE() {
  BLEDevice::init("RobotArm_Calibrator");
  
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  
  BLEService *pService = pServer->createService(SERVICE_UUID);
  
  pCharacteristic = pService->createCharacteristic(
                      CHARACTERISTIC_UUID,
                      BLECharacteristic::PROPERTY_READ   |
                      BLECharacteristic::PROPERTY_WRITE  |
                      BLECharacteristic::PROPERTY_NOTIFY
                    );
  
  pCharacteristic->addDescriptor(new BLE2902());
  pCharacteristic->setCallbacks(new MyCharacteristicCallbacks());
  
  pService->start();
  
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->setMinPreferred(0x12);
  BLEDevice::startAdvertising();
  
  Serial.println("BLE服务已启动，设备名: RobotArm_Calibrator");
}

// ==================== 舵机控制函数 ====================
void setServoAngle(int servoId, int angle) {
  if (servoId < 0 || servoId >= SERVO_COUNT) {
    sendResponse("ERROR:无效的舵机ID");
    return;
  }
  
  if (angle < 0 || angle > 180) {
    sendResponse("ERROR:角度必须在0-180之间");
    return;
  }
  
  // 检查舵机是否已attach
  if (!servos[servoId].attached()) {
    Serial.println("警告: 舵机未连接，正在重新初始化...");
    if (servoId == SERVO_GRIPPER) {
      servos[servoId].setPeriodHertz(SERVO_FREQ);
      servos[servoId].attach(servoPins[servoId], MG90S_MIN_PULSE, MG90S_MAX_PULSE);
    } else {
      servos[servoId].setPeriodHertz(SERVO_FREQ);
      servos[servoId].attach(servoPins[servoId], MG996_MIN_PULSE, MG996_MAX_PULSE);
    }
  }
  
  currentAngles[servoId] = angle;
  servos[servoId].write(angle);
  
  // 确保信号稳定发送
  delay(15);  // 舵机需要时间接收信号
  
  String response = "OK:" + String(servoNames[servoId]) + "=" + String(angle);
  sendResponse(response);
  
  Serial.print(servoNames[servoId]);
  Serial.print(" 已设置到: ");
  Serial.print(angle);
  Serial.print("° (脉宽: ");
  Serial.print(servos[servoId].readMicroseconds());
  Serial.println("μs)");
}

void getServoAngle(int servoId) {
  if (servoId < 0 || servoId >= SERVO_COUNT) {
    sendResponse("ERROR:无效的舵机ID");
    return;
  }
  
  String response = "ANGLE:" + String(servoId) + "=" + String(currentAngles[servoId]);
  sendResponse(response);
}

void getAllAngles() {
  String response = "ANGLES:";
  for (int i = 0; i < SERVO_COUNT; i++) {
    if (i > 0) response += ",";
    response += String(currentAngles[i]);
  }
  sendResponse(response);
}

void initAllServos() {
  Serial.println("初始化所有舵机到初始位置...");
  for (int i = 0; i < SERVO_COUNT; i++) {
    // 确保舵机已连接
    if (!servos[i].attached()) {
      Serial.print("重新连接舵机 ");
      Serial.println(servoNames[i]);
      if (i == SERVO_GRIPPER) {
        servos[i].setPeriodHertz(SERVO_FREQ);
        servos[i].attach(servoPins[i], MG90S_MIN_PULSE, MG90S_MAX_PULSE);
      } else {
        servos[i].setPeriodHertz(SERVO_FREQ);
        servos[i].attach(servoPins[i], MG996_MIN_PULSE, MG996_MAX_PULSE);
      }
    }
    
    currentAngles[i] = initialAngles[i];
    servos[i].write(currentAngles[i]);
    Serial.print("  ");
    Serial.print(servoNames[i]);
    Serial.print(": ");
    Serial.print(currentAngles[i]);
    Serial.println("°");
    delay(300);
  }
  sendResponse("OK:所有舵机已初始化");
  Serial.println("✓ 所有舵机已回到初始位置");
  printAllAngles();
}

void printAllAngles() {
  Serial.println("当前角度:");
  for (int i = 0; i < SERVO_COUNT; i++) {
    Serial.print("  ");
    Serial.print(servoNames[i]);
    Serial.print(": ");
    Serial.print(currentAngles[i]);
    Serial.println("°");
  }
}

// ==================== 通信函数 ====================
void sendResponse(String response) {
  if (deviceConnected) {
    pCharacteristic->setValue(response.c_str());
    pCharacteristic->notify();
    delay(10);  // 给BLE一点时间发送
  }
  Serial.print("发送响应: ");
  Serial.println(response);
}

void processCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  
  if (cmd.startsWith("SET,")) {
    // 格式: SET,<servo_id>,<angle>
    int firstComma = cmd.indexOf(',');
    int secondComma = cmd.indexOf(',', firstComma + 1);
    
    if (secondComma > firstComma) {
      int servoId = cmd.substring(firstComma + 1, secondComma).toInt();
      int angle = cmd.substring(secondComma + 1).toInt();
      setServoAngle(servoId, angle);
    } else {
      sendResponse("ERROR:SET命令格式错误");
    }
  }
  else if (cmd.startsWith("GET,")) {
    // 格式: GET,<servo_id>
    int comma = cmd.indexOf(',');
    if (comma > 0) {
      int servoId = cmd.substring(comma + 1).toInt();
      getServoAngle(servoId);
    } else {
      sendResponse("ERROR:GET命令格式错误");
    }
  }
  else if (cmd == "GETALL") {
    getAllAngles();
  }
  else if (cmd == "INIT") {
    initAllServos();
  }
  else if (cmd == "PING") {
    sendResponse("PONG");
  }
  else {
    sendResponse("ERROR:未知命令");
  }
}

// ==================== 主程序 ====================
void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("===================================");
  Serial.println("  机械臂舵机校准程序 - BLE版");
  Serial.println("===================================");
  Serial.println();
  
  setupServos();
  setupBLE();
  
  Serial.println();
  Serial.println("等待BLE连接...");
}

void loop() {
  // 处理BLE连接状态变化
  if (!deviceConnected && oldDeviceConnected) {
    delay(500);
    pServer->startAdvertising();
    Serial.println("开始广播，等待新连接...");
    oldDeviceConnected = deviceConnected;
  }
  
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = deviceConnected;
  }
  
  // 处理接收到的命令
  if (commandReady) {
    processCommand(receivedCommand);
    commandReady = false;
    receivedCommand = "";
  }
  
  // 也支持串口命令（用于调试）
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() > 0) {
      Serial.print("串口命令: ");
      Serial.println(input);
      processCommand(input);
    }
  }
  
  delay(10);
}
