/*
 * 机械臂 BLE 无线控制固件
 * ESP32-S3 + BLE GATT Server
 *
 * 通过 Web Bluetooth API 接收舵机角度指令，平滑驱动4个舵机。
 * BLE 协议：
 *   Service UUID:  12345678-1234-1234-1234-123456789abc
 *   CMD_CHAR  (Write):  12345678-1234-1234-1234-123456789a01  — 4字节 [As, Bs, Cs, Gs]
 *   STATE_CHAR(Notify): 12345678-1234-1234-1234-123456789a02  — 4字节 当前角度
 */

#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <ESP32Servo.h>
#include <Ticker.h>

// ==================== BLE UUID ====================
#define SERVICE_UUID        "12345678-1234-1234-1234-123456789abc"
#define CMD_CHAR_UUID       "12345678-1234-1234-1234-123456789a01"
#define STATE_CHAR_UUID     "12345678-1234-1234-1234-123456789a02"

// ==================== 舵机引脚 ====================
#define BASE_PIN    9    // A轴 底座旋转
#define UPPER_PIN   10   // B轴 大臂俯仰
#define LOWER_PIN   11   // C轴 小臂俯仰
#define GRIPPER_PIN 12   // G轴 末端夹爪

#define SERVO_COUNT 4
#define SERVO_FREQ  50

// ==================== 限位参数 ====================
// A轴 (底座旋转舵机角度)
#define AS_MIN  0
#define AS_MAX  180

// B轴 (大臂俯仰舵机角度)
#define BS_MIN  14
#define BS_MAX  91

// C轴 (小臂俯仰舵机角度) — 动态限制由 B 轴决定
// Cs_min = 140 - Bs,  Cs_max = min(180, 196 - Bs)

// G轴 (夹爪舵机角度)
#define GS_MIN  104
#define GS_MAX  147

// ==================== 初始角度 ====================
static uint8_t initialAngles[SERVO_COUNT] = {90, 30, 150, 120};

// ==================== 舵机控制 ====================
Servo servos[SERVO_COUNT];
const int servoPins[SERVO_COUNT] = {BASE_PIN, UPPER_PIN, LOWER_PIN, GRIPPER_PIN};

// 当前实际角度 & 目标角度 (平滑运动用)
static uint8_t currentAngles[SERVO_COUNT];
static uint8_t targetAngles[SERVO_COUNT];
static float   currentAnglesF[SERVO_COUNT]; // 浮点累加器，实现协调运动子度平滑

Ticker motionTicker;

// ==================== BLE 状态 ====================
BLEServer* pServer = nullptr;
BLECharacteristic* pCmdChar = nullptr;
BLECharacteristic* pStateChar = nullptr;
bool deviceConnected = false;
bool stateChanged = false;

// ==================== 限位计算 ====================
// C 轴上限表 — 来自 calibration_data.json（csMax 实测，比 example 公式更大）
// csMin 使用 example 公式: max(0, 140 - Bs)，比实测更宽松
struct CsMaxEntry { uint8_t bs; uint8_t csMax; };
static const CsMaxEntry CS_MAX_TABLE[] = {
  {  14, 180 },
  {  20, 180 },
  {  40, 180 },
  {  60, 170 },
  {  70, 180 },
  {  90, 155 },
};
static const int CS_MAX_TABLE_SIZE = sizeof(CS_MAX_TABLE) / sizeof(CS_MAX_TABLE[0]);

static uint8_t clampCs(uint8_t bs, uint8_t cs) {
  // 下限: example 公式
  uint8_t csMin = (bs < 140) ? (uint8_t)(140 - bs) : 0;

  // 上限: 校准表插值
  uint8_t csMax;
  if (bs <= CS_MAX_TABLE[0].bs) {
    csMax = CS_MAX_TABLE[0].csMax;
  } else if (bs >= CS_MAX_TABLE[CS_MAX_TABLE_SIZE - 1].bs) {
    csMax = CS_MAX_TABLE[CS_MAX_TABLE_SIZE - 1].csMax;
  } else {
    csMax = CS_MAX_TABLE[CS_MAX_TABLE_SIZE - 1].csMax;
    for (int i = 0; i < CS_MAX_TABLE_SIZE - 1; i++) {
      if (bs >= CS_MAX_TABLE[i].bs && bs <= CS_MAX_TABLE[i + 1].bs) {
        float f = (float)(bs - CS_MAX_TABLE[i].bs) / (CS_MAX_TABLE[i + 1].bs - CS_MAX_TABLE[i].bs);
        csMax = (uint8_t)round(CS_MAX_TABLE[i].csMax + f * (int)(CS_MAX_TABLE[i + 1].csMax - CS_MAX_TABLE[i].csMax));
        break;
      }
    }
  }
  if (cs < csMin) return csMin;
  if (cs > csMax) return csMax;
  return cs;
}

static void applyLimits(uint8_t* angles) {
  // A轴
  if (angles[0] < AS_MIN) angles[0] = AS_MIN;
  if (angles[0] > AS_MAX) angles[0] = AS_MAX;
  // B轴
  if (angles[1] < BS_MIN) angles[1] = BS_MIN;
  if (angles[1] > BS_MAX) angles[1] = BS_MAX;
  // C轴 (动态)
  angles[2] = clampCs(angles[1], angles[2]);
  // G轴
  if (angles[3] < GS_MIN) angles[3] = GS_MIN;
  if (angles[3] > GS_MAX) angles[3] = GS_MAX;
}

// ==================== 平滑运动 (Ticker 回调, 15ms) ====================
// 协调运动: 所有轴按各自 delta 比例分配速度，同时到达目标
static void motionStep() {
  // 计算各轴剩余位移量，找到最大値作为步进频度基准
  float maxDelta = 0.0f;
  for (int i = 0; i < SERVO_COUNT; i++) {
    float d = fabsf((float)targetAngles[i] - currentAnglesF[i]);
    if (d > maxDelta) maxDelta = d;
  }
  if (maxDelta < 0.02f) return; // 已到达目标

  // 领头轴最大步进 3°/tick ≈ 200°/s，其余轴按比例缩放
  const float MAX_STEP = 3.0f;

  bool changed = false;
  for (int i = 0; i < SERVO_COUNT; i++) {
    float target = (float)targetAngles[i];
    float delta  = target - currentAnglesF[i];
    if (fabsf(delta) < 0.02f) continue;

    // 比例步进: 剩余位移量越大走得越快
    float step = (fabsf(delta) / maxDelta) * MAX_STEP;
    if (step < 0.05f) step = 0.05f; // 保证最小步进不卡死

    if (delta > 0) {
      currentAnglesF[i] = fminf(currentAnglesF[i] + step, target);
    } else {
      currentAnglesF[i] = fmaxf(currentAnglesF[i] - step, target);
    }

    uint8_t newAngle = (uint8_t)roundf(currentAnglesF[i]);
    if (newAngle != currentAngles[i]) {
      currentAngles[i] = newAngle;
      servos[i].write(newAngle);
      changed = true;
    }
  }
  if (changed) stateChanged = true;
}

// ==================== BLE 回调 ====================
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override {
    deviceConnected = true;
    Serial.println("BLE client connected");
  }
  void onDisconnect(BLEServer* s) override {
    deviceConnected = false;
    Serial.println("BLE client disconnected");
    // 重新开始广播
    BLEDevice::startAdvertising();
  }
};

class CmdCharCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    String val = pChar->getValue();
    if (val.length() >= 4) {
      uint8_t angles[4] = {
        (uint8_t)val[0],
        (uint8_t)val[1],
        (uint8_t)val[2],
        (uint8_t)val[3]
      };
      applyLimits(angles);
      for (int i = 0; i < SERVO_COUNT; i++) {
        targetAngles[i] = angles[i];
      }
      Serial.printf("CMD: As=%d Bs=%d Cs=%d Gs=%d\n",
                     angles[0], angles[1], angles[2], angles[3]);
    }
  }
};

// ==================== 通知当前角度 ====================
static void notifyState() {
  if (deviceConnected && stateChanged) {
    uint8_t buf[4] = {
      currentAngles[0],
      currentAngles[1],
      currentAngles[2],
      currentAngles[3]
    };
    pStateChar->setValue(buf, 4);
    pStateChar->notify();
    stateChanged = false;
  }
}

// ==================== 初始化 ====================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("============================");
  Serial.println("  BLE Robot Arm Controller");
  Serial.println("============================");

  // 初始化角度
  for (int i = 0; i < SERVO_COUNT; i++) {
    currentAngles[i]  = initialAngles[i];
    targetAngles[i]   = initialAngles[i];
    currentAnglesF[i] = (float)initialAngles[i]; // 浮点累加器同步
  }

  // 初始化舵机
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  // MG996 舵机 (底座 / 大臂 / 小臂)
  for (int i = 0; i < 3; i++) {
    servos[i].setPeriodHertz(SERVO_FREQ);
    servos[i].attach(servoPins[i], 500, 2500);
    servos[i].write(currentAngles[i]);
    delay(200);
  }
  // MG90S 舵机 (夹爪)
  servos[3].setPeriodHertz(SERVO_FREQ);
  servos[3].attach(servoPins[3], 544, 2400);
  servos[3].write(currentAngles[3]);
  delay(200);

  Serial.printf("Servos init: %d %d %d %d\n",
                currentAngles[0], currentAngles[1],
                currentAngles[2], currentAngles[3]);

  // 启动平滑运动定时器 (15ms 步进 1°)
  motionTicker.attach_ms(15, motionStep);

  // 初始化 BLE
  BLEDevice::init("RobotArm");
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService* pService = pServer->createService(SERVICE_UUID);

  // CMD 特征 (Write)
  pCmdChar = pService->createCharacteristic(
    CMD_CHAR_UUID,
    BLECharacteristic::PROPERTY_WRITE
  );
  pCmdChar->setCallbacks(new CmdCharCallbacks());

  // STATE 特征 (Notify)
  pStateChar = pService->createCharacteristic(
    STATE_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
  );
  pStateChar->addDescriptor(new BLE2902());

  // 设置初始状态
  pStateChar->setValue(currentAngles, 4);

  pService->start();

  // 开始广播
  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  BLEDevice::startAdvertising();

  Serial.println("BLE advertising started — name: RobotArm");
}

// ==================== 主循环 ====================
void loop() {
  // 发送状态通知 (角度变化时)
  notifyState();
  delay(20);
}
