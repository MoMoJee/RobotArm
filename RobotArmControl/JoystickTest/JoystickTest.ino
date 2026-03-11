/*
 * 五向导航按键测试程序
 * 用于诊断按键连接问题
 */

// ==================== 引脚定义 ====================
// 请根据你实际的接线修改这些引脚

// 摇杆1引脚
#define JOY1_UP     32
#define JOY1_DOWN   33
#define JOY1_LEFT   25
#define JOY1_RIGHT  26
#define JOY1_MID    27

// 摇杆2引脚
#define JOY2_UP     14
#define JOY2_DOWN   12
#define JOY2_LEFT   13
#define JOY2_RIGHT  15
#define JOY2_MID    2

// 所有按键引脚数组
const int allPins[] = {
  JOY1_UP, JOY1_DOWN, JOY1_LEFT, JOY1_RIGHT, JOY1_MID,
  JOY2_UP, JOY2_DOWN, JOY2_LEFT, JOY2_RIGHT, JOY2_MID
};
const char* pinNames[] = {
  "J1_UP", "J1_DOWN", "J1_LEFT", "J1_RIGHT", "J1_MID",
  "J2_UP", "J2_DOWN", "J2_LEFT", "J2_RIGHT", "J2_MID"
};
const int pinCount = 10;

// 上一次状态（用于检测变化）
int lastStates[10];

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  Serial.println("==========================================");
  Serial.println("  五向导航按键测试程序");
  Serial.println("==========================================");
  Serial.println();
  
  // 显示引脚配置
  Serial.println("当前引脚配置:");
  Serial.println("  摇杆1: UP=32, DOWN=33, LEFT=25, RIGHT=26, MID=27");
  Serial.println("  摇杆2: UP=14, DOWN=12, LEFT=13, RIGHT=15, MID=2");
  Serial.println();
  
  // 初始化所有引脚为输入上拉
  Serial.println("初始化引脚 (INPUT_PULLUP 模式)...");
  for (int i = 0; i < pinCount; i++) {
    pinMode(allPins[i], INPUT_PULLUP);
    lastStates[i] = HIGH;
  }
  
  Serial.println();
  Serial.println("==========================================");
  Serial.println("接线说明:");
  Serial.println("  COM -> GND (接地)");
  Serial.println("  各方向引脚 -> 对应GPIO");
  Serial.println();
  Serial.println("正常情况:");
  Serial.println("  松开 = HIGH (1)");
  Serial.println("  按下 = LOW  (0)");
  Serial.println("==========================================");
  Serial.println();
  
  // 显示初始状态
  Serial.println("当前所有引脚状态:");
  printAllStates();
  
  Serial.println();
  Serial.println("等待按键操作... (按下任意方向会显示变化)");
  Serial.println();
}

void loop() {
  // 检测状态变化
  for (int i = 0; i < pinCount; i++) {
    int currentState = digitalRead(allPins[i]);
    
    if (currentState != lastStates[i]) {
      // 状态发生变化
      Serial.print("[GPIO ");
      Serial.print(allPins[i]);
      Serial.print(" / ");
      Serial.print(pinNames[i]);
      Serial.print("] ");
      
      if (currentState == LOW) {
        Serial.println("按下 <<<");
      } else {
        Serial.println("释放");
      }
      
      lastStates[i] = currentState;
    }
  }
  
  delay(10);
}

void printAllStates() {
  for (int i = 0; i < pinCount; i++) {
    int state = digitalRead(allPins[i]);
    Serial.print("  GPIO ");
    Serial.print(allPins[i]);
    Serial.print(" (");
    Serial.print(pinNames[i]);
    Serial.print("): ");
    Serial.println(state == HIGH ? "HIGH" : "LOW");
  }
}
