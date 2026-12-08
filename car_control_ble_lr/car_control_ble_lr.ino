/*
 * 第二台車（單馬達）控制 — 按鍵 + BLE 雙輸入                  [ v1.4-LR + 啟動/急停復歸擴充 ]
 * ==================================================================
 * [新增功能] 
 *   - A0 工作燈：啟動時恆亮，急停時關閉。
 *   - A1 啟動按鈕 (常閉 NC)：按一下觸發啟動解鎖。急停後用作「復歸鍵」。
 *   - D9 急停按鈕 (常閉 NC)：拍下斷路時觸發最高優先級硬體中斷，瞬間切斷動力。
 *   - 序列埠 L 左轉 / R 右轉 / C 回中，有效 3 秒，可搭配 F / B 行走測試。
 *     轉向與行走分別計時，L / R / C 不延長馬達測試；X 取消兩者。
 *     轉向指令需先啟動解鎖，急停時取消；逾時後交還原控制來源。
 * 
 * 原本的 BLE、四倍頻編碼器、PCA9685 轉向與滑行手感完全保留未更動。
 * ==================================================================
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "BM7701-00-1.h"

#define FW_VERSION  "v1.4-LR"

// ==================================================================
// 硬體差異開關 —— 燒錄前逐項確認
// ==================================================================
#define PWM_INVERT          1
#define PCA_CALIBRATE_OSC   0
#define PCA_OSC_HZ          25880000UL
#define SERVO_CENTER_DEG    65
#define SERVO_LEFT_DEG      15
#define SERVO_RIGHT_DEG     115
#define STEER_INVERT        0
#define MOTOR_INVERT        1
// ==================================================================

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire1);
BM7701_00_1 BC7701(&Serial3);

#define SERVO_CH        0
#define MOTOR_IN3_CH    1
#define MOTOR_IN4_CH    2

const int MOTOR_PWM_PIN = 8;
const int ENCODER_A     = 4;
const int ENCODER_B     = 5;

const int BTN_RIGHT     = 13;
const int BTN_LEFT      = 12;
const int BTN_FORWARD   = 11;
const int BTN_BACKWARD  = 10;

// ==================================================================
// --- 新增：緊急停止、啟動按鈕、工作燈腳位與變數 ---
// ==================================================================
const int PIN_WORK_LIGHT = A0; // 工作燈
const int PIN_START      = A1; // 啟動按鈕 (常閉 NC)
const int PIN_ESTOP      = 9;  // 急停按鈕 (常閉 NC)

bool isRunning = false;        // 系統啟動狀態
volatile bool isEStopTriggered = false; // 急停觸發標記 (給中斷使用)
bool estopMsgPrinted = false;  // 避免急停訊息洗頻
// ==================================================================

int maxSpeed  = 255;   
int accelStep = 10;    
int glideStep = 3;     

float currentSpeed = 0;
int   currentDir   = 0;
volatile long encoderCount = 0;

unsigned long lastSpeedUpdate = 0;
unsigned long lastPrintTime   = 0;

int   lastAngle = -1;
int   lastDir   = -99;
float lastSpeed = -1;

// ---- BLE ----------------------------------------------------------------
#define CMD_MOVE            'M'
#define THROTTLE_DEADZONE   6
#define STEER_DEADZONE      6
#define COMMAND_TIMEOUT_MS  300

#define TX_POWER     0x0F
#define XTAL_CLOAD   0x04
#define ADV_MIN      100
#define ADV_MAX      100
#define CON_MIN      30
#define CON_MAX      30
#define CON_LATENCY  0
#define CON_TIMEOUT  300

uint8_t BDAddress[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
uint8_t BDName[]     = {'B', 'M', 'C', '_', 'C', 'A', 'R'};  
uint8_t Adata[]      = {0x02, 0x01, 0x06};
uint8_t Sdata[]      = {0x03, 0x02, 0x0f, 0x18};

bool     bleInitOK   = false;
bool     bleConnect  = false;
bool     bleConnIntv = false;
uint8_t  rxBuf[256]  = {0};
uint8_t  rxLen       = 0;

int  bleDir      = 0;      
int  bleSpeed    = 0;      
int  bleAngle    = SERVO_CENTER_DEG;
unsigned long lastCommandMs = 0;

bool pwmInvert   = PWM_INVERT;
bool motorInvert = MOTOR_INVERT;
int  manualDir = 0, manualSpeed = 0;
unsigned long manualUntil = 0;
int manualAngle = SERVO_CENTER_DEG;
bool manualSteerEnabled = false;
unsigned long manualSteerStartedMs = 0;
#define MANUAL_TEST_MS    3000
#define MANUAL_TEST_SPEED 255   

bool manualSteerActive() {
  if (manualSteerEnabled && millis() - manualSteerStartedMs >= MANUAL_TEST_MS) {
    manualSteerEnabled = false;
  }
  return manualSteerEnabled;
}

bool bleActive() {
  return bleConnect && (millis() - lastCommandMs <= COMMAND_TIMEOUT_MS);
}

// ---- 舵機 ---------------------------------------------------------------
void setServoAngle(uint8_t channel, int angle) {
  int pulse = map(angle, 0, 180, 150, 600);
  pwm.setPWM(channel, 0, pulse);
}

// ---- 編碼器（四倍頻）-----------------------------------------------------
void updateEncoderA() {
  if (digitalRead(ENCODER_A) == digitalRead(ENCODER_B)) encoderCount++;
  else encoderCount--;
}
void updateEncoderB() {
  if (digitalRead(ENCODER_A) != digitalRead(ENCODER_B)) encoderCount++;
  else encoderCount--;
}

// ---- 馬達輸出 -----------------------------------------------------------
void writeMotorSpeed(int speed) {
  if (speed < 0)   speed = 0;
  if (speed > 255) speed = 255;
  analogWrite(MOTOR_PWM_PIN, pwmInvert ? (255 - speed) : speed);
}

void applyMotor(int dir, int speed) {
  if (motorInvert) dir = -dir;   

  if (dir == 1) {
    pwm.setPWM(MOTOR_IN3_CH, 0, 4096);
    pwm.setPWM(MOTOR_IN4_CH, 4096, 0);
    writeMotorSpeed(speed);
  } else if (dir == -1) {
    pwm.setPWM(MOTOR_IN3_CH, 4096, 0);
    pwm.setPWM(MOTOR_IN4_CH, 0, 4096);
    writeMotorSpeed(speed);
  } else {
    pwm.setPWM(MOTOR_IN3_CH, 0, 4096);
    pwm.setPWM(MOTOR_IN4_CH, 0, 4096);
    writeMotorSpeed(0);
  }
}

// ==================================================================
// --- 新增：急停中斷服務函式 (最高優先級) ---
// ==================================================================
void isrEmergencyStop() {
  isEStopTriggered = true;
  isRunning = false;
  writeMotorSpeed(0); // 瞬間切斷 PWM 輸出
}
// ==================================================================

// ---- 序列埠診斷 ---------------------------------------------------------
void printStatus() {
  long enc;
  noInterrupts(); enc = encoderCount; interrupts();
  Serial.println(F("---------------- 狀態 ----------------"));
  Serial.print(F("控制來源  "));
  if (!isRunning)             Serial.println(F("等待啟動中 (未解鎖)"));
  else if (isEStopTriggered)  Serial.println(F("緊急停止鎖死中"));
  else if (millis() < manualUntil || manualSteerActive()) Serial.println(F("序列埠手動測試"));
  else if (bleActive())       Serial.println(F("BLE"));
  else                        Serial.println(F("實體按鍵"));
  
  Serial.print(F("BLE       init="));
  Serial.print(bleInitOK ? F("OK") : F("FAIL"));
  Serial.print(F("  連線="));
  Serial.println(bleConnect ? F("已連") : F("未連"));
  Serial.print(F("PWM 極性  pwmInvert="));
  Serial.print(pwmInvert);
  Serial.println(pwmInvert ? F("（停止時 D8 輸出 255）") : F("（停止時 D8 輸出 0）"));
  Serial.print(F("動力      方向 "));
  Serial.print(currentDir);
  Serial.print(F("  油門 "));
  Serial.println((int)currentSpeed);
  Serial.print(F("轉向      "));
  Serial.print(lastAngle);
  Serial.println(F(" 度"));
  Serial.println(F("--------------------------------------"));
}

void manualTest(int dir) {
  manualDir   = dir;
  manualSpeed = dir ? MANUAL_TEST_SPEED : 0;
  manualUntil = dir ? millis() + MANUAL_TEST_MS : 0;
  if (dir == 0) {
    manualSteerEnabled = false;
    manualAngle = SERVO_CENTER_DEG;
  }
  Serial.print(F(">>> 手動測試："));
  if (dir > 0)      Serial.print(F("前進"));
  else if (dir < 0) Serial.print(F("後退"));
  else              Serial.print(F("停止"));
  Serial.println();
}

void manualSteer(int angle) {
  if (!isRunning || isEStopTriggered) {
    Serial.println(F("轉向指令未執行：請先解除急停並按 A1 啟動。"));
    return;
  }
  manualAngle = angle;
  manualSteerStartedMs = millis();
  manualSteerEnabled = true;
  Serial.print(F(">>> 手動轉向："));
  if (angle == SERVO_LEFT_DEG)       Serial.print(F("左轉 "));
  else if (angle == SERVO_RIGHT_DEG) Serial.print(F("右轉 "));
  else                             Serial.print(F("回中 "));
  Serial.print(angle);
  Serial.println(F(" 度，有效 3 秒（不延長行走測試）"));
}

void handleSerial() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 10 || c == 13) return;      

  switch (toupper(c)) {
    case 'P':
      pwmInvert = !pwmInvert;
      writeMotorSpeed((int)currentSpeed);
      break;
    case 'M':
      manualTest(0);                       
      motorInvert = !motorInvert;
      applyMotor(0, 0);
      currentSpeed = 0; currentDir = 0; lastDir = -99; lastSpeed = -1;
      break;
    case 'F': manualTest( 1); break;
    case 'B': manualTest(-1); break;
    case 'L': manualSteer(SERVO_LEFT_DEG); break;
    case 'R': manualSteer(SERVO_RIGHT_DEG); break;
    case 'C': manualSteer(SERVO_CENTER_DEG); break;
    case 'X': case '0': case ' ': manualTest(0); break;
    case '?': printStatus(); break;
  }
}

// ---- 封包 ---------------------------------------------------------------
void handleMovePacket(uint8_t throttleByte, uint8_t steerByte) {
  int t = (int)throttleByte - 128;
  if (abs(t) <= THROTTLE_DEADZONE) {
    bleDir = 0; bleSpeed = 0;
  } else {
    bleDir   = (t > 0) ? 1 : -1;
    bleSpeed = constrain(abs(t) * 255 / 127, 0, 255);
  }

  int s = (int)steerByte - 128;
  if (STEER_INVERT) s = -s;
  if (abs(s) <= STEER_DEADZONE) {
    bleAngle = SERVO_CENTER_DEG;
  } else if (s > 0) {   
    bleAngle = SERVO_CENTER_DEG + (long)s * (SERVO_RIGHT_DEG - SERVO_CENTER_DEG) / 127;
  } else {              
    bleAngle = SERVO_CENTER_DEG + (long)s * (SERVO_CENTER_DEG - SERVO_LEFT_DEG) / 127;
  }
  lastCommandMs = millis();
}

void bleFailsafe(const __FlashStringHelper *why) {
  manualSteerEnabled = false;
  bleDir = 0; bleSpeed = 0; bleAngle = SERVO_CENTER_DEG;
  currentSpeed = 0; currentDir = 0;
  applyMotor(0, 0);
  setServoAngle(SERVO_CH, SERVO_CENTER_DEG);
  lastAngle = SERVO_CENTER_DEG;
  lastDir = 0; lastSpeed = 0;
  Serial.print(F("!! 失效保護：動力歸零 + 轉向回中 — "));
  Serial.println(why);
}

// ---- BLE 初始化 ---------------------------------------------------------
bool bleInit() {
  BC7701.begin(BAUD_115200);
  uint8_t step = 1;
  while (step != 10) {
    switch (step) {
      case 1: if (BC7701.setAddress(BDAddress)) step++; else return false; break;
      case 2: if (BC7701.setName(sizeof(BDName), BDName)) step++; else return false; break;
      case 3: if (BC7701.setAdvIntv(ADV_MIN / 0.625, ADV_MAX / 0.625, 7)) step++; else return false; break;
      case 4: if (BC7701.setAdvData(APPEND_NAME, sizeof(Adata), Adata)) step++; else return false; break;
      case 5: if (BC7701.setScanData(sizeof(Sdata), Sdata)) step++; else return false; break;
      case 6: if (BC7701.setTXpower(TX_POWER)) step++; else return false; break;
      case 7: if (BC7701.setCrystalOffset(XTAL_CLOAD)) step++; else return false; break;
      case 8: if (BC7701.setFeature(FEATURE_DIR, AUTO_SEND_SATUS)) step++; else return false; break;
      case 9: if (BC7701.setAdvCtrl(ENABLE)) step++; else return false; break;
    }
  }
  return true;
}

// ---- setup --------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(60);

  pinMode(MOTOR_PWM_PIN, OUTPUT);
  writeMotorSpeed(0);

  Wire1.begin();
  pwm.begin();
#if PCA_CALIBRATE_OSC
  pwm.setOscillatorFrequency(PCA_OSC_HZ);
#endif
  pwm.setPWMFreq(50);

  applyMotor(0, 0);
  setServoAngle(SERVO_CH, SERVO_CENTER_DEG);
  lastAngle = SERVO_CENTER_DEG;

  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), updateEncoderA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER_B), updateEncoderB, CHANGE);

  pinMode(BTN_FORWARD,  INPUT_PULLUP);
  pinMode(BTN_BACKWARD, INPUT_PULLUP);
  pinMode(BTN_LEFT,     INPUT_PULLUP);
  pinMode(BTN_RIGHT,    INPUT_PULLUP);

  // ==================================================================
  // --- 燈號與按鈕初始化 ---
  // ==================================================================
  pinMode(PIN_WORK_LIGHT, OUTPUT);
  digitalWrite(PIN_WORK_LIGHT, LOW); // 預設關閉工作燈

  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_ESTOP, INPUT_PULLUP);

  // 掛載急停中斷 (常閉，按下斷路時變 HIGH 觸發)
  attachInterrupt(digitalPinToInterrupt(PIN_ESTOP), isrEmergencyStop, RISING);
  // ==================================================================

  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("第二台車（單馬達）控制 [加入啟動/急停]"));
  Serial.print(F("韌體 "));
  Serial.println(F(FW_VERSION));
  Serial.println(F("========================================"));

  bleInitOK = bleInit();
  delay(650);
  
  // 提示等待啟動
  Serial.println(F("\n>>> 系統待命。請按下「啟動按鈕」(A1) 以解鎖動力與控制 <<<"));
  Serial.println(F("序列埠：F 前進 / B 後退 / L 左轉 / R 右轉 / C 回中 / X 結束手動測試 / ? 狀態"));
}

// ---- loop ---------------------------------------------------------------
void loop() {
  unsigned long now = millis();
  handleSerial();

  // ---------- BLE 事件 (放在最前，讓未啟動前也能保持連線) ----------
  uint8_t status = BC7701.receiveData(rxBuf, rxLen);
  if (status) {
    switch (status) {
      case API_CONNECTED:
        if (!bleConnect) {
          bleConnect    = true;
          lastCommandMs = now;
          if (!bleConnIntv) {
            BC7701.wakeUp();
            delay(30);
            if (BC7701.setConnIntv(CON_MIN / 1.25, CON_MAX / 1.25,
                                   CON_LATENCY, CON_TIMEOUT)) bleConnIntv = true;
          }
        }
        break;
      case API_DISCONNECTED:
        bleConnect  = false;
        bleConnIntv = false;
        bleFailsafe(F("BLE 斷線，控制權交還按鍵"));
        break;
      case DATA_RECEIVED:
        if (rxLen == 3 && rxBuf[0] == CMD_MOVE) handleMovePacket(rxBuf[1], rxBuf[2]);
        break;
    }
  }

  static bool wasActive = false;
  bool active = bleActive();
  if (wasActive && !active && bleConnect) bleFailsafe(F("逾時未收到移動封包"));
  wasActive = active;

  // ==================================================================
  // --- 急停與啟動卡控區塊 (加入復歸機制) ---
  // ==================================================================
  // 1. 急停最高優先：一旦被拍下去，鎖死並等待重新啟動
  if (isEStopTriggered) {
    manualSteerEnabled = false;
    if (!estopMsgPrinted) {
      applyMotor(0, 0); // 徹底切斷方向
      digitalWrite(PIN_WORK_LIGHT, LOW); // 關閉工作燈
      Serial.println(F("\n!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"));
      Serial.println(F("   ❌ 緊急停止已觸發！系統動力已切斷！"));
      Serial.println(F("   >>> 狀況排除後，請先拉起急停，再按「啟動按鈕」恢復 <<<"));
      Serial.println(F("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\n"));
      estopMsgPrinted = true;
    }

    // 在急停鎖死狀態下，監聽「啟動按鈕」來解除鎖定
    if (digitalRead(PIN_START) == HIGH) {
      delay(50); // 防彈跳
      if (digitalRead(PIN_START) == HIGH) {
        // 安全檢查：確認急停按鈕已經「物理上」放開 (NC 恢復接地為 LOW)
        if (digitalRead(PIN_ESTOP) == LOW) {
          isEStopTriggered = false; 
          estopMsgPrinted = false;  
          isRunning = true;         
          digitalWrite(PIN_WORK_LIGHT, HIGH); // 重新點亮工作燈
          
          Serial.println(F("\n>>> ✅ 急停已解除！系統重新啟動，開放控制 <<<"));
          
          lastCommandMs = millis();
          lastSpeedUpdate = millis();
          delay(500); // 避免按住不放造成連觸
        } else {
          Serial.println(F("⚠️ 無法啟動：急停按鈕仍卡在「按下」狀態，請先旋轉/拉起解除！"));
          delay(1000); // 避免洗頻
        }
      }
    }
    return; // 鎖定狀態，不再向下更新馬達或舵機
  }

  // 2. 一般啟動按鈕：未按前攔截控制
  if (!isRunning) {
    manualSteerEnabled = false;
    if (digitalRead(PIN_START) == HIGH) {
      delay(50); // 防彈跳
      if (digitalRead(PIN_START) == HIGH) {
        isRunning = true;
        digitalWrite(PIN_WORK_LIGHT, HIGH); 
        
        Serial.println(F("\n>>> ✅ 系統已啟動！工作燈點亮，開放控制 <<<"));
        
        lastCommandMs = millis();
        lastSpeedUpdate = millis();
      }
    }
    return; // 尚未啟動，跳出不執行馬達邏輯
  }
  // ==================================================================


  // ---------- 讀取控制來源 ----------
  bool isForward, isBackward, isLeft, isRight;
  int  targetAngle;
  int  wantDir, wantSpeed;

  bool manualMotorActive = millis() < manualUntil;
  bool steeringActive = manualSteerActive();
  bool manualActive = manualMotorActive || steeringActive;
  if (manualActive) {
    isForward = isBackward = isLeft = isRight = false;
    targetAngle = steeringActive ? manualAngle : SERVO_CENTER_DEG;
    wantDir     = manualMotorActive ? manualDir : 0;
    wantSpeed   = manualMotorActive ? manualSpeed : 0;
  } else if (active) {
    isForward = isBackward = isLeft = isRight = false;
    targetAngle = bleAngle;
    wantDir     = bleDir;
    wantSpeed   = bleSpeed;
  } else {
    isForward  = digitalRead(BTN_FORWARD)  == LOW;
    isBackward = digitalRead(BTN_BACKWARD) == LOW;
    isLeft     = digitalRead(BTN_LEFT)     == LOW;
    isRight    = digitalRead(BTN_RIGHT)    == LOW;

    targetAngle = SERVO_CENTER_DEG;
    if (isLeft && !isRight)      targetAngle = SERVO_LEFT_DEG;
    else if (isRight && !isLeft) targetAngle = SERVO_RIGHT_DEG;

    wantDir   = 0;
    wantSpeed = 0;
    if (isForward && !isBackward)      { wantDir =  1; wantSpeed = maxSpeed; }
    else if (isBackward && !isForward) { wantDir = -1; wantSpeed = maxSpeed; }
  }

  // ---------- 1. 轉向 ----------
  if (targetAngle != lastAngle) {
    setServoAngle(SERVO_CH, targetAngle);
    lastAngle = targetAngle;
  }

  // ---------- 2. 動力 ----------
  if (now - lastSpeedUpdate > 20) {
    lastSpeedUpdate = now;

    if (wantDir == 0) {
      currentSpeed -= glideStep;                       
    } else if (currentDir != 0 && currentDir != wantDir && currentSpeed > 0) {
      currentSpeed -= (accelStep * 2);                 
    } else {
      currentDir = wantDir;
      if (currentSpeed < wantSpeed)      currentSpeed += accelStep;
      else if (currentSpeed > wantSpeed) currentSpeed -= accelStep;
    }

    if (currentSpeed > maxSpeed) currentSpeed = maxSpeed;
    if (currentSpeed <= 0) { currentSpeed = 0; currentDir = 0; }

    if (currentDir != lastDir || (int)currentSpeed != (int)lastSpeed) {
      applyMotor(currentDir, (int)currentSpeed);
      lastDir   = currentDir;
      lastSpeed = currentSpeed;
    }
  }

  // ---------- 狀態監控 ----------
  if (now - lastPrintTime > 200) {
    lastPrintTime = now;
    long currentEncoder;
    noInterrupts(); currentEncoder = encoderCount; interrupts();

    if (currentSpeed > 0 || targetAngle != SERVO_CENTER_DEG) {
      Serial.print(manualActive ? F("[手動] ") : (active ? F("[BLE] ") : F("[按鍵] ")));
      Serial.print(F("狀態 ["));
      if (currentDir == 1)       Serial.print(F("前進 "));
      else if (currentDir == -1) Serial.print(F("後退 "));
      else                       Serial.print(F("滑行中 "));
      Serial.print(F("]\t| 油門: "));  Serial.print((int)currentSpeed);
      Serial.print(F("\t| 角度: "));   Serial.print(targetAngle);
      Serial.print(F("\t| 編碼: "));   Serial.println(currentEncoder);
    }
  }
}
