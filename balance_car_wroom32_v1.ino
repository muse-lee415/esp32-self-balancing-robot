// 自平衡跟随小车 v1 固件：ESP32-WROOM-32 + TB6612FNG + MPU6050 + 520 电机 + 85mm 轮
// 状态：2026-12-07 已在 Arduino-ESP32 3.3.13 下编译通过（ESP32 Dev Module 板型，
//   程序 967218 字节/73%，内存 49972 字节/15%，零警告；同目录有编好的 .bin，
//   可直接用 esptool 刷，不用再装 Arduino IDE 编译）。仍未在真机上跑过。
//   先架空轮子试，再落地，见文末“上机顺序”。
//
// 从哪来的：移植自 WHEELTEC B570 平衡小车 520 版 control.c（本地存档
// ~/workspace/goals/esp32/files/stm32-b570-reference/，只有 control.c 被解出，
// motor.c / encoder.c 不在包里，所以电机输出与编码器读取按 B570 的惯例重写）。
// 算法结构、增益、限幅全部照搬 520 版原文，只把 STM32 的定时中断 / DMP / PWM
// 换成 ESP32 Arduino 的做法：
//   控制环 200Hz（5ms 定时中断）→ 速度环 PI → 直立环 PD → 转向环 → 左右电机
//   直立 Kp=-400、Kd=-1.92；速度 Kp=-0.44、Ki=-0.0022；转向 Kp=20、Kd=0.6
//   速度目标限幅 ±40，转向目标限幅 ±100，速度环积分限幅 ±20000，低通系数 a=0.7
//   左电机编码器取反（B570 原文注释：左电机安装反了 180°，为与右电机一致要取反）
//
// 与文件夹里旧文件 rc_car_wroom32*.ino 的区别（重要，别烧错）：
//   旧文件是四轮遥控车的：BIN1/BIN2/PWMB 控的是前轮转向电机，STBY 直接接 3V3。
//   这台平衡车左右各一个驱动电机，BIN1/BIN2/PWMB 是右电机，STBY 必须走 GPIO27
//   （加 10kΩ 下拉，程序里拉高才工作，摔倒/堵转时拉低急停）。烧旧文件车不会平衡。
//
// 接线（与《自平衡跟随机器人方案.md》§七、《自平衡小车-周末组装清单.md》一致）：
//   AIN1=4 AIN2=13 PWMA=14（左电机）| BIN1=16 BIN2=17 PWMB=19（右电机）| STBY=27
//   MPU6050 SDA=21 SCL=22 | HC-SR04-P 宽电压版 Trig=23 Echo=18，VCC 接 3V3，Echo 直连不用分压（旧 5V 版接法已作废）
//   520 电机线色（2026-12-14 产品说明实锤）：红=动力−、白=动力+（动力线是红白不是红黑！）
//   黑=编码器地、蓝=编码器 3.3V、绿=A 相、黄=B 相。A：红→AO1 白→AO2 绿→P32 黄→P33；B：红→BO1 白→BO2 绿→P25 黄→P26
//   左编码器 A/B=32/33，右编码器 A/B=25/26 | 电池电压 ADC=34（47k+10k 分压，或成品 0-25V 模块）
//   驱动 VCC 接 3V3（不是 5V），VM 接 3S 电池，VM 脚旁并 470-1000uF 电解 + 100nF
//
// iPhone / 上位机发指令：UDP 到本机 4210 端口，JSON 一行一条，如 {"v":0.5,"w":0.2}
//   v：目标前进速度 m/s（正前进，程序里限到 ±0.8 m/s）；w：目标角速度 rad/s（正左转）
//   400ms 收不到包 → 目标速度归零（只原地平衡，不按最后一条指令继续走）
// 串口 115200：每 100ms 打印一行 角度/角速度/编码器/PWM/电池/超声波，供调参看；
//   串口命令：m <角度> 改机械中值 Med_Angle（如 m 2.5）；r 清除摔倒锁定；s 立即停车。
//
// 三处“上机再定”的数（已按资料算好初值，架空试车时核对，见“上机顺序”）：
//   1) PWM 量程：B570 输出单位是 ±7200，这里按 7200→255 映射到 LEDC 8 位占空比。
//   2) 速度换算：编码器 4 倍频后每轮转 1320 个脉冲，85mm 轮周长 0.267m，
//      目标速度（两轮 5ms 脉冲数之和）= v × 49.4，±40 对应约 ±0.8 m/s。
//   3) 转向换算：角速度 w → 转向目标 RC = w × 50（限幅 ±100），方向上机核对。
//   4) 角度正负：MPU6050 平放、芯片朝上时，前倾（车头向下）角度应为正。
//      手推车头看串口角度：前倾角度变大为正就是对的；反了就把 VERTICAL_KP/VERTICAL_KD
//      的符号对调，或把 MPU6050 转 180° 装（转了记得重校 Med_Angle）。

#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

// ---------- 家里 Wi-Fi（2.4GHz，5GHz 连不上）----------
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "改成你家WiFi密码";  // ← 烧录前改掉
const unsigned int UDP_PORT = 4210;

// ---------- 引脚 ----------
const int AIN1 = 4, AIN2 = 13, PWMA = 14;    // 左电机
const int BIN1 = 16, BIN2 = 17, PWMB = 19;   // 右电机
const int STBY_PIN = 27;                     // 驱动使能，程序拉高；摔倒/堵转时拉低
const int MPU_SDA = 21, MPU_SCL = 22;
const int TRIG_PIN = 23, ECHO_PIN = 18;      // HC-SR04-P 宽电压版，VCC=3V3，Echo 直连
const int ENC_LA = 32, ENC_LB = 33;          // 左编码器
const int ENC_RA = 25, ENC_RB = 26;          // 右编码器
const int BATT_ADC = 34;                      // 电池电压检测

// ---------- 控制参数（B570 520 版原文）----------
const float VERTICAL_KP = -400.0f;
const float VERTICAL_KD = -1.92f;
const float VELOCITY_KP = -0.44f;
const float VELOCITY_KI = -0.0022f;
const float TURN_KP = 20.0f;
const float TURN_KD = 0.6f;
const int   SPEED_TARGET_MAX = 40;    // 速度目标限幅（两轮 5ms 脉冲数之和）
const int   TURN_TARGET_MAX  = 100;   // 转向目标限幅
const float SPEED_PER_MPS = 49.4f;    // 1 m/s = 49.4（脉冲数/5ms，两轮之和）
const float TURN_PER_RADS = 50.0f;    // 1 rad/s = 50 转向目标
const float MAX_SPEED_MPS = 0.8f;     // 速度指令上限（方案 §八，留纠偏余量）
const float FALL_ANGLE = 28.0f;       // 摔倒阈值（方案：25–30°）
const float BATT_LOW_V = 9.6f;        // 低于 9.6V 报警停车
const float BATT_DIVIDER = 5.7f;      // 47k+10k 分压比；用成品 0–25V 模块时改成 5.0
const unsigned long UDP_TIMEOUT_MS = 400;
const unsigned long STALL_MS = 500;   // 有 PWM 但编码器不动 500ms → 断电防烧

// MPU6050 寄存器
const uint8_t MPU_ADDR = 0x68;
const float GYRO_SCALE = 131.0f;      // ±250°/s 档：131 LSB/(°/s)
const float ACCEL_SCALE = 16384.0f;   // ±2g 档
const float COMP_ALPHA = 0.98f;       // 互补滤波：陀螺仪权重（DMP 的平替，上机核对）

volatile long encLeftCount = 0, encRightCount = 0;
volatile long encAbsTotal = 0;  // v1.6：两轮编码器绝对脉冲累计，只给堵转保护看“轮子动没动”
volatile float targetV = 0;           // m/s，loop() 里由 UDP 改，控制环只读
volatile float targetW = 0;           // rad/s
volatile unsigned long lastUdpMs = 0;
volatile bool fallen = false;         // 摔倒锁定，需串口 r 清除
volatile bool stalled = false;

float medAngle = 91.9f;               // 机械中值（度）：2026-12-14 Lee 扶正实测 +91.9°（MPU 调正方向后），v1.6 烧进默认值，免得每次重启串口重设；装机后重心变了再用 m 微调
volatile float pitchDeg = 91.9f, gyroYDeg = 0.0f, gyroZDeg = 0.0f;  // 初值=medAngle，防上电第一拍误锁摔倒（v1.5 修，v1.6 跟随新中值）
float velIntegral = 0.0f, velLowLast = 0.0f;
volatile int pwmLeft = 0, pwmRight = 0;
volatile bool tickReady = false;      // 200Hz 定时器只置位，主循环做 PID+电机输出
                                      // （中断里做浮点 PID 会崩：FPU 上下文不保存，_xt_lowint1 里 LoadProhibited）
float battV = 0.0f, distCm = -1.0f;
unsigned long lastStallCheckMs = 0;
long lastEncSum = 0;
int stillTicks = 0;

hw_timer_t* ctrlTimer = nullptr;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

// ---------- 编码器中断（4 倍频：A/B 双边沿都计数）----------
void IRAM_ATTR onEncL() {
  bool a = digitalRead(ENC_LA), b = digitalRead(ENC_LB);
  encLeftCount += (a == b) ? 1 : -1;
}
void IRAM_ATTR onEncR() {
  bool a = digitalRead(ENC_RA), b = digitalRead(ENC_RB);
  encRightCount += (a == b) ? 1 : -1;
}

// ---------- MPU6050 ----------
bool mpuRead(int16_t& ax, int16_t& ay, int16_t& az, int16_t& gx, int16_t& gy, int16_t& gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();  // 温度，跳过
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

// ---------- 电机 ----------
void motorDrive(int in1, int in2, int pwmPin, int pwm) {
  // pwm: -255..255，正转 in1 高 / in2 低
  if (pwm >= 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
    ledcWrite(pwmPin, pwm);
  } else {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH);
    ledcWrite(pwmPin, -pwm);
  }
}
void motorsStop() {
  ledcWrite(PWMA, 0); ledcWrite(PWMB, 0);
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
  pwmLeft = 0; pwmRight = 0;
}
void motorsEnable(bool on) {
  digitalWrite(STBY_PIN, on ? HIGH : LOW);
  if (!on) motorsStop();
}

// ---------- 200Hz 控制节拍（B570 control.c 的 EXTI 中断，结构照搬）----------
// 注意：定时器中断只置位 tickReady，不做任何浮点运算、不调 millis()/GPIO/ledc——
// v1.0/v1.1 证明中断里做 PID 浮点运算会在 _xt_lowint1 里 LoadProhibited 死机。
// PID 与电机输出全部挪到 loop() 里做。
void IRAM_ATTR onControlTick() {
  tickReady = true;
}

// ---------- 200Hz 控制步进（主循环调用，5ms 一次）----------
void controlStep() {
  // 1) 取本周期编码器脉冲数（左电机取反：安装反了 180°，见 B570 原文注释）
  long el = encLeftCount;  encLeftCount = 0;
  long er = encRightCount; encRightCount = 0;
  int encL = (int)(-el);
  int encR = (int)(er);
  encAbsTotal += abs(encL) + abs(encR);  // 原始计数每 5ms 清零，堵转判断不能直接比原始和（B 取反后前进时原始和还会互相抵消）

  // 目标速度：UDP 超时由 loop() 把 targetV/targetW 归零，这里只读
  float v = targetV, w = targetW;
  v = constrain(v, -MAX_SPEED_MPS, MAX_SPEED_MPS);
  int targetSpeed = (int)(v * SPEED_PER_MPS);
  targetSpeed = constrain(targetSpeed, -SPEED_TARGET_MAX, SPEED_TARGET_MAX);
  int turnTarget = (int)(w * TURN_PER_RADS);
  turnTarget = constrain(turnTarget, -TURN_TARGET_MAX, TURN_TARGET_MAX);

  // 2) 速度环 PI（B570 Velocity() 原文：低通 a=0.7，积分限幅 ±20000）
  int encErr = (encL + encR) - targetSpeed;
  float encErrLow = (1 - 0.7f) * encErr + 0.7f * velLowLast;
  velLowLast = encErrLow;
  velIntegral += encErrLow;
  velIntegral = constrain(velIntegral, -20000.0f, 20000.0f);
  float velocityOut = VELOCITY_KP * encErrLow + VELOCITY_KI * velIntegral;

  // 3) 直立环 PD（B570 Vertical() 原文：目标角 = 速度环输出 + 机械中值）
  float verticalOut = VERTICAL_KP * (pitchDeg - (velocityOut + medAngle))
                    + VERTICAL_KD * gyroYDeg;

  // 4) 转向环（B570 Turn() 原文）
  float turnOut = TURN_KD * gyroZDeg + TURN_KP * turnTarget;

  // 5) 合成左右电机（B570 原文：左 = 直立 - 转向，右 = 直立 + 转向），
  //    B570 单位 ±7200 → LEDC 0–255
  int m1 = (int)(verticalOut - turnOut);
  int m2 = (int)(verticalOut + turnOut);
  m1 = constrain(m1, -7200, 7200);
  m2 = constrain(m2, -7200, 7200);
  pwmLeft = m1 * 255 / 7200;
  pwmRight = m2 * 255 / 7200;

  // 6) 安全：摔倒锁定则断电（恢复要串口发 r）
  if (fallen || stalled) {
    pwmLeft = 0; pwmRight = 0;
    motorsEnable(false);
    return;
  }
  motorsEnable(true);
  motorDrive(AIN1, AIN2, PWMA, pwmLeft);
  // v1.6：B（右）电机在固件里取反。2026-12-14 实测：两台电机线序接法相同
  // （红→O1、白→O2），但左右镜像对装，同电信号下两轮物理方向相反，双转时会原地打转。
  // 取反后两轮同向。编码器符号不用改：bringup 实测两台正转步原始计数都递减，
  // B 取反后车前进时 A 原始计数递减、B 原始计数递增，正好与上面 encL=-el、encR=+er 对上，
  // 速度环 encL+encR 前进为正。装机后架空验证：扶车前倾，两轮顶部都应朝车头方向转。
  motorDrive(BIN1, BIN2, PWMB, -pwmRight);
}

// ---------- 超声波（loop 里 10Hz 测一次，只上报距离，跟随逻辑在 iPhone 端）----------
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long us = pulseIn(ECHO_PIN, HIGH, 30000);
  if (us == 0) return -1;
  return us / 58.0f;
}

WiFiUDP udp;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n[balance v1.6] 自平衡小车启动，先架空轮子试！（v1.6：B 电机固件取反治镜像对装反转；机械中值默认 91.9°（2026-12-14 扶正实测）；堵转保护改看编码器绝对累计；低压保护仍禁用，分压未接）");

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  digitalWrite(STBY_PIN, LOW);  // 先不使能，防上电抽动
  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);
  motorsStop();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(ENC_LA, INPUT_PULLUP); pinMode(ENC_LB, INPUT_PULLUP);
  pinMode(ENC_RA, INPUT_PULLUP); pinMode(ENC_RB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_LA), onEncL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_LB), onEncL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RA), onEncR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RB), onEncR, CHANGE);

  Wire.begin(MPU_SDA, MPU_SCL);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); Wire.write(0x00);  // 唤醒 MPU6050
  Wire.endTransmission(true);
  delay(100);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("连 Wi-Fi 中");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
    delay(500); Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("小车 IP: "); Serial.println(WiFi.localIP());
    udp.begin(UDP_PORT);
    Serial.print("UDP 端口: "); Serial.println(UDP_PORT);
  } else {
    Serial.println("Wi-Fi 没连上：先串口调平衡，UDP 跟随等连上 Wi-Fi 再试。");
  }
  lastUdpMs = millis();

  // 200Hz 控制定时器
  ctrlTimer = timerBegin(1000000);  // 1MHz 计数
  timerAttachInterrupt(ctrlTimer, &onControlTick);
  timerAlarm(ctrlTimer, 5000, true, 0);  // 每 5000us = 5ms
  Serial.println("控制节拍 200Hz 已启动（中断置位，主循环跑 PID）。串口命令：m <角度> 校中值，r 清摔倒锁定，s 停车。");
}

void loop() {
  static unsigned long lastMpuMs = 0, lastTeleMs = 0, lastUsMs = 0;
  unsigned long now = millis();

  // 角度解算（100Hz 读 MPU，互补滤波；控制环 200Hz 用最新值）
  if (now - lastMpuMs >= 10) {
    lastMpuMs = now;
    int16_t ax, ay, az, gx, gy, gz;
    if (mpuRead(ax, ay, az, gx, gy, gz)) {
      float accPitch = atan2((float)ax, (float)az) * 57.2958f;
      float dt = 0.01f;
      pitchDeg = COMP_ALPHA * (pitchDeg + (gy / GYRO_SCALE) * dt)
               + (1 - COMP_ALPHA) * accPitch;
      gyroYDeg = gy / GYRO_SCALE;
      gyroZDeg = gz / GYRO_SCALE;
    }
  }

  // 摔倒检测（主循环判，控制环执行断电）
  if (!fallen && fabs(pitchDeg - medAngle) > FALL_ANGLE) {
    fallen = true;
    Serial.println("!! 摔倒锁定：倾角超 28°，电机已断电。扶正后串口发 r 恢复。");
  }

  // UDP 超时则目标速度归零（原来在中断里调 millis()，现挪到主循环）
  if (millis() - lastUdpMs > UDP_TIMEOUT_MS) { targetV = 0; targetW = 0; }

  // 200Hz 控制步进：定时器中断只置位，PID+电机输出全在主循环做
  if (tickReady) {
    tickReady = false;
    controlStep();
  }

  // 电池电压（10Hz）
  static unsigned long lastBattMs = 0;
  if (now - lastBattMs >= 100) {
    lastBattMs = now;
    int adc = analogRead(BATT_ADC);
    battV = adc / 4095.0f * 3.3f * BATT_DIVIDER;
    // 低压保护已禁用：分压电阻（47k+10k）还没接，ADC 悬空会乱跳、误报 5–9.6V 而锁死电机。
    // 等 47k 电阻或成品 0–25V 模块到货接好后，再恢复下面三行。
    // if (battV < BATT_LOW_V && battV > 5.0f) {
    //   Serial.println("!! 电池低于 9.6V，停车。");
    //   stalled = true;  // 借用断电锁存，换电池后重启
    // }
  }

  // 堵转保护：有 PWM 指令但编码器 500ms 没动 → 断电
  if (now - lastStallCheckMs >= 100) {
    lastStallCheckMs = now;
    long sum = encAbsTotal;
    if ((abs(pwmLeft) > 50 || abs(pwmRight) > 50) && sum == lastEncSum) {
      if (++stillTicks >= 5) {
        stalled = true;
        Serial.println("!! 堵转保护：有 PWM 但轮子 500ms 没转，已断电。查机械卡死/接线后重启。");
      }
    } else {
      stillTicks = 0;  // 轮子在转，清零
    }
    lastEncSum = sum;
  }

  // 超声波（10Hz）
  if (now - lastUsMs >= 100) {
    lastUsMs = now;
    distCm = readDistanceCm();
  }

  // UDP 指令：{"v":0.5,"w":0.2}
  int packetSize = udp.parsePacket();
  if (packetSize) {
    char buf[128];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      buf[len] = '\0';
      String s(buf);
      int vi = s.indexOf("\"v\"");
      int wi = s.indexOf("\"w\"");
      if (vi >= 0) targetV = s.substring(s.indexOf(':', vi) + 1).toFloat();
      if (wi >= 0) targetW = s.substring(s.indexOf(':', wi) + 1).toFloat();
      lastUdpMs = millis();
    }
  }

  // 串口命令
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.startsWith("m ")) {
      medAngle = cmd.substring(2).toFloat();
      Serial.print("机械中值 Med_Angle 改为 "); Serial.println(medAngle);
    } else if (cmd == "r") {
      fallen = false; stalled = false; velIntegral = 0; velLowLast = 0;
      Serial.println("锁定已清除，电机恢复。");
    } else if (cmd == "s") {
      targetV = 0; targetW = 0;
      Serial.println("目标速度已归零（原地平衡）。");
    }
  }

  // 遥测（10Hz）：角度 / 角速度 / 编码器 / PWM / 电池 / 距离
  if (now - lastTeleMs >= 100) {
    lastTeleMs = now;
    Serial.print("ang="); Serial.print(pitchDeg, 2);
    Serial.print(" gyroY="); Serial.print(gyroYDeg, 1);
    Serial.print(" encL="); Serial.print(encLeftCount);
    Serial.print(" encR="); Serial.print(encRightCount);
    Serial.print(" pwmL="); Serial.print(pwmLeft);
    Serial.print(" pwmR="); Serial.print(pwmRight);
    Serial.print(" batt="); Serial.print(battV, 2); Serial.print("V");
    Serial.print(" dist="); Serial.print(distCm, 0); Serial.println("cm");
  }
}

// ---------- 上机顺序（别跳步）----------
// 1) 不装电池，先万用表确认：降压输出 5.0V；电池检测分压 47k+10k（ADC 脚约 2.2V）。
// 2) 烧录本文件（不是 rc_car_wroom32*.ino）。Wi-Fi 密码先改掉。
// 3) 车轮架空（车翻过来或架起来），上电：串口应打印角度，
//    手推车头前倾 → ang 变大为正；后仰 → 变小。反了就对调 VERTICAL_KP/KD 符号。
// 4) 扶车竖直、轮子离地，看轮子是否朝“扶正”的方向转；方向反了就对调一侧电机线，
//    或把 VERTICAL_KP/KD 符号对调（二选一，别两个一起改）。
// 5) 轮子着地、轻扶车把：应能自己站稳几秒。再松手。
// 6) 站稳后再调 Med_Angle：车总往前跑就把 medAngle 往跑的方向反向调 0.5° 一步步试，
//    串口发 m <角度>，不用重烧。
// 7) 站稳了再接 iPhone UDP 跟随；先 200g 配重块代替真手机，稳定后再换真机、重校中值。
// 8) 调参顺序：机械中值 → 直立环 → 速度环 → 转向环（方案 §八）。增益符号以实际接线为准。
