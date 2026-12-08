/*
 * =====================================================================
 *  XE ROBOT CHUA CHAY - ESP32 DOIT DEVKIT V1 (GAMEPAD BLUETOOTH)
 *  OLED hien thi chu "XE CHUA CHAY" xep doc va cuon qua lai ngang.
 * =====================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <BluetoothSerial.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_BME280.h>
#include <ESP32Servo.h>
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "config.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth Classic chua duoc kich hoat tren board nay!
#endif

// =====================================================================
//  DOI TUONG PHAN CUNG & BIEN TOAN CUC
// =====================================================================

static const uint8_t MOTOR_PINS[4] = {PIN_LF, PIN_LB, PIN_RF, PIN_RB};
enum { M_LF = 0, M_LB = 1, M_RF = 2, M_RB = 3 };

static BluetoothSerial  SerialBT;
static Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1, I2C_FREQ_HZ, I2C_FREQ_HZ);
static Adafruit_BME280  bme;
static Servo            waterServo;
static Servo            waterServo2;

// Trang thai phan cung & ket noi
static bool oledOk         = false;
static bool bmeOk          = false;
static bool btWasConnected = false;

// Dong co & gia toc mem
static char     currentCommand = 'S';
static int      curL = 0, curR = 0;
static int      tgtL = 0, tgtR = 0;
static uint32_t lastRampAt     = 0;

// Bom nuoc (giu Start de phun) & bao ve 15s/8s
static bool     pumpHoldActive = false;
static bool     pumpOn         = false;
static bool     pumpCooling    = false;
static uint32_t pumpStartAt    = 0;
static uint32_t pumpStopAt     = 0;

// 2 Servo dieu khien thu cong bang nut hinh hoc (dir: -1, 0, +1)
static int      servo1Angle = SERVO1_CENTER;
static int      servo1Dir   = 0;
static int      servo2Angle = SERVO2_CENTER;
static int      servo2Dir   = 0;
static uint32_t lastServoAt = 0;

// Coi bao dong (canh bao nhiet BME280)
static bool     muted           = false;
static uint32_t tempWarnCycleAt = 0;
#if !BUZZER_ACTIVE
static uint32_t currentBuzzerHz = 0;
#endif

// Cam bien BME280 & OLED cuon doc-ngang
static float    temperature  = NAN;
static float    humidity     = NAN;
static uint32_t lastSensorAt = 0;
static uint32_t lastOledAt   = 0;

static const char*    OLED_VERT_TEXT    = "XE CHUA CHAY";
static const uint8_t  OLED_TEXT_SIZE    = 1;
static const int      OLED_CHAR_W       = 6 * OLED_TEXT_SIZE;
static const int      OLED_CHAR_H       = 8 * OLED_TEXT_SIZE;
static const int      OLED_ROW_STEP     = 5;   // Moi chu cach nhau 5px theo chieu doc (12*5=60px <= 64px)
static const int      OLED_SCROLL_STEP  = 2;   // Toc do cuon ngang moi nhip (px)
static const uint32_t OLED_SCROLL_MS    = 35;  // Chu ky cuon ngang (ms)

static int            oledScrollX       = 0;
static int            oledScrollDir     = 1;   // 1: sang phai, -1: sang trai

// =====================================================================
//  DIEU KHIEN DONG CO BANH XE (L9110S #1 + GIA TOC MEM)
// =====================================================================

static void pwmOut(uint8_t idx, int duty) {
  duty = constrain(duty, 0, 255);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PINS[idx], duty);
#else
  ledcWrite(PWM_CH_BASE + idx, duty);
#endif
}

static void pwmInit() {
  for (uint8_t i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(MOTOR_PINS[i], PWM_FREQ, PWM_BITS);
#else
    ledcSetup(PWM_CH_BASE + i, PWM_FREQ, PWM_BITS);
    ledcAttachPin(MOTOR_PINS[i], PWM_CH_BASE + i);
#endif
    pwmOut(i, 0);
  }
}

static void driveSide(uint8_t fwdIdx, uint8_t backIdx, int v) {
  v = constrain(v, -255, 255);
  pwmOut(fwdIdx,  v > 0 ?  v : 0);
  pwmOut(backIdx, v < 0 ? -v : 0);
}

static void applyMotors() {
  driveSide(M_LF, M_LB, curL);
  driveSide(M_RF, M_RB, curR);
}

static void stopCarNow() {
  tgtL = tgtR = curL = curR = 0;
  currentCommand = 'S';
  applyMotors();
}

static int rampToward(int cur, int tgt) {
  if (tgt == 0)  return 0;
  if (cur < tgt) return min(cur + RAMP_STEP, tgt);
  if (cur > tgt) return max(cur - RAMP_STEP, tgt);
  return cur;
}

static void updateMotors(uint32_t now) {
  if ((uint32_t)(now - lastRampAt) < RAMP_INTERVAL_MS) return;
  lastRampAt = now;
  int nl = rampToward(curL, tgtL);
  int nr = rampToward(curR, tgtR);
  if (nl != curL || nr != curR) {
    curL = nl;
    curR = nr;
    applyMotors();
  }
}

static void driveCommand(char cmd) {
  int l = 0, r = 0;
  switch (cmd) {
    case 'F': l =  DRIVE_SPEED; r =  DRIVE_SPEED; break;
    case 'B': l = -DRIVE_SPEED; r = -DRIVE_SPEED; break;
    case 'L': l = -DRIVE_SPEED; r =  DRIVE_SPEED; break;
    case 'R': l =  DRIVE_SPEED; r = -DRIVE_SPEED; break;
    default:  break;
  }
#if SWAP_TURN_DIRECTION
  if (cmd == 'L' || cmd == 'R') { l = -l; r = -r; }
#endif
#if INVERT_LEFT_MOTOR
  l = -l;
#endif
#if INVERT_RIGHT_MOTOR
  r = -r;
#endif
  tgtL = l;
  tgtR = r;
  currentCommand = cmd;
}

// =====================================================================
//  BOM NUOC (L9110S #2 - GIU START), 2 SERVO & COI BAO DONG
// =====================================================================

static void pumpHardwareWrite(bool on) {
  if (!on) {
    digitalWrite(PIN_PUMP_A, LOW);
    digitalWrite(PIN_PUMP_B, LOW);
    return;
  }
#if INVERT_PUMP_MOTOR
  digitalWrite(PIN_PUMP_A, LOW);
  digitalWrite(PIN_PUMP_B, HIGH);
#else
  digitalWrite(PIN_PUMP_A, HIGH);
  digitalWrite(PIN_PUMP_B, LOW);
#endif
}

static void pumpSet(bool on, uint32_t now) {
  if (on == pumpOn) return;
  pumpOn = on;
  pumpHardwareWrite(on);
  if (on) {
    pumpStartAt = now;
  } else {
    pumpStopAt = now;
  }
}

static void updatePump(uint32_t now) {
  if (pumpCooling && ((uint32_t)(now - pumpStopAt) >= PUMP_REST_MS)) {
    pumpCooling = false;
  }

  if (!pumpHoldActive) {
    pumpSet(false, now);
    return;
  }

  if (pumpOn) {
    if ((uint32_t)(now - pumpStartAt) >= PUMP_MAX_RUN_MS) {
      pumpSet(false, now);
      pumpCooling = true;
      Serial.println(F("[PUMP] Giu qua 15s -> Tam nghi lam mat 8s"));
    }
  } else if (!pumpCooling) {
    pumpSet(true, now);
  }
}

static void updateServo(uint32_t now) {
  if ((uint32_t)(now - lastServoAt) < SERVO_STEP_MS) return;
  lastServoAt = now;

  // Servo #1 (D13 - Tam giac / X)
  if (servo1Dir != 0) {
    int dir1 = servo1Dir;
#if INVERT_SERVO_1
    dir1 = -dir1;
#endif
    int next1 = constrain(servo1Angle + dir1 * SERVO_STEP_DEG, SERVO1_MIN_DEG, SERVO1_MAX_DEG);
    if (next1 != servo1Angle) {
      servo1Angle = next1;
      waterServo.write(servo1Angle);
    }
  }

  // Servo #2 (D4 - Vuong / Tron)
  if (servo2Dir != 0) {
    int dir2 = servo2Dir;
#if INVERT_SERVO_2
    dir2 = -dir2;
#endif
    int next2 = constrain(servo2Angle + dir2 * SERVO_STEP_DEG, SERVO2_MIN_DEG, SERVO2_MAX_DEG);
    if (next2 != servo2Angle) {
      servo2Angle = next2;
      waterServo2.write(servo2Angle);
    }
  }
}

static void buzzerInit() {
#if BUZZER_ACTIVE
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, (BUZZER_ACTIVE_LEVEL == HIGH) ? LOW : HIGH);
#else
  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttachChannel(PIN_BUZZER, BUZZER_FREQ_SIREN_HZ, 8, BUZZER_PWM_CH);
    ledcWriteTone(PIN_BUZZER, 0);
  #else
    ledcSetup(BUZZER_PWM_CH, BUZZER_FREQ_SIREN_HZ, 8);
    ledcAttachPin(PIN_BUZZER, BUZZER_PWM_CH);
    ledcWrite(BUZZER_PWM_CH, 0);
  #endif
#endif
}

static void updateBuzzer(uint32_t now) {
  bool tempBeep = false;

  if (!muted && bmeOk && isfinite(temperature) && temperature >= TEMP_WARN_C) {
    uint32_t elapsed = (uint32_t)(now - tempWarnCycleAt);
    if (elapsed >= 2000U) {
      tempWarnCycleAt = now;
      elapsed = 0;
    }
    tempBeep = (elapsed < 120U);
  }

#if BUZZER_ACTIVE
  uint8_t pinState = tempBeep
                       ? BUZZER_ACTIVE_LEVEL
                       : ((BUZZER_ACTIVE_LEVEL == HIGH) ? LOW : HIGH);
  digitalWrite(PIN_BUZZER, pinState);
#else
  uint32_t targetHz = tempBeep ? BUZZER_FREQ_WARN_HZ : 0;
  if (targetHz != currentBuzzerHz) {
    currentBuzzerHz = targetHz;
    #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcWriteTone(PIN_BUZZER, targetHz);
    #else
      if (targetHz == 0) ledcWrite(BUZZER_PWM_CH, 0);
      else               ledcWriteTone(BUZZER_PWM_CH, targetHz);
    #endif
  }
#endif
}

// =====================================================================
//  XU LY LENH GAMEPAD BLUETOOTH & FAILSAFE MAT KET NOI
// =====================================================================

static void stopAllActions() {
  stopCarNow();
  pumpHoldActive = false;
  servo1Dir      = 0;
  servo2Dir      = 0;
}

static void updateBluetooth(uint32_t now) {
  bool btConnected = SerialBT.hasClient();

  if (!btConnected && btWasConnected) {
    stopAllActions();
    Serial.println(F("[BT] Mat ket noi dien thoai -> Da dung toan bo"));
  } else if (btConnected && !btWasConnected) {
    Serial.println(F("[BT] Dien thoai da ket noi"));
  }
  btWasConnected = btConnected;

  while (SerialBT.available()) {
    char raw = (char)SerialBT.read();
    if (raw == '\n' || raw == '\r' || raw == ' ' || raw == '\t') continue;

    char c = (char)toupper((unsigned char)raw);
    Serial.printf("[BT] Gamepad gui: %c\n", c);

    switch (c) {
      case 'F':
      case 'B':
      case 'L':
      case 'R':
        driveCommand(c);
        break;

      case 'T':
      case 'U':
        servo1Dir = 1;
        break;

      case 'X':
      case 'D':
        servo1Dir = -1;
        break;

      case 'Q':
      case 'V':
        servo2Dir = -1;
        break;

      case 'C':
      case 'O':
        servo2Dir = 1;
        break;

      case 'A':
      case 'P':
      case '1':
        pumpHoldActive = true;
        updatePump(now);
        break;

      case 'S':
      case '0':
        stopAllActions();
        break;

      case 'E':
      case 'Z':
        break;

      case 'M':
        muted = !muted;
        break;

      default:
        break;
    }
  }
}

// =====================================================================
//  CAM BIEN BME280 & MAN HINH OLED SSD1306 (DOC + CUON NGANG QUA LAI)
// =====================================================================

static void readBmeSensor() {
  if (!bmeOk) return;
  float t = bme.readTemperature();
  float h = bme.readHumidity();

  if (isfinite(t) && t > BME_TEMP_MIN_C && t < BME_TEMP_MAX_C) {
    temperature = t;
  } else {
    temperature = NAN;
  }

  if (isfinite(h) && h >= BME_HUM_MIN_PCT && h <= BME_HUM_MAX_PCT) {
    humidity = h;
  } else {
    humidity = NAN;
  }
}

static void updateSensors(uint32_t now) {
  if ((uint32_t)(now - lastSensorAt) < SENSOR_INTERVAL_MS) return;
  lastSensorAt = now;
  readBmeSensor();
}

static void updateOled(uint32_t now) {
  if (!oledOk || ((uint32_t)(now - lastOledAt) < OLED_SCROLL_MS)) return;
  lastOledAt = now;

  int maxX = max(0, (int)OLED_WIDTH - OLED_CHAR_W);
  oledScrollX += oledScrollDir * OLED_SCROLL_STEP;
  if (oledScrollX >= maxX) {
    oledScrollX = maxX;
    oledScrollDir = -1;
  } else if (oledScrollX <= 0) {
    oledScrollX = 0;
    oledScrollDir = 1;
  }

  display.clearDisplay();
  display.setTextWrap(false);
  display.setTextSize(OLED_TEXT_SIZE);
  display.setTextColor(SSD1306_WHITE);

  int len = (int)strlen(OLED_VERT_TEXT);
  int totalH = (len > 0) ? ((len - 1) * OLED_ROW_STEP + OLED_CHAR_H) : OLED_CHAR_H;
  int startY = max(0, ((int)OLED_HEIGHT - totalH) / 2);

  for (int i = 0; i < len; i++) {
    char ch = OLED_VERT_TEXT[i];
    if (ch == ' ') continue;
    int y = startY + i * OLED_ROW_STEP;
    if (y < 0 || y >= (int)OLED_HEIGHT) break;
    display.setCursor(oledScrollX, y);
    display.print(ch);
  }

  display.display();
}

// =====================================================================
//  SETUP & LOOP
// =====================================================================

void setup() {
  const uint8_t powerPins[] = {
    PIN_LF, PIN_LB, PIN_RF, PIN_RB,
    PIN_PUMP_A, PIN_PUMP_B, PIN_BUZZER
  };
  for (uint8_t i = 0; i < sizeof(powerPins); i++) {
    digitalWrite(powerPins[i], LOW);
    pinMode(powerPins[i], OUTPUT);
    digitalWrite(powerPins[i], LOW);
  }
#if BUZZER_ACTIVE && (BUZZER_ACTIVE_LEVEL == LOW)
  digitalWrite(PIN_BUZZER, HIGH);
#endif

  Serial.begin(115200);
  Serial.println(F("\n=== XE ROBOT CHUA CHAY ESP32 - GAMEPAD BLUETOOTH ==="));

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  waterServo.setPeriodHertz(SERVO_FREQ_HZ);
  waterServo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);
  waterServo.write(SERVO1_CENTER);

  waterServo2.setPeriodHertz(SERVO_FREQ_HZ);
  waterServo2.attach(PIN_SERVO_2, SERVO_MIN_US, SERVO_MAX_US);
  waterServo2.write(SERVO2_CENTER);

  pwmInit();
  stopAllActions();
  buzzerInit();

  if (SerialBT.begin(BT_DEVICE_NAME)) {
    Serial.printf("[BT] San sang! Hay ket noi thiet bi: %s\n", BT_DEVICE_NAME);
  } else {
    Serial.println(F("[BT] LOI khoi tao Bluetooth!"));
  }

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_FREQ_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  oledOk = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDR, true, false);
  if (oledOk) {
    display.clearDisplay();
    display.display();
  } else {
    Serial.println(F("[OLED] Khong tim thay SSD1306 (0x3C)"));
  }

  bmeOk = bme.begin(0x76, &Wire) || bme.begin(0x77, &Wire);
  if (bmeOk) {
    readBmeSensor();
  } else {
    Serial.println(F("[BME280] Khong tim thay cam bien (0x76/0x77)"));
  }

  uint32_t bootNow = millis();
  lastRampAt       = bootNow;
  lastServoAt      = bootNow;
  lastSensorAt     = bootNow;
  lastOledAt       = bootNow;
  tempWarnCycleAt  = bootNow;
}

void loop() {
  uint32_t now = millis();

  updateBluetooth(now);
  updatePump(now);
  updateServo(now);
  updateBuzzer(now);
  updateMotors(now);

  updateSensors(now);
  updateOled(now);
}
