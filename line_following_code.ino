/*
 * 0.40V 15-Channel Line Follower (C6 Center, C8 Ignored, Line-Width-Only Cal/Reset)
 * Platform: STM32F103C6 Blue Pill (<32KB Flash Footprint)
 *
 * Switch Functions (Left -> Right):
 *  - Extreme Left  (PA5): Calibrate Line Width ONLY (Blinking Green; PID & Speed untouched)
 *  - Left / Off   (Open): Idle Standby (Motors disabled)
 *  - Right         (PA6): Run Mode (Solid Red when PB12 Armed, Solid Green when PB12 Safe)
 *  - Extreme Right (PA7): Reset Line Width ONLY to 2.0 sensors (Blinks Red 3x; PID & Speed untouched)
 *
 * Laptop Serial Commands @ 115200 baud (Newline) — ONLY way to change PID & Speeds:
 *  - p <val> : Set Kp (Steering)         | d <val> : Set Kd (Damping)
 *  - b <val> : Set CurveBrake            | v <val> : Set BaseSpeed | m <val> : Set MaxSpeed
 *  - t <V>   : Set Voltage Threshold     | t       : Lift-wheel motor polarity test
 *  - l <val> : Set Line Width manually   | f       : Flip steering polarity
 *  - x <0-14>: Toggle sensor channel     | w       : Live run watch | i : Static volts | h/g : Halt/Go
 */

#include <EEPROM.h>
#include <IWatchdog.h>

// ---------------- PIN DEFINITIONS ----------------
#define PIN_IN1        PA0  // Left Forward  (TIM2 CH1)
#define PIN_IN2        PA1  // Left Reverse  (TIM2 CH2)
#define PIN_IN3        PA2  // Right Forward (TIM2 CH3)
#define PIN_IN4        PA3  // Right Reverse (TIM2 CH4)
#define PIN_DRV_SLEEP  PB5  // DRV8833 Enable (HIGH = Active, LOW = Sleep)

#define MUX_S0         PB6
#define MUX_S1         PB7
#define MUX_S2         PB8
#define MUX_S3         PB9
#define MUX_SIG        PA4  // 12-bit ADC (0 - 4095 @ 3.3V)

#define PIN_SW_CAL     PA5  // Extreme Left: Calibrate Line Width ONLY
#define PIN_SW_RUN     PA6  // Right: Run Mode
#define PIN_SW_RESET   PA7  // Extreme Right: Reset Line Width ONLY
#define PIN_SW_ARM     PB12 // Safety Switch (LOW = Armed, HIGH = Safe Stop)

#define PIN_LED_RED    PB0
#define PIN_LED_GREEN  PB1

// ---------------- SENSOR & LOOP CONSTANTS ----------------
#define NUM_SENSORS           15     // C0 = Far Left .. C6 = Target Center .. C14 = Far Right
#define CENTER_SENSOR         6      // Keep main line centered on C6 (Err = 0.00)
#define ADC_REF_VOLTS         3.30f
#define LOOP_PERIOD_US        3000   // Fixed 3ms loop (333 Hz)
#define LOST_COAST_TICKS      12     // 36ms smooth arc before sharp pivot on line loss
#define DEFAULT_LINE_WIDTH_X10 20    // 2.0 sensors default line width
#define EEPROM_MAGIC          0xC8   // Flash signature

// C8 is disabled so it is completely ignored at all times
bool sensorEnabled[NUM_SENSORS] = {
  true, true, true, true, true,   // C0..C4
  true, true, true, false, true,  // C5, C6(Center), C7, C8(IGNORED), C9
  true, true, true, true, true    // C10..C14
};

// ---------------- FLASH CONFIG STRUCT ----------------
struct RobotConfig {
  uint8_t  magic;
  uint8_t  lineWidthX10;     // Calibrated line width * 10 (ONLY parameter changed by switches)
  float    voltageThreshold; // Laptop-only
  float    Kp;               // Laptop-only
  float    Kd;               // Laptop-only
  float    curveBrake;       // Laptop-only
  int16_t  baseSpeed;        // Laptop-only
  int16_t  maxSpeed;         // Laptop-only
  bool     invertSteering;   // Laptop-only
};

// ---------------- TUNABLE PARAMETERS (LAPTOP-ONLY FOR PID & SPEEDS) ----------------
uint8_t  lineWidthX10     = DEFAULT_LINE_WIDTH_X10; // Updated by Calibration/Reset switches
float    voltageThreshold = 0.40f;                  // >= 0.40V = BLACK (#), < 0.40V = WHITE (.)
uint16_t adcThreshold     = 496;                    // (0.40 / 3.30) * 4095
float    Kp               = 13.5f;
float    Kd               = 105.0f;
float    curveBrake       = 12.0f;
int16_t  baseSpeed        = 160;
int16_t  maxSpeed         = 240;
bool     invertSteering   = false;

// ---------------- RUNTIME & LINE-WIDTH CALIBRATION STATE ----------------
uint16_t rawAdc[NUM_SENSORS];
bool     isBlack[NUM_SENSORS];

uint32_t calWidthSumX10   = 0;
uint32_t calWidthSamples  = 0;

float    error            = 0.0f;
float    prevError        = 0.0f;
float    derivFiltered    = 0.0f;
int8_t   lastDir          = 1;
uint16_t lostTicks        = 0;
bool     lineDetected     = false;
bool     wasLost          = false;
bool     wasRunning       = false;

int16_t  lastLeftPWM      = 0;
int16_t  lastRightPWM     = 0;
uint32_t lastLoopUs       = 0;

// Switch & Serial State
bool     calActive        = false;
uint32_t calExitMs        = 0;
bool     resetDone        = false;
bool     serialHalt       = false;
bool     streamVolts      = false;
bool     watchRunning     = false;
uint32_t lastPrintMs      = 0;
uint32_t lastBlinkMs      = 0;
bool     blinkState       = false;
char     rxBuf[24];
uint8_t  rxIdx            = 0;

// ---------------- HELPERS ----------------
void setLed(bool redOn, bool greenOn) {
  digitalWrite(PIN_LED_RED,   redOn   ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN, greenOn ? HIGH : LOW);
}

void updateThreshold(float volts) {
  voltageThreshold = constrain(volts, 0.25f, 2.50f);
  adcThreshold     = (uint16_t)((voltageThreshold / ADC_REF_VOLTS) * 4095.0f + 0.5f);
}

void safeDelay(uint32_t ms) {
  uint32_t s = millis();
  while (millis() - s < ms) {
    IWatchdog.reload();
    delay(5);
  }
}

float parseFloatCompact(const char* p) {
  while (*p == ' ') p++;
  bool neg = (*p == '-');
  if (*p == '-' || *p == '+') p++;
  float v = 0.0f;
  while (*p >= '0' && *p <= '9') { v = v * 10.0f + (*p - '0'); p++; }
  if (*p == '.') {
    p++;
    float d = 0.1f;
    while (*p >= '0' && *p <= '9') { v += (*p - '0') * d; d *= 0.1f; p++; }
  }
  return neg ? -v : v;
}

int16_t parseIntCompact(const char* p) {
  while (*p == ' ') p++;
  bool neg = (*p == '-');
  if (*p == '-' || *p == '+') p++;
  int16_t v = 0;
  while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); p++; }
  return neg ? -v : v;
}

// ---------------- TIM2 PWM MOTOR DRIVER ----------------
void driveChannel(uint32_t pinFwd, uint32_t pinRev, int16_t spd, int16_t &lastSpd) {
  if (spd == lastSpd) return;

  if (spd == 0) {
    analogWrite(pinFwd, 0);
    analogWrite(pinRev, 0);
  } else if (spd > 0) {
    if (lastSpd <= 0) analogWrite(pinRev, 0);
    analogWrite(pinFwd, spd);
  } else {
    if (lastSpd >= 0) analogWrite(pinFwd, 0);
    analogWrite(pinRev, -spd);
  }
  lastSpd = spd;
}

void setMotors(int16_t leftSpd, int16_t rightSpd) {
  leftSpd  = constrain(leftSpd,  -maxSpeed, maxSpeed);
  rightSpd = constrain(rightSpd, -maxSpeed, maxSpeed);

  if (leftSpd == 0 && rightSpd == 0) {
    driveChannel(PIN_IN1, PIN_IN2, 0, lastLeftPWM);
    driveChannel(PIN_IN3, PIN_IN4, 0, lastRightPWM);
    digitalWrite(PIN_DRV_SLEEP, LOW);
  } else {
    digitalWrite(PIN_DRV_SLEEP, HIGH);
    driveChannel(PIN_IN1, PIN_IN2, leftSpd,  lastLeftPWM);
    driveChannel(PIN_IN3, PIN_IN4, rightSpd, lastRightPWM);
  }
}

void stopMotors() {
  driveChannel(PIN_IN1, PIN_IN2, 0, lastLeftPWM);
  driveChannel(PIN_IN3, PIN_IN4, 0, lastRightPWM);
  digitalWrite(PIN_DRV_SLEEP, LOW);
}

void resetPidState() {
  error         = 0.0f;
  prevError     = 0.0f;
  derivFiltered = 0.0f;
  lostTicks     = 0;
  wasLost       = false;
}

void runMotorPolarityTest() {
  stopMotors();
  Serial.println(F("\n[MOTOR TEST] Keep wheels lifted..."));
  Serial.println(F("  1) LEFT wheel forward  (PWM 110)"));
  setMotors(110, 0);
  safeDelay(800);
  stopMotors();
  safeDelay(300);

  Serial.println(F("  2) RIGHT wheel forward (PWM 110)"));
  setMotors(0, 110);
  safeDelay(800);
  stopMotors();
  safeDelay(300);

  Serial.println(F("  3) BOTH wheels forward (PWM 110)"));
  setMotors(110, 110);
  safeDelay(800);
  stopMotors();
  Serial.println(F("[MOTOR TEST DONE]\n"));
}

// ---------------- FLASH STORAGE ----------------
void saveConfig() {
  stopMotors();
  IWatchdog.reload();

  RobotConfig cfg;
  cfg.magic            = EEPROM_MAGIC;
  cfg.lineWidthX10     = lineWidthX10;
  cfg.voltageThreshold = voltageThreshold;
  cfg.Kp               = Kp;
  cfg.Kd               = Kd;
  cfg.curveBrake       = curveBrake;
  cfg.baseSpeed        = baseSpeed;
  cfg.maxSpeed         = maxSpeed;
  cfg.invertSteering   = invertSteering;

  eeprom_buffer_fill();
  const uint8_t* ptr = (const uint8_t*)&cfg;
  for (uint16_t i = 0; i < sizeof(RobotConfig); i++) {
    eeprom_buffered_write_byte(i, ptr[i]);
  }
  eeprom_buffer_flush();
  IWatchdog.reload();
  Serial.println(F("[SAVED TO FLASH]"));
}

void loadConfig() {
  RobotConfig cfg;
  eeprom_buffer_fill();
  uint8_t* ptr = (uint8_t*)&cfg;
  for (uint16_t i = 0; i < sizeof(RobotConfig); i++) {
    ptr[i] = eeprom_buffered_read_byte(i);
  }

  if (cfg.magic == EEPROM_MAGIC && cfg.voltageThreshold >= 0.25f && cfg.voltageThreshold <= 2.50f) {
    lineWidthX10     = constrain(cfg.lineWidthX10, 10, 50);
    updateThreshold(cfg.voltageThreshold);
    Kp               = cfg.Kp;
    Kd               = cfg.Kd;
    curveBrake       = cfg.curveBrake;
    baseSpeed        = constrain(cfg.baseSpeed, 40, 255);
    maxSpeed         = constrain(cfg.maxSpeed,  60, 255);
    invertSteering   = cfg.invertSteering;
    Serial.println(F("[BOOT] Loaded settings from Flash."));
  } else {
    lineWidthX10 = DEFAULT_LINE_WIDTH_X10;
    updateThreshold(0.40f);
    saveConfig();
  }
}

// ---------------- 15-CHANNEL EMI-FILTERED MUX READER ----------------
uint16_t readMuxMedian3(uint8_t ch) {
  digitalWrite(MUX_S0, (ch & 0x01) ? HIGH : LOW);
  digitalWrite(MUX_S1, (ch & 0x02) ? HIGH : LOW);
  digitalWrite(MUX_S2, (ch & 0x04) ? HIGH : LOW);
  digitalWrite(MUX_S3, (ch & 0x08) ? HIGH : LOW);

  delayMicroseconds(18);
  analogRead(MUX_SIG);  // Flush previous channel charge

  uint16_t a = analogRead(MUX_SIG);
  uint16_t b = analogRead(MUX_SIG);
  uint16_t c = analogRead(MUX_SIG);
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) { uint16_t t = b; b = c; c = t; }
  if (a > b) { b = a; }
  return b;
}

// ---------------- LINE-WIDTH-ONLY CALIBRATION ----------------
void finishLineWidthCalibration() {
  if (calWidthSamples < 5) {
    Serial.println(F("[CAL REJECTED] Sweep sensors over the black line first! Previous line width kept."));
    for (uint8_t k = 0; k < 3; k++) {
      setLed(true, false);  safeDelay(90);
      setLed(false, true);  safeDelay(90);
    }
    setLed(false, false);
    return;
  }

  uint16_t avgWidthX10 = (uint16_t)((calWidthSumX10 + (calWidthSamples / 2)) / calWidthSamples);
  lineWidthX10 = (uint8_t)constrain(avgWidthX10, 10, 50);

  // Saves ONLY updated lineWidthX10; Kp, Kd, Brake, BaseSpeed, MaxSpeed remain untouched
  saveConfig();

  for (uint8_t k = 0; k < 3; k++) {
    setLed(false, true);  safeDelay(80);
    setLed(false, false); safeDelay(80);
  }
  Serial.print(F("[CAL SAVED] Line Width: "));
  Serial.print((float)lineWidthX10 / 10.0f, 1);
  Serial.println(F(" sensors (PID & Speed unchanged)"));
}

// ---------------- PD LINE TRACKING (C6 CENTER, C8 IGNORED, ENACTED LINE WIDTH) ----------------
void computeSteering(int16_t &leftOut, int16_t &rightOut, bool updateMemory) {
  int8_t   peakIdx    = CENTER_SENSOR;
  uint16_t peakAdc    = 0;
  uint8_t  blackCount = 0;

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (!sensorEnabled[i]) {
      rawAdc[i]  = 0;
      isBlack[i] = false;
      continue;
    }

    uint16_t adc = readMuxMedian3(i);
    rawAdc[i] = adc;

    if (adc >= adcThreshold) {
      isBlack[i] = true;
      blackCount++;
      if (adc > peakAdc) {
        peakAdc = adc;
        peakIdx = (int8_t)i;
      }
    } else {
      isBlack[i] = false;
    }
  }

  // Enact calibrated line width for cross-junction threshold & centroid window
  float   lineWidth      = (float)lineWidthX10 / 10.0f;
  uint8_t crossThresh    = (uint8_t)constrain((int16_t)(lineWidth * 2.5f + 2.0f), 6, 12);
  int8_t  centroidRadius = (int8_t)constrain((int16_t)(lineWidth * 0.6f + 1.5f), 2, 4);

  // 1. Cross-junction (scales automatically with calibrated line width) -> drive straight
  if (blackCount >= crossThresh) {
    lineDetected = true;
    lostTicks    = 0;
    leftOut      = baseSpeed;
    rightOut     = baseSpeed;
    return;
  }

  // 2. Line lost (all active sensors < threshold)
  if (blackCount == 0) {
    lineDetected = false;
    if (updateMemory) {
      if (lostTicks < 1000) lostTicks++;
      wasLost       = true;
      derivFiltered = 0.0f;
    }

    if (lostTicks <= LOST_COAST_TICKS) {
      if (lastDir < 0) {
        leftOut  = baseSpeed / 2;
        rightOut = baseSpeed;
      } else {
        leftOut  = baseSpeed;
        rightOut = baseSpeed / 2;
      }
    } else {
      int16_t revPivot = -constrain((baseSpeed * 2) / 3, 55, 110);
      int16_t fwdPivot =  constrain(baseSpeed + 20, 80, maxSpeed);
      if (lastDir < 0) {
        leftOut  = revPivot;
        rightOut = fwdPivot;
      } else {
        leftOut  = fwdPivot;
        rightOut = revPivot;
      }
    }
    return;
  }

  // 3. Line detected: weighted centroid using line-width-scaled window around peak
  lineDetected = true;
  lostTicks    = 0;
  int8_t sIdx  = (peakIdx > centroidRadius) ? (peakIdx - centroidRadius) : 0;
  int8_t eIdx  = (peakIdx < NUM_SENSORS - 1 - centroidRadius) ? (peakIdx + centroidRadius) : (NUM_SENSORS - 1);

  int32_t weightedSum = 0;
  int32_t totalWeight = 0;
  for (int8_t i = sIdx; i <= eIdx; i++) {
    if (isBlack[i]) {
      int32_t w   = 400 + (int32_t)(rawAdc[i] - adcThreshold);
      int32_t pos = (int32_t)i - CENTER_SENSOR;  // C0 = -6 .. C6 = 0 .. C14 = +8
      weightedSum += pos * w;
      totalWeight += w;
    }
  }

  float err = (totalWeight > 0) ? ((float)weightedSum / (float)totalWeight) : (float)(peakIdx - CENTER_SENSOR);
  if (invertSteering) err = -err;
  error = err;

  // 4. PD controller (uses laptop-tuned Kp & Kd exclusively)
  float corr = 0.0f;
  if (updateMemory) {
    if (err < -0.35f)     lastDir = -1;
    else if (err > 0.35f) lastDir =  1;

    if (wasLost) {
      prevError     = err;
      derivFiltered = 0.0f;
      wasLost       = false;
    }

    float rawDeriv = err - prevError;
    derivFiltered  = (0.35f * derivFiltered) + (0.65f * rawDeriv);
    corr           = (Kp * err) + (Kd * derivFiltered);
    prevError      = err;
  } else {
    corr = Kp * err;
  }

  // 5. Dynamic curve braking + differential drive
  float   absErr  = (err < 0.0f) ? -err : err;
  int16_t effBase = baseSpeed - (int16_t)(absErr * curveBrake);
  if (effBase < 45) effBase = 45;

  leftOut  = effBase + (int16_t)corr;
  rightOut = effBase - (int16_t)corr;
}

// ---------------- SERIAL MONITOR CONTROLS (LAPTOP TUNING) ----------------
void printSettings() {
  Serial.print(F("\n[TRACKER | C6 | Ign:C8] LineW(l): ")); Serial.print((float)lineWidthX10 / 10.0f, 1);
  Serial.print(F(" | Thresh(t): ")); Serial.print(voltageThreshold, 2);
  Serial.print(F("V | Kp(p): ")); Serial.print(Kp, 1);
  Serial.print(F(" | Kd(d): ")); Serial.print(Kd, 1);
  Serial.print(F(" | Brake(b): ")); Serial.print(curveBrake, 1);
  Serial.print(F(" | v: ")); Serial.print(baseSpeed);
  Serial.print(F(" | m: ")); Serial.println(maxSpeed);
  Serial.print(F("  Switch: "));
  if (digitalRead(PIN_SW_CAL) == LOW)        Serial.print(F("EXTREME LEFT (CAL LINE WIDTH)"));
  else if (digitalRead(PIN_SW_RUN) == LOW)   Serial.print(F("RIGHT (RUN)"));
  else if (digitalRead(PIN_SW_RESET) == LOW) Serial.print(F("EXTREME RIGHT (RESET LINE WIDTH)"));
  else                                       Serial.print(F("LEFT/OFF (STANDBY)"));
  Serial.print(F(" | Arm(PB12): "));
  Serial.println((digitalRead(PIN_SW_ARM) == LOW) ? F("ARMED") : F("SAFE"));
}

void handleSerial(char* cmdBuf) {
  while (*cmdBuf == ' ') cmdBuf++;
  if (*cmdBuf == '\0') return;
  char  c = cmdBuf[0];
  char* v = cmdBuf + 1;

  if (c == 't' || c == 'T') {
    while (*v == ' ') v++;
    if (*v == '\0') runMotorPolarityTest();
    else { updateThreshold(parseFloatCompact(v)); saveConfig(); printSettings(); }
  }
  else if (c == 'l' || c == 'L') {
    float w = parseFloatCompact(v);
    lineWidthX10 = (uint8_t)constrain((int16_t)(w * 10.0f + 0.5f), 10, 50);
    saveConfig();
    printSettings();
  }
  else if (c == 'f' || c == 'F') { invertSteering = !invertSteering; saveConfig(); printSettings(); }
  else if (c == 'p' || c == 'P') { Kp = parseFloatCompact(v); saveConfig(); printSettings(); }
  else if (c == 'd' || c == 'D') { Kd = parseFloatCompact(v); saveConfig(); printSettings(); }
  else if (c == 'b' || c == 'B') { curveBrake = parseFloatCompact(v); if (curveBrake < 0) curveBrake = 0; saveConfig(); printSettings(); }
  else if (c == 'v' || c == 'V') { baseSpeed = constrain(parseIntCompact(v), 40, 255); saveConfig(); printSettings(); }
  else if (c == 'm' || c == 'M') { maxSpeed  = constrain(parseIntCompact(v), 60, 255); saveConfig(); printSettings(); }
  else if (c == 'x' || c == 'X') {
    int16_t ch = parseIntCompact(v);
    if (ch >= 0 && ch < NUM_SENSORS) {
      sensorEnabled[ch] = !sensorEnabled[ch];
      Serial.print(F("Sensor C")); Serial.print(ch);
      Serial.println(sensorEnabled[ch] ? F(" ENABLED") : F(" DISABLED"));
    }
  }
  else if (c == 'w' || c == 'W') { watchRunning = !watchRunning; Serial.println(watchRunning ? F("[LIVE WATCH ON]") : F("[LIVE WATCH OFF]")); }
  else if (c == 'h' || c == 'H') { serialHalt = true;  streamVolts = false; stopMotors(); Serial.println(F("[HALTED] Send 'g' or toggle Right switch.")); }
  else if (c == 'g' || c == 'G') { serialHalt = false; streamVolts = false; resetPidState(); Serial.println(F("[GO] Ready.")); }
  else if (c == 'i' || c == 'I') { serialHalt = true;  streamVolts = true;  stopMotors(); Serial.println(F("\n[VOLTAGE STREAM - Send 'g' to exit]")); }
  else if (c == '?')             { printSettings(); }
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  analogWriteResolution(8);

  pinMode(MUX_S0, OUTPUT);
  pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(MUX_S3, OUTPUT);
  pinMode(MUX_SIG, INPUT_ANALOG);

  pinMode(PIN_SW_CAL,   INPUT_PULLUP);
  pinMode(PIN_SW_RUN,   INPUT_PULLUP);
  pinMode(PIN_SW_RESET, INPUT_PULLUP);
  pinMode(PIN_SW_ARM,   INPUT_PULLUP);

  pinMode(PIN_LED_RED,   OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  setLed(false, false);

  pinMode(PIN_DRV_SLEEP, OUTPUT);
  stopMotors();

  IWatchdog.begin(300000);
  loadConfig();
  printSettings();
  lastLoopUs = micros();
}

void loop() {
  IWatchdog.reload();

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxIdx > 0) {
        rxBuf[rxIdx] = '\0';
        handleSerial(rxBuf);
        rxIdx = 0;
      }
    } else if (rxIdx < sizeof(rxBuf) - 1) {
      rxBuf[rxIdx++] = c;
    }
  }

  if (streamVolts) {
    stopMotors();
    wasRunning = false;
    if (millis() - lastPrintMs >= 250) {
      lastPrintMs = millis();
      int16_t lOut = 0, rOut = 0;
      computeSteering(lOut, rOut, false);
      setLed(!lineDetected, lineDetected);

      Serial.print(F("["));
      for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        if (!sensorEnabled[i]) Serial.print('x');
        else Serial.print(isBlack[i] ? '#' : '.');
      }
      Serial.print(F("] "));
      for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        if (!sensorEnabled[i]) {
          Serial.print(F("C")); Serial.print(i); Serial.print(F(":IGN "));
        } else {
          float volts = (rawAdc[i] * ADC_REF_VOLTS) / 4095.0f;
          Serial.print(F("C")); Serial.print(i); Serial.print(F(":"));
          Serial.print(volts, 2); Serial.print(F("V "));
        }
      }
      Serial.print(F("| Err:")); Serial.println(error, 2);
    }
    return;
  }

  bool swCal   = (digitalRead(PIN_SW_CAL)   == LOW);
  bool swRun   = (digitalRead(PIN_SW_RUN)   == LOW);
  bool swReset = (digitalRead(PIN_SW_RESET) == LOW);
  bool isArmed = (digitalRead(PIN_SW_ARM)   == LOW);

  if (!swRun || !isArmed) serialHalt = false;

  // ---------------- EXTREME LEFT: CALIBRATE LINE WIDTH ONLY (PA5) ----------------
  if (swCal) {
    stopMotors();
    wasRunning = false;
    calExitMs  = 0;
    resetPidState();

    if (!calActive) {
      calWidthSumX10  = 0;
      calWidthSamples = 0;
      calActive       = true;
      Serial.println(F("\n[EXTREME LEFT: CALIBRATING LINE WIDTH] Sweep sensors across the black line..."));
    }

    uint8_t activeBlack = 0;
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (!sensorEnabled[i]) {
        isBlack[i] = false;
        continue;
      }
      uint16_t v = readMuxMedian3(i);
      isBlack[i] = (v >= adcThreshold);
      if (isBlack[i]) activeBlack++;
    }

    // Account for ignored C8 if the black line spans across both C7 and C9
    uint8_t physicalSpan = activeBlack;
    if (!sensorEnabled[8] && isBlack[7] && isBlack[9]) {
      physicalSpan++;
    }

    if (physicalSpan >= 1 && physicalSpan <= 5) {
      calWidthSumX10 += (uint32_t)physicalSpan * 10UL;
      calWidthSamples++;
    }

    if (millis() - lastBlinkMs >= 150) {
      lastBlinkMs = millis();
      blinkState = !blinkState;
      setLed(false, blinkState);
    }
    safeDelay(5);
    return;
  } else if (calActive) {
    stopMotors();
    if (calExitMs == 0) { calExitMs = millis(); return; }
    if (millis() - calExitMs < 250) return;

    calActive = false;
    calExitMs = 0;
    finishLineWidthCalibration();
    printSettings();
  }

  // ---------------- EXTREME RIGHT: RESET LINE WIDTH ONLY (PA7) ----------------
  if (swReset) {
    stopMotors();
    wasRunning = false;
    resetPidState();

    if (!resetDone) {
      // Resets ONLY lineWidthX10; all PID & speed settings remain untouched
      lineWidthX10 = DEFAULT_LINE_WIDTH_X10;
      saveConfig();
      for (uint8_t k = 0; k < 3; k++) {
        setLed(true, false);  safeDelay(100);
        setLed(false, false); safeDelay(100);
      }
      resetDone = true;
      Serial.println(F("[EXTREME RIGHT: RESET] Line Width reset to 2.0 sensors (PID & Speed unchanged)."));
      printSettings();
    }
    setLed(true, false);
    safeDelay(20);
    return;
  } else {
    resetDone = false;
  }

  // ---------------- RIGHT: RUN MODE (PA6) ----------------
  if (swRun) {
    if (!isArmed || serialHalt) {
      stopMotors();
      wasRunning = false;
      setLed(false, true);
      resetPidState();
      safeDelay(15);
      return;
    }

    if (!wasRunning) {
      wasRunning = true;
      lastLoopUs = micros();
      resetPidState();
    }

    uint32_t nowUs = micros();
    if (nowUs - lastLoopUs < LOOP_PERIOD_US) return;
    lastLoopUs = nowUs;

    setLed(true, false);
    int16_t leftCmd = 0, rightCmd = 0;
    computeSteering(leftCmd, rightCmd, true);
    setMotors(leftCmd, rightCmd);

    if (watchRunning && (millis() - lastPrintMs >= 180)) {
      lastPrintMs = millis();
      Serial.print(F("RUN ["));
      for (uint8_t i = 0; i < NUM_SENSORS; i++) {
        if (!sensorEnabled[i]) Serial.print('x');
        else Serial.print(isBlack[i] ? '#' : '.');
      }
      Serial.print(F("] Err:")); Serial.print(error, 2);
      Serial.print(F(" | L:")); Serial.print(lastLeftPWM);
      Serial.print(F(" R:"));   Serial.println(lastRightPWM);
    }
    return;
  }

  // ---------------- LEFT / OFF: IDLE STANDBY ----------------
  stopMotors();
  wasRunning = false;
  setLed(false, false);
  resetPidState();
  safeDelay(20);
}