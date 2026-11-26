const uint8_t NUM_LEDS = 22;
const uint8_t TOUCH_PIN = PB14;

// Clockwise pin order starting at Top Center Dip (index 0)
const uint8_t ledPins[NUM_LEDS] = {
  PA0,  PA1,  PA2,  PA3,  PA4,  PA5,  PA6,  PA7,  PA8,  PA11, PA12,
  PB0,  PB1,  PB5,  PB6,  PB7,  PB8,  PB9,  PB10, PB11, PB12, PB13
};

// Physical board row height of each LED (6 = bottom tip, 27 = top peaks)
const uint8_t ledRow[NUM_LEDS] = {
  23, 25, 27, 27, 25, 22, 19, 16, 14, 11, 9,
  6,  9,  11, 14, 16, 19, 22, 25, 27, 27, 25
};

// Symmetric horizontal distance from center axis (0 = center, 5 = widest sides)
const uint8_t widthGroup[NUM_LEDS] = {
  0, 1, 2, 3, 4, 5, 4, 3, 2, 2, 1,
  0, 1, 2, 2, 3, 4, 5, 4, 3, 2, 1
};

// LED indices forming the letter 'J' (Triple-Click Mode)
const uint8_t J_PATH[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14 };
const uint8_t J_LEN = sizeof(J_PATH);

// Brightness buffer: 0 (OFF) to 50 (MAX)
uint8_t brightness[NUM_LEDS] = {0};

// Software PWM settings (50 steps * 200 us = 10 ms -> 100 Hz flicker-free)
const uint8_t PWM_MAX = 50;
const unsigned long PWM_TICK_US = 200;
unsigned long lastPwmMicros = 0;
uint8_t pwmStep = 0;

// Operating Modes
enum OperatingMode {
  MODE_NORMAL_PATTERNS,
  MODE_HOLD_HEARTBEAT,
  MODE_LOCKED_HEARTBEAT,
  MODE_LOCKED_J_HEARTBEAT
};

OperatingMode currentMode = MODE_NORMAL_PATTERNS;

// Active-High Touch Sensor Timing (HIGH = Hand on sensor, LOW = Untouched)
const unsigned long DEBOUNCE_MS = 20;
const unsigned long HOLD_THRESHOLD_MS = 280;
const unsigned long MULTI_CLICK_WINDOW_MS = 500;

bool lastRawTouch = LOW;
bool stableTouch = LOW;
unsigned long lastDebounceMs = 0;

bool isTouched = false;
unsigned long touchStartMs = 0;
uint8_t clickCount = 0;
unsigned long lastTapReleaseMs = 0;
bool ignoreNextRelease = false;

// 10 Running Patterns (9 seconds each)
const uint8_t TOTAL_PATTERNS = 10;
const unsigned long PATTERN_DURATION_MS = 9000;
uint8_t currentPattern = 0;
unsigned long patternStartMs = 0;
unsigned long heartbeatStartMs = 0;
unsigned long jHeartbeatStartMs = 0;

// Lightweight PRNG for sparkle mode
uint16_t lfsr = 0xACE1u;
uint8_t nextRandLed() {
  uint16_t bit = ((lfsr >> 0) ^ (lfsr >> 2) ^ (lfsr >> 3) ^ (lfsr >> 5)) & 1u;
  lfsr = (lfsr >> 1) | (bit << 15);
  return lfsr % NUM_LEDS;
}

void setAll(uint8_t val) {
  for (uint8_t i = 0; i < NUM_LEDS; i++) {
    brightness[i] = val;
  }
}

// ============================================================================
// Heartbeat Brightness Curve (2 quick "lub-dub" blinks + 1 slow fade blink)
// ============================================================================
uint8_t getHeartbeatLevel(unsigned long elapsedMs) {
  unsigned long t = elapsedMs % 1650;

  if (t < 100) {
    return PWM_MAX;                          // 1st quick blink ("Lub")
  } else if (t < 220) {
    return 0;                                // Short pause
  } else if (t < 340) {
    return PWM_MAX;                          // 2nd quick blink ("Dub")
  } else if (t < 500) {
    return 0;                                // Pause before slow blink
  } else if (t < 850) {
    return map(t, 500, 850, 0, PWM_MAX);     // 3rd slow blink: smooth rise
  } else if (t < 1250) {
    return map(t, 850, 1250, PWM_MAX, 0);    // 3rd slow blink: smooth fade out
  } else {
    return 0;                                // Rest pause
  }
}

// Full-Heart Heartbeat Mode (Hold or Double-Click)
void runHeartbeat(unsigned long elapsedMs) {
  setAll(getHeartbeatLevel(elapsedMs));
}

// Letter 'J' Heartbeat Mode (Triple-Click from Normal Mode or Heart Mode)
void runJHeartbeat(unsigned long elapsedMs) {
  uint8_t level = getHeartbeatLevel(elapsedMs);
  setAll(0);
  for (uint8_t k = 0; k < J_LEN; k++) {
    brightness[J_PATH[k]] = level;
  }
}

// ============================================================================
// 10 Normal Running Patterns (9 seconds each)
// ============================================================================
void runClockwiseChase(unsigned long elapsedMs) {
  uint8_t head = (elapsedMs / 55) % NUM_LEDS;
  for (uint8_t i = 0; i < NUM_LEDS; i++) {
    uint8_t dist = (head + NUM_LEDS - i) % NUM_LEDS;
    if (dist == 0)      brightness[i] = PWM_MAX;
    else if (dist == 1) brightness[i] = 32;
    else if (dist == 2) brightness[i] = 16;
    else if (dist == 3) brightness[i] = 6;
    else                brightness[i] = 0;
  }
}

void runFillAndDrain(unsigned long elapsedMs) {
  uint16_t cycle = elapsedMs % 1500;
  uint8_t level = (cycle < 750)
                  ? map(cycle, 0, 750, 5, 28)
                  : map(cycle, 750, 1500, 28, 5);

  for (uint8_t i = 0; i < NUM_LEDS; i++) {
    brightness[i] = (ledRow[i] <= level) ? PWM_MAX : 0;
  }
}

void runDualChasers(unsigned long elapsedMs) {
  uint8_t phase = (elapsedMs / 65) % 22;
  uint8_t pos = (phase <= 11) ? phase : (22 - phase);

  setAll(0);
  brightness[pos] = PWM_MAX;
  if (pos > 0 && pos < 11) {
    brightness[NUM_LEDS - pos] = PWM_MAX;
  }
}

void runLeftRightFade(unsigned long elapsedMs) {
  uint16_t cycle = elapsedMs % 1125;
  uint8_t rightVal = (cycle < 562)
                     ? map(cycle, 0, 562, 0, PWM_MAX)
                     : map(cycle, 562, 1125, PWM_MAX, 0);
  uint8_t leftVal = PWM_MAX - rightVal;

  brightness[0] = PWM_MAX / 2;
  brightness[11] = PWM_MAX / 2;
  for (uint8_t i = 1; i <= 10; i++) {
    brightness[i] = rightVal;
    brightness[NUM_LEDS - i] = leftVal;
  }
}

void runOutwardRipple(unsigned long elapsedMs) {
  uint8_t wave = (elapsedMs / 95) % 6;
  for (uint8_t i = 0; i < NUM_LEDS; i++) {
    if (widthGroup[i] == wave) brightness[i] = PWM_MAX;
    else if (abs((int)widthGroup[i] - (int)wave) == 1) brightness[i] = 14;
    else brightness[i] = 0;
  }
}

void runTopToBottomWave(unsigned long elapsedMs) {
  uint8_t step = (elapsedMs / 75) % 12;
  for (uint8_t i = 0; i < NUM_LEDS; i++) {
    uint8_t tierFromTop = (i <= 11) ? i : (22 - i);
    if (tierFromTop == step) brightness[i] = PWM_MAX;
    else if (abs((int)tierFromTop - (int)step) == 1) brightness[i] = 15;
    else brightness[i] = 0;
  }
}

void runAlternatingMarquee(unsigned long elapsedMs) {
  bool flip = ((elapsedMs / 225) % 2) == 0;
  for (uint8_t i = 0; i < NUM_LEDS; i++) {
    bool isEven = (i % 2) == 0;
    brightness[i] = (isEven == flip) ? PWM_MAX : 4;
  }
}

void runBreathingGlow(unsigned long elapsedMs) {
  uint16_t cycle = elapsedMs % 1800;
  uint8_t glow = (cycle < 900)
                 ? map(cycle, 0, 900, 2, PWM_MAX)
                 : map(cycle, 900, 1800, PWM_MAX, 2);
  setAll(glow);
}

void runSparkle(unsigned long elapsedMs) {
  static unsigned long lastTickMs = 0;
  if (elapsedMs < lastTickMs) lastTickMs = 0;

  if (elapsedMs - lastTickMs >= 45) {
    lastTickMs = elapsedMs;
    for (uint8_t i = 0; i < NUM_LEDS; i++) {
      if (brightness[i] > 4) brightness[i] -= 4;
      else brightness[i] = 0;
    }
    brightness[nextRandLed()] = PWM_MAX;
    brightness[nextRandLed()] = PWM_MAX;
  }
}

void runSymmetricRiseFill(unsigned long elapsedMs) {
  uint16_t cycle = elapsedMs % 1800;
  setAll(0);

  if (cycle < 1600) {
    uint8_t maxStep = cycle / 110;
    if (maxStep > 11) maxStep = 11;

    for (uint8_t s = 0; s <= maxStep; s++) {
      uint8_t val = (s == maxStep && cycle < 1300) ? PWM_MAX : 36;
      if (s == 0) {
        brightness[11] = val;
      } else if (s < 11) {
        brightness[11 - s] = val;
        brightness[11 + s] = val;
      } else {
        brightness[0] = val;
      }
    }
  }
}

// ============================================================================
// Touch State Machine
// - Hold (> 280 ms) in Normal Mode -> Hold Heart Mode
// - Double-Click in Normal Mode -> Lock Heart Mode
// - Triple-Click in Normal Mode OR Heart Mode -> Lock 'J' Heartbeat Mode
// - Single-Click in Heart Mode or 'J' Mode -> Disengage to Normal Mode
// ============================================================================
void handleTouch(unsigned long nowMs) {
  bool rawTouch = digitalRead(TOUCH_PIN);

  if (rawTouch != lastRawTouch) {
    lastDebounceMs = nowMs;
    lastRawTouch = rawTouch;
  }

  if ((nowMs - lastDebounceMs) >= DEBOUNCE_MS) {
    if (rawTouch != stableTouch) {
      stableTouch = rawTouch;

      if (stableTouch == HIGH) {
        // Hand placed on sensor
        isTouched = true;
        touchStartMs = nowMs;

        // 3rd click within window (from Normal Mode OR Locked Heart Mode) -> Lock 'J' Mode
        if ((currentMode == MODE_NORMAL_PATTERNS || currentMode == MODE_LOCKED_HEARTBEAT) &&
            clickCount == 2 && (nowMs - lastTapReleaseMs <= MULTI_CLICK_WINDOW_MS)) {
          clickCount = 0;
          currentMode = MODE_LOCKED_J_HEARTBEAT;
          jHeartbeatStartMs = nowMs;
          ignoreNextRelease = true;
        }
      } else {
        // Hand lifted off sensor
        isTouched = false;

        if (ignoreNextRelease) {
          ignoreNextRelease = false;
        } else if (currentMode == MODE_HOLD_HEARTBEAT) {
          currentMode = MODE_NORMAL_PATTERNS;
          clickCount = 0;
          patternStartMs = nowMs;
        } else if (currentMode == MODE_LOCKED_J_HEARTBEAT) {
          // Single click in 'J' Mode -> immediately disengage to Normal Mode
          currentMode = MODE_NORMAL_PATTERNS;
          clickCount = 0;
          patternStartMs = nowMs;
        } else if (currentMode == MODE_NORMAL_PATTERNS || currentMode == MODE_LOCKED_HEARTBEAT) {
          // Record click and wait up to MULTI_CLICK_WINDOW_MS for additional clicks
          if (clickCount > 0 && (nowMs - lastTapReleaseMs > MULTI_CLICK_WINDOW_MS)) {
            clickCount = 0;
          }
          clickCount++;
          lastTapReleaseMs = nowMs;
        }
      }
    }
  }

  // Keep hand on sensor (> 280 ms) -> switch to Hold Heartbeat mode
  if (isTouched && currentMode == MODE_NORMAL_PATTERNS && clickCount == 0) {
    if (nowMs - touchStartMs >= HOLD_THRESHOLD_MS) {
      currentMode = MODE_HOLD_HEARTBEAT;
      heartbeatStartMs = nowMs;
    }
  }

  // Resolve pending clicks once the multi-click wait window expires
  if (!isTouched && clickCount > 0 && (nowMs - lastTapReleaseMs > MULTI_CLICK_WINDOW_MS)) {
    if (currentMode == MODE_NORMAL_PATTERNS) {
      if (clickCount == 2) {
        currentMode = MODE_LOCKED_HEARTBEAT;
        heartbeatStartMs = nowMs;
      }
    } else if (currentMode == MODE_LOCKED_HEARTBEAT) {
      if (clickCount == 1) {
        // Single click in Heart Mode -> disengage back to Normal Mode
        currentMode = MODE_NORMAL_PATTERNS;
        patternStartMs = nowMs;
      }
    }
    clickCount = 0;
  }
}

// ============================================================================
// Software PWM Output Driver
// ============================================================================
void refreshPwm() {
  unsigned long nowUs = micros();
  if (nowUs - lastPwmMicros >= PWM_TICK_US) {
    lastPwmMicros = nowUs;
    pwmStep++;
    if (pwmStep >= PWM_MAX) {
      pwmStep = 0;
    }

    for (uint8_t i = 0; i < NUM_LEDS; i++) {
      digitalWrite(ledPins[i], (brightness[i] > pwmStep) ? HIGH : LOW);
    }
  }
}

void setup() {
  for (uint8_t i = 0; i < NUM_LEDS; i++) {
    pinMode(ledPins[i], OUTPUT);
    digitalWrite(ledPins[i], LOW);
  }

  pinMode(TOUCH_PIN, INPUT_PULLDOWN);
  patternStartMs = millis();
}

void loop() {
  unsigned long nowMs = millis();

  handleTouch(nowMs);

  if (currentMode == MODE_HOLD_HEARTBEAT || currentMode == MODE_LOCKED_HEARTBEAT) {
    runHeartbeat(nowMs - heartbeatStartMs);
  } else if (currentMode == MODE_LOCKED_J_HEARTBEAT) {
    runJHeartbeat(nowMs - jHeartbeatStartMs);
  } else {
    if (nowMs - patternStartMs >= PATTERN_DURATION_MS) {
      patternStartMs = nowMs;
      currentPattern = (currentPattern + 1) % TOTAL_PATTERNS;
    }

    unsigned long elapsed = nowMs - patternStartMs;
    switch (currentPattern) {
      case 0: runClockwiseChase(elapsed);     break;
      case 1: runFillAndDrain(elapsed);       break;
      case 2: runDualChasers(elapsed);        break;
      case 3: runLeftRightFade(elapsed);      break;
      case 4: runOutwardRipple(elapsed);      break;
      case 5: runTopToBottomWave(elapsed);    break;
      case 6: runAlternatingMarquee(elapsed); break;
      case 7: runBreathingGlow(elapsed);      break;
      case 8: runSparkle(elapsed);            break;
      case 9: runSymmetricRiseFill(elapsed);  break;
    }
  }

  refreshPwm();
}