#include <Wire.h>
#include <RTClib.h>
#include <TM1637Display.h>
#include <FastLED.h>

// ---- Controls ----
// Joystick X (editing)     : switch between the two fields being edited (hour/minute, timer min/sec)
// Joystick X (not editing) : adjust display + LED brightness together
// Joystick Y (any screen)  : switch screen  Clock -> Stopwatch -> Timer -> Temperature -> ...
// Rotary encoder (editing) : adjust hour/minute/timer value
// Encoder click   : Clock: enter/advance time-set. Stopwatch: start/pause/resume. Timer: set/start/pause/resume, ack alarm.
// Joystick switch click     : reset (stopwatch/timer), only allowed while paused/idle.
// Joystick switch long-press: toggle LED status animations on/off (any screen).
// Button feedback: short beep on any click (encoder or joystick switch), lower beep on long-press.
// Timer done: speaker beeps in sync with the flashing display until acknowledged (encoder click).
//
// ---- Timer: Duration vs Clock-time ----
// From idle, click enters a Duration/Clock picker (encoder rotates to choose, shown as
// "dUr " or "CLoC" on the display), then click confirms:
//   Duration : set minutes then seconds (as before) -> counts down from that duration.
//   Clock    : set target hour then minute -> counts down to the next occurrence of that
//              time (today, or tomorrow if it's already passed today).
// Both converge on the same TMR_RUNNING/PAUSED/DONE behavior once started. The countdown
// shows MM:SS under ~100 minutes remaining, HH:MM above that (a clock-time alarm can be
// scheduled up to ~24h out, which MM:SS can't represent).
//
// ---- Restart resilience ----
// While the Stopwatch or Timer is actively RUNNING, its state is mirrored into the
// DS3231's Alarm1 (Timer target time) / Alarm2 (Stopwatch start-time anchor). Those
// registers live on the RTC's own battery backup, so if the Arduino resets or loses
// power mid-run, on boot we read them back and resume counting from real wall-clock
// time instead of snapping to zero. Pausing disarms the alarm, so a reset while
// paused still resets to idle (same as before) — only the running state persists.
// Alarm2 has no seconds field, so a resumed Stopwatch may be off by up to ~1 minute.

// ---- Pin definitions ----
#define CLK_PIN     5   // TM1637 clock
#define DIO_PIN     6   // TM1637 data
#define JOY_VRX     A0
#define JOY_VRY     A1
#define JOY_SW      4   // joystick push button
#define ENC_CLK     3   // rotary encoder A (PORTD pin, PCINT19)
#define ENC_DT      7   // rotary encoder B (PORTD pin, PCINT23)
#define ENC_SW      A2  // rotary encoder push button
#define LED_PIN     2   // pre-wired, do not move
#define NUM_LEDS    3
#define SPEAKER_PIN 9   // speaker/buzzer, through a ~100ohm series resistor to GND

RTC_DS3231 rtc;
TM1637Display display(CLK_PIN, DIO_PIN);
CRGB leds[NUM_LEDS];

const int JOY_LOW  = 300;
const int JOY_HIGH = 700;

// ---- Screens ----
enum Screen { SCR_CLOCK, SCR_STOPWATCH, SCR_TIMER, SCR_TEMP };
const int NUM_SCREENS = 4;
Screen screen = SCR_CLOCK;

unsigned long lastScreenMove = 0;
const unsigned long screenRepeatDelay = 350;

// ---- Clock state ----
enum ClockMode { CLK_RUN, CLK_SET_HOUR, CLK_SET_MINUTE };
ClockMode clockMode = CLK_RUN;
int setHour = 0;
int setMinute = 0;

// ---- Stopwatch state ----
enum StopwatchMode { SW_IDLE, SW_RUNNING, SW_PAUSED };
StopwatchMode swMode = SW_IDLE;
unsigned long swElapsedMs = 0;
unsigned long swStartMillis = 0;

// ---- Timer state ----
enum TimerMode {
  TMR_IDLE, TMR_CHOOSE_MODE,
  TMR_SET_MIN, TMR_SET_SEC,               // duration entry
  TMR_SET_ALARM_HOUR, TMR_SET_ALARM_MIN,  // clock-time entry
  TMR_RUNNING, TMR_PAUSED, TMR_DONE
};
TimerMode timerMode = TMR_IDLE;

enum TimerSetType { TMR_TYPE_DURATION, TMR_TYPE_CLOCK };
TimerSetType timerSetType = TMR_TYPE_DURATION;

int timerSetMin = 5;
int timerSetSec = 0;
int alarmHour = 0;
int alarmMinute = 0;
long timerRemainingMs = 0;
long timerTotalMs = 0;  // original duration, for the LED progress bar — doesn't shrink like timerRemainingMs
unsigned long timerLastMillis = 0;

// Below this, the countdown shows MM:SS (as before); at/above it shows HH:MM,
// since a clock-time alarm can be scheduled up to ~24h out and MM:SS can't
// represent that. Also the cap for the plain duration-entry fields.
const long MAX_DURATION_SEC = 99L * 60 + 59;

// Dedicated blink state for the Timer alarm beep — kept separate from the
// shared lastBlink/colonOn used by other screens' blinking, since the alarm
// must keep beeping every loop regardless of which screen is on-screen, and
// sharing a timer would make it fight with whatever else is blinking there.
unsigned long lastAlarmBeep = 0;
bool alarmBeepOn = false;
const unsigned long alarmBeepInterval = 200;

unsigned long lastBlink = 0;
bool colonOn = true;

// ---- Brightness control ----
int brightness = 5;              // 0 (dim) to 7 (brightest)
unsigned long lastBrightnessMove = 0;
const unsigned long brightnessRepeatDelay = 200;

// ---- Field-switch control (joystick X while editing) ----
unsigned long lastFieldMove = 0;
const unsigned long fieldRepeatDelay = 250;

// ---- Button state / debounce ----
struct ButtonTracker {
  bool flickerState = HIGH;
  bool buttonState  = HIGH;
  unsigned long lastDebounceTime = 0;
  unsigned long buttonDownTime = 0;
  bool longPressFired = false;
};
ButtonTracker encBtn;
ButtonTracker joyBtn;
const unsigned long debounceDelay = 10;
const unsigned long longPressThreshold = 700;

enum ButtonEvent { BTN_NONE, BTN_CLICK, BTN_LONG };

// ---- LED animation timing ----
unsigned long lastLedUpdate = 0;
const unsigned long ledUpdateInterval = 10;
bool ledsEnabled = true;

// ---- Rotary encoder (pin-change interrupts, full quadrature decode) ----
// D2 is taken by the LEDs, and Arduino's attachInterrupt() only supports D2/D3.
// So instead we use the AVR's pin-change interrupts directly, which work on
// almost any pin (D0-D7 share PCINT2/PORTD) — lets us keep true 4x quadrature
// decoding (robust against contact bounce) without needing D2 or D3 together.
// Table indexed by (prevState<<2 | curState); invalid/bounce transitions decode to 0.
const int8_t ENC_TABLE[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
volatile uint8_t encPrevState = 0;
volatile int8_t  encAccum = 0;
volatile int      encoderDelta = 0;  // whole detents accumulated since last read

void encoderUpdate() {
  uint8_t curState = (digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT);
  uint8_t idx = (encPrevState << 2) | curState;
  encAccum += ENC_TABLE[idx];
  if (encAccum >= 4)      { encoderDelta++; encAccum = 0; }
  else if (encAccum <= -4) { encoderDelta--; encAccum = 0; }
  encPrevState = curState;
}

ISR(PCINT2_vect) {
  encoderUpdate();
}

int readEncoderDelta() {
  noInterrupts();
  int d = encoderDelta;
  encoderDelta = 0;
  interrupts();
  return d;
}

// ---- LED brightness (follows the same 0-7 slider as the display) ----
uint8_t ledBrightnessFor(int b) {
  return map(b, 0, 7, 0, 255);
}

// ---- 7-segment letter glyphs, for the Timer's Duration/Clock mode picker ----
// Bit layout matches TM1637Display::setSegments(): bit0=A .. bit6=G.
// Named GLYPH_* (not SEG_*) since TM1637Display.h already #defines SEG_A..SEG_G
// as individual segment bit masks, and SEG_C in particular collides with ours.
const uint8_t GLYPH_d = 0x5E;  // lowercase d
const uint8_t GLYPH_U = 0x3E;  // uppercase U
const uint8_t GLYPH_r = 0x50;  // lowercase r
const uint8_t GLYPH_C = 0x39;  // uppercase C
const uint8_t GLYPH_L = 0x38;  // uppercase L
const uint8_t GLYPH_o = 0x5C;  // lowercase o
const uint8_t GLYPH_DEGREE = 0x63;  // ° — segments A+B+F+G, an enclosed square at the digit's top
const uint8_t GLYPH_BLANK = 0x00;

// ---- DS3231 alarm registers used as restart-surviving state ----
const uint8_t DS3231_ADDR     = 0x68;
const uint8_t DS3231_CTRL_REG = 0x0E;  // bit0 = A1IE, bit1 = A2IE

bool alarmEnabled(uint8_t alarmNum) {
  Wire.beginTransmission(DS3231_ADDR);
  Wire.write(DS3231_CTRL_REG);
  if (Wire.endTransmission() != 0) return false;
  Wire.requestFrom(DS3231_ADDR, (uint8_t)1);
  if (Wire.available() < 1) return false;
  uint8_t ctrl = Wire.read();
  return ctrl & (alarmNum == 1 ? 0x01 : 0x02);
}

void armTimerAlarm(long remainingMs) {
  if (remainingMs < 0) remainingMs = 0;
  DateTime target = rtc.now() + TimeSpan(remainingMs / 1000);
  rtc.setAlarm1(target, DS3231_A1_Hour);  // matches hour:min:sec, ignores date
}

void disarmTimerAlarm() {
  rtc.disableAlarm(1);
  rtc.clearAlarm(1);
}

void armStopwatchAlarm(unsigned long elapsedMs) {
  DateTime virtualStart = rtc.now() - TimeSpan((long)(elapsedMs / 1000));
  rtc.setAlarm2(virtualStart, DS3231_A2_Minute);  // matches hour:min only (no seconds field)
}

void disarmStopwatchAlarm() {
  rtc.disableAlarm(2);
  rtc.clearAlarm(2);
}

void setup() {
  Serial.begin(9600);
  pinMode(SPEAKER_PIN, OUTPUT);
  pinMode(JOY_SW, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  encPrevState = (digitalRead(ENC_CLK) << 1) | digitalRead(ENC_DT);
  PCICR  |= (1 << PCIE2);                      // enable pin-change interrupts on PORTD (D0-D7)
  PCMSK2 |= (1 << PCINT19) | (1 << PCINT23);   // watch D3 (ENC_CLK) and D7 (ENC_DT) specifically
  display.setBrightness(brightness);

  FastLED.addLeds<NEOPIXEL, LED_PIN>(leds, NUM_LEDS);
  FastLED.setBrightness(ledBrightnessFor(brightness));
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  FastLED.show();

  if (!rtc.begin()) {
    Serial.println("Couldn't find RTC!");
    while (1) delay(10);
  }
  if (rtc.lostPower()) {
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  }

  // Resume Timer from Alarm1 if it was actively running when we last reset/lost power.
  // The DS3231 evaluates alarm matches continuously off its own battery, independent of
  // the Arduino, so alarmFired() tells us definitively whether the target has already
  // been reached (even if it happened while we were completely powered off) — no need
  // to guess from elapsed time alone, which would break for clock-time alarms scheduled
  // many hours out.
  if (alarmEnabled(1)) {
    if (rtc.alarmFired(1)) {
      timerMode = TMR_DONE;
      timerRemainingMs = 0;
      disarmTimerAlarm();
      screen = SCR_TIMER;  // it already expired while we were off — show it immediately
    } else {
      DateTime a1 = rtc.getAlarm1();
      DateTime now = rtc.now();
      long nowSec = (long)now.hour() * 3600 + now.minute() * 60 + now.second();
      long targetSec = (long)a1.hour() * 3600 + a1.minute() * 60 + a1.second();
      long remainSec = targetSec - nowSec;
      if (remainSec < 0) remainSec += 86400;

      timerRemainingMs = remainSec * 1000L;
      timerTotalMs = timerRemainingMs;  // original total is unrecoverable; treat "now" as the start
      timerLastMillis = millis();
      timerMode = TMR_RUNNING;
    }
  }

  // Resume Stopwatch from Alarm2 if it was actively running when we last reset/lost power.
  if (alarmEnabled(2)) {
    DateTime a2 = rtc.getAlarm2();
    DateTime now = rtc.now();
    long nowSec = (long)now.hour() * 3600 + now.minute() * 60 + now.second();
    long startSec = (long)a2.hour() * 3600 + a2.minute() * 60;  // Alarm2 has no seconds field
    long elapsedSec = nowSec - startSec;
    if (elapsedSec < 0) elapsedSec += 86400;

    swElapsedMs = (unsigned long)elapsedSec * 1000UL;
    swStartMillis = millis();
    swMode = SW_RUNNING;
  }
}

void loop() {
  ButtonEvent encEvt = readButtonEvent(encBtn, ENC_SW);
  ButtonEvent joyEvt = readButtonEvent(joyBtn, JOY_SW);

  // Frequency (1500 vs 800 Hz) only matters on a passive buzzer/speaker — an active
  // buzzer has its own fixed pitch and ignores it, so these are kept clearly apart by
  // duration too (short tick vs a distinctly longer buzz), audible on either type.
  if (encEvt == BTN_CLICK || joyEvt == BTN_CLICK) tone(SPEAKER_PIN, 1500, 30);
  if (joyEvt == BTN_LONG) {
    ledsEnabled = !ledsEnabled;
    tone(SPEAKER_PIN, 800, 150);
  }

  checkJoystickX();   // brightness, or field-switch while editing
  checkScreenSwitch();
  updateTimerAlarm(encEvt);  // expiry + beep run regardless of which screen is active

  switch (screen) {
    case SCR_CLOCK:     updateClock(encEvt);            break;
    case SCR_STOPWATCH: updateStopwatch(encEvt, joyEvt); break;
    case SCR_TIMER:     updateTimer(encEvt, joyEvt);     break;
    case SCR_TEMP:      updateTemp();                   break;
  }

  updateLeds();
}

// ---------------- EDIT-MODE DETECTION ----------------
bool isEditingValue() {
  if (screen == SCR_CLOCK && (clockMode == CLK_SET_HOUR || clockMode == CLK_SET_MINUTE)) return true;
  if (screen == SCR_TIMER && (timerMode == TMR_SET_MIN || timerMode == TMR_SET_SEC ||
                              timerMode == TMR_SET_ALARM_HOUR || timerMode == TMR_SET_ALARM_MIN)) return true;
  return false;
}

// ---------------- SCREEN SWITCH ----------------
void checkScreenSwitch() {
  int yVal = analogRead(JOY_VRY);
  if (millis() - lastScreenMove > screenRepeatDelay) {
    if (yVal > JOY_HIGH) {
      screen = (Screen)((screen + 1) % NUM_SCREENS);
      lastScreenMove = millis();
    } else if (yVal < JOY_LOW) {
      screen = (Screen)((screen + NUM_SCREENS - 1) % NUM_SCREENS);
      lastScreenMove = millis();
    }
  }
}

// ---------------- JOYSTICK X: BRIGHTNESS, OR FIELD SWITCH WHILE EDITING ----------------
void checkJoystickX() {
  if (isEditingValue()) {
    checkFieldSwitch();
  } else {
    checkBrightnessAdjust();
  }
}

void checkBrightnessAdjust() {
  int xVal = analogRead(JOY_VRX);

  if (millis() - lastBrightnessMove > brightnessRepeatDelay) {
    if (xVal > JOY_HIGH && brightness < 7) {
      brightness++;
      display.setBrightness(brightness);
      FastLED.setBrightness(ledBrightnessFor(brightness));
      lastBrightnessMove = millis();
    } else if (xVal < JOY_LOW && brightness > 0) {
      brightness--;
      display.setBrightness(brightness);
      FastLED.setBrightness(ledBrightnessFor(brightness));
      lastBrightnessMove = millis();
    }
  }
}

void checkFieldSwitch() {
  int xVal = analogRead(JOY_VRX);

  if (millis() - lastFieldMove > fieldRepeatDelay) {
    if (xVal > JOY_HIGH) {
      if (screen == SCR_CLOCK) clockMode = CLK_SET_MINUTE;
      else if (screen == SCR_TIMER) {
        if (timerMode == TMR_SET_MIN || timerMode == TMR_SET_SEC) timerMode = TMR_SET_SEC;
        else if (timerMode == TMR_SET_ALARM_HOUR || timerMode == TMR_SET_ALARM_MIN) timerMode = TMR_SET_ALARM_MIN;
      }
      lastFieldMove = millis();
    } else if (xVal < JOY_LOW) {
      if (screen == SCR_CLOCK) clockMode = CLK_SET_HOUR;
      else if (screen == SCR_TIMER) {
        if (timerMode == TMR_SET_MIN || timerMode == TMR_SET_SEC) timerMode = TMR_SET_MIN;
        else if (timerMode == TMR_SET_ALARM_HOUR || timerMode == TMR_SET_ALARM_MIN) timerMode = TMR_SET_ALARM_HOUR;
      }
      lastFieldMove = millis();
    }
  }
}

// ================= CLOCK =================
void updateClock(ButtonEvent evt) {
  bool clicked = (evt == BTN_CLICK);
  switch (clockMode) {
    case CLK_RUN:        clockRunMode(clicked);       break;
    case CLK_SET_HOUR:   clockSetHourMode(clicked);   break;
    case CLK_SET_MINUTE: clockSetMinuteMode(clicked); break;
  }
}

void clockRunMode(bool clicked) {
  DateTime now = rtc.now();

  if (millis() - lastBlink >= 500) {
    lastBlink = millis();
    colonOn = !colonOn;
  }

  int timeValue = now.hour() * 100 + now.minute();
  uint8_t colonMask = colonOn ? 0b01000000 : 0;
  display.showNumberDecEx(timeValue, colonMask, true);

  if (clicked) {
    setHour = now.hour();
    setMinute = now.minute();
    clockMode = CLK_SET_HOUR;
  }
}

void clockSetHourMode(bool clicked) {
  int delta = readEncoderDelta();
  if (delta != 0) setHour = ((setHour + delta) % 24 + 24) % 24;

  if (millis() - lastBlink >= 300) {
    lastBlink = millis();
    colonOn = !colonOn;
  }

  if (colonOn) {
    uint8_t segs[2] = {0, 0};
    display.showNumberDec(setHour, true, 2, 0);
    display.setSegments(segs, 2, 2);
  } else {
    display.clear();
  }

  if (clicked) clockMode = CLK_SET_MINUTE;
}

void clockSetMinuteMode(bool clicked) {
  int delta = readEncoderDelta();
  if (delta != 0) setMinute = ((setMinute + delta) % 60 + 60) % 60;

  if (millis() - lastBlink >= 300) {
    lastBlink = millis();
    colonOn = !colonOn;
  }

  if (colonOn) {
    uint8_t segs[2] = {0, 0};
    display.setSegments(segs, 2, 0);
    display.showNumberDec(setMinute, true, 2, 2);
  } else {
    display.clear();
  }

  if (clicked) {
    DateTime now = rtc.now();
    rtc.adjust(DateTime(now.year(), now.month(), now.day(), setHour, setMinute, 0));
    clockMode = CLK_RUN;
  }
}

// ================= STOPWATCH =================
void updateStopwatch(ButtonEvent evt, ButtonEvent joyEvt) {
  if (evt == BTN_CLICK) {
    if (swMode == SW_IDLE) {
      swMode = SW_RUNNING;
      swStartMillis = millis();
      swElapsedMs = 0;
      armStopwatchAlarm(swElapsedMs);
    } else if (swMode == SW_RUNNING) {
      swElapsedMs += millis() - swStartMillis;
      swMode = SW_PAUSED;
      disarmStopwatchAlarm();
    } else { // SW_PAUSED
      swStartMillis = millis();
      swMode = SW_RUNNING;
      armStopwatchAlarm(swElapsedMs);
    }
  }

  if (joyEvt == BTN_CLICK) {
    if (swMode == SW_PAUSED || swMode == SW_IDLE) {
      swMode = SW_IDLE;
      swElapsedMs = 0;
      disarmStopwatchAlarm();
    }
  }

  unsigned long elapsed = swElapsedMs + (swMode == SW_RUNNING ? millis() - swStartMillis : 0);
  const unsigned long maxElapsed = 99UL * 60000UL + 59000UL; // cap display at 99:59
  if (elapsed > maxElapsed) elapsed = maxElapsed;

  int mm = elapsed / 60000;
  int ss = (elapsed / 1000) % 60;

  uint8_t colonMask;
  if (swMode == SW_RUNNING) {
    colonMask = 0b01000000;
  } else if (swMode == SW_PAUSED) {
    if (millis() - lastBlink >= 300) { lastBlink = millis(); colonOn = !colonOn; }
    colonMask = colonOn ? 0b01000000 : 0;
  } else {
    colonMask = 0;
  }

  display.showNumberDecEx(mm * 100 + ss, colonMask, true);
}

// ---------------- TIMER ALARM: runs every loop, independent of the active screen ----------------
// Expiry detection and the alarm beep used to live entirely inside updateTimer(), which
// only ran while the Timer screen itself was on-screen — so switching to the Clock screen
// while a countdown (or clock-time alarm) was running silently froze it: it would never
// flip to TMR_DONE or make a sound until you switched back. This runs unconditionally so
// the alarm actually fires no matter what screen you're looking at.
void updateTimerAlarm(ButtonEvent evt) {
  if (timerMode == TMR_RUNNING) {
    long remaining = timerRemainingMs - (long)(millis() - timerLastMillis);
    if (remaining <= 0) {
      timerMode = TMR_DONE;
      disarmTimerAlarm();
      screen = SCR_TIMER;  // jump to the alarm screen so it's actually visible, not just audible
    }
  }

  if (timerMode == TMR_DONE) {
    // While actually on the Timer screen, updateTimer()'s own click handling acks the
    // alarm (and drives the visual flash) — skip here to avoid double-processing the
    // same click. This is just the fallback so you can silence it from elsewhere too.
    if (screen != SCR_TIMER && evt == BTN_CLICK) {
      timerMode = TMR_IDLE;
      alarmBeepOn = false;
      noTone(SPEAKER_PIN);
      return;
    }

    if (millis() - lastAlarmBeep >= alarmBeepInterval) {
      lastAlarmBeep = millis();
      alarmBeepOn = !alarmBeepOn;
    }
    if (alarmBeepOn) tone(SPEAKER_PIN, 2000);
    else noTone(SPEAKER_PIN);
  }
}

// ================= TIMER =================
void updateTimer(ButtonEvent evt, ButtonEvent joyEvt) {
  if (evt == BTN_CLICK) {
    switch (timerMode) {
      case TMR_IDLE:
        timerMode = TMR_CHOOSE_MODE;
        break;
      case TMR_CHOOSE_MODE:
        if (timerSetType == TMR_TYPE_DURATION) {
          timerMode = TMR_SET_MIN;
        } else {
          DateTime now = rtc.now();
          alarmHour = now.hour();
          alarmMinute = now.minute();
          timerMode = TMR_SET_ALARM_HOUR;
        }
        break;
      case TMR_SET_MIN:
        timerMode = TMR_SET_SEC;
        break;
      case TMR_SET_SEC:
        timerRemainingMs = (long)(timerSetMin * 60 + timerSetSec) * 1000L;
        timerTotalMs = timerRemainingMs;
        timerLastMillis = millis();
        timerMode = TMR_RUNNING;
        armTimerAlarm(timerRemainingMs);
        break;
      case TMR_SET_ALARM_HOUR:
        timerMode = TMR_SET_ALARM_MIN;
        break;
      case TMR_SET_ALARM_MIN: {
        DateTime now = rtc.now();
        long nowSec = (long)now.hour() * 3600 + now.minute() * 60 + now.second();
        long targetSec = (long)alarmHour * 3600 + alarmMinute * 60;
        long diff = targetSec - nowSec;
        if (diff <= 0) diff += 86400;  // already passed today -> next occurrence is tomorrow
        timerRemainingMs = diff * 1000L;
        timerTotalMs = timerRemainingMs;
        timerLastMillis = millis();
        timerMode = TMR_RUNNING;
        armTimerAlarm(timerRemainingMs);
        break;
      }
      case TMR_RUNNING:
        timerRemainingMs -= (long)(millis() - timerLastMillis);
        if (timerRemainingMs < 0) timerRemainingMs = 0;
        timerMode = TMR_PAUSED;
        disarmTimerAlarm();
        break;
      case TMR_PAUSED:
        timerLastMillis = millis();
        timerMode = TMR_RUNNING;
        armTimerAlarm(timerRemainingMs);
        break;
      case TMR_DONE:
        timerMode = TMR_IDLE;
        alarmBeepOn = false;
        noTone(SPEAKER_PIN);
        break;
    }
  }

  if (joyEvt == BTN_CLICK) {
    if (timerMode == TMR_PAUSED || timerMode == TMR_IDLE) {
      timerMode = TMR_IDLE;
      timerRemainingMs = 0;
      disarmTimerAlarm();
    }
  }

  if (timerMode == TMR_CHOOSE_MODE) {
    int delta = readEncoderDelta();
    if (delta != 0) {
      timerSetType = (timerSetType == TMR_TYPE_DURATION) ? TMR_TYPE_CLOCK : TMR_TYPE_DURATION;
    }
    drawTimerModeChoice();
    return;
  }

  if (timerMode == TMR_SET_MIN || timerMode == TMR_SET_SEC) {
    int delta = readEncoderDelta();
    if (delta != 0) {
      if (timerMode == TMR_SET_MIN) {
        timerSetMin = ((timerSetMin + delta) % 100 + 100) % 100;
      } else {
        timerSetSec = ((timerSetSec + delta) % 60 + 60) % 60;
      }
    }
    drawTimerEdit();
    return;
  }

  if (timerMode == TMR_SET_ALARM_HOUR || timerMode == TMR_SET_ALARM_MIN) {
    int delta = readEncoderDelta();
    if (delta != 0) {
      if (timerMode == TMR_SET_ALARM_HOUR) {
        alarmHour = ((alarmHour + delta) % 24 + 24) % 24;
      } else {
        alarmMinute = ((alarmMinute + delta) % 60 + 60) % 60;
      }
    }
    drawAlarmEdit();
    return;
  }

  if (timerMode == TMR_RUNNING) {
    // Expiry itself is detected in updateTimerAlarm(), which runs every loop
    // regardless of screen — by the time we get here, remaining is always > 0.
    long remaining = timerRemainingMs - (long)(millis() - timerLastMillis);
    drawTimerTime(remaining, false);
  } else if (timerMode == TMR_PAUSED) {
    drawTimerTime(timerRemainingMs, true);
  } else if (timerMode == TMR_DONE) {
    drawTimerAlarm();
  } else { // TMR_IDLE
    long total = (long)(timerSetMin * 60 + timerSetSec) * 1000L;
    drawTimerTime(total, false);
  }
}

void drawTimerTime(long ms, bool blinkColon) {
  if (ms < 0) ms = 0;
  long totalSec = ms / 1000;

  // Below MAX_DURATION_SEC: MM:SS (fine-grained, as always). At/above it (only
  // reachable via a clock-time alarm scheduled far out): HH:MM instead, since
  // MM:SS alone can't represent up to ~24h. Naturally switches to MM:SS once
  // the countdown drops under the threshold.
  int left, right;
  if (totalSec >= MAX_DURATION_SEC) {
    long totalMin = totalSec / 60;
    left = totalMin / 60;
    right = totalMin % 60;
  } else {
    left = totalSec / 60;
    right = totalSec % 60;
  }

  uint8_t colonMask;
  if (blinkColon) {
    if (millis() - lastBlink >= 300) { lastBlink = millis(); colonOn = !colonOn; }
    colonMask = colonOn ? 0b01000000 : 0;
  } else {
    colonMask = 0b01000000;
  }

  display.showNumberDecEx(left * 100 + right, colonMask, true);
}

void drawTimerModeChoice() {
  if (timerSetType == TMR_TYPE_DURATION) {
    uint8_t segs[4] = {GLYPH_d, GLYPH_U, GLYPH_r, GLYPH_BLANK};
    display.setSegments(segs, 4, 0);
  } else {
    uint8_t segs[4] = {GLYPH_C, GLYPH_L, GLYPH_o, GLYPH_C};
    display.setSegments(segs, 4, 0);
  }
}

void drawAlarmEdit() {
  if (millis() - lastBlink >= 300) {
    lastBlink = millis();
    colonOn = !colonOn;
  }

  if (colonOn) {
    uint8_t segs[2] = {0, 0};
    if (timerMode == TMR_SET_ALARM_HOUR) {
      display.showNumberDec(alarmHour, true, 2, 0);
      display.setSegments(segs, 2, 2);
    } else { // TMR_SET_ALARM_MIN
      display.setSegments(segs, 2, 0);
      display.showNumberDec(alarmMinute, true, 2, 2);
    }
  } else {
    display.clear();
  }
}

void drawTimerEdit() {
  if (millis() - lastBlink >= 300) {
    lastBlink = millis();
    colonOn = !colonOn;
  }

  if (colonOn) {
    uint8_t segs[2] = {0, 0};
    if (timerMode == TMR_SET_MIN) {
      display.showNumberDec(timerSetMin, true, 2, 0);
      display.setSegments(segs, 2, 2);
    } else { // TMR_SET_SEC
      display.setSegments(segs, 2, 0);
      display.showNumberDec(timerSetSec, true, 2, 2);
    }
  } else {
    display.clear();
  }
}

void drawTimerAlarm() {
  // Timing and the actual tone() are owned by updateTimerAlarm(), which runs every
  // loop regardless of screen — this just mirrors alarmBeepOn onto the display
  // whenever the Timer screen happens to be the one showing.
  if (alarmBeepOn) {
    display.showNumberDecEx(0, 0b01000000, true);
  } else {
    display.clear();
  }
}

// ================= TEMPERATURE =================
// DS3231's built-in sensor, read via its own I2C registers (RTClib exposes it as
// getTemperature()). It's a passive readout screen — no click/edit behavior — and
// the sensor itself only actually updates roughly every 64s per the DS3231 datasheet,
// so don't expect it to visibly move faster than that regardless of how often we poll it.
void updateTemp() {
  float tempC = rtc.getTemperature();
  int tempWhole = (int)round(tempC);

  display.showNumberDec(tempWhole, false, 2, 0);  // positions 0-1: the number, right-aligned
  uint8_t segs[2] = {GLYPH_DEGREE, GLYPH_C};
  display.setSegments(segs, 2, 2);                // position 2: °, position 3: C
}

// ---------------- BUTTON: DEBOUNCE + CLICK/LONG-PRESS ----------------
ButtonEvent readButtonEvent(ButtonTracker &bt, int pin) {
  bool reading = digitalRead(pin);
  ButtonEvent evt = BTN_NONE;

  if (reading != bt.flickerState) {
    bt.lastDebounceTime = millis();
    bt.flickerState = reading;
  }

  if ((millis() - bt.lastDebounceTime) > debounceDelay) {
    if (reading != bt.buttonState) {
      bt.buttonState = reading;
      if (bt.buttonState == LOW) {
        bt.buttonDownTime = millis();
        bt.longPressFired = false;
      } else if (!bt.longPressFired) {
        evt = BTN_CLICK;
      }
    }
  }

  // fire long-press once, while still held, without waiting for release
  if (bt.buttonState == LOW && !bt.longPressFired && (millis() - bt.buttonDownTime) > longPressThreshold) {
    bt.longPressFired = true;
    evt = BTN_LONG;
  }

  return evt;
}

// ---------------- LED ANIMATIONS ----------------
void updateLeds() {
  if (millis() - lastLedUpdate < ledUpdateInterval) return;
  lastLedUpdate = millis();

  if (!ledsEnabled) {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
    FastLED.show();
    return;
  }

  switch (screen) {
    case SCR_CLOCK:     ledsClockAnim();     break;
    case SCR_STOPWATCH: ledsStopwatchAnim(); break;
    case SCR_TIMER:     ledsTimerAnim();     break;
    case SCR_TEMP:      ledsTempAnim();      break;
  }
  FastLED.show();
}

void ledsClockAnim() {
  uint8_t hue = beatsin8(6, 0, 255);
  for (int i = 0; i < NUM_LEDS; i++) {
    uint8_t b = beatsin8(10, 40, 180, 0, i * 40);
    leds[i] = CHSV(hue + i * 25, 200, b);
  }
}

void ledsStopwatchAnim() {
  if (swMode == SW_RUNNING) {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
    int pos = (millis() / 200) % NUM_LEDS;
    leds[pos] = CRGB::Green;
  } else if (swMode == SW_PAUSED) {
    uint8_t b = beatsin8(30, 30, 150);
    fill_solid(leds, NUM_LEDS, CHSV(40, 255, b));
  } else {
    fill_solid(leds, NUM_LEDS, CRGB(10, 10, 10));
  }
}

void ledsTimerAnim() {
  switch (timerMode) {
    case TMR_RUNNING: {
      long remaining = timerRemainingMs - (long)(millis() - timerLastMillis);
      if (remaining < 0) remaining = 0;
      float frac = timerTotalMs > 0 ? (float)remaining / (float)timerTotalMs : 0;
      int lit = round(frac * NUM_LEDS);
      for (int i = 0; i < NUM_LEDS; i++) {
        leds[i] = (i < lit) ? CRGB::Orange : CRGB(5, 5, 5);
      }
      break;
    }
    case TMR_PAUSED: {
      uint8_t b = beatsin8(20, 20, 150);
      fill_solid(leds, NUM_LEDS, CHSV(20, 255, b));
      break;
    }
    case TMR_DONE: {
      bool on = (millis() / 150) % 2 == 0;
      fill_solid(leds, NUM_LEDS, on ? CRGB::Red : CRGB::Black);
      break;
    }
    default: // TMR_IDLE, TMR_CHOOSE_MODE, TMR_SET_MIN, TMR_SET_SEC, TMR_SET_ALARM_HOUR, TMR_SET_ALARM_MIN
      fill_solid(leds, NUM_LEDS, CRGB(0, 0, 20));
      break;
  }
}

void ledsTempAnim() {
  float tempC = rtc.getTemperature();
  CRGB color = (tempC < 18) ? CRGB::Blue : (tempC < 26) ? CRGB::Green : CRGB::Red;
  uint8_t b = beatsin8(10, 40, 180);
  for (int i = 0; i < NUM_LEDS; i++) {
    leds[i] = color;
    leds[i].nscale8_video(b);
  }
}
