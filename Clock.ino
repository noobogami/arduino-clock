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

// ---- LED matrix (separate strip from the 3-LED status strip above) ----
#define MATRIX_LED_PIN 8   // adjust to match actual wiring
#define GRID_W 16
#define GRID_H 8
#define MATRIX_NUM_LEDS (GRID_W * GRID_H)

// Physical LED driver index (1-based) for each (row, col) position in the grid.
// Eight 4x4 panels, 2 rows x 4 cols. Chain order (per panel, left-to-right
// then right-to-left, a continuous serpentine): bottom row 1->2->3->4 (left
// to right), then up to the top row 5->6->7->8 (right to left, ending
// top-left). Panels 1-6 are the original wiring; panels 4 (bottom-right) and
// 5 (top-right) are the two newly added panels — their internal snake
// pattern is inferred from the other panels in their row (all 3 original
// bottom panels share one identical pattern, all 3 original top panels
// share the mirrored one, zero exceptions), not directly confirmed. If
// anything lights up in the wrong spot, re-verify with a per-LED test.
const uint8_t LED_MAP[GRID_H][GRID_W] = {
  {125,126,127,128, 109,110,111,112,  93, 94, 95, 96,  77, 78, 79, 80},
  {124,123,122,121, 108,107,106,105,  92, 91, 90, 89,  76, 75, 74, 73},
  {117,118,119,120, 101,102,103,104,  85, 86, 87, 88,  69, 70, 71, 72},
  {116,115,114,113, 100, 99, 98, 97,  84, 83, 82, 81,  68, 67, 66, 65},
  {  1,  2,  3,  4,  17, 18, 19, 20,  33, 34, 35, 36,  49, 50, 51, 52},
  {  8,  7,  6,  5,  24, 23, 22, 21,  40, 39, 38, 37,  56, 55, 54, 53},
  {  9, 10, 11, 12,  25, 26, 27, 28,  41, 42, 43, 44,  57, 58, 59, 60},
  { 16, 15, 14, 13,  32, 31, 30, 29,  48, 47, 46, 45,  64, 63, 62, 61}
};

RTC_DS3231 rtc;
TM1637Display display(CLK_PIN, DIO_PIN);
CRGB leds[NUM_LEDS];
CRGB matrixLeds[MATRIX_NUM_LEDS];

#define XY(x, y) (LED_MAP[(y)][(x)] - 1)  // LED_MAP is 1-based

const int JOY_LOW  = 300;
const int JOY_HIGH = 700;

// ---- Screens ----
enum Screen { SCR_CLOCK, SCR_STOPWATCH, SCR_TIMER, SCR_TEMP, SCR_ANIMATION };
const int NUM_SCREENS = 5;
Screen screen = SCR_CLOCK;

unsigned long lastScreenMove = 0;
const unsigned long screenRepeatDelay = 350;

// ---- Clock state ----
enum ClockMode { CLK_RUN, CLK_SET_HOUR, CLK_SET_MINUTE };
ClockMode clockMode = CLK_RUN;
int setHour = 0;
int setMinute = 0;

// ---- Animation screen state ----
// Rotary encoder is otherwise unused on this screen (no value to set here),
// so it browses between effects instead — rotate to switch, no click needed.
enum AnimEffect { ANIM_FIRE, ANIM_PLASMA, ANIM_TWINKLE, ANIM_CHASE, NUM_ANIM_EFFECTS };
AnimEffect animEffect = ANIM_FIRE;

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

// Explicit prototypes: Arduino's auto-prototype scanner fails to pick these up
// on its own (breaks on something earlier in the sketch), so loop()'s calls to
// them below get "not declared in this scope" without these.
void updateClock(ButtonEvent evt);
void updateStopwatch(ButtonEvent evt, ButtonEvent joyEvt);
void updateTimer(ButtonEvent evt, ButtonEvent joyEvt);
void updateAnimationScreen();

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

// ---- Edit-mode LED breathing ----
// The TM1637 can only hard on/off blink a field while it's being edited, but the
// addressable LEDs can fade smoothly, so edit-mode LED animations use this instead
// of hard-blinking in lockstep with the display. 20 bpm -> ~3s per full cycle, slow
// enough to read as a breathing fade rather than a flicker.
uint8_t editBreathBrightness() {
  return beatsin8(60, 0, 180);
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
  FastLED.addLeds<NEOPIXEL, MATRIX_LED_PIN>(matrixLeds, MATRIX_NUM_LEDS);
  FastLED.setBrightness(ledBrightnessFor(brightness));
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Black);
  FastLED.show();

  // Give the power rail and I2C bus a moment to settle before talking to the
  // RTC — right after a rough power reconnect, VCC can still be ramping and
  // an I2C transaction during that window can read back corrupted register
  // values (garbled date/time) even though the RTC chip itself is fine.
  delay(50);

  if (!rtc.begin()) {
    Serial.println("Couldn't find RTC!");
    while (1) delay(10);
  }
  if (rtc.lostPower()) {
    // This only fires if the RTC's own oscillator-stop flag is set — meaning
    // it lost its own time reference (dead/missing/poorly-contacted backup
    // battery), not just a normal Arduino power cycle. There's no way to
    // recover the real time from here, only a plausible-looking guess (the
    // moment this sketch was compiled, which is stale by however long it's
    // been since). Rather than silently trusting that guess, flash an
    // unmistakable "the clock was just reset, go fix it" warning instead of
    // quietly showing a wrong-but-normal-looking time.
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    uint8_t dashes[] = {SEG_G, SEG_G, SEG_G, SEG_G};
    for (int i = 0; i < 8; i++) {
      display.setSegments(dashes, 4, 0);
      fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Red);
      FastLED.show();
      delay(250);
      display.clear();
      fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Black);
      FastLED.show();
      delay(250);
    }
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
    case SCR_ANIMATION: updateAnimationScreen();         break;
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

// ================= ANIMATION =================
// Pure ambient screen, no clock/timer function of its own — just eye candy
// on the matrix. The TM1637 keeps showing the real time here too (same
// blink pattern as the Clock screen), so it's still a working clock even
// while this is up.
void updateAnimationScreen() {
  int delta = readEncoderDelta();
  if (delta != 0) {
    int idx = ((int)animEffect + delta) % NUM_ANIM_EFFECTS;
    if (idx < 0) idx += NUM_ANIM_EFFECTS;
    animEffect = (AnimEffect)idx;
  }

  DateTime now = rtc.now();
  if (millis() - lastBlink >= 500) {
    lastBlink = millis();
    colonOn = !colonOn;
  }
  int timeValue = now.hour() * 100 + now.minute();
  uint8_t colonMask = colonOn ? 0b01000000 : 0;
  display.showNumberDecEx(timeValue, colonMask, true);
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
    fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Black);
    FastLED.show();
    return;
  }

  switch (screen) {
    case SCR_CLOCK:     ledsClockAnim();     matrixClockAnim();     break;
    case SCR_STOPWATCH: ledsStopwatchAnim(); matrixStopwatchAnim(); break;
    case SCR_TIMER:     ledsTimerAnim();     matrixTimerAnim();     break;
    case SCR_TEMP:      ledsTempAnim();      matrixTempAnim();      break;
    case SCR_ANIMATION: ledsClockAnim();     matrixAnimationScreen(); break;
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

// ---------------- LED MATRIX ANIMATIONS ----------------
// Same per-screen dispatch as the status strip above, driven off the same state,
// just rendered onto the 12x8 grid via XY(). Each screen gets a different style
// so they're easy to compare by just switching screens (joystick Y).

// 4 packed digits blurred together, thin analog hands scattered into dots, and
// a ring dial all missed — the matrix does better with one bold, unambiguous
// shape at a time. Back to 2 digits (HH, then MM), but filling almost the
// whole grid, flat single-color per page (no rainbow competing for attention),
// and transitioning with a hard top-to-bottom "split-flap" wipe instead of a
// soft fade — reads like an airport departure board flipping over.
void plotDot(int x, int y, CRGB color) {
  if (x >= 0 && x < GRID_W && y >= 0 && y < GRID_H) {
    matrixLeds[XY(x, y)] = color;
  }
}

// Big bold single-letter mode identifiers for Stopwatch ("S") and Timer
// ("T") — shown at idle, before there's any meaningful duration to display
// yet. Deliberately one big letter rather than an abbreviation: multi-letter
// words ("dUr", "CLo") already turned out cramped at 3px-per-letter, so
// identity markers get the opposite treatment — one letter, full 7-column
// width, maximally bold and unambiguous.
const uint8_t BIG_LETTER_S[8] = {0b1111111,0b1000000,0b1000000,0b1111111,0b0000001,0b0000001,0b0000001,0b1111111};
const uint8_t BIG_LETTER_T[8] = {0b1111111,0b0001000,0b0001000,0b0001000,0b0001000,0b0001000,0b0001000,0b0001000};

void drawBigLetter(const uint8_t glyph[8], CRGB color) {
  int x0 = (GRID_W - 7) / 2;
  for (int row = 0; row < 8; row++) {
    uint8_t bits = glyph[row];
    for (int col = 0; col < 7; col++) {
      if (bits & (1 << (6 - col))) plotDot(x0 + col, row, color);
    }
  }
}

// 5x7 digit font, one row per byte, bits 4..0 = columns 0..4 (bit4 = leftmost).
const uint8_t DIGIT_FONT[10][7] = {
  {0b01110,0b10001,0b10011,0b10101,0b11001,0b10001,0b01110}, // 0
  {0b00100,0b01100,0b00100,0b00100,0b00100,0b00100,0b01110}, // 1
  {0b01110,0b10001,0b00001,0b00010,0b00100,0b01000,0b11111}, // 2
  {0b11111,0b00010,0b00100,0b00010,0b00001,0b10001,0b01110}, // 3
  {0b00010,0b00110,0b01010,0b10010,0b11111,0b00010,0b00010}, // 4
  {0b11111,0b10000,0b11110,0b00001,0b00001,0b10001,0b01110}, // 5
  {0b00110,0b01000,0b10000,0b11110,0b10001,0b10001,0b01110}, // 6
  {0b11111,0b00001,0b00010,0b00100,0b01000,0b01000,0b01000}, // 7
  {0b01110,0b10001,0b10001,0b01110,0b10001,0b10001,0b01110}, // 8
  {0b01110,0b10001,0b10001,0b01111,0b00001,0b00010,0b01100}, // 9
};

void drawDigit(int x0, int y0, int digit, CRGB color) {
  if (digit < 0 || digit > 9) return;
  for (int row = 0; row < 7; row++) {
    uint8_t bits = DIGIT_FONT[digit][row];
    for (int col = 0; col < 5; col++) {
      if (bits & (1 << (4 - col))) plotDot(x0 + col, row, color);
    }
  }
}

// Compact 3-wide digit font, 8 rows tall (fills the grid's full height):
// row0 top bar, rows1-2 upper verticals, rows3-4 middle bar (2 rows thick to
// stay visually balanced against the verticals), rows5-6 lower verticals,
// row7 bottom bar. One row per byte, bits 2..0 = columns 0..2 (bit2 = left).
const uint8_t DIGIT_FONT_3x8[10][8] = {
  {0b111,0b101,0b101,0b101,0b101,0b101,0b101,0b111}, // 0
  {0b010,0b110,0b010,0b010,0b010,0b010,0b010,0b111}, // 1
  {0b111,0b001,0b001,0b001,0b111,0b100,0b100,0b111}, // 2
  {0b111,0b001,0b001,0b001,0b111,0b001,0b001,0b111}, // 3
  {0b101,0b101,0b101,0b101,0b111,0b001,0b001,0b001}, // 4
  {0b111,0b100,0b100,0b100,0b111,0b001,0b001,0b111}, // 5
  {0b111,0b100,0b100,0b100,0b111,0b101,0b101,0b111}, // 6
  {0b111,0b001,0b001,0b010,0b010,0b010,0b100,0b100}, // 7
  {0b111,0b101,0b101,0b101,0b111,0b101,0b101,0b111}, // 8
  {0b111,0b101,0b101,0b101,0b111,0b001,0b001,0b111}, // 9
};

void drawDigit3(int x0, int y0, int digit, CRGB color) {
  if (digit < 0 || digit > 9) return;
  for (int row = 0; row < 8; row++) {
    uint8_t bits = DIGIT_FONT_3x8[digit][row];
    for (int col = 0; col < 3; col++) {
      if (bits & (1 << (2 - col))) plotDot(x0 + col, y0 + row, color);
    }
  }
}

// Split-flap wipe for the 3x8 digits: rows above wipeRow show newDigit, rows
// at/below still show oldDigit.
void drawDigit3Wiped(int x0, int oldDigit, int newDigit, int wipeRow, CRGB color) {
  for (int row = 0; row < 8; row++) {
    int d = (row < wipeRow) ? newDigit : oldDigit;
    if (d < 0 || d > 9) continue;
    uint8_t bits = DIGIT_FONT_3x8[d][row];
    for (int col = 0; col < 3; col++) {
      if (bits & (1 << (2 - col))) plotDot(x0 + col, row, color);
    }
  }
}

// Draws one digit slot mid-wipe, given the flip's elapsed time.
void drawSlot3(int x0, int oldDigit, int newDigit, unsigned long elapsed, unsigned long wipeMs, CRGB color) {
  if (oldDigit == newDigit || elapsed >= wipeMs) {
    drawDigit3(x0, 0, newDigit, color);
  } else {
    int wipeRow = map(elapsed, 0, wipeMs, 0, 8);
    drawDigit3Wiped(x0, oldDigit, newDigit, wipeRow, color);
  }
}

// Tracks one digit slot's change history. `settled` mirrors the live value
// and updates the instant a change is detected (so the same change is never
// detected twice); `wipeFrom` is a separate snapshot, frozen at whatever
// `settled` was the moment a change was detected, and stays frozen for the
// rest of that flip since `settled` won't differ from the live value again
// until a real subsequent change. drawSlot3 animates wipeFrom -> newDigit
// based on elapsed time alone, so once wipeMs has passed it's just drawing
// newDigit anyway — nothing here needs to "notice" the flip finishing.
void updateFlipSlot(int newDigit, int &settled, int &wipeFrom, unsigned long &flipStart, unsigned long t) {
  if (newDigit != settled) {
    wipeFrom = settled;
    settled = newDigit;
    flipStart = t;
  }
}

// Shows two 2-digit fields simultaneously — 4 digits total, each flipping
// independently the instant its own value changes — instead of alternating
// between them a page at a time. Only fits now that the grid is wide enough:
// 3+1+3 (field A, digit gap) + 2 (field gap) + 3+1+3 (field B) = 16 columns
// exactly. Caller owns the per-slot state arrays (index order: aTens, aOnes,
// bTens, bOnes) so each screen that uses this keeps its own independent
// flip history.
void drawFlipQuad(int aTens, int aOnes, int bTens, int bOnes, CRGB colorA, CRGB colorB,
                   int settled[4], int wipeFrom[4], unsigned long flipStart[4]) {
  unsigned long t = millis();
  const unsigned long wipeMs = 350;
  int values[4] = {aTens, aOnes, bTens, bOnes};
  for (int i = 0; i < 4; i++) {
    updateFlipSlot(values[i], settled[i], wipeFrom[i], flipStart[i], t);
  }

  int x0 = (GRID_W - 16) / 2;
  int xs[4] = {x0, x0 + 4, x0 + 9, x0 + 13};
  CRGB colors[4] = {colorA, colorA, colorB, colorB};
  for (int i = 0; i < 4; i++) {
    drawSlot3(xs[i], wipeFrom[i], values[i], t - flipStart[i], wipeMs, colors[i]);
  }
}

// Small 3x8 letter set for Timer's "dUr "/"CLoC " mode picker — only the
// letters actually needed, not a full alphabet. Same row/bit layout as the
// digit fonts. Uppercase letters use the full 8 rows; lowercase (o, r) sit at
// x-height (rows 3-7, matching how "o" already reads); "d" keeps its
// ascender (rows 0-2) since real lowercase d does too.
#define LETTER_BLANK 0
#define LETTER_U 1
#define LETTER_C 2
#define LETTER_L 3
#define LETTER_o 4
#define LETTER_d 5
#define LETTER_r 6
const uint8_t LETTER_FONT_3x8[7][8] = {
  {0b000,0b000,0b000,0b000,0b000,0b000,0b000,0b000}, // blank
  {0b101,0b101,0b101,0b101,0b101,0b101,0b101,0b111}, // U
  {0b111,0b100,0b100,0b100,0b100,0b100,0b100,0b111}, // C
  {0b100,0b100,0b100,0b100,0b100,0b100,0b100,0b111}, // L
  {0b000,0b000,0b000,0b111,0b101,0b101,0b101,0b111}, // o
  {0b001,0b001,0b001,0b111,0b101,0b101,0b101,0b111}, // d
  {0b000,0b000,0b000,0b110,0b100,0b100,0b100,0b100}, // r
};

void drawLetter3(int x0, int y0, int idx, CRGB color) {
  if (idx < 0 || idx > 6) return;
  for (int row = 0; row < 8; row++) {
    uint8_t bits = LETTER_FONT_3x8[idx][row];
    for (int col = 0; col < 3; col++) {
      if (bits & (1 << (2 - col))) plotDot(x0 + col, y0 + row, color);
    }
  }
}

// Draws a 3-letter word with a blank gap between each (3+1+3+1+3 = 11
// columns, centered) — packed edge-to-edge with no gap turned out just as
// unreadable as it did for digits, so mode labels are trimmed to 3 letters
// each ("dUr", "CLo") to leave room for the gaps.
void drawWord3(const int letters[3], CRGB color) {
  int x0 = (GRID_W - 11) / 2;
  for (int i = 0; i < 3; i++) drawLetter3(x0 + i * 4, 0, letters[i], color);
}

// Real 24-hour HH:MM, all 4 digits at once — the 12-hour compaction trick
// (narrow "1", single-digit hours) was only ever needed because the old
// 12-column grid couldn't fit 4 full digits with gaps. At 16 columns it fits
// exactly: 3+1+3 (HH, digit gap) + 2 (field gap) + 3+1+3 (MM) = 16.
// While setting the clock (CLK_SET_HOUR/CLK_SET_MINUTE), unlike the TM1637
// (which blanks the field not being edited), the LED matrix keeps both fields
// visible: the field being edited breathes in/out via editBreathBrightness(),
// while the other stays lit at a low, static brightness so it's still
// readable without competing for attention.
void matrixClockEditAnim() {
  fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Black);

  uint8_t breath = editBreathBrightness();
  const uint8_t dimBrightness = 40;
  bool editingHour = (clockMode == CLK_SET_HOUR);

  bool isPM = setHour >= 12;
  CRGB hourColor = isPM ? CHSV(200, 255, 230) : CHSV(30, 255, 230);  // PM blue/purple, AM amber
  CRGB minColor  = CHSV(140, 255, 230);  // cyan
  hourColor.nscale8_video(editingHour ? breath : dimBrightness);
  minColor.nscale8_video(editingHour ? dimBrightness : breath);

  int x0 = (GRID_W - 16) / 2;
  drawDigit3(x0, 0, setHour / 10, hourColor);
  drawDigit3(x0 + 4, 0, setHour % 10, hourColor);
  drawDigit3(x0 + 9, 0, setMinute / 10, minColor);
  drawDigit3(x0 + 13, 0, setMinute % 10, minColor);
}

void matrixClockAnim() {
  if (clockMode == CLK_SET_HOUR || clockMode == CLK_SET_MINUTE) {
    matrixClockEditAnim();
    return;
  }

  fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Black);
  DateTime now = rtc.now();

  bool isPM = now.hour() >= 12;
  CRGB hourColor = isPM ? CHSV(200, 255, 230) : CHSV(30, 255, 230);  // PM blue/purple, AM amber
  CRGB minColor  = CHSV(140, 255, 230);  // cyan

  static int settled[4] = {-1, -1, -1, -1};
  static int wipeFrom[4] = {-1, -1, -1, -1};
  static unsigned long flipStart[4] = {0, 0, 0, 0};
  drawFlipQuad(now.hour() / 10, now.hour() % 10, now.minute() / 10, now.minute() % 10,
               hourColor, minColor, settled, wipeFrom, flipStart);
}

// MM:SS shown simultaneously (4 digits fill the full 16-column width now, so
// no leftover column/row is left for the border accent this used to have —
// it was drawing right over the digits once they stopped leaving a gap).
void matrixStopwatchAnim() {
  fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Black);
  if (swMode == SW_RUNNING || swMode == SW_PAUSED) {
    unsigned long elapsed = swElapsedMs + (swMode == SW_RUNNING ? millis() - swStartMillis : 0);
    int mm = (elapsed / 60000) % 100;
    int ss = (elapsed / 1000) % 60;
    static int settled[4] = {-1, -1, -1, -1};
    static int wipeFrom[4] = {-1, -1, -1, -1};
    static unsigned long flipStart[4] = {0, 0, 0, 0};
    drawFlipQuad(mm / 10, mm % 10, ss / 10, ss % 10, CRGB(0, 200, 90), CRGB(0, 170, 255),
                 settled, wipeFrom, flipStart);
  } else {
    // SW_IDLE: nothing meaningful to show yet (elapsed is always 0 here) —
    // identify the screen instead.
    drawBigLetter(BIG_LETTER_S, CRGB(0, 200, 90));
  }
}

// MM:SS shown simultaneously, colored by urgency (green when there's plenty
// of time, red as it runs low) — same green-to-red logic the old countdown
// bar used. TMR_DONE keeps its rainbow firework flash; the setup/idle states
// keep their ambient wash.
// Mirrors drawTimerEdit()/drawAlarmEdit(): shows just the field being edited,
// nothing else — no flip animation, since the TM1637 doesn't animate this
// either, just blinks. The TM1637 can only hard on/off blink; the LED matrix
// fades the digits in/out via editBreathBrightness() instead.
void matrixTimerEditAnim(int value) {
  fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Black);
  uint8_t b = editBreathBrightness();
  CRGB color = CRGB::White;
  color.nscale8_video(b);
  int x0 = (GRID_W - 11) / 2;
  drawDigit(x0, 0, value / 10, color);
  drawDigit(x0 + 6, 0, value % 10, color);
}

void matrixTimerAnim() {
  fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Black);
  switch (timerMode) {
    case TMR_RUNNING:
    case TMR_PAUSED: {
      long remaining = (timerMode == TMR_RUNNING)
        ? timerRemainingMs - (long)(millis() - timerLastMillis)
        : timerRemainingMs;
      if (remaining < 0) remaining = 0;
      float frac = timerTotalMs > 0 ? (float)remaining / (float)timerTotalMs : 0;
      uint8_t hue = frac * 96;  // 96=green, 0=red
      int totalSec = remaining / 1000;
      int mm = (totalSec / 60) % 100;
      int ss = totalSec % 60;
      CRGB color = CHSV(hue, 255, 220);
      static int settled[4] = {-1, -1, -1, -1};
      static int wipeFrom[4] = {-1, -1, -1, -1};
      static unsigned long flipStart[4] = {0, 0, 0, 0};
      drawFlipQuad(mm / 10, mm % 10, ss / 10, ss % 10, color, color, settled, wipeFrom, flipStart);
      break;
    }
    case TMR_DONE: {
      uint8_t hue = (millis() / 8) % 256;
      bool on = (millis() / 150) % 2 == 0;
      fill_solid(matrixLeds, MATRIX_NUM_LEDS, on ? CHSV(hue, 255, 255) : CRGB(0, 0, 0));
      break;
    }
    case TMR_IDLE: {
      // Identify the screen; the configured duration becomes visible once you
      // actually start setting it (TMR_CHOOSE_MODE onward already shows it).
      drawBigLetter(BIG_LETTER_T, CRGB(255, 140, 0));
      break;
    }
    case TMR_CHOOSE_MODE: {
      CRGB color = CRGB(200, 200, 200);
      if (timerSetType == TMR_TYPE_DURATION) {
        int word[3] = {LETTER_d, LETTER_U, LETTER_r};
        drawWord3(word, color);
      } else {
        int word[3] = {LETTER_C, LETTER_L, LETTER_o};
        drawWord3(word, color);
      }
      break;
    }
    case TMR_SET_MIN:
      matrixTimerEditAnim(timerSetMin);
      break;
    case TMR_SET_SEC:
      matrixTimerEditAnim(timerSetSec);
      break;
    case TMR_SET_ALARM_HOUR:
      matrixTimerEditAnim(alarmHour);
      break;
    case TMR_SET_ALARM_MIN:
      matrixTimerEditAnim(alarmMinute);
      break;
  }
}

// TM1637 shows the actual reading here ("23°C") — the old plasma wash never
// showed the number at all, just an abstract color. Layout: tens at 0-2, a
// blank gap at 3, ones at 4-6, a small 2x2 degree mark at 7-8, "C" at 9-11
// (3+1+3+2+3 = 12). Still color-coded by temperature (blue/green/red), same
// thresholds the old wash used, just applied to real digits now.
void matrixTempAnim() {
  fill_solid(matrixLeds, MATRIX_NUM_LEDS, CRGB::Black);
  float tempC = rtc.getTemperature();
  int tempWhole = (int)round(tempC);
  int tens = tempWhole / 10;
  int ones = tempWhole % 10;

  CRGB color = (tempC < 18) ? CRGB(60, 100, 255) : (tempC < 26) ? CRGB(60, 220, 90) : CRGB(255, 70, 40);

  int x0 = (GRID_W - 12) / 2;  // center the 12-column-wide readout
  drawDigit3(x0, 0, tens, color);
  drawDigit3(x0 + 4, 0, ones, color);

  plotDot(x0 + 7, 0, color); plotDot(x0 + 8, 0, color);  // degree mark
  plotDot(x0 + 7, 1, color); plotDot(x0 + 8, 1, color);

  drawLetter3(x0 + 9, 0, LETTER_C, color);
}

// ================= ANIMATION =================
// Four selectable effects (rotary encoder browses between them — see
// updateAnimationScreen()). This screen used to be the Clock's own ambiance
// before Clock became a real digit readout; now it's a dedicated home for
// pure eye candy instead of competing with numbers for space.

// Fire2012-style flame, run per-column (fire rises from the bottom row
// upward): heat cools, diffuses upward, and randomly sparks at the bottom,
// mapped through FastLED's black-red-orange-yellow-white heat palette. Runs
// its own slower update pace (fireInterval) independent of the shared LED
// refresh rate — at the normal ~10ms cadence the flame cooled/sparked too
// fast and read as jittery flicker rather than a flame.
#define FIRE_COOLING  60
#define FIRE_SPARKING 130
void matrixFireEffect() {
  static unsigned long lastUpdate = 0;
  static uint8_t heat[GRID_W][GRID_H];
  const unsigned long fireInterval = 70;
  if (millis() - lastUpdate < fireInterval) return;  // hold the last frame until due
  lastUpdate = millis();

  for (int x = 0; x < GRID_W; x++) {
    for (int y = 0; y < GRID_H; y++) {
      heat[x][y] = qsub8(heat[x][y], random8(0, ((FIRE_COOLING * 10) / GRID_H) + 2));
    }
    for (int y = 0; y <= GRID_H - 2; y++) {
      uint8_t below1 = heat[x][y + 1];
      uint8_t below2 = (y + 2 < GRID_H) ? heat[x][y + 2] : below1;
      heat[x][y] = (below1 + below2 + below2) / 3;
    }
    if (random8() < FIRE_SPARKING) {
      uint8_t y = GRID_H - 1;
      heat[x][y] = qadd8(heat[x][y], random8(160, 255));
    }
    for (int y = 0; y < GRID_H; y++) {
      matrixLeds[XY(x, y)] = HeatColor(heat[x][y]);
    }
  }
}

// Full-spectrum flowing color wash — Perlin noise driving hue directly
// (not just a wobble around one base color), giving a slow aurora/lava-lamp
// flow across the whole grid.
void matrixPlasmaEffect() {
  static uint16_t t = 0;
  t += 4;
  for (int y = 0; y < GRID_H; y++) {
    for (int x = 0; x < GRID_W; x++) {
      uint8_t n = inoise8(x * 24, y * 24, t);
      matrixLeds[XY(x, y)] = CHSV(n, 255, 180 + (n >> 3));
    }
  }
}

// Random pixels spark to a bright random hue and fade out, like a starfield.
void matrixTwinkleEffect() {
  for (int i = 0; i < MATRIX_NUM_LEDS; i++) {
    matrixLeds[i].nscale8(200);  // fade the whole grid down a little each frame
  }
  if (random8() < 80) {
    matrixLeds[XY(random8(GRID_W), random8(GRID_H))] = CHSV(random8(), 200, 255);
  }
}

// Diagonal rainbow band scrolling across the grid.
void matrixChaseEffect() {
  uint8_t t = millis() / 10;
  for (int y = 0; y < GRID_H; y++) {
    for (int x = 0; x < GRID_W; x++) {
      matrixLeds[XY(x, y)] = CHSV(t + x * 8 + y * 8, 255, 200);
    }
  }
}

void matrixAnimationScreen() {
  switch (animEffect) {
    case ANIM_FIRE:    matrixFireEffect();    break;
    case ANIM_PLASMA:  matrixPlasmaEffect();  break;
    case ANIM_TWINKLE: matrixTwinkleEffect(); break;
    case ANIM_CHASE:   matrixChaseEffect();   break;
    case NUM_ANIM_EFFECTS: break;  // not a real value, just the enum's count
  }
}
