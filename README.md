# Clock

Arduino-based multi-function clock built around a TM1637 4-digit display, a
DS3231 RTC, a joystick, a rotary encoder, and 3 WS2812 status LEDs. Three
screens: **Clock**, **Stopwatch**, **Timer**.

## Hardware

- Arduino Uno or Nano (ATmega328P)
- DS3231 RTC module
- TM1637 4-digit 7-segment display
- 2-axis analog joystick module
- Rotary encoder module (KY-040 style, with push-button)
- 3× WS2812 / NeoPixel LEDs
- Speaker or piezo buzzer (a simple magnetic speaker works via a ~100Ω series resistor)

## Wiring diagram

![Wiring diagram](schematic.svg)

## Pin mapping

| Signal | Pin | Notes |
|---|---|---|
| Joystick VRx | `A0` | brightness (idle) / field switch (editing) |
| Joystick VRy | `A1` | screen switch: Clock → Stopwatch → Timer → ... |
| Joystick SW | `D4` | click = reset, long-press = toggle LEDs |
| Encoder CLK | `D3` | quadrature signal A, pin-change interrupt (PCINT19) |
| Encoder DT | `D7` | quadrature signal B, pin-change interrupt (PCINT23) |
| Encoder SW | `A2` | click = select/advance |
| TM1637 CLK | `D5` | display clock |
| TM1637 DIO | `D6` | display data |
| RTC SDA | `A4` | hardware I2C (fixed on Uno/Nano) |
| RTC SCL | `A5` | hardware I2C (fixed on Uno/Nano) |
| LED data | `D2` | pre-wired; do not move |
| Speaker | `D9` | through a ~100Ω series resistor to GND — a plain speaker has much lower impedance than a piezo buzzer, so it needs current limiting to avoid overloading the pin |

## Controls

- **Joystick X** (not editing): adjust display **and** LED brightness together (0-7, same slider).
- **Joystick X** (editing a value): switch between the two fields being edited — hour/minute on the Clock screen, minutes/seconds on the Timer screen.
- **Joystick Y** (any screen): switch screen, Clock → Stopwatch → Timer → ...
- **Joystick switch click**: reset stopwatch/timer, only while paused/idle.
- **Joystick switch long-press**: toggle the LED status animations on/off (any screen).
- **Rotary encoder** (while editing a value): adjust hour/minute or timer minutes/seconds.
- **Encoder click**: Clock — enter/advance time-set. Stopwatch — start/pause/resume. Timer — set/start/pause/resume, ack alarm.
- **Button feedback**: every click (encoder or joystick switch) plays a short 1.5kHz beep; the joystick long-press plays a lower 800Hz beep.
- **Timer done**: fires regardless of which screen is active — the display auto-switches to the Timer screen (so the flashing alarm and LED animation are actually visible, not just audible) and the speaker beeps at 2kHz until acknowledged with an encoder click, from the Timer screen or any other.

## Timer: Duration or Clock-time alarm

From the Timer screen's idle state, clicking opens a Duration/Clock picker —
turn the encoder to choose, shown on the display as `dUr ` (Duration) or
`CLoC` (Clock), then click to confirm:

- **Duration** (the original behavior): set minutes, then seconds, then it
  counts down from that length.
- **Clock**: set a target hour, then minute, then it counts down to the next
  time that hour:minute occurs — today if it hasn't happened yet, tomorrow if
  it has already passed.

Both converge on the exact same running/paused/done behavior once started —
same countdown, same LEDs, same alarm sound and DS3231-backed persistence
described below. The one difference: since a Clock alarm can be scheduled up
to ~24h out, the display shows **HH:MM** while more than ~100 minutes remain,
and switches to the usual **MM:SS** once it drops below that (a plain
Duration timer, capped at 99:59, never reaches the HH:MM range).

## Stopwatch/Timer survive a reset

The DS3231 has two independent alarms, and its registers live on the RTC's
own coin-cell backup — so they persist even when the Arduino itself resets or
loses power. While a Stopwatch or Timer is actively **running**, its state is
mirrored into those registers:

- **Timer** → Alarm1, storing the target completion time (`DS3231_A1_Hour`
  mode: matches hour:minute:second, ignoring date).
- **Stopwatch** → Alarm2, storing a "virtual start time" anchor
  (`DS3231_A2_Minute` mode: matches hour:minute only — Alarm2 has no seconds
  field in hardware).

On boot, [setup()](Clock/Clock.ino:214) checks whether either alarm is armed
(by reading the DS3231 control register's A1IE/A2IE bits directly over I2C —
see `alarmEnabled()`), and if so reconstructs remaining/elapsed time from
real wall-clock time instead of resetting to zero.

For the Timer specifically, the DS3231 evaluates alarm matches continuously
off its own battery, independent of the Arduino — so `rtc.alarmFired(1)`
tells us definitively whether the target has already been reached, even if
that happened while the board was completely powered off. This is what
makes the resume logic correct for Clock-time alarms scheduled many hours
out, not just short Duration timers.

Trade-offs, by design:

- Only the **running** state persists. Pausing disarms the alarm, so a reset
  while paused still comes back as idle/zero, same as before adding this.
- A resumed Stopwatch can be off by up to ~1 minute, since Alarm2 has no
  seconds field.
- The Stopwatch is capped at 99:59 (`maxElapsed` in `updateStopwatch()`), so
  its resume math never needs to disambiguate beyond that range.

## Why the encoder uses pin-change interrupts

D2 is hard-wired to the LEDs, and Arduino's `attachInterrupt()` only supports
D2/D3 on the Uno/Nano. To still get true 4x quadrature decoding on two pins
(robust against mechanical contact bounce — a single-edge "read the other pin
and guess direction" approach is prone to jitter), the firmware drives the
AVR's pin-change interrupts directly (`PCICR`/`PCMSK2`, `ISR(PCINT2_vect)`),
which work on nearly any pin. CLK (`D3`) and DT (`D7`) both live on PORTD, so
they share one interrupt vector. See the comments in
[Clock/Clock.ino](Clock/Clock.ino) near `ENC_TABLE` for the decode table.

## Libraries required

Install via the Arduino Library Manager:

- `Wire` (bundled with the IDE)
- `RTClib` (Adafruit)
- `TM1637Display`
- `FastLED`

## Building / uploading

1. Open `Clock/Clock.ino` in the Arduino IDE.
2. Select board **Arduino Uno** or **Arduino Nano** and the correct port.
3. Upload.
