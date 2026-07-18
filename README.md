# Clock

Arduino-based multi-function clock built around a TM1637 4-digit display, a
DS3231 RTC, a joystick, a rotary encoder, and 3 WS2812 status LEDs. Four
screens: **Clock**, **Stopwatch**, **Timer**, **Temperature**.

## Hardware

- Arduino Uno or Nano (ATmega328P)
- DS3231 RTC module
- TM1637 4-digit 7-segment display
- 2-axis analog joystick module
- Rotary encoder module (KY-040 style, with push-button)
- 3× WS2812 / NeoPixel LEDs
- Speaker, passive piezo buzzer, or active (polarized, `+`/`-`) buzzer — see wiring notes below, they're not all wired the same way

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
| Speaker/buzzer | `D9` | see below — wiring depends on which of the three you have |

## Speaker/buzzer wiring

`D9` is driven with `tone()`/`noTone()`, but exactly how to wire it depends on
which of these you have:

- **Plain magnetic speaker** (low impedance, not polarized): `D9` → ~100Ω
  series resistor → one lead, other lead → GND. The resistor is required —
  a speaker draws far more current than the pin is rated for without it.
- **Passive piezo buzzer** (not polarized, no `+`/`-` marking): `D9` → one
  lead, other lead → GND, no resistor needed — piezo elements have very high
  impedance and draw negligible current either way.
- **Active buzzer** (has its own oscillator, marked `+`/`-`, polarized):
  `D9` → `+`, GND → `-`. No series resistor (or at most a small ~22–33Ω one)
  — the ~100Ω value that suits a speaker would starve an active buzzer of
  voltage. Getting the polarity backward just means silence, not damage, on
  most modules.

One behavioral note if you're on an active buzzer: it has its own fixed
pitch, so it doesn't matter what frequency `tone()` asks for — the click,
long-press, and alarm feedback are kept distinguishable by **duration**
(short tick vs. a clearly longer buzz vs. continuous alarm repeat) rather
than by pitch, so it still works, just without the tonal variety a passive
buzzer or speaker would give you.

## Controls

- **Joystick X** (not editing): adjust display **and** LED brightness together (0-7, same slider).
- **Joystick X** (editing a value): switch between the two fields being edited — hour/minute on the Clock screen, minutes/seconds on the Timer screen.
- **Joystick Y** (any screen): switch screen, Clock → Stopwatch → Timer → Temperature → ...
- **Joystick switch click**: reset stopwatch/timer, only while paused/idle.
- **Joystick switch long-press**: toggle the LED status animations on/off (any screen).
- **Rotary encoder** (while editing a value): adjust hour/minute or timer minutes/seconds.
- **Encoder click**: Clock — enter/advance time-set. Stopwatch — start/pause/resume. Timer — set/start/pause/resume, ack alarm.
- **Button feedback**: every click (encoder or joystick switch) plays a short beep; the joystick long-press plays a clearly longer one (see the wiring note above re: pitch vs. duration on active buzzers).
- **Timer done**: fires regardless of which screen is active — the display auto-switches to the Timer screen (so the flashing alarm and LED animation are actually visible, not just audible) and the speaker beeps at 2kHz until acknowledged with an encoder click, from the Timer screen or any other.

## Temperature screen

Reads the DS3231's built-in temperature sensor, rounds to the nearest whole
degree, and shows it across all 4 digits as e.g. `23°C` — the last two
positions are hand-built glyphs, not real characters (see `GLYPH_DEGREE`/
`GLYPH_C` in `Clock.ino`); the degree symbol is the classic 7-segment trick
of lighting the top four segments (A+B+F+G) to form a small enclosed square.
Purely a readout — no click/edit behavior. The LEDs tint blue/green/red for cold/comfortable/hot.
Note the DS3231 only actually updates its temperature reading roughly every
64 seconds internally (per its datasheet), so don't expect the display to
visibly change faster than that.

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

On boot, [setup()](Clock.ino:224) checks whether either alarm is armed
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
[Clock.ino](Clock.ino) near `ENC_TABLE` for the decode table.

## Libraries required

Install via the Arduino Library Manager:

- `Wire` (bundled with the IDE)
- `RTClib` (Adafruit)
- `TM1637Display`
- `FastLED`

## Building / uploading

1. Open `Clock.ino` in the Arduino IDE.
2. Select board **Arduino Uno** or **Arduino Nano** and the correct port.
3. Upload.
