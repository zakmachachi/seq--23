# seq-23 hardware reference

Pins, button and LED maps, wiring and the USB serial commands. The authoritative pin list is [include/SeqConfig.h](../include/SeqConfig.h).

## Layout

| Component | Pins | Notes |
|---|---|---|
| Button matrix | rows 6–10, cols 0–5 | 5×6 = 30 keys, columns scan |
| 6× pot + button | A pins 38/40/14/22/24/26, B pins 39/41/15/23/25/27, buttons 36/35/34/33/30/31 | Two analog inputs per pot for direction-aware turning |
| Primary OLED (SH1106 128×64) | SDA 19, SCL 18 (Wire, I²C 400 kHz) | Per-menu detail view |
| Secondary OLED (SH1106 128×64) | SDA1 17, SCL1 16 (Wire1) | Dual-screen overview; auto-detected, optional |
| WS2812 LED chain | data pin 29, 30 LEDs in series | Step + channel + UI indicator LEDs |
| MIDI OUT | Serial5 TX = pin 20, RX = pin 21, 31250 baud | Drives any standard MIDI receiver |

Screen orientation is a build option, `SCREEN_ROTATION` (default **0°** for the public release). Boards with the OLEDs mounted upside down build at 180° via a local, gitignored `platformio_override.ini` containing `build_flags = -D SCREEN_ROTATION=2` — `platformio.ini` auto-loads any `*_override.ini` through `extra_configs`. The second screen is optional — if it isn't present at boot the firmware just runs the primary screen.

### Matrix index map

The matrix is row-major (`idx = row × 6 + col`). Verified assignments:

| Index | Button |
|---|---|
| 0–15 | Step buttons 1–16 |
| 16 | Page (edit page; Function + Page = page count) |
| 17 | Fill (performance) |
| 18 | Menu 1 — Notes (Generative) |
| 19 | Menu 2 — Analog Outs (CV) |
| 20 | Menu 3 — Euclid |
| 21 | Menu 4 — Trigger Machines |
| 22 | Function (modifier) |
| 23–29 | Channel buttons **CH7…CH1** (idx 23 = CH7 … idx 29 = CH1) |

If a physical button doesn't behave as expected, send `t` over serial to enter switch test and confirm the index.

### LED chain map (30 LEDs, 0-based)

| Index | LED |
|---|---|
| 0–15 | Step buttons 1–16 |
| 16 | Page button |
| 17 | Fill button |
| 18–21 | Menu 1–4 buttons |
| 22 | Function button |
| 23–29 | Channel LEDs **CH7…CH1** (CH1 = idx 29 … CH7 = idx 23) |

## Wiring between the boards

Teensy MIDI OUT is pin 20 (Serial5 TX), through a standard MIDI driver circuit. Each Daisy Seed receives MIDI on D1 (USART3) through a MIDI input circuit. The kick Daisy's Eurorack outputs are described in [daisy-kick/EURORACK_OUTPUTS.md](../daisy-kick/EURORACK_OUTPUTS.md).

## Pin mapping (full reference)

See [include/SeqConfig.h](../include/SeqConfig.h) for the authoritative list. Summary:

```
MATRIX_ROW_PINS[5]    = {6, 7, 8, 9, 10}   // inputs
MATRIX_COL_PINS[6]    = {5, 4, 3, 2, 1, 0} // outputs, scan
POT_A_PINS[6]         = {38, 40, 14, 22, 24, 26}
POT_B_PINS[6]         = {39, 41, 15, 23, 25, 27}
POT_BTN_PINS[6]       = {36, 35, 34, 33, 30, 31}
OLED1_SDA_PIN         = 19   // Wire  (primary)
OLED1_SCL_PIN         = 18
OLED2_SDA_PIN         = 17   // Wire1 (secondary, optional)
OLED2_SCL_PIN         = 16
LED_PIN               = 29   // WS2812 chain, 30 LEDs
MIDI_TX_PIN           = 20   // Serial5 TX
MIDI_RX_PIN           = 21   // Serial5 RX
```

## Serial commands (USB)

Send these at 115200 baud:

| Command | Action |
|---|---|
| `t` | Run 10 s switch test — prints matrix index when a button is pressed/released |
| `e` | Run 10 s pot-button test |
| `r` | Print raw pot readings continuously (encoder/quadrature debug) |
| `m` | 2 s MIDI pin monitor |
| `d` | Cycle step division (whole / half / quarter / 8th / 16th) |
| `p` | Play a test note C3 on selected channel |
| `c` | Clear saved EEPROM state |
| `g` | Dump full diagnostic state (channels, steps, params) |

You'll also see live MIDI logs in the monitor: `NOTE_ON …`, `NOTE_OFF …`, `TRANSPORT PLAY/STOP`, `CONTOUR CH…`, etc.
