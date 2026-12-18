# seq-23: Sequencer Prototype (Work in Progress)

![Status: Prototype](https://img.shields.io/badge/Status-Prototype-orange?style=flat-square)
![Version: 2.0.0](https://img.shields.io/badge/Version-2.0.0-blue?style=flat-square)

![The seq-23 prototype](./images/prototype_v2.jpeg)

seq-23 is a prototype of a 7-channel, 16-step hardware MIDI sequencer built on a Teensy 4.1, with its own kick drum and synth voices running on Daisy Seed boards. It is made for playing hard techno live: generative patterns, a kick you can shape and perform from the step buttons, and an audio input the kick ducks.

> [!WARNING]
> **Status:** WORK IN PROGRESS. This is an ongoing prototype, not a finished product: use it at your own risk and expect frequent, breaking changes.

> [!CAUTION]
> The code was entirely _vibe coded_ since I have no clue how to write C and C++.

**Current prototype version: v2.0.0.** The version numbers mark stages of the prototype, not finished releases. What changed in each is in the [version history](CHANGELOG.md).

## What it does

**Sequencer** (Teensy 4.1)
- 7 channels, each with 1 to 4 pages of 16 steps, its own MIDI channel, scale, gate length and velocity
- Generative note engine with scales, octave spread, slides, contour bias and one-press mutate; longer patterns are built as variations of the first page
- Euclidean rhythms and trigger machines (kick, hi-hat, snare, perc) with a density knob
- Per-step parameter locks, fills, ratchets, recorded knob movements
- Two OLED screens, 30 RGB LEDs, six knobs with push buttons
- MIDI out, and MIDI in for clock and transport

**Kick** (Daisy Seed)
- A 909-style kick voice: pitch sweep, decay, tail and tuning on the knobs
- Three distortions (Mackie, Tube, RAT) and a three-band resonant filter bank
- 16 performance pads on the step buttons: mute, roll, reverse, dub echo, filter sweeps, stutter and more
- Bus compressor, reverb, and a ±20 ms timing offset against the other channels

**Audio input** (on the kick Daisy)
- An external source is mixed with the kick and ducked by it through a sidechain compressor
- A 90 Hz high-pass, a bypass and a quarter-note stutter for the input

**Synths** (second Daisy Seed, optional)
- Three machines: ACID (an Open303 voice), HOOVER and SCREECH
- Shared effects: bar-synced band-pass, distortion, high-pass, synced delay, erosion

## Documentation

| | |
|---|---|
| [Manual](docs/MANUAL.md) | How to play it: transport, channels, steps, menus, the kick, the audio input, the synths |
| [Hardware reference](docs/HARDWARE.md) | Pins, button and LED maps, wiring, serial commands |
| [Version history](CHANGELOG.md) | What changed in each version |
| [Kick pads](docs/HELD_FX.md) | Every performance pad in detail, with its MIDI |
| [Kick menus](docs/KICK_MENU2.md) | Every kick control and its MIDI CC |
| [Kick firmware](daisy-kick/README.md) | The kick's sound engine, signal path and build notes |
| [Synth firmware](acid-seed3/README.md) | The three synth machines and their MIDI CCs |
| [MIDI sync](docs/MIDI_SYNC.md) | How MIDI IN clock and transport are handled |

## Install

seq-23 runs on up to three boards, each with its own firmware:

| Board | Firmware | Built with |
|---|---|---|
| Teensy 4.1: sequencer, screens, LEDs | this folder (`src/`) | PlatformIO |
| Daisy Seed: kick and audio input | [`daisy-kick/`](daisy-kick/README.md) | make + ARM GCC |
| Daisy Seed: ACID / HOOVER / SCREECH synths (optional) | [`acid-seed3/`](acid-seed3/README.md) | make + ARM GCC |

Update all the boards you use together. They share a MIDI protocol, and old firmware on one side gives wrong pitches and dead controls.

### 1. Tools (once)

- [PlatformIO](https://platformio.org/install), as the VS Code extension or the command line
- The ARM GNU toolchain (`arm-none-eabi-gcc`) and `dfu-util`. On macOS:
  ```bash
  brew install --cask gcc-arm-embedded
  brew install dfu-util
  ```
- libDaisy and DaisySP, cloned and built once. By default the Makefiles look for them inside this folder:
  ```bash
  git clone --recurse-submodules https://github.com/electro-smith/libDaisy
  git clone https://github.com/electro-smith/DaisySP
  make -C libDaisy
  make -C DaisySP
  ```
  The revisions this project was tested with are listed in [daisy-kick/README.md](daisy-kick/README.md#dependency-versions). If the libraries live somewhere else, create `daisy-kick/local.mk` (and `acid-seed3/local.mk` for the synth board). Git ignores these files:
  ```make
  LIBDAISY_DIR = /path/to/libDaisy
  DAISYSP_DIR = /path/to/DaisySP
  # Only if arm-none-eabi-gcc is not on your PATH:
  GCC_PATH = /path/to/arm-gcc/bin
  ```

### 2. Teensy

Connect the Teensy over USB and, from this folder, run:

```bash
pio run -e teensy41 -t upload
```

If `pio` is not found, use `~/.platformio/penv/bin/pio`. If the Teensy Loader asks, press the button on the Teensy.

Screens mounted upside down: create `platformio_override.ini` next to `platformio.ini`. Git ignores it:

```ini
[env:teensy41]
build_flags =
  -D SCREEN_ROTATION=2
```

If screen 2's picture sits off the glass at one edge, add `-D OLED2_NUDGE_PX=0` to the same `build_flags` (the default is 2).

### 3. Kick Daisy

Connect the Daisy Seed's own USB. Hold **BOOT**, tap **RESET**, release **BOOT**, then from this folder run:

```bash
make -C daisy-kick program-dfu
```

This builds the firmware and then flashes it. An `Error during download get_status` and `make: Error 74` after `File downloaded successfully` are normal: the Seed restarts into the new firmware before answering the last status check.

### 4. Synth Daisy (optional)

Put the second Seed into DFU mode the same way, then run:

```bash
make -C acid-seed3
make -C acid-seed3 program-dfu
```

This Makefile does not build before flashing, hence the first line.

### Wiring

Teensy MIDI OUT is pin 20 (Serial5 TX), through a standard MIDI driver circuit. Each Seed receives MIDI on D1 (USART3) through a MIDI input circuit. The rest is in the [hardware reference](docs/HARDWARE.md).

## First steps

| To | Do |
|---|---|
| Play / stop | Hold **Function**, tap **Menu 4** |
| Set the tempo | Hold **Function**, turn **knob 1** |
| Select a channel | Tap **CH1 … CH7** |
| Mute a channel | Hold **Function**, tap its channel button |
| Toggle a step | Tap a step button |
| Generate a pattern | **Menu 1**, press knob 1 to switch generating on, press knob 2 for a new one |
| Add pages to a channel | Hold **Function**, tap **Page** |
| Make a channel the kick | **Menu 4**, turn knob 1 to KICK, and set the channel's MIDI Out to 15 (hold its channel button, turn knob 1) |
| Save | Tap **Function** five times |

Everything else is in the [manual](docs/MANUAL.md).

## Repository layout

| Folder | Contents |
|---|---|
| `src/`, `include/` | Teensy sequencer firmware, and the headers it shares with the Daisy firmwares |
| `daisy-kick/` | Kick and audio-input firmware for a Daisy Seed |
| `acid-seed3/` | Synth firmware for a second Daisy Seed |
| `test/` | Desktop tests that run the firmware code off the boards |
| `docs/` | Manual, references, and older design notes in `docs/history/` |
| `led_test/`, `power_test/` | Small bring-up programs for the LED chain and the power supply |
| `images/` | Photos |

## Contributing

This is a private prototype. To contribute or report bugs, open an issue or contact the author.

## License

There is no license file yet, so no formal license is granted for this prototype.

---

_This project is actively under development — expect breaking changes._
