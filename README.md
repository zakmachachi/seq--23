# seq-23: Sequencer Prototype (Work in Progress)
![Status: Prototype](https://img.shields.io/badge/Status-Prototype-orange?style=flat-square)
![Prototype Image](./images/prototype_v2.jpeg)
>[!WARNING]
>**Status:** WORK IN PROGRESS — ongoing prototype. Use at your own risk; expect frequent changes.

A **7-channel, 16-step** MIDI sequencer for Teensy 4.1 driving **two** SH1106 OLEDs, a button matrix, six dual-pot+button controls, a 30-LED WS2812 chain, and MIDI out via Serial5.

> [!CAUTION]
> The code was entirely _vibe coded_ since I have no clue how to write C and C++. All LLMs used were free versions.

---

## Install

seq-23 runs on up to three boards, each with its own firmware:

| Board | Firmware | Built with |
|---|---|---|
| Teensy 4.1: sequencer, screens, LEDs | this folder (`src/`) | PlatformIO |
| Daisy Seed: kick | [`daisy-kick/`](daisy-kick/README.md) | make + ARM GCC |
| Daisy Seed: ACID / HOOVER / SCREECH synths (optional) | [`acid-seed3/`](acid-seed3/README.md) | make + ARM GCC |

Update the Teensy and the kick Daisy together: they share a MIDI protocol, and old firmware on either side gives wrong pitches and dead kick controls.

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
make -C acid-seed3 program-dfu
```

This Makefile does not build before flashing, so run `make` first.

### Wiring

Teensy MIDI OUT is pin 20 (Serial5 TX), through a standard MIDI driver circuit. Each Seed receives MIDI on D1 (USART3) through a MIDI input circuit. Pin mappings live in [include/SeqConfig.h](include/SeqConfig.h); the Daisy's Eurorack outputs are in [daisy-kick/EURORACK_OUTPUTS.md](daisy-kick/EURORACK_OUTPUTS.md).

---

## What's new in v1.5.0

**A new kick engine and performance pads, plus a round of fixes that make them usable.** Flash both the Teensy and the Daisy: the boards talk a new protocol, and old firmware on either side gives wrong pitches and dead kick controls.

**A new kick engine.** The kick is one 909-inspired oscillator with a 0–20 ms tok, 20–100 ms harmonic punch and an independently decaying tail. DECAY reaches 16 beats and its maximum holds indefinitely until DECAY is lowered. Before every hit the Teensy sends the kick's pitch, decay, shape, sweep and tail tune together, so a hit never starts with half-old, half-new settings. Any track with the KICK machine on MIDI channel 15 plays it.

| Page | Knob 1 | Knob 2 | Knob 3 | Knob 4 | Knob 5 | Knob 6 |
|---|---|---|---|---|---|---|
| Menu 1 | KEY | HARM | SPREAD (click: scale) | PUMP / REVERB (click: switch) | TMOD | TUNE |
| Menu 2 | SWEEP | DECAY (click: reverse) | TAIL (click: 32 ms gap) | BPF 1–3 (click: how many) | MACKIE / TUBE (click: switch) | SHAPE |
| FUNCTION + Menu 2 | Tail-gate start | Acid clock division | Tanh compressor (click: on/off) | Kick gain, −15 to +21 dB | Cut fade (click: on) | Reverb |

- **HARM** adds phase-locked 2nd, 3rd and 5th harmonics to the oscillator, from a round body at zero to a harder, drum-machine kick
- **SHAPE** is how far the pitch sweep starts above the note; at exactly zero the kick becomes a sustained sine bass that glides between notes
- **TUNE** moves the tail's pitch up to ±12 semitones, and **TMOD** wobbles it, so TMOD only does something once TUNE is away from the middle
- **TAIL** holds the kick open and then cuts it. Turn it fully clockwise and the screen shows **OPEN**: nothing is cut and DECAY alone sets the length. **For long kicks, turn TAIL fully up**
- **BPF** is three broad mid boosts, 85 Hz–3.2 kHz, feeding the distortion
- **Mackie** is a two-stage desk-style drive. **Tube** is the v1.4.0 Tube again
- Menu 3 on a KICK channel is Euclid again; it replaces only the kick generator's rhythm

**Performance pads.** With the KICK channel selected, the step buttons play kick effects while held; on every other track they edit the pattern as normal (LIVE STEPS). In the acid back menu (FUNCTION + MENU2 on a synth row) a K4 push selects KICK MODE, where the step buttons are the kick pads on every channel; K3 there is ACID TIME, −20 to +20 ms for all Acid Seed rows (K3 push resets it to 0). Most pads take effect from the next kick, so they stay on the beat.

| Step | While held |
|---|---|
| 1 | Mutes new kick hits; tails keep ringing |
| 2 | Random high-pass, 140–800 Hz |
| 3 | Kick up one semitone |
| 4 | 40 ms decay |
| 6 | **REVERSE**: kicks play reversed |
| 7 | Rolls a random variation of the kick (the cue) |
| 8 | **DRIVE**: Mackie/Tube flips, to full if it is below halfway, to clean if it is above |
| 9 | Random BPF, held |
| 10 | Roll: 1/4 → 1/8 → 1/16 → 1/32 across one bar, played by the sequencer on the kick's own grid from the next beat |
| 11 | Kick fades down over 2 s, back in ½ s |
| 12 | Dub echo |
| 13 | **GROUND SCREAM**: a crackle, half a second of silence, then a 50 Hz roar; kicks come back underneath after 4 s |
| 14 | Back to the previous kick |
| 15 | Hear the cue instead of the kick |
| 16 | Keep the cue |

- **On the KICK channel every step is a pad**, so program the kick's own rhythm with Euclid or the kick generator
- **Screen 2 shows what a pad does** while you hold it on the KICK channel, with live values: the high-pass frequency, the note step 3 will play, the cue's settings, or the drive change, e.g. `MACKIE 30% > 100%`
- **FUNCTION + steps 1–3** are still the knob-loop record controls: keep an edit, turn a movement into a loop, clear the loops
- The full reference is in [HELD_FX.md](HELD_FX.md) and [KICK_MENU2.md](KICK_MENU2.md)

**A second Daisy for synths (optional).** A second Seed running [acid-seed3](acid-seed3/README.md) plays ACID, HOOVER and SCREECH voices. In Menu 4, press knob 1 to switch a track's sound between them. Row 5 on MIDI 12 can also follow the kick, playing an off-beat bass on the kick's tail pitch; mute row 5 to stop it.

**MIDI IN is clock and transport only.** Clock, Start, Continue and Stop are followed and passed through to MIDI OUT; incoming notes and CCs are ignored. MIDI OUT never waits on the port, so a busy bus can no longer stall the buttons and screens. Details in [MIDI_SYNC.md](MIDI_SYNC.md).

**Fixed**
- The whole unit felt laggy and slow. Every screen update sent a full frame over I²C, about 25 ms per screen, so knobs and buttons were only read about 20 times a second while a screen was changing. Screens now send only the bytes that changed, a fraction of a millisecond for a knob turn, and refresh at 25 frames a second again
- Step LEDs froze while playing and never updated on the menu pages. They follow the playhead and your presses again
- Menu 1 on a KICK channel was very laggy: screen 2's waveform was re-simulated in full on every frame while HARM, TUNE or TMOD moved, although none of them change the picture
- KEY, SPREAD, TUNE, TMOD, DECAY and SHAPE did nothing unless the kick was on row 4. The kick can be on any track again, and the Daisy keeps its per-hit settings in step with the knobs
- The kick was cut off after its sweep however long DECAY was; see TAIL above
- The MIDI channel selector (hold **CHn** + **Pot 1**) locked rows 4 and 5 and skipped channels 12 and 15. Every track can use any channel 1–16 again, and saved channels load as you set them
- PUMP did nothing: EXT IN had been muted. It is back, with v1.4.0's noise gate keeping an unplugged input silent
- The ground scream's feedback locked at full scale and put out a DC offset with clicks instead of a roar. It is now a 50 Hz roar at a level near the kick's, and it stops when released even with the transport stopped
- FUNCTION + steps 1–3 had been taken over by the kick pads
- The boot animation is back
- Screen 2's left edge was cut off on some screens. It is moved 2 pixels in; `OLED2_NUDGE_PX` in `include/SeqConfig.h` sets it (0 restores the old placement)

**Under the hood**
- Mackie's two oversampled stages run in one pass: about 30 % less CPU, with the output within −82 dB of before
- If the Daisy runs short of CPU, Mackie/Tube fades out for 2 s instead of the whole machine freezing
- Audio blocks stay at two samples, keeping v1.4.0's whine fix

Saved patches from v1.4.0 load; the new controls start at their defaults. If you ran a pre-release build in between, check each track's MIDI channel once.

---

## What's new in v1.4.0

**The kick has its own FX menu.** On a KICK channel, **MENU3** (the Euclid button) now opens six effect slots. Other machines keep Euclid there.

| Knob | Effect | Click |
|---|---|---|
| 1 | DELAY → LOOP → STUT → PITCH | Cycles between them |
| 2 | HPF ↔ LPF | Switches between them |
| 3 | PUMP | EXT IN only, or EXT IN + kick |
| 4 | REVERB | EXT IN only, EXT IN + kick, or kick only |
| 5 | BITCRUSH | EXT IN only, or EXT IN + kick |
| 6 | EROSION (**FUNCTION + turn** sets its frequency, 80 Hz–12 kHz) | EXT IN only, or EXT IN + kick |

- **Hold any knob for a second** to send that effect back to zero at the end of the bar. A `*` marks a queued reset, and turning the knob again cancels it
- **Three new effects:** BITCRUSH, EROSION (a short delay wobbled by a sine and filtered noise, after Ableton's Erosion) and PITCH (±12 semitones, on EXT IN)
- **Reverb** now keeps its tail between hits, ducks under the kick, and adds clocked eighth-note repeats above 65 %
- After five seconds untouched, screen 2 shows an overview of all six slots
- The full reference is in [KICK_MENU2.md](KICK_MENU2.md)

**The kick voice was rebuilt.** On Menu 1 a KICK channel now has:
- **WAVE** (pot 2): from sine towards saw harmonics, without changing the bass
- **SWEEP** (pot 3): how long the pitch sweep lasts, 4–240 ms. Record it under FUNCTION and it changes per step
- **TMOD** (pot 5): 0 is a single glide; above that, a 0.125–16 Hz pitch wobble on the tail
- **TUNE** (pot 6): where the tail's pitch moves to, ±12 semitones

Elsewhere on the kick:
- **SUB** is now a clean +15 dB bass shelf rather than a second oscillator
- **Mackie** runs four times oversampled, through up to three mid-boost stages (the BPF layers)
- **TAIL DELAY** cuts a gap between the punch and the bass, and **BELLY** sets where that gap starts

**Both Daisy outputs now carry the kick and EXT IN as one mono mix.** An unplugged input stays silent instead of adding noise.

**Eurorack outputs:** the Daisy's D2 sends a 5 ms trigger on every kick, and D3 sends MIDI clock at 24 PPQN. Both are 3.3 V logic, so use a buffer for 5 V gear. Wiring is in [daisy-kick/EURORACK_OUTPUTS.md](daisy-kick/EURORACK_OUTPUTS.md).

**Fixed**
- A constant high whine from the Daisy, through any headphones or speaker. Every block of audio is processed in a short burst of CPU work, and those bursts were rippling the power supply into the output, at 3 kHz and later 6 kHz. Blocks are now two samples, which moves the ripple to 24 kHz, above hearing
- FUNCTION + pot 3 on a kick's Menu 1 records the SWEEP lane again; it was being taken over by melody contour
- TUNE could reach the Daisy one hit late and retune the next kick instead
- Releasing FUNCTION on the kick page no longer cancels an FX reset queued for the end of the bar
- The idle FX overview no longer redraws both screens 25 times a second, which slowed knob and button handling

**Under the hood**
- The Daisy skips Mackie, reverb, erosion and pitch entirely while they are off, and works out filter and effect settings only when a knob moves. In desktop tests the default patch runs about 3.5 times faster
- The long delay buffer moved to the Daisy's external memory, freeing internal RAM (90 % → 64 % used)
- About 1,300 lines of code that could never run are gone

Saved patches from v1.3.0 load as before; the new effects start switched off.

---

## What's new in v1.3.0

**The kick has been rebuilt from scratch.** It is one oscillator that starts the same way on every hit. Three things set its shape, the way they do on a dedicated drum machine: the **note** is the pitch the kick settles on, **DEPTH** is how far above that note the punch's pitch sweep starts, and **SHAPE** is how long the sweep lasts and how hard the front of the kick is.

**Shape the kick from the Notes page.** On a KICK channel, Menu 1's knobs take on kick duties:
- **WAVE** (pot 2) morphs the oscillator from a pure sine through a saw (middle) to a square (full), drawn as a little waveform that bends from sine into saw and then square as you turn it, the way Elektron's wave displays do. The bass stays exactly the same at every setting: WAVE only adds harmonics. It is the same oscillator as the sine, locked to it, so the body never phases against the sub and every kick starts the same. The strike's first half-cycle is always the plain swept sine, so SHAPE's punch stays on top and the low end stays put at full WAVE
- **SWEEP TIME** (pot 5) stretches or shortens SHAPE's sweep, from 0.65x to 1.55x, and shows the result in milliseconds. It clicks into place at 1.00x on the way past, and its button snaps it straight back there. Record it under FUNCTION like any Notes-page knob and it changes per step
- **DEPTH** (pot 6, formerly velocity) is where the sweep starts, 0 to 127: 0 is no sweep at all, 127 starts four octaves above the note
- **CURVE** (pot 3) is how the sweep falls: turn it down for a snappy drop that settles fast (a hard tock), up for a pitch that hangs high and then falls (laser / boing). It clicks into place at the plain curve in the middle, and **FUNCTION + pot 3** snaps it back there. Drawn as a little falling curve
- Gate is gone for the kick: the Daisy never used it
- Screen 2 shows the kick's waveform as a scope: the sweep's tight cycles at the front opening out onto the body. While a hit plays, a cursor runs across it in real time

**Tail delay separates the punch from the bass.** The front of the kick plays as normal; with tail delay on, the tail, clean and distorted together, is held down and comes back in at the tail delay time, while it keeps running underneath. Back Menu 2 sets the punch end from 40–100 ms and the Reverb knob click selects KICK TIME, which moves the kick −20 to +20 ms against the clock (see [KICK_MENU2.md](KICK_MENU2.md)).

**One distortion dial.** On the mix page, **DIST** (pot 2) sets the Mackie and Tube levels together.

**K5 no longer dulls as you turn it up.** The compressor that took over the distortion from about a quarter of the way up (and flattened MID I–III) is gone; the drive curve and filter bank are otherwise as before.

**Tube replaces Sherman.** K5's second distortion is now a two-stage tube preamp: it compresses and sags on loud hits, adds warmth underneath, and rolls off gently at the top. It sits at the same level Sherman did, on the same knob, button and mixer slot.

**The kick**
- Mackie sounds the way it did before the rebuild, and turning it up no longer eats the low end
- The DJ **LPF** now works on the kick too; it only ever reached EXT IN before
- Turning any mixer level (LINE, MACKIE, TUBE, BPF, SUB, PUNCH) no longer ticks
- **PUNCH** on the mix page lifts the front of the kick, through the sweep, by up to 6 dB: 0 % is a flat kick. **SUB** is the level of the whole kick
- **BELLY** on the mix page (pot 3) sets how long the punch carries the body before tail delay ducks it, from a tight 0.35x to a fat 2x: a short tock or a punch with a big belly. It also sets how far PUNCH's lift reaches
- Reverse kicks (Menu 2, pot 2's click) no longer click: they start straight from the reversed kick and stay silent after it, instead of letting a sliver of the forward kick through at either end
- The Daisy's unused on-board screen code is gone, along with its per-note redraws
- EXT IN gets a 25 Hz high-pass. The kick does not: after the Mackie it turned the distortion's flat tops back into spikes and clipped hard at high LINE, and before it the Mackie's punch lost bite, while saving no headroom

**Fixed**
- A loud click whenever the kick's HPF was engaged: at the start of every hit it switched back to the unfiltered kick in a single sample
- A tick on every hit when the tail was still sounding, getting louder as SUB went up
- WAVE phasing against the sub: its old saws were detuned in Hz, so every harmonic drifted off the sub and swept through deep nulls over each tail (WAVE is now one phase-locked sine/saw/square oscillator)

Saved patches from v1.2.0 load as before; the new controls start at their centre settings.

---

## What's new in v1.2.0

**Knob movements can now be recorded and looped.** Hold **FUNCTION**, move a knob, then press **step 2**: that movement becomes a loop, replayed one value per step and quantised to the sequencer. Press step 2 again after moving a different knob and the two run together; **step 3** clears them. Grabbing a knob hands that parameter straight back, so a loop can always be caught by hand.

It works on the kick page for every performance parameter except the two repeats, whose CC is a position inside a repeat session rather than a plain amount. On the Notes page it covers pitch, gate and velocity — so a melody can rise and fall on its own. Committing a loop returns the pattern to where it was before you started moving, so the shape plays instead of stacking on top of what you dialled in.

**Holding FUNCTION now makes knob edits provisional.** Release it and the values go back. **FUNCTION + step 1** keeps them instead, so an idea can be tried against the track before committing to it. **FUNCTION + step 3** drops the per-step locks on the page.

**The kick**
- The filter bank reaches down to **85 Hz**, and tightens as it descends, so a low layer picks out a pitch rather than adding weight under the sub
- Stacking filter layers no longer dims the distortion character — only the bank is compensated for its own added energy, not the whole bus
- Fixed a click on every hit with sub and punch down, worse the longer the decay: a gate was cutting the previous tail off in a single sample
- **LOOP** now works on EXT IN rather than the kick, where it belongs; **STUT** covers both, and no longer needs a kick playing to engage
- Tail delay and the FX reset land on the beat instead of wherever the button was pressed
- **STUT** spans `1/4 · 1/4T · 1/8 · 1/8T`, always opening at 1/4 and sweeping up, so a knob position always gives the same rate

**Patterns**
- **Mutate** moves more of the bar at once, keeps evolving while held, and with FUNCTION held reverts the whole burst when released
- **Random velocity** is now rolled once for the pattern and held, so a bar has a shape instead of shimmering; switching it off and on rolls a new one
- **Random slide** gets its own on/off on pot 4's button, re-rolling each time; pot 4's turn sets how many notes it catches
- **Random filter character** on kick fills is now a choice rather than always on — pot 4's button on the kick machine page cycles off, narrow, wide, and everything
- Screen 2 on the kick machine draws the actual filter response, with staged layers dotted in so you can see where they come in
- The Pages menu is also reachable on **FUNCTION + MENU3**

**Fixed**
- Muting with FUNCTION + channels 3–6 often selected the channel instead. The matrix was acting on a key before it had finished reading the row FUNCTION sits on
- The kick could go permanently silent, holding one endless note, until both boards were power-cycled. Its MIDI input had no error handling, so a burst arriving while the screen was redrawing left the port deaf for good

---

## What's new in v1.1.0

**seq-23 now has a voice of its own.** Alongside sequencing external gear, it drives a dedicated kick synthesiser running on a Daisy Seed, played live from the sequencer's own knobs.

**The kick**
- Two distortion characters — *Mackie* and *Tube* — on a parallel send, so the low end stays clean however hard you drive them
- **SHAPE** sweeps the whole voice from a round body, through a tight punch, to a long descending laser
- A three-layer resonant filter bank you can sweep and stack
- A **sidechain reverb** that ducks and re-triggers on every hit, so tails bloom in the gaps instead of washing into the next kick
- Per-hit control of decay, tail delay, pitch sweep and note velocity

**Playing it**
- **MENU2** on a KICK channel — six endless pots for the performance controls
- **FUNCTION + MENU2** — the mix stage: levels for each distortion, the filter bank, sub and punch
- Kick fills pick their own filter character and keep it until the pattern re-seeds, so builds stay varied without drifting
- Patches now save and restore the kick settings along with everything else

**Also fixed:** per-step velocity is respected again when a scale is active.

> The kick firmware lives in [`daisy-kick/`](daisy-kick/) and builds with Make rather than PlatformIO — see its README. Its filter is modelled on the VCF-4 by [Skull & Circuits](https://www.skullandcircuits.com/blog/write-ups-2/vcf-4-2).

---

## Quick start

```bash
cd Sequencer_prototybe
platformio run
platformio run --target upload
```

Connect MIDI OUT (Teensy pin 20 / Serial5 TX) through a standard MIDI driver circuit to your target's MIDI IN. Open the PlatformIO serial monitor at 115200 baud to see firmware logs.

The kick runs on a separate board, a Daisy Seed. To flash it, connect the Seed's USB, hold BOOT, tap RESET, release BOOT, then run:

```bash
make -C daisy-kick program-dfu
```

An `Error 74` after `File downloaded successfully` is normal. See [daisy-kick/README.md](daisy-kick/README.md) for the toolchain.

Pin mappings live in [include/SeqConfig.h](include/SeqConfig.h).

---

## Hardware layout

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

---

## LED behaviour

- **Step LEDs (0–15):** show the selected channel's pattern on the current edit page. Active steps in the channel hue, dim hint when off, white playhead, fill-only steps a steady dim green.
- **Channel LEDs (23–29):** selected channel **green** (or **yellow** if it's muted); every other unmuted channel **red**; muted channels **off**. (Replaces the on-screen channel-number tabs.)
- **Menu / modifier LEDs (16–22):** the active menu's button lights up; the Fill and Function LEDs light while held. The **Page LED** is dark on a one-page channel; on a multi-page channel its colour names the page being edited (1 white, 2 cyan, 3 amber, 4 magenta).
- **Page map:** for a moment after a Page tap, Function + Page or Function + step 1–4, step LEDs 1–4 show the channel's pages: the edit page white, other enabled pages in the channel hue, disabled pages dark.
- **Paused hint:** when stopped, the **Function** and **Menu 4** LEDs slow-pulse white to show the Play combo.
- **Slide-all (Function + Fill):** the whole chain ripples as a dark-purple wave.

---

## Transport

| Action | How |
|---|---|
| Play / Stop | Hold **Function** + tap **Menu 4** |
| Tempo (BPM) ± 1 | Hold **Function** + rotate **Pot 1** anywhere |
| Save patch | Tap **Function** 5 times in a row (≤ 2 s between taps, no step held). `SAVED!` splash on success. |
| Clear current channel | Hold **Function + Page + Fill** together for **1 second** — `CLEAR CH n` splash |
| Clear EEPROM | Send `c` over serial |

Internal MIDI clock runs from the Teensy hardware timer at 24 PPQN. If external clock (`0xF8`) is detected on MIDI IN, the firmware switches to external sync automatically; if it stops for > 2 s, it falls back to internal.

---

## Channels

Seven independent tracks, each with its own pattern, pages, MIDI Out channel, default note, velocity, mute state, machine, scale, etc.

| Action | How |
|---|---|
| Select channel | Tap **CH1..CH7** button (its LED turns green) |
| Mute / Unmute channel | Hold **Function** + tap **CHn** — `MUTE` splash with strikethrough; LED turns yellow |
| Open channel focus (mute + MIDI Out) | Hold **CHn** — OLED switches to focus view |
| Change MIDI Out channel for held channel | Hold **CHn** + rotate **Pot 1** (1..16, persisted per channel) |
| Change root note for held channel | Hold **CHn** + rotate **Pot 2** (transposes the channel's notes) |

Default MIDI Out mapping at first boot: `CH1 → MIDI ch 1`, `CH2 → ch 2`, … `CH7 → ch 7`. Persisted to EEPROM after a save.

---

## Step editing

Step buttons toggle the active channel's pattern on the current edit page in every menu. While a step is **held**:

- **Tap Function** — cycle that step's Fill state (`NORMAL → FILL-ONLY`). Fill-only steps trigger only while the Fill button is held. Splash shows `STEP n FILL`.
- **Turn a pot (Notes page)** — write a **P-Lock** for that step (see below).

When a step is turned off it resets all per-step P-Locks (pitch, gate, velocity, slide, ratchet, fill) so re-enabling starts clean.

The **Fill** button held (alone) = global performance modifier: any step whose Fill state is `1` triggers; anti-fill (`2`) steps drop out. Fills are global (all channels).

### P-Locks (per-step parameter locks)

On the **Notes** page, hold a step and turn a pot to pin a value on just that step, independent of the channel/generative settings:

| Held step + | Locks |
|---|---|
| Pot 1 (rotate) | Note (pitch) for that step |
| Pot 4 (rotate) | Slide on/off for that step |
| Pot 5 (rotate) | Gate length for that step |
| Pot 6 (rotate) | Velocity for that step |

P-Locked steps keep their values until the channel is regenerated (Pot 2 button) — then they "re-join" the generated pattern. Random velocity / random gate (below) never override a P-Locked step.

---

## Menus

Four menus, on the matrix menu buttons (pages live on the Page button, see **Pages** below). On boot the unit starts on the **Notes** page.

### Menu 1 — Notes (Generative)
Per-channel generative note engine. The six pots are laid out in two rows of three to line up physically with the encoders:

| Pot | Rotate | Button press |
|---|---|---|
| Pot 1 | Root note (transposes existing pattern) | Toggle generative mode (scale 0 ↔ last used) |
| Pot 2 | Scale: Major, Minor, Penta, Locrian, Dim, Atonal | Re-randomize note sequence |
| Pot 3 | Octave spread 0–60 semitones | **Mutate** — nudge one currently-triggering note |
| Pot 4 | Slide probability 0–100 % (re-rolls slides) | — |
| Pot 5 | Gate length (11 divisions) | Toggle **random gate** (per note, full 1/32..1) |
| Pot 6 | Channel velocity 0–127 | Toggle **random velocity** (per note, ± 27) |

- **Function + Pot 3 (encoder 3) = contour bias** (−100…+100): clockwise biases new generations toward **ascending** motion, anti-clockwise toward **descending**; the harder you turn, the more consistently mono-directional. Shown as a growing up/down arrow on screen 2.
- **Mutate** (Pot 3 press) only changes a step that is actually being triggered (honours machine overlays, skips anti-fill steps). On a multi-page channel it can change any sounding step on any enabled page, never a disabled one.
- `R` next to GATE / VEL on screen indicates random gate / random velocity is on.

**Screen 2:** a piano-roll of the channel's notes — block height = pitch, width = note length (clipped to the next note). It follows the page that's **playing** on multi-page channels, and shows the contour-bias arrow on the right.

### Menu 2 — Analog Outs (CV)
Analog CV outputs via the MAX11300 (PIXI) over SPI. `NUM_CV_OUTS` assignable ports (default 4 → PIXI ports 0–3) are configured as 0–10V DACs. First version is a manual control surface — pots 1..N set each output's voltage (0–10V), which also serves as a no-serial bring-up test. **Screen 2** shows level bars per output. Assignment modes (follow channel pitch / gate / velocity / etc.) are TBD. Pins: MOSI 11 / MISO 12 / SCK 13 / CS 37 / CNVTB 32 / INTB 28. Serial `v` runs a voltage self-test. (The old Step Visualizer view still exists in firmware but is no longer bound to a menu button.)

### Menu 3 — Euclid
On a KICK channel, Euclid can replace the kick generator's trigger positions without changing its note, key, or timbre controls.

Euclidean rhythm generator, laid out like the Notes page (pattern grid + ON/OFF header over a pot-aligned 2×3 grid):

| Pot | Rotate | Button |
|---|---|---|
| Pot 1 | Pulses (number of triggers) | Toggle Euclid engine on/off |
| Pot 2 | Offset (rotates pattern) | — |
| Pot 3 | Scale mode | — |
| Pot 4 | Channel velocity | — |
| Pot 5 | Gate length | — |
| Pot 6 | Slide probability (re-rolls) | — |

**Screen 2:** a circular pulse view with slide chains drawn between sliding steps. When Euclid is off the ring simply reads as off (no redundant OFF label or empty bar).

### Menu 4 — Trigger Machines
Per-channel drum/trigger generators. All machines now share one **incremental accumulation** engine: each machine has a skeleton (always-on steps) and density adds one weighted-random extra trigger at a time. Lower-weighted steps come in less often, giving each machine its character; at maximum density every machine fills all 16 steps. Selecting a machine starts at density 0 (skeleton only). Dropping density back to 0 re-seeds a fresh set, so it varies slightly each pass.

| Pot | Action |
|---|---|
| Pot 1 (rotate) | Machine type: OFF, KICK, HIHAT, SNARE, ANTIKICK, PERC, EUCLID (resets density to 0) |
| Pot 2 (rotate) | Density 0 … machine pool size (incremental, one trigger per step) |
| Pot 3 (rotate) | Shift 0–15 (rotates the whole pattern) |
| Pot 4–6 (rotate) | KICK only: note spread, ratchet probability, "extras-as-fills" toggle |
| **Step button (1–16)** | Cycles the step's overlay: `AUTO → FORCE-ON → FORCE-OFF → AUTO` (persists across machine changes) |

Machines:
- **KICK** — 4-on-the-floor skeleton (steps 1, 5, 9, 13). Density first fills the 8th-note offbeats (~70 % weighted toward steps 3, 7, 11, 15) to split 4/4 into 8/8, with ~30 % variation on the other 1/16ths. KICK can also add note spread and ratchet fills on the extras.
- **HIHAT** — skeleton on the offbeats; fills downbeats then 1/16ths.
- **SNARE** — skeleton on the backbeats (5, 13); fills ghost notes around them.
- **ANTIKICK** — skeleton on the 1/8 offbeats; fills the other 1/16ths before the downbeats.
- **PERC** — skeleton on every 1/8; fills the in-between 1/16ths.
- **EUCLID** — re-uses the Menu 3 Euclid pattern, with the Menu 4 shift applied.

**Screen 2:** machine icon + name + a density fill bar (one segment per pool slot). OLED grid marks: `+` = force-on, line through cell = force-off, faint dot = machine wanted it on but you overrode it off. User P-Lock ratchets (Step Visualizer) merge with machine ratchets — the larger wins.

### Pages — Page button
Each channel has **1–4 pages** of 16 steps and plays its own pages in order (1 → last → 1 …), whatever the other channels use.

| Control | Action |
|---|---|
| **Function + Page** | Cycle the selected channel's page count 1 → 2 → 3 → 4 → 1 (applied when Page is released; if Fill joins in it is the clear combo instead and the count is left alone) |
| Tap **Page** | Step the page being edited through the channel's enabled pages |
| **Function + step 1–4** | Jump to that page, if the channel already has it. Not on the KICK channel (its pads), not over a Trigger Machines overlay edit, and FUNCTION + step 1–3 keep their record roles first (commit, loop, clear locks) |

A splash shows the channel and its pages (edit page filled).

**Adding pages** copies page 1 into the new pages, so the pattern sounds the same until you generate or mutate. **Removing pages** only disables them.

**Generating with pages (motif).** Every note generator writes page 1 as before and builds the other enabled pages from it: each step copies page 1, and a few are changed — a different note from the same scale and spread, or less often a re-rolled slide. Changes cluster in the **last quarter** of the pattern: the last 8 steps of page 2 with 2 pages, the last 12 of page 3 with 3, all of page 4 with 4 (about 60 % of those steps change, about 6 % elsewhere). One page is generated freely, as before. This covers Notes generate / regenerate / scale changes, random slide, and the KICK machine's note spread. Disabled pages are never touched.

The old Pages menu (Pattern length, rate, Global/Channel scope) is gone; a saved pattern length still loads and plays.

## Modifier combos cheat-sheet

| Combo | Effect |
|---|---|
| **Function + Menu 4** | Play / Stop |
| **Function + Pot 1 turn** | BPM ± 1 with full-screen splash |
| **Function + Pot 3 turn** (Notes) | Melodic contour bias (ascending / descending) |
| **Function + CHn** | Mute / unmute channel n |
| **Function + Fill** (held) | Slide-all on the active channel (purple LED wave) |
| **Function + Page** | Cycle the selected channel's page count 1 → 2 → 3 → 4 → 1 |
| **Function + step 1–4** | Jump to that page (enabled pages only) |
| **Function + Page + Fill** (held 1 s) | Clear the active channel |
| **Function × 5 (taps)** | Save patch to EEPROM |
| **Function tap with step held** | Toggle that step's Fill state |
| **CHn held** | OLED focus view for that channel (mute + MIDI Out ch) |
| **CHn held + Pot 1 turn** | Change that channel's MIDI Out channel (1–16) |
| **CHn held + Pot 2 turn** | Change that channel's root note |
| **Fill held (alone)** | Global performance fill — fill-only steps trigger, anti-fill steps drop out |

---

## Gate lengths

11 divisions, in ticks (24 PPQN — one 16th step = 6 ticks):

| Index | Name | Ticks |
|---|---|---|
| 0 | 1 (whole) | 96 |
| 1 | 3/4 | 72 |
| 2 | 1/2 | 48 |
| 3 | 3/8 | 36 |
| 4 | 1/4 | 24 |
| 5 | 3/16 | 18 |
| 6 | 1/8 | 12 |
| 7 | 3/32 | 9 |
| 8 | 1/16 (default) | 6 |
| 9 | 1/24 | 4 |
| 10 | 1/32 | 3 |

Slide steps automatically extend their gate past the step boundary so the next note gets portamento on synths that support it. Non-slide steps end one tick early to leave room for envelope release.

---

## Save / load

EEPROM layout is versioned (current = **v11**, magic `13572477`). On boot the firmware checks the magic and loads everything; a mismatch (e.g. after a version bump) starts blank with defaults.

Saved per channel: pattern + per-step pitches/velocities/slides/ratchets/lengths/fill states (all pages), mute, Euclid params, channel pitch/velocity, MIDI Out channel, generative slide probability, octave spread, trigger machine type + density + shift, machine overlay, kick live params, **number of pages**, and **pattern step count**.

> Live performance toggles — random velocity, random gate, and the contour bias — are intentionally **not** persisted.

**To persist your work:** tap **Function 5 times in a row**. Without that, changes are lost on reset. To wipe EEPROM: send `c` in the serial monitor.

---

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

---

## Visual feedback (OLED splashes)

| Splash | Trigger | Duration |
|---|---|---|
| Spiral boot animation (mirrored on screen 2) + centred boot card | Power-on | ~1.8 s spiral, then card held 3 s |
| `PLAY` / `STOP` (inverted full-screen) | Function + Menu 4 | 900 ms |
| `BPM nnn` (full-screen) | Function + Pot 1 | 1.5 s (refreshes per tick) |
| `CH n  MIDI OUT ch n` | CHn held | While held |
| `MUTE` / `ON` (bordered) | Function + CHn | 600 ms |
| `STEP n FILL/NORM` (bordered) | Function tap with step held | 700 ms |
| `CLEAR CH n` (inverted) | Function + Page + Fill (1 s hold) | 700 ms |
| `CH n` + page boxes (bordered) | Function + Page, Page tap, Function + step 1–4 | 800 ms |
| `SAVED!` (large text) | Function × 5 taps | 600 ms |

---

## Defaults at first boot

- BPM: 200
- Channel pitch: **A1** (MIDI note 33, matches Rytm MK2 default trig note)
- Channel velocity: **100** for every channel
- MIDI Out: `CH n → MIDI channel n`
- Gate length: 1/16
- Scale (when gen mode enabled): Major
- Trigger machine: OFF
- Pages: 1 page, 16 steps
- Boots into the Notes page

---

## Pin mapping (full reference)

See [include/SeqConfig.h](include/SeqConfig.h) for the authoritative list. Summary:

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

---

## Troubleshooting

| Symptom | Check |
|---|---|
| Target doesn't trigger | Verify the channel's MIDI Out (`CHn held + Pot 1`) matches the receiver. Default trig note is **A1 (33)**. |
| A button does the wrong thing | Send `t`, press it, note the index, and compare against the matrix map / `include/SeqConfig.h`. |
| Patch doesn't survive reboot | You must tap Function × 5 to save. EEPROM version bumps reset to defaults. |
| Second screen blank | The secondary OLED is optional and auto-detected on Wire1 (pins 17/16). The unit runs fine without it. |
| External clock drifts | The firmware re-locks BPM from a rolling timestamp window; sustained drift means the external master is unstable. |

---

## Contributing

This is a private prototype. To contribute or report bugs, open an issue or contact the author.

## License

See project root for any license files. No formal release license is guaranteed for this prototype.

---

_This project is actively under development — expect breaking changes._
