# seq-23 manual

How to play seq-23: the sequencer first, then the kick, the audio input and the synth machines. For building and flashing see the [README](../README.md); for pins and wiring see [HARDWARE.md](HARDWARE.md).

**Contents**
- [Transport](#transport) · [Channels](#channels) · [Step editing](#step-editing) · [Menus](#menus)
- [The kick channel](#the-kick-channel) · [EXT IN](#ext-in-the-audio-input) · [Synth channels](#synth-channels)
- [Modifier combos](#modifier-combos-cheat-sheet) · [LEDs](#led-behaviour) · [Gate lengths](#gate-lengths) · [Save / load](#save--load)
- [Screen messages](#visual-feedback-oled-splashes) · [Defaults](#defaults-at-first-boot) · [Troubleshooting](#troubleshooting)

## Transport

| Action | How |
|---|---|
| Play / Stop | Hold **Function** + tap **Menu 4** |
| Tempo (BPM) ± 1 | Hold **Function** + rotate **Pot 1** anywhere |
| Save patch | Tap **Function** 5 times in a row (≤ 2 s between taps, no step held). `SAVED!` splash on success. |
| Clear current channel | Hold **Function + Page + Fill** together for **1 second** — `CLEAR CH n` splash |
| Clear EEPROM | Send `c` over serial |

Internal MIDI clock runs from the Teensy hardware timer at 24 PPQN. If external clock (`0xF8`) is detected on MIDI IN, the firmware switches to external sync automatically; if it stops for > 2 s, it falls back to internal.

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
On a KICK channel, a synth channel or EXT IN this button opens that instrument's page instead; see the sections below. On every other channel:

Analog CV outputs via the MAX11300 (PIXI) over SPI. `NUM_CV_OUTS` assignable ports (default 4 → PIXI ports 0–3) are configured as 0–10V DACs. First version is a manual control surface — pots 1..N set each output's voltage (0–10V), which also serves as a no-serial bring-up test. **Screen 2** shows level bars per output. Assignment modes (follow channel pitch / gate / velocity / etc.) are TBD. Pins: MOSI 11 / MISO 12 / SCK 13 / CS 37 / CNVTB 32 / INTB 28. Serial `v` runs a voltage self-test. (The old Step Visualizer view still exists in firmware but is no longer bound to a menu button.)

### Menu 3 — Euclid
On a KICK channel, Euclid can replace the kick generator's trigger positions without changing its note, key, or timbre controls. On a synth channel this button opens the synth's FX page instead.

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

## The kick channel

A channel becomes the kick by choosing the **KICK** machine in Menu 4 with its MIDI Out on channel 15. Its menus then control the kick Daisy.

| Page | Knob 1 | Knob 2 | Knob 3 | Knob 4 | Knob 5 | Knob 6 |
|---|---|---|---|---|---|---|
| Menu 1 | KEY | BPF MIX | SPREAD (press: scale) | PUMP / REVERB (press: switch) | TMOD | TUNE |
| Menu 2 | SWEEP | DECAY (press: reverse) | TAIL (press: 32 ms gap) | BPF 1–3 (press: how many) | MACKIE / TUBE / RAT (press: switch) | SHAPE |
| Function + Menu 2 | PUNCH END, 40–150 ms | Synth clock division | Bus compressor (press: on/off) | KICK GAIN, −15 to +21 dB | Cut fade (press: on) | Reverb (click: KICK TIME, ±20 ms) |

Menu 3 is Euclid, which replaces only the kick's rhythm. Menu 4 is Trigger Machines as on any channel.

- **SHAPE** is how far the pitch starts above the note, **SWEEP** how long it takes to fall, **DECAY** how long the kick rings
- **TAIL** holds the kick open and then cuts it; fully clockwise nothing is cut and DECAY alone sets the length
- **BPF** is three resonant bands after the distortion; **BPF MIX** sets their level, and at zero they are out of the path
- **MACKIE**, **TUBE** and **RAT** are three distortions; the clean kick is layered beside the distorted one
- **KICK TIME** moves every kick up to 20 ms early or late against the other channels

### Kick pads

With the KICK channel selected, the 16 step buttons are performance pads that act while held. Most take effect from the next kick, so they stay on the beat. Screen 2 shows what the held pad is doing.

| Step | While held |
|---|---|
| 1 | Mutes new kicks; tails keep ringing |
| 2 | Random high-pass, 140–800 Hz |
| 3 | Kick up one semitone |
| 4 | New kicks are cut at PUNCH END |
| 5 | Stutter on the audio input: the last quarter note repeats |
| 6 | Kicks play reversed |
| 7 | Rolls a random variation of the kick (the cue) |
| 8 | DRIVE: the selected distortion flips, to full if it is below halfway, to clean if above |
| 9 | Random BPF setting, held |
| 10 | Roll: 1/4 → 1/8 → 1/16 → 1/32 across one bar |
| 11 | Kick fades down over 2 s, back in ½ s |
| 12 | Dub echo |
| 13 | BPF LFO: one resonant band sweeps up and down once per bar |
| 14 | Back to the previous kick |
| 15 | Hear the cue instead of the kick |
| 16 | Keep the cue |

Because every step is a pad on the KICK channel, program the kick's rhythm with Euclid or the kick machine. **Function + steps 1–3** remain the knob-loop record controls (keep an edit, turn a movement into a loop, clear the loops).

To have the pads at hand on every channel, open the synth back menu (Function + Menu 2 on a synth channel) and push knob 4 for **KICK MODE**; push again for **LIVE STEPS**.

Full detail: [HELD_FX.md](HELD_FX.md) for the pads, [KICK_MENU2.md](KICK_MENU2.md) for the menus and MIDI CCs, [daisy-kick/README.md](../daisy-kick/README.md) for the sound engine.

## EXT IN: the audio input

The kick Daisy has an audio input. Channel 7 can become its page: in Menu 4, press knob 1 until the machine reads **EXT IN**. The channel's steps then send no MIDI.

The two inputs are summed to mono and mixed with the kick at the end of the chain. Each kick turns the input down through a compressor and lets it come back afterwards, so the kick always cuts through.

| Menu 1 knob | Turn | Press |
|---|---|---|
| 1 | DEPTH: how loud a kick has to be to duck the input | Compressor on / off |
| 2 | RATIO, 1.5:1 to 20:1, then LIMIT | — |
| 3 | ATTACK, 0.5–50 ms | — |
| 4 | RELEASE, 20 ms–1 s | — |
| 5 | IN LEVEL, mute to +10.8 dB | 90 Hz high-pass on the input, on / off |
| 6 | SC HPF: the compressor hears the kick only above this. Fully left is AUTO | Bypass: the input goes straight to the mix |

Kick pad 5 stutters the input. Detail: [daisy-kick/README.md](../daisy-kick/README.md#ext-in-the-audio-input-ducked-by-the-kick).

## Synth channels

With the second Daisy fitted, a channel can play one of three machines: in Menu 4, press knob 1 to step through **ACID**, **HOOVER** and **SCREECH**. Notes, slides and accents come from the channel's pattern.

| Page | Knobs 1–6 |
|---|---|
| Menu 2, ACID | CUTOFF, RESONANCE, ENV MOD, DECAY, ACCENT, SAW / SQUARE |
| Menu 2, HOOVER | BODY, SWARM, CHO, BAND, MOTION, BRUTAL |
| Menu 2, SCREECH | LENGTH, SWEEP, METAL, VOWEL, ERROR, BURN |
| Menu 3, all three | Band-pass, distortion, high-pass, delay, reverb (not connected in the current synth firmware), erosion |
| Function + Menu 2 | Knob 3 is ACID TIME, ±20 ms for all synth channels (push: back to 0). A push on knob 4 switches the step buttons between LIVE STEPS and KICK MODE |

Detail: [acid-seed3/README.md](../acid-seed3/README.md).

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

## LED behaviour

- **Step LEDs (0–15):** show the selected channel's pattern on the current edit page. Active steps in the channel hue, dim hint when off, white playhead, fill-only steps a steady dim green.
- **Channel LEDs (23–29):** selected channel **green** (or **yellow** if it's muted); every other unmuted channel **red**; muted channels **off**. (Replaces the on-screen channel-number tabs.)
- **Menu / modifier LEDs (16–22):** the active menu's button lights up; the Fill and Function LEDs light while held. The **Page LED** is dark on a one-page channel; on a multi-page channel its colour names the page being edited (1 white, 2 cyan, 3 amber, 4 magenta).
- **Page map:** for a moment after a Page tap, Function + Page or Function + step 1–4, step LEDs 1–4 show the channel's pages: the edit page white, other enabled pages in the channel hue, disabled pages dark.
- **Paused hint:** when stopped, the **Function** and **Menu 4** LEDs slow-pulse white to show the Play combo.
- **Slide-all (Function + Fill):** the whole chain ripples as a dark-purple wave.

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

## Save / load

The patch is kept in the Teensy's EEPROM in a versioned layout (currently v28). Patches saved by older firmware, back to v11, still load; anything they do not contain starts at its default. An EEPROM the firmware does not recognise starts blank with defaults.

Saved per channel: pattern + per-step pitches/velocities/slides/ratchets/lengths/fill states (all pages), mute, Euclid params, channel pitch/velocity, MIDI Out channel, generative slide probability, octave spread, trigger machine type + density + shift, machine overlay, the kick's settings, the synth machines' settings, the EXT IN settings, KICK TIME and ACID TIME, the step-button mode, **number of pages**, and **pattern step count**.

> Live performance toggles — random velocity, random gate, and the contour bias — are intentionally **not** persisted.

**To persist your work:** tap **Function 5 times in a row**. Without that, changes are lost on reset. To wipe EEPROM: send `c` in the serial monitor.

## Visual feedback (OLED splashes)

| Splash | Trigger | Duration |
|---|---|---|
| Spiral boot animation (mirrored on screen 2) + centred boot card | Power-on | ~1.8 s spiral, then the card (name and version) for 0.3 s |
| `PLAY` / `STOP` (inverted full-screen) | Function + Menu 4 | 900 ms |
| `BPM nnn` (full-screen) | Function + Pot 1 | 1.5 s (refreshes per tick) |
| `CH n  MIDI OUT ch n` | CHn held | While held |
| `MUTE` / `ON` (bordered) | Function + CHn | 600 ms |
| `STEP n FILL/NORM` (bordered) | Function tap with step held | 700 ms |
| `CLEAR CH n` (inverted) | Function + Page + Fill (1 s hold) | 700 ms |
| `CH n` + page boxes (bordered) | Function + Page, Page tap, Function + step 1–4 | 800 ms |
| `SAVED!` (large text) | Function × 5 taps | 600 ms |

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

## Troubleshooting

| Symptom | Check |
|---|---|
| Target doesn't trigger | Verify the channel's MIDI Out (`CHn held + Pot 1`) matches the receiver. Default trig note is **A1 (33)**. |
| A button does the wrong thing | Send `t`, press it, note the index, and compare against the matrix map / `include/SeqConfig.h`. |
| Patch doesn't survive reboot | You must tap Function × 5 to save. Patches from older firmware still load. |
| Second screen blank | The secondary OLED is optional and auto-detected on Wire1 (pins 17/16). The unit runs fine without it. |
| External clock drifts | The firmware re-locks BPM from a rolling timestamp window; sustained drift means the external master is unstable. |
