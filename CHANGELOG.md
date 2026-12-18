# seq-23 version history

seq-23 is an ongoing prototype; these versions mark its stages, not finished
releases. The newest is first. A version covers all three firmwares: the Teensy
sequencer, the kick Daisy and the synth Daisy. Unless a version says
otherwise, flash every board you use when you move to it; the boards share a
MIDI protocol that changes between versions.

| Version | In short |
|---|---|
| [v2.0.0](#v200) | New kick voice, three distortions, resonant filter bank; the audio input becomes a channel the kick ducks; three synth machines; up to four pages per channel |
| [v1.5.0](#v150) | New kick engine, performance pads, a second Daisy for synths, MIDI IN as clock only |
| [v1.4.0](#v140) | The kick gets its own FX menu |
| [v1.3.0](#v130) | The kick rebuilt from scratch as one oscillator |
| [v1.2.0](#v120) | Knob movements can be recorded and looped |
| [v1.1.0](#v110) | A kick voice of its own, on a Daisy Seed |

## v2.0.0

**The kick has a new voice, three distortions and a resonant filter bank. The kick board's audio input becomes a channel of its own that the kick ducks. The synth board plays three machines, and every channel can run up to four pages.** Flash all three boards: the Teensy, the kick Daisy and the synth Daisy.

(The boot screen briefly read v1.6.0 during development. There was no v1.6.0 release; its work is part of this version.)

**Kick voice**
- The pitch now falls from the very first sample, as a 909's does. It used to rise for a few milliseconds before falling, which made the hit feel late
- Every hit starts the same way: nothing is carried over from the hit before
- The oscillator enters the chain 6 dB quieter, which gives the distortions and the output more room before anything clips

**Three distortions.** Menu 2 knob 5 is **MACKIE**, **TUBE** or **RAT**; press the knob to switch.
- All three run four times oversampled, so they no longer add the harsh digital edge the RAT had
- The clean kick is layered beside the distorted one, so the sub and the hit stay intact at full drive
- Tube keeps its low end

**BPF: a resonant filter bank after the distortion.** Menu 2 knob 4 tunes up to three bands (press: how many). **BPF MIX** on Menu 1 knob 2 sets how loud they are, from off to 200 %; it replaces HARM. Turning a band glides instead of stepping, and with BPF MIX at zero the bank is out of the path completely.

**Output.** The back menu's compressor (FUNCTION + Menu 2, knob 3) is now a bus compressor in the style of an SSL desk. The output limiter is gone. KICK GAIN sets the kick's level only.

**Pads** (step buttons held on the KICK channel). Changed since v1.5.0:

| Step | While held |
|---|---|
| 4 | New hits are cut at **PUNCH END** (back menu knob 1, 40 to 150 ms) whatever DECAY is |
| 5 | **Stutter** on the audio input: the last quarter note repeats |
| 8 | DRIVE flips whichever of Mackie, Tube or RAT is selected |
| 10 | The roll is played by the sequencer itself, so its hits land exactly on the kick's grid |
| 12 | Dub echo, with the same PUNCH END cut as step 4 |
| 13 | **BPF LFO**: one resonant band sweeps up and down once per bar. It replaces GROUND SCREAM |

In the synth back menu (FUNCTION + Menu 2 on a synth channel) a push on knob 4 selects **KICK MODE**: the step buttons are then kick pads on every channel.

**EXT IN: the audio input as a channel.** Channel 7 can become the page for the kick Daisy's audio input: Menu 4, press knob 1 until it reads EXT IN. Its steps then send no MIDI.
- The two inputs are summed to mono and mixed with the kick at the very end of the chain
- Each kick turns the input down through a sidechain compressor and lets it come back afterwards. The compressor listens to the kick through a high-pass, so the hit ducks the input and the sub under it does not
- Menu 1 on that channel: knob 1 DEPTH (press: on/off), 2 RATIO, 3 ATTACK, 4 RELEASE, 5 IN LEVEL (press: a 90 Hz high-pass on the input), 6 SC HPF (press: bypass the compressor)

**Synth board: three machines.** Each synth channel plays **ACID** (now built on the Open303 voice), **HOOVER** or **SCREECH**; Menu 4, knob 1 press switches. The three share one effects page: a band-pass that sweeps in time with the bar (1, 2, 4 or 8 bars), distortion, a 24 dB/octave high-pass up to 1 kHz, a tempo-synced delay and erosion.

**Pages.** Every channel has its own 1 to 4 pages and plays them in order, whatever the other channels use.
- **FUNCTION + PAGE** cycles the selected channel's page count; a tap on **PAGE** steps through its pages for editing
- New pages start as copies of page 1. The note generators then build the later pages as variations of page 1, with most of the changes in the last quarter of the pattern, so a long pattern keeps a motif and ends with a turnaround
- The old Pages menu (pattern length and rate knobs) is removed

**Timing.** **KICK TIME** (kick back menu, knob 6 after a click) and **ACID TIME** (synth back menu, knob 3) move the kick or the synths up to 20 ms early or late against everything else.

**Fixed**
- Three-page patterns played the wrong pages
- The kick's timing offset never took effect
- The LEDs of pads 4 and 11 were swapped
- The boot card is shown for 0.3 s instead of 3 s

**Under the hood**
- The kick Daisy runs its code from the processor's fast on-chip RAM and hands each block of audio to the converter at a fixed time, so its timing no longer depends on how a build happens to be laid out
- The kick's work is spread evenly over the audio blocks; bursts of work were audible as noise on this board

Saved patches from v1.5.0 load; the new controls start at their defaults.

## v1.5.0

**A new kick engine and performance pads, plus a round of fixes that make them usable.** Flash both the Teensy and the Daisy: the boards talk a new protocol, and old firmware on either side gives wrong pitches and dead kick controls.

**A new kick engine.** The kick is one oscillator, modelled on a 909, with a fixed 60 ms body and a DECAY from 40 ms to 2.4 s after it. Before every hit the Teensy sends the kick's pitch, decay, shape, sweep and tail tune together, so a hit never starts with half-old, half-new settings. Any track with the KICK machine on MIDI channel 15 plays it.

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

**Performance pads.** With the KICK channel selected, the step buttons play kick effects while held; on every other track they edit the pattern as normal. Most take effect from the next kick, so they stay on the beat.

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
| 10 | Ratchet: 1/4 → 1/8 → 1/16 → 1/32 across one bar |
| 11 | Kick fades down over 2 s, back in ½ s |
| 12 | Dub echo |
| 13 | **GROUND SCREAM**: a crackle, half a second of silence, then a 50 Hz roar; kicks come back underneath after 4 s |
| 14 | Back to the previous kick |
| 15 | Hear the cue instead of the kick |
| 16 | Keep the cue |

- **On the KICK channel every step is a pad**, so program the kick's own rhythm with Euclid or the kick generator
- **Screen 2 shows what a pad does** while you hold it on the KICK channel, with live values: the high-pass frequency, the note step 3 will play, the cue's settings, or the drive change, e.g. `MACKIE 30% > 100%`
- **FUNCTION + steps 1–3** are still the knob-loop record controls: keep an edit, turn a movement into a loop, clear the loops
- The full reference is in [HELD_FX.md](docs/HELD_FX.md) and [KICK_MENU2.md](docs/KICK_MENU2.md)

**A second Daisy for synths (optional).** A second Seed running [acid-seed3](acid-seed3/README.md) plays ACID, HOOVER and SCREECH voices. In Menu 4, press knob 1 to switch a track's sound between them. Row 5 on MIDI 12 can also follow the kick, playing an off-beat bass on the kick's tail pitch; mute row 5 to stop it.

**MIDI IN is clock and transport only.** Clock, Start, Continue and Stop are followed and passed through to MIDI OUT; incoming notes and CCs are ignored. MIDI OUT never waits on the port, so a busy bus can no longer stall the buttons and screens. Details in [MIDI_SYNC.md](docs/MIDI_SYNC.md).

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

## v1.4.0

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
- The full reference is in [KICK_MENU2.md](docs/KICK_MENU2.md)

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

## v1.3.0

**The kick has been rebuilt from scratch.** It is one oscillator that starts the same way on every hit. Three things set its shape, the way they do on a dedicated drum machine: the **note** is the pitch the kick settles on, **DEPTH** is how far above that note the punch's pitch sweep starts, and **SHAPE** is how long the sweep lasts and how hard the front of the kick is.

**Shape the kick from the Notes page.** On a KICK channel, Menu 1's knobs take on kick duties:
- **WAVE** (pot 2) morphs the oscillator from a pure sine to a five-voice supersaw, drawn as a little waveform that bends from sine into saw as you turn it, the way Elektron's wave displays do. The bass stays exactly the same at every setting: WAVE only adds the saw's harmonics. The saws are locked to the sub the way the sine is, so the body never phases against it and every kick starts the same; only the top shimmers. Their buzz is kept above 250 Hz, a sine sub under a high-passed supersaw, so SHAPE's punch cuts through and the low end stays put at full WAVE
- **SWEEP TIME** (pot 5) stretches or shortens SHAPE's sweep, from 0.65x to 1.55x, and shows the result in milliseconds. It clicks into place at 1.00x on the way past, and its button snaps it straight back there. Record it under FUNCTION like any Notes-page knob and it changes per step
- **DEPTH** (pot 6, formerly velocity) is where the sweep starts, 0 to 127: 0 is no sweep at all, 127 starts four octaves above the note
- **CURVE** (pot 3) is how the sweep falls: turn it down for a snappy drop that settles fast (a hard tock), up for a pitch that hangs high and then falls (laser / boing). It clicks into place at the plain curve in the middle, and **FUNCTION + pot 3** snaps it back there. Drawn as a little falling curve
- Gate is gone for the kick: the Daisy never used it
- Screen 2 shows the kick's waveform as a scope: the sweep's tight cycles at the front opening out onto the body. While a hit plays, a cursor runs across it in real time

**Tail delay separates the punch from the bass.** The front of the kick plays as normal; with tail delay on, the tail, clean and distorted together, is held down and comes back in at the tail delay time, while it keeps running underneath. **DECAY** now runs from 45 ms to 2.4 s; there is no infinite setting any more.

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
- The supersaw phasing against the sub: its saws were detuned in Hz, so every harmonic drifted off the sub and swept through deep nulls over each tail

Saved patches from v1.2.0 load as before; the new controls start at their centre settings.

## v1.2.0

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

## v1.1.0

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
