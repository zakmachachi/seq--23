# Acid Seed 3 — Open303, Hoover, Screech

This firmware is a native C++ Open303 voice, the Hoover and the Screech, and
their MIDI receiver. The optional post-voice stages, shared by the three
machines, are skitter, a bar-synced dual band-pass, RAT
distortion, a clock-synced delay, erosion and a 24 dB/oct high-pass. All are exact
bypasses at zero: they do not process or update their state while bypassed and
return the input unchanged; the band-pass and high-pass fade in and out over
20 ms and 10 ms. While the band-pass, the Hoover or the Screech runs, a peak
ceiling holds the output at 0.9 of full scale. It does not instantiate the
older synth effects (reverb, tube send), a compressor or a sidechain
pump. Open303's wavetable data
is in onboard SDRAM; executable code is linked to internal flash. QSPI is unused.

There are three machines with one monophonic voice each. Each of MIDI channels
12, 13 and 14 plays the machine its last CC119 chose: 0 Acid (the default),
64 Screech, 127 Hoover. Channels on different machines sound together;
channels on the same machine share its voice, and a note is played
immediately, so one lane cannot wait behind another lane's handoff. The
machines are summed into the shared effects. A machine nobody plays is not
run: with only the acid in use the output is bit-identical to the
Open303-only firmware. Changing a channel's machine releases the note it held
on the old one. Channel 15
kick messages and non-voice channels are ignored. MIDI is received on Seed D1 / PC11
through USART3 at 31,250 baud. The UART interrupt only queues bytes; its priority
is above the audio DMA callback, and each audio callback drains the queued burst
before rendering.

## Open303 controls

| CC | Control |
|---|---|
| 20 | Cutoff, 200 Hz–9 kHz |
| 21 | Resonance |
| 22 | Filter envelope amount |
| 23 | Filter envelope decay |
| 24 | Accent |
| 25 | Saw–square blend |
| 27 | Slide time |
| 28 | Voice level |
| 29 | Slide the next note when value is at least 64 |
| 80 | Band-pass depth: two bands mirror around 4× the note, up to ±2.5 octaves (zero bypasses it) |
| 81 | RAT amount (CC86 selects RAT; zero bypasses it) |
| 82 | End-of-chain 24 dB/oct HPF, 20 Hz–1 kHz, exponential (zero bypasses it) |
| 83 | Tempo-synced delay amount (zero bypasses it) |
| 85 | Erosion: a short delay read at a moving distance (up to 63 samples) that follows a sine at 4× the note, turning to noise as the amount rises (zero bypasses it) |
| 109 | Band-pass LFO period: 0 off, 1, 2, 4 or 8 bars |
| 119 | Machine for this channel: 0 Acid, 64 Screech, 127 Hoover |

The Hoover (`dsp/Hoover.h`, see [HOOVER_DESIGN.md](HOOVER_DESIGN.md)) takes
CC70–75 (BODY, SWARM, CHO, BAND, MOTION, BRUTAL), CC76 (motion period: off,
4 bars, 8 bars), CC77 (band mix), CC78 (level) and CC29 (slide into the next
note). The Screech (`dsp/Screech.h`, see [SCREECH_DESIGN.md](SCREECH_DESIGN.md))
takes CC90–95 (LENGTH, SWEEP, METAL, VOWEL, ERROR, BURN), CC96 (level) and
CC97 (style 0–5: SQUEAL, ERROR, CHATTER, LASER, VOWEL, STATIC). Both voices
are as they were before the Open303 swap; their filters use a tangent
approximation (relative error below 2e-6) instead of libm's, which saves
3.8 KB of flash. The Hoover comes out at its original level, beside an
accented, resonant acid line; the Screech is 4 dB under its original level.
The band-pass and the erosion follow the pitch of the machine played last.

The RAT (CC81, CC86) is one knob for all three machines, but each machine has
its own (`dsp/MachineRat.h`). The acid keeps the shared model behind its
band-pass. The Hoover and the Screech would reach that one at 1.5 to 2.5,
three to four times its diodes' 0.58: from the first step of the knob they
were clipped flat to a third of their peak and lost 4 dB and their dynamics.
Each now goes into its own RAT at about 0.3 and comes back up; the first
quarter of the knob fades from the clean voice into the RAT, and the make-up
gain falls as the diodes take over, so the level stays within 4 dB of the
clean voice at every setting. The Hoover's RAT sits inside the voice, ahead of
its chorus, so the swell between the chorus copies survives. Both join the
acid behind its band-pass and RAT: the bar-LFO band-pass (CC80/CC109) acts on
the acid only.

Skitter (CC87: 0 off, 1 and 2 sixteenths over 2 and 4 bars, 3 and 4 eighths)
gates the three machines on the MIDI clock, ahead of the shared effects, so
the delay rings on through the gaps. It needs a running clock, is one setting
for all three machines like the other effects, and is not run while off. Its
gate shape is worked out every 16th sample.

CC26 (former external drive), CC30 and the reverb control (CC84)
are ignored. CC108 selects delay division. Open303's own
nonlinear ladder filter remains active at neutral drive. Its normal note
release is 55 ms; output is sent with fixed headroom rather than compressed or
limited after the voice, except for the band-pass ceiling above.

The band-pass LFO follows MIDI clock at 96 ticks per bar; the first clock after
Start is the downbeat. Stop freezes it, Continue resumes it, and without clock
it free-runs at the last tempo (120 BPM until clock is seen).

## Build and flash

From this directory:

```sh
make LIBDAISY_DIR="$HOME/Desktop/DaisyExamples/libDaisy" DAISYSP_DIR="$HOME/Desktop/DaisyExamples/DaisySP"
make program-dfu LIBDAISY_DIR="$HOME/Desktop/DaisyExamples/libDaisy" DAISYSP_DIR="$HOME/Desktop/DaisyExamples/DaisySP"
```

The second command programs the internal-flash image. Put only the Acid Seed
into DFU mode before running it.

## Host smoke check

```sh
c++ -O2 -std=c++14 tests/acid_artifacts.cpp vendor/open303/*.cpp -o /tmp/acid-open303-smoke && /tmp/acid-open303-smoke
c++ -O2 -std=c++14 tests/machines.cpp vendor/open303/*.cpp -o /tmp/acid-machines && /tmp/acid-machines
```

The first checks exact zero-level effect bypasses, RAT output, delay timing, HPF
attenuation, band-pass motion, bar clock, output peaks, and repeated short notes across all three synth channels. The
second checks the three machines: an unplayed machine changes nothing, the
Hoover and Screech play on their channels and stop, the acid path is exact
again afterwards, everything together stays under the ceiling, and machine
changes release held notes, the RAT fades in from the clean Hoover and
Screech and holds their level, erosion works on both and bypasses
exactly at zero, and skitter gates all three on the clock and leaves no
trace when off. The image uses 128,636 of 131,072 bytes of flash.
An emulated Cortex-M7 estimates 26 % of the audio budget for the acid alone,
about 47 % with the Hoover, and 91 % in the worst block with all three
machines playing and every effect and skitter on (75 % on average): that case is close
to the limit and has not been measured on the board. Neither test can
measure the Seed's real-time callback deadline or replace listening on hardware.
