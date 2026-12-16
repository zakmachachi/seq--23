# Acid Seed 3 — Open303

This firmware is reduced to one native C++ Open303 voice and its MIDI receiver.
Its only optional post-voice stages are a bar-synced dual band-pass, RAT
distortion, a clock-synced delay and a 24 dB/oct high-pass. All are exact
bypasses at zero: they do not process or update their state while bypassed and
return the input unchanged; the band-pass and high-pass fade in and out over
20 ms and 10 ms. While the band-pass runs, a peak ceiling holds the output at
0.9 of full scale. It does not instantiate Hoover, Screech, other synth effects,
a compressor or a sidechain pump. Open303's wavetable data
is in onboard SDRAM; executable code is linked to internal flash. QSPI is unused.

The voice is monophonic. MIDI channels 12, 13 and 14 all trigger that same voice
immediately, so one lane cannot wait behind another lane's handoff. Channel 15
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
| 109 | Band-pass LFO period: 0 off, 1, 2, 4 or 8 bars |

CC26 (former external drive), CC30, other effect controls and non-Acid machine
selection messages are ignored. CC108 selects delay division. Open303's own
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
```

This checks exact zero-level effect bypasses, RAT output, delay timing, HPF
attenuation, band-pass motion, bar clock, output peaks, and repeated short notes across all three synth channels. It cannot
measure the Seed's real-time callback deadline or replace listening on hardware.
