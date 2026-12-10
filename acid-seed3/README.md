# Acid Seed 3 — Open303

This firmware is reduced to one native C++ Open303 voice and its MIDI receiver.
Its only optional post-voice stages are RAT distortion, a clock-synced delay,
and a gentle high-pass. All three are exact bypasses at zero: RAT and delay do
not process or update their state while bypassed, and the HPF returns the input
unchanged. It does not instantiate Hoover, Screech, other synth effects, a
compressor, a sidechain pump, or a post-voice limiter. Open303's wavetable data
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
| 81 | RAT amount (CC86 selects RAT; zero bypasses it) |
| 82 | End-of-chain HPF, 25–150 Hz (zero bypasses it) |
| 83 | Tempo-synced delay amount (zero bypasses it) |

CC26 (former external drive), CC30, other effect controls and non-Acid machine
selection messages are ignored. CC108 selects delay division. Open303's own
nonlinear ladder filter remains active at neutral drive. Its normal note
release is 55 ms; output is sent with fixed headroom rather than compressed or
limited after the voice.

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
behaviour, and repeated short notes across all three synth channels. It cannot
measure the Seed's real-time callback deadline or replace listening on hardware.
