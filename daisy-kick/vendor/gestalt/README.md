# GESTALT for Digitakt (vendored)

From https://github.com/ClaidArremer/digitakt-gestalt, commit `d81fc25`
("GESTALT for Digitakt 1.0: RADS and PUMP on two master pages"), by Robbie.
GPL-2.0-or-later; see `LICENSE`. Unchanged copies of its `src/`:

| File | Used by |
|---|---|
| `rads.c`, `pump.c` | `test/gestalt/run.sh`, as the reference the Kick Seed's port is checked against |
| `pump_tables.h`, `rads_data.h` | the port (`daisy-kick/effects/Gestalt.h`): the gain, rate, log and release tables; the raw wave tables in `rads_data.h` only by the test |
| `rads_pack.h` | `daisy-kick/gestalt-tables`, which unpacks the 512 wave tables into the Seed's QSPI flash |

The Digitakt page, its assembly loops and the table tools were not copied.
