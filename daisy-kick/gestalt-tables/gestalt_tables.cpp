/* SPDX-License-Identifier: GPL-2.0-or-later
 * One-time loader for a Kick Seed: writes GESTALT's 512 wave tables into the
 * Seed's QSPI flash, where the kick firmware's RADS reads them
 * (../effects/GestaltTables.h has the layout and why they are there).
 *
 * The tables are GESTALT for Digitakt 1.0's, by Robbie
 * (https://github.com/ClaidArremer/digitakt-gestalt, GPL-2.0-or-later),
 * packed as that package packs them (../vendor/gestalt/rads_pack.h).
 *
 * Use, once a Seed:
 *   1. flash this by DFU and let it run (about 3 seconds);
 *   2. read the Seed's LED:
 *        slow, even blink (1 s on, 1 s off)   written and checked
 *        fast flicker                         failed: nothing usable written
 *   3. flash the kick firmware as usual.
 * Kick firmware updates by DFU only touch the internal flash, so the tables
 * stay. Running this again on a Seed that has them changes nothing.
 */
#include "daisy.h"
#include <string.h>
extern "C" {
#include "../vendor/gestalt/rads_pack.h"
}
#define GESTALT_WITH_PACKED_TABLES
#include "../effects/GestaltTables.h"

using namespace daisy;

/* System::Init resets the I2C, SPI and UART drivers' bookkeeping, which links
 * all three (and their HAL halves, about 20 KB) into a firmware that uses
 * none of them. These stand in for those three resets, so the packed tables
 * fit. */
extern "C" {
void dsy_i2c_global_init(void) {}
void dsy_spi_global_init(void) {}
void dsy_uart_global_init(void) {}
}

/* The Seed's system, QSPI chip and LED only, set up as DaisySeed::Init sets
 * them up: the whole DaisySeed (audio, SDRAM, USB) does not fit in the 128 KB
 * of internal flash beside the 76 KB of packed tables. */
static System     sys;
static QSPIHandle qspi;
static GPIO       led;
static uint8_t image[sizeof(gestalt::TablesHeader) + gestalt::TABLES_BYTES];

int main(void)
{
    System::Config syscfg;
    syscfg.Defaults();
    sys.Init(syscfg);

    QSPIHandle::Config qcfg;
    qcfg.device = QSPIHandle::Config::Device::IS25LP064A;
    qcfg.mode   = QSPIHandle::Config::Mode::MEMORY_MAPPED;
    qcfg.pin_config.io0 = Pin(PORTF, 8);
    qcfg.pin_config.io1 = Pin(PORTF, 9);
    qcfg.pin_config.io2 = Pin(PORTF, 7);
    qcfg.pin_config.io3 = Pin(PORTF, 6);
    qcfg.pin_config.clk = Pin(PORTF, 10);
    qcfg.pin_config.ncs = Pin(PORTG, 6);
    const bool chip = qspi.Init(qcfg) == QSPIHandle::Result::OK;

    led.Init(Pin(PORTC, 7), GPIO::Mode::OUTPUT);
    led.Write(true);

    uint8_t* const tables = image + sizeof(gestalt::TablesHeader);
    for(int t = 0; t < 512; t++)
        gestalt::UnpackTable(t, tables + t * 256);
    const gestalt::TablesHeader header = {gestalt::TABLES_MAGIC_A, gestalt::TABLES_MAGIC_B,
                                          gestalt::TABLES_BYTES,
                                          gestalt::TablesChecksum(tables, gestalt::TABLES_BYTES)};
    memcpy(image, &header, sizeof header);

    const uint32_t at = gestalt::TABLES_QSPI_OFFSET;
    const void* const flash = qspi.GetData(at);
    // The checksum of the unpacked tables is fixed (test/gestalt prints it):
    // a wrong unpack is caught here before anything is erased.
    bool ok = chip && header.checksum == 0x970053eeu;
    if(ok && memcmp(flash, image, sizeof image) != 0)
    {
        ok = qspi.Erase(at, at + sizeof image) == QSPIHandle::Result::OK
             && qspi.Write(at, sizeof image, image) == QSPIHandle::Result::OK;
    }
    ok = ok && memcmp(flash, image, sizeof image) == 0
         && gestalt::FindTables(flash) == static_cast<const uint8_t*>(flash) + sizeof header;

    for(;;)
    {
        led.Write(true);
        System::Delay(ok ? 1000 : 50);
        led.Write(false);
        System::Delay(ok ? 1000 : 50);
    }
}
