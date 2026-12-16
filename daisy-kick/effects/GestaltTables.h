/* SPDX-License-Identifier: GPL-2.0-or-later
 * Where GESTALT's 512 wave tables live on a Kick Seed, and how they get there.
 *
 * The tables are 512 x 256 bytes = 131,072 bytes, the size of the Seed's whole
 * internal flash, so they are kept in its QSPI flash chip (8 MB, memory-mapped
 * at 0x90000000 by libDaisy's DaisySeed::Init, otherwise unused by the kick
 * firmware). daisy-kick/gestalt-tables is a small firmware that writes them
 * there once; DFU updates of the kick firmware never touch that chip.
 *
 *   QSPI offset 0x700000: Header (16 bytes), then the tables in order.
 *
 * The kick firmware checks the header and the checksum at boot and leaves
 * RADS off if they are not right.
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace gestalt {

constexpr uint32_t TABLES_QSPI_OFFSET = 0x00700000u;
constexpr uint32_t TABLES_BYTES = 512u * 256u;
constexpr uint32_t TABLES_MAGIC_A = 0x54535347u;   // "GSTL"
constexpr uint32_t TABLES_MAGIC_B = 0x314C4254u;   // "TBL1"

struct TablesHeader
{
    uint32_t magic_a, magic_b, bytes, checksum;
};

/* FNV-1a, 32 bits */
inline uint32_t TablesChecksum(const uint8_t* p, size_t n)
{
    uint32_t h = 2166136261u;
    while(n--)
        h = (h ^ *p++) * 16777619u;
    return h;
}

/* The tables at `base` (the header's address), or null. */
inline const uint8_t* FindTables(const void* base)
{
    const TablesHeader* h = static_cast<const TablesHeader*>(base);
    const uint8_t* data = static_cast<const uint8_t*>(base) + sizeof(TablesHeader);
    if(h->magic_a != TABLES_MAGIC_A || h->magic_b != TABLES_MAGIC_B || h->bytes != TABLES_BYTES)
        return nullptr;
    return TablesChecksum(data, TABLES_BYTES) == h->checksum ? data : nullptr;
}

#ifdef GESTALT_WITH_PACKED_TABLES
/* Table t (0..511) out of vendor/gestalt/rads_pack.h, as GESTALT's rd_unpack:
 * its first value, then each step in a canonical Huffman code, an escape
 * followed by the value itself. Include rads_pack.h before this header. */
inline void UnpackTable(int t, uint8_t* o)
{
    const unsigned char* d = rd_pk_bits + rd_pk_off[t];
    unsigned p = 0;
    int v = 0;
    auto bit = [&]() -> int { const int b = (d[p >> 3] >> (7 - (p & 7))) & 1; p++; return b; };
    for(int b = 0; b < 8; b++)
        v = (v << 1) | bit();
    o[0] = uint8_t(v);
    for(int n = 1; n < 256; n++)
    {
        int c = 0, first = 0, idx = 0, sy = RD_PK_ESC;
        for(int l = 1; l <= 16; l++)
        {
            const int cnt = rd_pk_count[l];
            c |= bit();
            if(c - first < cnt)
            {
                sy = rd_pk_sym[idx + c - first];
                break;
            }
            idx += cnt;
            first = (first + cnt) << 1;
            c <<= 1;
        }
        if(sy == RD_PK_ESC)
        {
            v = 0;
            for(int b = 0; b < 8; b++)
                v = (v << 1) | bit();
        }
        else
            v += sy - RD_PK_LIM;
        o[n] = uint8_t(v);
    }
}
#endif

} // namespace gestalt
