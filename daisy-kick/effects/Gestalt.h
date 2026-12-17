/* SPDX-License-Identifier: GPL-2.0-or-later
 * GESTALT on the Kick Seed's audio input: RADS (Geiger Counter-style wave
 * table destruction) into PUMP (an SP-303 Vinyl Sim-style levelling
 * compressor).
 *
 * This is GESTALT for Digitakt 1.0 by Robbie,
 * https://github.com/ClaidArremer/digitakt-gestalt (GPL-2.0-or-later), its
 * rads.c and pump.c (kept beside this in vendor/gestalt) rearranged to run a
 * sample at a time, in mono. The arithmetic is theirs, integer for integer:
 * test/gestalt checks this against the original C bit for bit.
 *
 * Why rearranged. The original works on 32-frame blocks; the Kick Seed's
 * audio callback is 2 samples long, and one whole GESTALT block inside one
 * callback would cost more than the callback has. So the block's constants
 * are worked out on its first sample, the rest of the block's work is spread
 * over its 32 samples, and nothing is delayed: a block's gain always came
 * from the block before.
 *
 * Two contexts, as in the original (its UI task and its render):
 *   Sync()     from the main loop: fetches the table TABLE asks for into a
 *              free buffer and puts RADS in or out of the chain;
 *   Process()  from the audio callback.
 *
 * The 512 wave tables are not in this firmware (128 KB; the Seed's internal
 * flash is 128 KB in all). They sit in the Seed's QSPI flash, written once by
 * daisy-kick/gestalt-tables; see GestaltTables.h. Without them TABLE stays
 * OFF and PUMP still works.
 */
#pragma once
#include <stdint.h>
#include <string.h>

#define RD_NO_TABLES
#include "../vendor/gestalt/rads_data.h"
#include "../vendor/gestalt/pump_tables.h"

namespace gestalt {

class Engine
{
  public:
    /* The settings, as GESTALT's pages keep them. Written from MIDI, read at
     * the start of each 32-sample block. */
    volatile int table = 0;     // 0 OFF, 1..512
    volatile int drive = 24;    // 0..127, 24 = 0 dB
    volatile int srr   = 127;   // 0..127, 127 = every sample
    volatile int mix   = 127;   // 0..127
    volatile int comp  = 0;     // 0 OFF, 1..127
    volatile int rel   = 64;    // 0..127, more is slower
    volatile int warm  = 0;     // 0..127
    volatile int out   = 64;    // 0..127, 64 = 0 dB

    /* 512 x 256 bytes, or null when the Seed has none. */
    void SetTables(const uint8_t* t) { tables_ = t; }
    bool HasTables() const { return tables_ != nullptr; }

    /* From the main loop (the original's digipump_owner_sync). */
    void Sync() { rads_in_chain_ = RadsSync(); }

    /* Gain reduction now, in dB, for a display. */
    float GainReductionDb() const { return float(gr_) * (6.0206f / 256.f); }

    /* One sample of the audio input. With TABLE OFF, COMP OFF and OUT at 0 dB
     * (and both faded out) the sample comes back as it went in.
     *
     * key: what else is on the bus (the kick). The original is a master
     * compressor: the drums are in what it measures, and that is its pump.
     * Here only the input passes through it, so the kick is handed to the
     * detector beside the input: it brings the gain down as it would in a
     * mix, and is itself never touched. 0 is the original, bit for bit. */
    inline float Process(float x, float key = 0.f)
    {
        if(frame_ == 0)
            BlockStart();
        float y = x;
        if(chain_)
        {
            float s = x * 8388608.f;
            s = s > 8388607.f ? 8388607.f : s < -8388607.f ? -8388607.f : s;
            int v = int(s < 0.f ? s - .5f : s + .5f);
            if(pump_ >= PUMP_COMP)
            {
                s = key * 8388608.f;
                key_ = int(s > 8388607.f ? 8388607.f : s < -8388607.f ? -8388607.f : s);
            }
            if(rads_)
                v = RadsFrame(v);
            if(pump_ == PUMP_GAIN)
                v = GainFrame(v);
            else if(pump_ == PUMP_COMP)
                v = CompFrame(v);
            else if(pump_ == PUMP_WARM)
                v = WarmFrame(v);
            y = float(v) * (1.f / 8388608.f);
        }
        if(++frame_ == FRAMES)
        {
            frame_ = 0;
            BlockEnd();
        }
        return y;
    }

    /* True while RADS or PUMP is working on the samples (this block). */
    bool Active() const { return chain_; }

    /* For the test: the original's state, to compare against. */
    int Frame() const { return frame_; }

  private:
    static constexpr int FRAMES = 32;
    enum { PUMP_OFF, PUMP_GAIN, PUMP_COMP, PUMP_WARM };

    static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

    /* ---------------------------------------------------------------- RADS */
    const uint8_t* tables_ = nullptr;
    uint8_t      rd_buf_[3][256] = {};
    volatile int rd_slot_[3] = {-1, -1, -1};
    volatile int rd_ba_ = 0, rd_bb_ = 0, rd_ready_ = -1;
    volatile int rd_wm_seen_ = 0;       // the mix at the end of the last block, for Sync()
    volatile bool rads_in_chain_ = false;
    int rd_run_ = 0;
    int rd_xf_ = 256;
    int rd_idx_ = 0, rd_dx_ = 0, rd_dy_ = 0;
    unsigned rd_ph_ = 0;
    int rd_ev_ = 4096 << 8;
    int rd_pin_ = 0, rd_pout_ = 0;
    int rd_wm_ = 0;
    /* the block's constants */
    int k_g_ = 0, k_lim_ = 0, k_ev_ = 0, k_f_ = 0, k_wm0_ = 0, k_dwm_ = 0, k_wmq_ = 0;
    unsigned k_inc_ = 0, k_pin_ = 0, k_pout_ = 0;
    bool k_full_ = false, k_sh_ = false;
    const uint8_t *k_ta_ = rd_buf_[0], *k_tb_ = rd_buf_[0];

    bool RadsActive() const { return tables_ && table > 0; }

    /* The table TABLE asks for, into a buffer the audio is not reading, and
     * offered (rd_ready_). rd_ready_ is written here only while it is -1 and
     * by the audio only while it is not. */
    void RadsPrepare()
    {
        const int want = clampi(table - 1, 0, 511);
        int b;
        if(!tables_ || rd_ready_ >= 0 || rd_slot_[rd_bb_] == want)
            return;
        for(b = 0; b < 3; b++)
            if(b != rd_ba_ && b != rd_bb_)
                break;
        if(rd_slot_[b] != want)
        {
            rd_slot_[b] = -1;
            memcpy(rd_buf_[b], tables_ + want * 256, 256);
            rd_slot_[b] = want;
        }
        rd_ready_ = b;
    }

    bool RadsSync()
    {
        const bool want = RadsActive() && mix > 0;
        const bool silent = rd_wm_seen_ == 0;
        if(RadsActive())
            RadsPrepare();
        if((!want && silent) || !rd_run_)
        {
            if(rd_ready_ >= 0)          // not heard: what TABLE asks for, at once
            {
                rd_ba_ = rd_bb_ = rd_ready_;
                rd_ready_ = -1;
                rd_xf_ = 256;
            }
        }
        if(!want && silent)
        {
            if(rd_run_)
            {
                rd_run_ = 0;
                rd_dx_ = rd_dy_ = rd_idx_ = 0;
            }
            return false;
        }
        if(!rd_run_)
        {
            rd_xf_ = 256;
            rd_run_ = 1;
        }
        return true;
    }

    static int RdLog2(unsigned p)
    {
        int n = 31, m;
        unsigned x;
        if(!p)
            return -8000;
        while(!(p & (1u << n)))
            n--;
        x = n >= 8 ? p >> (n - 8) : p << (8 - n);
        m = int(x) - 256;
        return (n << 8) + m + ((m * (256 - m)) * 87 >> 16);
    }

    static int RdExp2(int lu)
    {
        const int n = lu >> 8, f = lu & 255;
        const int b = 4096 + ((f << 4) - (((f * (256 - f)) * 87 >> 16) << 4));
        if(n >= 0)
            return n > 6 ? 4096 << 6 : b << n;
        return -n > 12 ? 0 : b >> -n;
    }

    /* the ceiling: transparent below about -2.5 dBFS, 2:1 above, held under -0.9 dBFS */
    static inline int Ceil(int x)
    {
        const int knee = 0x600000, max = 0x740000;
        if(x > knee)
        {
            x = knee + ((x - knee) >> 1);
            return x > max ? max : x;
        }
        if(x < -knee)
        {
            x = -knee - ((-knee - x) >> 1);
            return x < -max ? -max : x;
        }
        return x;
    }

    void RadsBlockStart()
    {
        if(rd_xf_ >= 256)
        {
            const int r = rd_ready_;
            rd_ba_ = rd_bb_;
            if(r >= 0)
            {
                if(rd_slot_[r] != rd_slot_[rd_bb_])
                {
                    rd_bb_ = r;
                    rd_xf_ = 0;
                }
                rd_ready_ = -1;
            }
        }
        else
        {
            rd_xf_ += 12;               // 21 blocks: a 14 ms crossfade a change
            if(rd_xf_ > 256)
                rd_xf_ = 256;
        }
        k_f_  = rd_xf_ >= 256 ? 0 : rd_xf_;
        k_ta_ = rd_buf_[rd_xf_ >= 256 ? rd_bb_ : rd_ba_];
        k_tb_ = rd_buf_[rd_bb_];

        k_g_   = int(rd_gain[clampi(drive, 0, 127)]);
        k_lim_ = (32767 << 8) / k_g_ + 1;
        k_inc_ = rd_sr_inc[clampi(srr, 0, 127)];

        int w = (clampi(mix, 0, 127) * 1024 + 63) / 127;
        if(!RadsActive())
            w = 0;                      // TABLE OFF: fade out
        k_wm0_ = rd_wm_;
        k_dwm_ = (w - k_wm0_) * 2048 / FRAMES;
        k_full_ = k_wm0_ == 1024 && w == 1024;
        rd_wm_ = w;
        k_wmq_ = 0;
        k_ev_  = rd_ev_ >> 9;
        k_sh_  = k_inc_ < 65536u;
        k_pin_ = k_pout_ = 0;
    }

    inline int RadsFrame(int x)
    {
        if(k_sh_)
            rd_ph_ += k_inc_;
        if(!k_sh_ || rd_ph_ >= 65536u)  // a new index (held: as it was)
        {
            if(k_sh_)
                rd_ph_ &= 0xffffu;
            const int y = x >> 8;       // the converter: preamp, clip and 8-bit index
            if(y >= k_lim_)
                rd_idx_ = 255;
            else if(y <= -k_lim_)
                rd_idx_ = 0;
            else
            {
                const int i = (y * k_g_ + 0x808000) >> 16;
                rd_idx_ = i > 255 ? 255 : i;
            }
        }
        int o = k_ta_[rd_idx_] << 8;
        if(k_f_)
            o += (k_tb_[rd_idx_] - k_ta_[rd_idx_]) * k_f_;
        const int t = (o - 32640) * 16;
        int leak = rd_dy_ >> 11;        // the DC block, settling at 0
        if(!leak && rd_dy_ > 0)
            leak = 1;
        rd_dy_ += t - rd_dx_ - leak;
        rd_dx_ = t;
        if(!(frame_ & 7))               // the levels for even, a frame in eight
        {
            const int xm = x >> 8, yh = rd_dy_ >> 6;
            k_pin_ += unsigned((xm * xm) >> 8);
            k_pout_ += unsigned((yh * yh) >> 4);
        }
        int w = ((rd_dy_ >> 4) * k_ev_) >> 3;
        if(!k_full_)
        {
            k_wmq_ += k_dwm_;
            const int wm = k_wm0_ + (k_wmq_ >> 11);
            w = x + ((((w - x) >> 7) * wm) >> 3);
        }
        return Ceil(w);
    }

    void RadsBlockEnd()
    {
        const unsigned pin = k_pin_ << 4, pout = k_pout_ << 4;
        rd_pin_ += (int(pin) - rd_pin_) / 256;
        rd_pout_ += (int(pout) - rd_pout_) / 256;
        if(rd_pin_ > 1024)              // the dry signal is not silent
        {
            const int lu = clampi((RdLog2(unsigned(rd_pin_)) - RdLog2(unsigned(rd_pout_) + 1)) / 2,
                                  -510, 510);
            rd_ev_ += (RdExp2(lu) * 256 - rd_ev_) >> 9;
        }
        rd_wm_seen_ = rd_wm_;
    }

    /* ---------------------------------------------------------------- PUMP */
    struct Svf { int lo, bd; };
    int pm_wet_ = 0;
    int pm_squash_ = 80;
    int pm_ef_ = 0, pm_es_ = 0;
    int pm_g_ = 4096;
    int pm_hold_ = 0, pm_held_ = 0;
    int pm_gfold_ = 1;
    int pm_og_ = 4096;
    int pm_peak_ = 0;
    int key_ = 0;                       // the kick, for the detector only
    Svf pm_hp_ = {0, 0};
    int gr_ = 0;
    /* the block's constants */
    int b_g_ = 0, b_dg_ = 0, b_nr_ = 0, b_peak_ = 0, b_o_ = 0, b_dog_ = 0, b_og_ = 4096;

    static int OutLu(int v) { return v <= 64 ? ((v - 64) * 1361) / 64 : ((v - 64) * 255) / 63; }

    static int PmLog2(unsigned p)
    {
        int n, m;
        if(p < 256u)
            return -8000;
        n = 31;
        while(!(p & (1u << n)))
            n--;
        m = int(n >= 8 ? p >> (n - 8) : p << (8 - n));
        return (n << 8) + pm_log2f[m - 256] - (23 << 8);
    }

    static int PmExp2(int lu)
    {
        const int n = lu >> 8;
        const int b = pm_exp2f[lu & 255];
        if(n > 4)
            return 131071;
        if(n >= 2)
            return b << (n - 2);
        if(2 - n >= 16)
            return 0;
        return b >> (2 - n);
    }

    static inline int Step(int e, int t, int c) { return e + (((t - e) >> 9) * c >> 6); }

    bool PumpIdle() const { return comp <= 0 && pm_wet_ == 0 && out == 64 && pm_g_ == 4096; }

    void PumpClean()
    {
        pm_ef_ = pm_es_ = 0;
        pm_hp_.lo = pm_hp_.bd = 0;
        pm_peak_ = 0;
        gr_ = 0;
    }

    /* the detector, every other frame: a 30 Hz high-pass, then the level */
    inline void Detect(int x)
    {
        const int b = pm_hp_.bd;
        pm_hp_.lo += b >> 7;
        const int hi = x * 16 - pm_hp_.lo - b - (b >> 1);
        pm_hp_.bd = b + (hi >> 7);
        int m = hi >> 4;
        if(m < 0)
            m = -m;
        if(m > b_peak_)
            b_peak_ = m;
    }

    static inline int Mul(int x, int g) { return (x >> 12) * g + (((x & 0xfff) * g) >> 12); }

    int PumpBlockStart()
    {
        if(comp > 0)
            pm_squash_ = clampi(comp, 1, 127);  // COMP OFF fades out at the last setting
        const int sq = pm_squash_, pmp = 127 - clampi(rel, 0, 127);
        const int o = clampi(out, 0, 127);
        const int og = o == 64 ? 4096 : PmExp2(OutLu(o));

        if(comp > 0)
        {
            if(pm_wet_ < 4096)
                pm_wet_ += 64;
        }
        else if(pm_wet_ > 0)
            pm_wet_ -= 64;
        else if(o == 64 && pm_g_ == 4096)
        {
            PumpClean();
            return PUMP_OFF;            // settled: as it came
        }
        else
        {
            /* COMP OFF and faded out, OUT not 0 dB or on its way back: the level alone */
            b_g_ = pm_g_;
            b_dg_ = (og - b_g_) >> 5;
            pm_g_ = og;
            pm_gfold_ = 1;
            PumpClean();
            return PUMP_GAIN;
        }

        const int lvl = PmLog2(unsigned(pm_peak_));
        b_peak_ = 0;

        /* the gain computer: a 10 dB soft knee, 4:1 .. 20:1, -10 .. -50 dBFS */
        const int knee = 425;
        const int thr = -425 - (sq * 1701) / 127;
        const int s = 256 - 4096 / (64 + (sq * 256) / 127);
        const int over = lvl - thr;
        int grt;
        if(2 * over <= -knee)
            grt = 0;
        else if(2 * over >= knee)
            grt = (over * s) >> 8;
        else
        {
            const int t = over + knee / 2;
            grt = (s * t * t / (2 * knee)) >> 8;
        }
        grt <<= 12;

        /* the attack hold (ATK fixed at 6), the fast stage and the slow leveller */
        if(grt > pm_ef_ + (128 << 12) && !pm_hold_ && !pm_held_)
        {
            pm_hold_ = 1 + (6 * 22) / 127;
            pm_held_ = 1;
        }
        if(grt <= pm_ef_)
            pm_held_ = 0;
        if(pm_hold_)
            pm_hold_--;
        else
            pm_ef_ = Step(pm_ef_, grt, grt > pm_ef_ ? PM_ATT_FAST : pm_relf[pmp & 127]);
        pm_es_ = Step(pm_es_, grt, grt > pm_es_ ? PM_ATT_SLOW : PM_REL_SLOW);
        const int w = 230 - (pmp * 192) / 127;
        const int gr_s = (pm_es_ >> 8) * w;
        const int gr = (pm_ef_ > gr_s ? pm_ef_ : gr_s) >> 12;
        gr_ = gr;

        /* make-up: what a -12 dBFS peak loses, back, plus up to 9 dB with COMP */
        int mk = -510 - thr;
        mk = (mk > 0 ? (mk * s) >> 8 : 0) + (sq * 383) / 127;

        int g = PmExp2(mk - gr);
        const int mixw = (((127 * 129) >> 2) * pm_wet_) >> 12;
        int gm = 4096 + (((g - 4096) * mixw) >> 12);

        const int k = (clampi(warm, 0, 127) * mixw) / 127;
        const int fold = k <= 0;
        if(fold)
            gm = (gm * og) >> 12;

        /* from the last block's gain to this one: over the block when it
         * rises, over the first 8 samples when it falls */
        g = pm_g_;
        if(fold != pm_gfold_)
            g = fold ? (g * og) >> 12 : (g << 12) / og;
        pm_gfold_ = fold;
        int dg;
        if(gm < g)
        {
            b_nr_ = 8;
            dg = (gm - g) >> 3;
        }
        else
        {
            b_nr_ = 32;
            dg = (gm - g) >> 5;
        }
        pm_g_ = gm;
        b_og_ = og;
        if(fold)
        {
            b_g_ = g;
            b_dg_ = dg;
            return PUMP_COMP;
        }
        /* WARM: the gain folded into the drive of a cubic soft clipper, OUT after it */
        const int dq = 2731 + 2 * k;
        b_g_ = ((g >> 4) * dq) >> 8;
        b_dg_ = ((dg >> 4) * dq) >> 8;
        b_o_ = pm_og_;
        b_dog_ = (og - pm_og_) >> 5;
        return PUMP_WARM;
    }

    inline int GainFrame(int x)
    {
        b_g_ += b_dg_;
        return Ceil(Mul(x, b_g_));
    }

    inline int CompFrame(int x)
    {
        if(frame_ < b_nr_)
            b_g_ += b_dg_;
        if(!(frame_ & 1))
            Detect(x + key_);
        return Ceil(Mul(x, b_g_));
    }

    inline int WarmFrame(int x)
    {
        if(!(frame_ & 1))
            Detect(x + key_);
        if(frame_ < b_nr_)
            b_g_ += b_dg_;
        const int v = ((x >> 8) * (b_g_ >> 4)) >> 8;
        int l;
        if(v >= 32767)
            l = 0x7fff00;
        else if(v <= -32767)
            l = -0x7fff00;
        else
            l = (3 * v - ((((v * v) >> 15) * v) >> 15)) * 128;
        b_o_ += b_dog_;
        if(b_o_ != 4096)
            l = ((l >> 8) * b_o_) >> 4;
        return Ceil(l);
    }

    /* ---------------------------------------------------------- the chain */
    int  frame_ = 0;
    bool chain_ = false, rads_ = false;
    int  pump_ = PUMP_OFF;

    void BlockStart()
    {
        rads_ = rads_in_chain_;
        if(rads_)
        {
            RadsBlockStart();
            if(PumpIdle())
            {
                PumpClean();
                pump_ = PUMP_OFF;
            }
            else
                pump_ = PumpBlockStart();
        }
        else
            pump_ = PumpIdle() ? PUMP_OFF : PumpBlockStart();
        chain_ = rads_ || pump_ != PUMP_OFF;
    }

    void BlockEnd()
    {
        if(rads_)
            RadsBlockEnd();
        if(pump_ == PUMP_COMP || pump_ == PUMP_WARM)
        {
            pm_og_ = b_og_;
            pm_peak_ = b_peak_;
            if(!pm_wet_)
                PumpClean();
        }
    }
};

} // namespace gestalt
