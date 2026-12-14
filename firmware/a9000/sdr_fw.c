/* SPDX-License-Identifier: MIT
 * AGENT 1037-A9000-SDR: PCAPAI's resident receiver program for the NETGEAR A9000 (MT7925U).
 * Original RV32I code, no vendor firmware. It runs from the MT7925 WM CPU's instruction RAM
 * (0x0090d000) after the boot ROM's ordinary FW_SCATTER download; everything it writes is
 * volatile RAM or registers (RF SPI bridge, ICAP/DFE) and a WFSYS reset clears it.
 * Provenance: spectrum-native/a9000/README.md and pcapai-usb-mt76/PROVENANCE.md.
 *
 * Mailbox (DLM 0x02212800, 32-bit words): [0] seq, [1] cmd, [2] arg0, [3] ack seq,
 * [4..6] args/results, [7] producer index, [8] consumer index, [9] boot magic,
 * [11] last register key whose readback differed after cmd 9 (restore); [12] its saved
 *      original, [13] what it read back.
 * [14] tunes in a cmd 8 stream whose PLL did not report lock (sdr_tune_mhz rc 2).
 * [15] AGENT 1038-SDR-MAC: the MHz of the last such tune (0 when none).
 * [16] AGENT 1038-SDR-MAC: bit 31 set = analog LPF override (bits 1:0) for band tables.
 * [10] AGENT 1037-A9000-SDR: running count of 8-sample groups with a raw14 range violation
 * during a cmd 8 stream (host clears it before the stream; pack28 drops the check bits, so the
 * host cannot see them any other way).
 */
#include <stdint.h>

#define MBOX_BASE    0x02212800u
#define HOP_TABLE    0x02212900u
#define ICAP_SRAM    0x00418000u
#define DEFAULT_DST  0x02220000u
#define IQ_BUF_B     0x02224000u
#define RF_SPI_BASE  0x7c098000u

#define REG32(addr) (*(volatile uint32_t *)(addr))

static inline void fence_rw(void) {
    __asm__ volatile ("fence rw, rw" ::: "memory");
}

static void delay_loops(uint32_t n) {
    for (volatile uint32_t i = 0; i < n; i++) {
        __asm__ volatile ("nop");
    }
}

/* AGENT 1037-A9000-SDR: every register this program changes is restored before the host
 * resets WFSYS. WFSYS reset does not reset the A-die behind the RF SPI bridge (nor, safely
 * assumed, CONN_INFRA), and stock firmware does not reprogram all of it, so a front-end value
 * left here outlives the session: on 2026-11-30 the A9000's stock 5/6 GHz receive was dead
 * after sessions that never restored them. The original of each register is saved on its
 * FIRST write (mmio_wr / RF writes), and cmd 9 writes them back in reverse order and counts
 * readback mismatches. */
#define SHADOW_MAX 128u
static uint32_t g_sh_n;
static uint32_t g_sh_overflow;
static uint32_t g_sh_key[SHADOW_MAX];  /* MMIO address, or 0x1 | port<<4 | reg<<8 for RF */
static uint32_t g_sh_val[SHADOW_MAX];

static int shadow_has(uint32_t key) {
    for (uint32_t i = 0; i < g_sh_n; i++) if (g_sh_key[i] == key) return 1;
    return 0;
}
static void shadow_put(uint32_t key, uint32_t orig) {
    if (g_sh_n < SHADOW_MAX) { g_sh_key[g_sh_n] = key; g_sh_val[g_sh_n] = orig; g_sh_n++; }
    else g_sh_overflow = 1u;
}
static void mmio_wr(uint32_t addr, uint32_t val) {
    if (!shadow_has(addr)) shadow_put(addr, REG32(addr));
    REG32(addr) = val;
}

static uint32_t rf_xfer_raw(uint32_t port, uint32_t reg, uint32_t val, uint32_t is_read);
static uint32_t rf_xfer(uint32_t port, uint32_t reg, uint32_t val, uint32_t is_read) {
    if (!is_read) {
        uint32_t key = 1u | ((port & 0xfu) << 4) | ((reg & 0xfffu) << 8);
        if (!shadow_has(key)) shadow_put(key, rf_xfer_raw(port, reg, 0u, 1u));
    }
    return rf_xfer_raw(port, reg, val, is_read);
}

static uint32_t rf_xfer_raw(uint32_t port, uint32_t reg, uint32_t val, uint32_t is_read) {
    uint32_t cmd = RF_SPI_BASE + ((port == 5u) ? 0x50u : 0x10u);
    uint32_t busy = (port == 5u) ? (1u << 5) : (1u << 1);
    for (uint32_t t = 0; t < 200u; t++) {
        if (!(REG32(RF_SPI_BASE) & busy)) break;
        delay_loops(40u);
    }
    uint32_t ctrl = (REG32(cmd) & 0xffff0000u) |
                    (port << 13) | (reg & 0xfffu) | (is_read ? 0x1000u : 0u);
    REG32(cmd) = ctrl;
    fence_rw();
    REG32(cmd + 4u) = is_read ? 0u : val;
    fence_rw();
    /* Wait for APB/RF-SPI bridge to assert busy and complete SPI frame */
    delay_loops(200u);
    for (uint32_t t = 0; t < 400u; t++) {
        if (!(REG32(RF_SPI_BASE) & busy)) break;
        delay_loops(40u);
    }
    fence_rw();
    uint32_t res = is_read ? REG32(cmd + 8u) : 0u;
    delay_loops(400u);
    return res;
}

static uint32_t divmod32(uint32_t num, uint32_t den, uint32_t *rem_out) {
    uint32_t q = 0u, r = 0u;
    for (int i = 31; i >= 0; i--) {
        r = (r << 1) | ((num >> i) & 1u);
        if (r >= den) {
            r -= den;
            q |= (1u << i);
        }
    }
    if (rem_out) *rem_out = r;
    return q;
}

/* Compute ((rem << 24) + (ref / 2)) / ref using pure RV32I math (rem < ref <= 60). */
static uint32_t calc_nfrac(uint32_t rem, uint32_t ref) {
    uint32_t hi = rem >> 8;
    uint32_t lo = (rem << 24) + (ref >> 1);
    if (lo < (rem << 24)) hi++;
    uint32_t q = 0u, r = 0u;
    for (int bit = 63; bit >= 0; bit--) {
        uint32_t b = (bit >= 32) ? ((hi >> (bit - 32)) & 1u) : ((lo >> bit) & 1u);
        r = (r << 1) | b;
        if (r >= ref) {
            r -= ref;
            if (bit < 32) q |= (1u << bit);
        }
    }
    return q;
}

/* 0x100 is the A-die bandwidth selector (0=20MHz, 3=160MHz); 0x1e1[17:16],
 * 0x1e8[1:0] and 0x083..0x086 follow 0x100 in hardware, and 0x1e3 bits 7-8 and 0x451
 * track 0x002. Keep 0x451 and 0x450 BEFORE 0x002 so shadow_put captures their true
 * pre-session values before 0x002 alters 0x451 in hardware! */
static const uint16_t kFeRegs[7] = {
    0x451u, 0x450u, 0x002u, 0x021u, 0x100u, 0x460u, 0x467u
};
static const uint32_t kFe2g[7] = {
    0x11445002u, 0x608c0000u, 0x03300000u, 0xa0000000u, 0x00000000u,
    0x000011c4u, 0x1e500000u
};
/* Stock MT7925U 160 MHz baseband LPF (0x100=3) + band FE (0x450/0x451) */
static const uint32_t kFe5g[7] = {
    0x11444002u, 0xa08c0000u, 0x02200000u, 0xf0000000u, 0x00000003u,
    0x00001fbfu, 0x1e320000u
};
static const uint32_t kFe6g[7] = {
    0x11445002u, 0xa08c0000u, 0x02200000u, 0xf0000000u, 0x00000003u,
    0x00001fbfu, 0x1e320000u
};

/* Zero-initialized .bss globals */
static uint32_t g_cur_band; /* 0=uninit, 2=2.4G, 5=5G, 6=6G */
static uint32_t g_icap_inited;
static uint32_t g_afe_armed;

static void icap0_init(void);
static uint32_t icap0_capture_pack(uint32_t rate, uint32_t n_samples, uint32_t dst_addr, uint32_t *out_bad14);

static uint32_t measure_iq_l1(void) {
    uint32_t bad = 0u;
    /* Discard first frame after AFE reset so DC transient settles before measuring noise RMS */
    icap0_capture_pack(0u, 256u, DEFAULT_DST, &bad);
    icap0_capture_pack(0u, 256u, DEFAULT_DST, &bad);
    volatile uint32_t *buf = (volatile uint32_t *)DEFAULT_DST;
    int32_t si = 0, sq = 0;
    for (uint32_t k = 0u; k < 256u; k++) {
        uint32_t w = buf[k];
        int32_t iv = (int32_t)(w & 0x3fffu);
        int32_t qv = (int32_t)((w >> 16) & 0x3fffu);
        if (iv >= 8192) iv -= 16384;
        if (qv >= 8192) qv -= 16384;
        si += iv;
        sq += qv;
    }
    int32_t mi = si >> 8, mq = sq >> 8;
    uint32_t l1 = 0u;
    for (uint32_t k = 0u; k < 256u; k++) {
        uint32_t w = buf[k];
        int32_t iv = (int32_t)(w & 0x3fffu);
        int32_t qv = (int32_t)((w >> 16) & 0x3fffu);
        if (iv >= 8192) iv -= 16384;
        if (qv >= 8192) qv -= 16384;
        int32_t di = iv - mi, dq = qv - mq;
        l1 += (uint32_t)(di < 0 ? -di : di) + (uint32_t)(dq < 0 ? -dq : dq);
    }
    return l1 >> 8; /* mean(|I-mi| + |Q-mq|) in LSBs: ~12-20 when cold, >=45 when hot */
}

static void icap0_arm_after_tune(void) {
    /* Reset AFE + RXFE + PHY against the live, locked RFIC until active high-gain state locks
     * (cold state: mean(|I|+|Q|) ~6-14 LSBs; hot state: >=22 LSBs on 5/6 GHz). */
    for (uint32_t attempt = 0u; attempt < 8u; attempt++) {
        mmio_wr(0x83080000u, 0x00000000u);
        mmio_wr(0x830a1000u, 0x00000000u);
        mmio_wr(0x830a3000u, 0x00212000u);
        mmio_wr(0x7c043020u, 0x00000000u);
        fence_rw();
        delay_loops(12000u);
        icap0_init();
        delay_loops(12000u);
        if (REG32(0x83080054u) != 0u && measure_iq_l1() >= 22u) break;
    }
    g_afe_armed = 1u;
}

/* Stock MT7925U DFE 0x83081000 selector: top nibble is band (0x8=2.4G, 0x9=5G, 0xa=6G),
 * bits 27:24 are bandwidth (0=20, 1=40, 2=80, 3=160 MHz), and 6 GHz >=40 MHz sets bit 20. */
static uint32_t dfe_cbw_val(uint32_t band, uint32_t rate) {
    uint32_t bw = 3u - (rate & 3u);
    if (band == 5u) return 0x90000000u | (bw << 24);
    if (band == 6u) return 0xa0000000u | (bw << 24) | (bw ? 0x00100000u : 0u);
    return 0x80000000u | (bw << 24);
}

static void write_fe_table(const uint32_t *tab, uint32_t both_ports) {
    for (int i = 0; i < 7; i++) {
        if (both_ports) {
            /* Match stock MT7925U on 5/6 GHz: p0.021=0xa0000000 disables Port 0 2.4 GHz RXFE. */
            uint32_t p0_val = (kFeRegs[i] == 0x460u) ? 0x0000115fu
                            : (kFeRegs[i] == 0x021u) ? 0xa0000000u : tab[i];
            rf_xfer(0u, kFeRegs[i], p0_val, 0u);
        }
        rf_xfer(1u, kFeRegs[i], tab[i], 0u);
    }
    /* Re-write 0x451 after 0x002 so the band-specific 0x451 value takes effect */
    if (both_ports) rf_xfer(0u, 0x451u, tab[0], 0u);
    rf_xfer(1u, 0x451u, tab[0], 0u);
    /* AGENT 1038-SDR-MAC: mailbox word 16 bit 31 overrides the band table's analog baseband
     * LPF (0x100: 0=20, 1=40, 2=80, 3=160 MHz) for the sweep, so the host can trade span for
     * anti-alias rejection (the 160 MHz LPF passes beyond the 160 Msps Nyquist edge). */
    uint32_t lpf = REG32(MBOX_BASE + 64u);
    if (lpf & 0x80000000u) {
        if (both_ports) rf_xfer(0u, 0x100u, lpf & 3u, 0u);
        rf_xfer(1u, 0x100u, lpf & 3u, 0u);
        if (!both_ports) rf_xfer(0u, 0x100u, lpf & 3u, 0u);
    }
}

static uint32_t sdr_tune_mhz(uint32_t freq_mhz, uint32_t vco_delay_loops, uint32_t *out_ca4) {
    uint32_t ref_mhz, cal, n_int, rem, n_frac;
    uint32_t o80, o81, o85;

    if (vco_delay_loops == 0u) vco_delay_loops = 50000u;

    if (freq_mhz >= 2400u && freq_mhz <= 2500u) {
        if (g_cur_band != 2u) {
            write_fe_table(kFe2g, 0u);
            /* Ensure Port 0 2.4 GHz RXFE is active (do not touch Port 0 0x1e3) */
            rf_xfer(0u, 0x451u, 0x11445002u, 0u);
            rf_xfer(0u, 0x450u, 0x608c0000u, 0u);
            rf_xfer(0u, 0x002u, 0x03300000u, 0u);
            rf_xfer(0u, 0x451u, 0x11445002u, 0u);
            rf_xfer(0u, 0x021u, 0xf0000000u, 0u);
            rf_xfer(0u, 0x460u, 0x00001f3eu, 0u);
            rf_xfer(0u, 0x467u, 0x1fe70000u, 0u);
            g_cur_band = 2u;
        }
        ref_mhz = 30u;
        cal = divmod32((freq_mhz << 4) + 1u, 3u, (uint32_t *)0);
        n_int = divmod32(freq_mhz, ref_mhz, &rem);
        n_frac = calc_nfrac(rem, ref_mhz);

        rf_xfer(0u, 0xaebu, (n_int << 20) | (cal & 0xffffu), 0u);
        rf_xfer(0u, 0xaeau, 0x80000000u | (n_frac & 0x00ffffffu), 0u);

        o80 = rf_xfer(0u, 0xb80u, 0u, 1u);
        o81 = rf_xfer(0u, 0xb81u, 0u, 1u);
        o85 = rf_xfer(0u, 0xb85u, 0u, 1u);
        rf_xfer(0u, 0xb80u, 0x00000001u, 0u);
        delay_loops(2000u);
        rf_xfer(0u, 0xb81u, 0x1u, 0u);
        rf_xfer(0u, 0xb80u, 0x60000001u, 0u);
        rf_xfer(0u, 0xb85u, o85 | 1u, 0u);
        delay_loops(vco_delay_loops);
        rf_xfer(0u, 0xb80u, 0x00000001u, 0u);
        rf_xfer(0u, 0xb85u, o85, 0u);
        rf_xfer(0u, 0xb81u, o81, 0u);
        (void)o80;

        *out_ca4 = rf_xfer(0u, 0x080u, 0u, 1u);
        if (!g_afe_armed) icap0_arm_after_tune();
        return 0u;
    }

    if (freq_mhz >= 5925u && freq_mhz <= 7200u) {
        if (g_cur_band != 6u) {
            write_fe_table(kFe6g, 1u);
            rf_xfer(1u, 0xb81u, 0x00000100u, 0u);
            delay_loops(8000u);
            g_cur_band = 6u;
        }
        /* Match stock MT7925U 6 GHz subband PLL bias (measured across ch 5..229) */
        uint32_t a52 = (freq_mhz < 6265u) ? 0x020a0200u
                     : (freq_mhz < 6425u) ? 0x020b0200u
                     : (freq_mhz < 6905u) ? 0x020c0200u : 0x020d0200u;
        uint32_t a5b = (freq_mhz < 6425u) ? 0x0800030au : 0x0800020au;
        uint32_t a44 = (freq_mhz < 6905u) ? 0x0004c300u : 0x0004e300u;
        rf_xfer(1u, 0xa52u, a52, 0u);
        rf_xfer(1u, 0xa5bu, a5b, 0u);
        rf_xfer(1u, 0xa40u, 0x00100010u, 0u);
        rf_xfer(1u, 0xa44u, a44, 0u);
        ref_mhz = 60u;
        cal = divmod32((freq_mhz << 3) + 1u, 3u, (uint32_t *)0);
    } else if (freq_mhz >= 5150u && freq_mhz < 5925u) {
        if (g_cur_band != 5u) {
            write_fe_table(kFe5g, 1u);
            rf_xfer(1u, 0xb81u, 0x00000100u, 0u);
            delay_loops(8000u);
            g_cur_band = 5u;
        }
        /* Match stock 5 GHz subband PLL bias: <5500 MHz uses 020a0200/0800030a, >=5500 uses 020d0200/0800020a */
        rf_xfer(1u, 0xa52u, (freq_mhz < 5500u) ? 0x020a0200u : 0x020d0200u, 0u);
        rf_xfer(1u, 0xa5bu, (freq_mhz < 5500u) ? 0x0800030au : 0x0800020au, 0u);
        /* Bit 20 enables 5 GHz VCO calibration; cleared back to 0x00000011 after lock */
        rf_xfer(1u, 0xa40u, 0x00100011u, 0u);
        rf_xfer(1u, 0xa44u, 0x0004e300u, 0u);
        ref_mhz = 50u;
        cal = divmod32((freq_mhz << 4) + 2u, 5u, (uint32_t *)0);
    } else {
        *out_ca4 = 0u;
        return 1u;
    }

    n_int = divmod32(freq_mhz, ref_mhz, &rem);
    n_frac = calc_nfrac(rem, ref_mhz);

    rf_xfer(1u, 0xa4bu, (n_int << 20) | (cal & 0xffffu), 0u);
    rf_xfer(1u, 0xa4au, 0x80000000u | (n_frac & 0x00ffffffu), 0u);
    delay_loops(4000u);

    /* Ensure AFE/CONN_INFRA clocks are armed before VCO calibration on the first tune,
     * otherwise the first 5/6 GHz VCO cal rails at ca4=0x3ff10001. */
    if (!g_afe_armed) icap0_arm_after_tune();

    /* AGENT 1038-SDR-MAC: the FIRST port-1 (5/6 GHz) VCO calibration of every session needs
     * 6-8 calibration triggers, not 1-2. Measured on an A9000 on macOS 2026-12-08 by
     * logging 0xca4 after each trigger of a session's first tune: 3ff10001 x5-6, 3ff10002,
     * 00010001, then a locked code (5570 MHz and 6025 MHz alike, from 2.4 GHz or from boot);
     * every later tune of the session locks on trigger 1. The search advances per TRIGGER, not
     * per unit of time: a 400000-loop settle with 5 triggers still railed. The old budget of 5
     * therefore failed the first 5/6 GHz hop of every macOS session (exit 7, "PLL failed to
     * lock around 5250 MHz"); a card the Windows stock driver keeps calibrated between
     * sessions hides it. 16 triggers is twice the worst count seen; the settle stops growing
     * after the fifth so an unlockable frequency still fails in well under the host's
     * command timeout. */
    uint32_t ca4 = 0u;
    uint32_t locked = 0u;
    /* p1.a40 with VCO cal (bit 20) off: the value each band tunes with, minus bit 20. */
    const uint32_t a40_run = (g_cur_band == 6u) ? 0x00000010u : 0x00000011u;
    for (uint32_t attempt = 0u; attempt < 16u; attempt++) {
        uint32_t d = vco_delay_loops + ((attempt < 4u) ? attempt : 4u) * 20000u;
        if (attempt > 0u) {
            /* Pulse a40 bit 20 and b80 low and reload a4b/a4a so VCO cal restarts cleanly after band wakeup */
            /* AGENT 1038-SDR-MAC: both port-1 bands set bit 20 at tune (5 GHz 0x00100011,
             * 6 GHz 0x00100010), so both get the pulse; it was 5 GHz only. */
            rf_xfer(1u, 0xa40u, a40_run, 0u);
            rf_xfer(1u, 0xb80u, 0x00000000u, 0u);
            delay_loops(4000u);
            rf_xfer(1u, 0xa40u, a40_run | 0x00100000u, 0u);
            rf_xfer(1u, 0xa4bu, (n_int << 20) | (cal & 0xffffu), 0u);
            rf_xfer(1u, 0xa4au, 0x80000000u | (n_frac & 0x00ffffffu), 0u);
            delay_loops(4000u);
        }
        o85 = rf_xfer(1u, 0xb85u, 0u, 1u);
        rf_xfer(1u, 0xb80u, 0x00000001u, 0u);
        delay_loops(4000u);
        rf_xfer(1u, 0xb81u, 0x1u, 0u);
        delay_loops(1000u);
        rf_xfer(1u, 0xb80u, 0x60000001u, 0u);
        delay_loops(1000u);
        rf_xfer(1u, 0xb85u, o85 | 1u, 0u);
        delay_loops(d);
        rf_xfer(1u, 0xb80u, 0x00000001u, 0u);
        delay_loops(1000u);
        rf_xfer(1u, 0xb85u, o85, 0u);
        delay_loops(1000u);
        /* Stock firmware leaves p1.b81=0x10 which prevents VCO lock release (ca4=0x3ff10001);
         * 0x100 releases lock cleanly and shadow_put restores the original value on cmd 9. */
        rf_xfer(1u, 0xb81u, 0x00000100u, 0u);
        delay_loops(4000u);

        ca4 = rf_xfer(1u, 0xca4u, 0u, 1u);
        if ((ca4 & 0xff000000u) != 0u && (ca4 & 0xfff00000u) != 0x3ff00000u) {
            locked = 1u;
            break;
        }
    }
    /* Clear VCO-cal bit 20 after lock to match stock (avoids +25 dB phase noise).
     * AGENT 1038-SDR-MAC: this ran for 5 GHz only, so every 6 GHz capture ran with VCO cal
     * still enabled (p1.a40=0x00100010, p1.b80=0x00000001 by --pll-readback): ~15-20% of
     * 6 GHz frames rose ~29 dB flat across the whole 160 MHz and --lpf had no effect there,
     * failing half-block selectivity at every LO (A9000, Dec 9 2026). */
    rf_xfer(1u, 0xa40u, a40_run, 0u);
    rf_xfer(1u, 0xb80u, 0x00000000u, 0u);

    *out_ca4 = ca4;
    return locked ? 0u : 2u;
}

static void icap0_init(void) {
    mmio_wr(0x88009024u, 0x02000000u);
    mmio_wr(0x88009028u, 0x00000400u);
    mmio_wr(0x7c043020u, 0x28034000u);
    mmio_wr(0x81030000u, 0x00800000u);
    mmio_wr(0x81030004u, 0x002d1343u);
    mmio_wr(0x830a3000u, 0x80212038u);
    mmio_wr(0x83080000u, 0x02020000u);
    mmio_wr(0x83081000u, 0xa3000000u);
    mmio_wr(0x82024090u, 0x00000400u);
    mmio_wr(0x830ad468u, 0x00000100u);
    mmio_wr(0x830ad448u, 0x00200014u);
    mmio_wr(0x830a1000u, 0x04090100u);
    mmio_wr(0x830a1008u, 0x00000000u);
    mmio_wr(0x83081910u, REG32(0x83081910u) & ~0x40u);
    mmio_wr(0x830ad440u, (REG32(0x830ad440u) & ~0xffu) | 0x11u);
    mmio_wr(0x820e3000u, REG32(0x820e3000u) & ~0x200u);
    mmio_wr(0x830add58u, REG32(0x830add58u) & ~0xc0000u);
    mmio_wr(0x830ad460u, (REG32(0x830ad460u) & ~3u) | 2u);
    mmio_wr(0x830a3008u, REG32(0x830a3008u) & ~0x600000u);
    mmio_wr(0x830a1004u, (REG32(0x830a1004u) & ~0x3ffu) | 0x10u);
    mmio_wr(0x83080004u, (REG32(0x83080004u) & ~0x02000000u) | 0x02000000u);
    mmio_wr(0x83080008u, (REG32(0x83080008u) & ~0x02000000u) | 0x02000000u);
    fence_rw();
    g_icap_inited = 1u;
}

static uint32_t icap0_capture_pack(uint32_t rate, uint32_t n_samples, uint32_t dst_addr, uint32_t *out_bad14) {
    if (!g_icap_inited) icap0_init();
    uint32_t r = rate & 3u;
    if (n_samples == 0u || n_samples > 2048u) n_samples = 1024u;
    if (dst_addr < 0x02218000u || dst_addr > 0x02230000u) dst_addr = DEFAULT_DST;

    mmio_wr(0x830ad440u, (REG32(0x830ad440u) & ~0xffu) | 0x11u);
    mmio_wr(0x830ad468u, 0x00000100u);
    mmio_wr(0x830ad448u, 0x00200014u | (r << 16));
    mmio_wr(0x83081000u, dfe_cbw_val(g_cur_band, r));
    mmio_wr(0x88009004u, 0xff000000u);
    mmio_wr(0x82023090u, 0u);
    mmio_wr(0x82023090u, 0x400u);
    mmio_wr(0x820230b0u, 0u);
    mmio_wr(0x82023098u, 0u);
    mmio_wr(0x8202309cu, 0xffcu);
    mmio_wr(0x820230a4u, 0x1000u);
    /* Bit 17 (0x9c020000) enables dense 4-sample/16B ICAP0 packing (eliminates
     * the 512-sample repeat and mod-16 sample discontinuities). */
    mmio_wr(0x820230b8u, 0x9c020000u);
    mmio_wr(0x82023090u, 0x401u);
    mmio_wr(0x82023090u, 0x403u);
    fence_rw();

    uint32_t to = 200000u;
    uint32_t cur = 0u;
    while (--to) {
        cur = REG32(0x820230b4u);
        if (cur == 0xffcu) break;
    }
    mmio_wr(0x88009004u, 0u);

    /* Dense 4-sample/16B IQ words (all 1024 samples unique in 4 KiB) */
    volatile uint32_t *src = (volatile uint32_t *)ICAP_SRAM;
    volatile uint32_t *dst = (volatile uint32_t *)dst_addr;
    uint32_t bad = 0u;
    for (uint32_t k = 0u; k < n_samples; k++) {
        uint32_t w = src[k];
        if (w & 0xc000c000u) bad++;
        dst[k] = w;
    }
    fence_rw();
    *out_bad14 = bad;
    return cur;
}

static uint32_t icap0_capture_pack28(uint32_t rate, uint32_t n_samples, uint32_t dst_addr, uint32_t *out_bad14) {
    if (!g_icap_inited) icap0_init();
    uint32_t r = rate & 3u;
    if (n_samples == 0u || n_samples > 2048u) n_samples = 1024u;
    if (dst_addr < 0x02218000u || dst_addr > 0x02230000u) dst_addr = DEFAULT_DST;

    mmio_wr(0x830ad440u, (REG32(0x830ad440u) & ~0xffu) | 0x11u);
    mmio_wr(0x830ad468u, 0x00000100u);
    mmio_wr(0x830ad448u, 0x00200014u | (r << 16));
    mmio_wr(0x83081000u, dfe_cbw_val(g_cur_band, r));
    mmio_wr(0x88009004u, 0xff000000u);
    mmio_wr(0x82023090u, 0u);
    mmio_wr(0x82023090u, 0x400u);
    mmio_wr(0x820230b0u, 0u);
    mmio_wr(0x82023098u, 0u);
    mmio_wr(0x8202309cu, 0xffcu);
    mmio_wr(0x820230a4u, 0x1000u);
    mmio_wr(0x820230b8u, 0x9c020000u);
    mmio_wr(0x82023090u, 0x401u);
    mmio_wr(0x82023090u, 0x403u);
    fence_rw();

    uint32_t to = 200000u;
    uint32_t cur = 0u;
    while (--to) {
        cur = REG32(0x820230b4u);
        if (cur == 0xffcu) break;
    }
    mmio_wr(0x88009004u, 0u);

    /* Lossless 28-bit packing from dense 4-sample/16B ICAP0 records:
     * 8 raw14 IQ samples (224 bits) -> 7 uint32_t words */
    volatile uint32_t *src = (volatile uint32_t *)ICAP_SRAM;
    volatile uint32_t *dst = (volatile uint32_t *)dst_addr;
    uint32_t bad = 0u;
    uint32_t groups = n_samples >> 3;
    for (uint32_t g = 0u; g < groups; g++) {
        uint32_t w0 = src[0], w1 = src[1], w2 = src[2], w3 = src[3];
        uint32_t w4 = src[4], w5 = src[5], w6 = src[6], w7 = src[7];
        src += 8;
        if ((w0 | w1 | w2 | w3 | w4 | w5 | w6 | w7) & 0xc000c000u) bad++;
        uint32_t v0 = (w0 & 0x3fffu) | ((w0 >> 2) & 0x0fffc000u);
        uint32_t v1 = (w1 & 0x3fffu) | ((w1 >> 2) & 0x0fffc000u);
        uint32_t v2 = (w2 & 0x3fffu) | ((w2 >> 2) & 0x0fffc000u);
        uint32_t v3 = (w3 & 0x3fffu) | ((w3 >> 2) & 0x0fffc000u);
        uint32_t v4 = (w4 & 0x3fffu) | ((w4 >> 2) & 0x0fffc000u);
        uint32_t v5 = (w5 & 0x3fffu) | ((w5 >> 2) & 0x0fffc000u);
        uint32_t v6 = (w6 & 0x3fffu) | ((w6 >> 2) & 0x0fffc000u);
        uint32_t v7 = (w7 & 0x3fffu) | ((w7 >> 2) & 0x0fffc000u);
        dst[0] = v0 | (v1 << 28);
        dst[1] = (v1 >> 4)  | (v2 << 24);
        dst[2] = (v2 >> 8)  | (v3 << 20);
        dst[3] = (v3 >> 12) | (v4 << 16);
        dst[4] = (v4 >> 16) | (v5 << 12);
        dst[5] = (v5 >> 20) | (v6 << 8);
        dst[6] = (v6 >> 24) | (v7 << 4);
        dst += 7;
    }
    fence_rw();
    *out_bad14 = bad;
    return cur;
}

void sdr_main(void) {
    volatile uint32_t *mbox = (volatile uint32_t *)MBOX_BASE;
    uint32_t challenge = mbox[1];
    uint32_t rol = (challenge << 7) | (challenge >> 25);
    mbox[2] = rol ^ 0x973cf145u;
    mbox[0] = 0u;
    mbox[3] = 0u;
    fence_rw();
    mbox[9] = 0xd04e25a5u;
    fence_rw();

    uint32_t last_seq = 0u;
    for (;;) {
        uint32_t seq = mbox[0];
        if (seq == last_seq) continue;

        uint32_t cmd = mbox[1];
        if (cmd == 1u) {
            /* MMIO read */
            mbox[4] = REG32(mbox[2]);
        } else if (cmd == 2u) {
            /* MMIO write */
            mmio_wr(mbox[2], mbox[4]);
            fence_rw();
        } else if (cmd == 3u) {
            /* Device-side RF SPI tune: arg0=freq_mhz, mbox[4]=vco_delay_loops */
            uint32_t dloops = mbox[4] ? mbox[4] : 50000u;
            uint32_t ca4 = 0u;
            uint32_t rc = sdr_tune_mhz(mbox[2], dloops, &ca4);
            mbox[4] = ca4;
            mbox[5] = rc;
        } else if (cmd == 4u) {
            /* ICAP0 init */
            icap0_init();
            mbox[4] = 1u;
        } else if (cmd == 5u) {
            /* ICAP0 capture + pack: arg0=rate(0..3), mbox[4]=n_samples, mbox[5]=dst */
            uint32_t bad = 0u;
            uint32_t cur = icap0_capture_pack(mbox[2], mbox[4], mbox[5], &bad);
            mbox[4] = bad;
            mbox[5] = cur;
        } else if (cmd == 6u) {
            /* Combined tune + capture: arg0=freq_mhz, mbox[4]=rate|(n_samples<<4), mbox[5]=dst, mbox[6]=vco_delay */
            uint32_t freq = mbox[2];
            uint32_t p = mbox[4];
            uint32_t rate = p & 3u;
            uint32_t nsamp = (p >> 4) & 0xfffu;
            uint32_t dst = mbox[5];
            uint32_t dloops = mbox[6] ? mbox[6] : 50000u;
            uint32_t ca4 = 0u, bad = 0u;
            uint32_t rc = sdr_tune_mhz(freq, dloops, &ca4);
            uint32_t cur = icap0_capture_pack(rate, nsamp, dst, &bad);
            mbox[4] = bad;
            mbox[5] = cur;
            mbox[6] = (ca4 & 0x3fffffffu) | (rc << 30);
        } else if (cmd == 9u) {
            /* Restore every saved register: forward pass first (restores mode/enable regs
             * like 0x002/0x021 before dependent FE regs like 0x451), then reverse pass. */
            for (uint32_t i = 0u; i < g_sh_n; i++) {
                uint32_t k = g_sh_key[i];
                if (k & 1u) rf_xfer_raw((k >> 4) & 0xfu, (k >> 8) & 0xfffu, g_sh_val[i], 0u);
                else REG32(k) = g_sh_val[i];
            }
            fence_rw();
            delay_loops(2000u);
            for (uint32_t i = g_sh_n; i-- > 0u;) {
                uint32_t k = g_sh_key[i];
                if (k & 1u) rf_xfer_raw((k >> 4) & 0xfu, (k >> 8) & 0xfffu, g_sh_val[i], 0u);
                else REG32(k) = g_sh_val[i];
            }
            fence_rw();
            /* Verify only what WFSYS reset does NOT clear: A-die RF registers and CONN_INFRA
             * (0x7c......). WF-domain registers (ICAP control 0x820230xx and friends) update
             * themselves after a capture and are reset by the host's WFSYS reset anyway;
             * counting them made every session look unrestored (2026-11-30). */
            uint32_t bad = 0u, unstable = 0u;
            for (uint32_t i = 0; i < g_sh_n; i++) {
                uint32_t k = g_sh_key[i];
                if (!(k & 1u) && (k >> 24) != 0x7cu) continue;
                uint32_t mask = (k == 0x7c043020u) ? ~0x20000000u : ~0u;
                uint32_t now = (k & 1u) ? rf_xfer_raw((k >> 4) & 0xfu, (k >> 8) & 0xfffu, 0u, 1u) : REG32(k);
                if ((now & mask) == (g_sh_val[i] & mask)) continue;
                /* Write it once more, then read twice: a register whose readback changes on
                 * its own (status bits) is counted apart from one that will not take. */
                if (k & 1u) rf_xfer_raw((k >> 4) & 0xfu, (k >> 8) & 0xfffu, g_sh_val[i], 0u);
                else REG32(k) = g_sh_val[i];
                delay_loops(2000u);
                uint32_t r1 = (k & 1u) ? rf_xfer_raw((k >> 4) & 0xfu, (k >> 8) & 0xfffu, 0u, 1u) : REG32(k);
                uint32_t r2 = (k & 1u) ? rf_xfer_raw((k >> 4) & 0xfu, (k >> 8) & 0xfffu, 0u, 1u) : REG32(k);
                if ((r1 & mask) == (g_sh_val[i] & mask)) continue;
                if (r1 != r2) { unstable++; continue; }
                bad++; mbox[11] = k; mbox[12] = g_sh_val[i]; mbox[13] = r1;
            }
            mbox[6] = unstable;
            mbox[4] = g_sh_n | (g_sh_overflow << 31);
            mbox[5] = bad;
            g_sh_n = 0u;
            g_icap_inited = 0u;
            g_cur_band = 0u;
            g_afe_armed = 0u;
        } else if (cmd == 7u) {
            /* RF SPI xfer: arg0=(port<<16)|(is_read<<12)|(reg&0xfff), mbox[4]=val */
            uint32_t a = mbox[2];
            mbox[4] = rf_xfer((a >> 16) & 0xfu, a & 0xfffu, mbox[4], (a >> 12) & 1u);
        } else if (cmd == 8u) {
            /* Autonomous ping-pong sweep sequencer
             * arg0 = n_hops | (rate << 8) | (use_pack28 << 10) | ((frames_per_hop - 1) << 12),
             * mbox[4] = vco_delay, mbox[5] = n_samples
             * Runs until mbox[0] != seq. Uses mbox[7]=prod_idx, mbox[8]=cons_idx, mbox[6]=last_ca4, mbox[5]=last_rc.
             * AGENT 1037-A9000-SDR: frames_per_hop (1..256) captures that many frames per dwell with
             * one tune, for the host's per-hop max-hold; mbox[14] counts tunes whose PLL did not
             * report lock (the host clears it before the stream).
             */
            uint32_t p = mbox[2];
            uint32_t nhops = p & 0xffu;
            if (nhops == 0u || nhops > 32u) nhops = 1u;
            uint32_t rate = (p >> 8) & 3u;
            uint32_t use_p28 = (p >> 10) & 1u;
            uint32_t fph = ((p >> 12) & 0xffu) + 1u, rep = 0u;
            uint32_t dloops = mbox[4] ? mbox[4] : 50000u;
            uint32_t nsamp = mbox[5] ? mbox[5] : 1024u;
            volatile uint16_t *hops = (volatile uint16_t *)HOP_TABLE;
            uint32_t prod = 0u, hop_i = 0u, last_freq = 0u, last_ca4 = 0u, last_rc = 0u;
            mbox[7] = 0u;
            mbox[3] = seq;
            last_seq = seq;
            fence_rw();
            for (;;) {
                if (mbox[0] != last_seq) break;
                uint32_t cons = mbox[8];
                if ((prod - cons) < 2u) {
                    uint32_t dst = (prod & 1u) ? IQ_BUF_B : DEFAULT_DST;
                    uint32_t freq = hops[hop_i];
                    if (freq != last_freq) {
                        last_rc = sdr_tune_mhz(freq, dloops, &last_ca4);
                        last_freq = freq;
                        mbox[6] = last_ca4;
                        mbox[5] = last_rc;
                        /* AGENT 1038-SDR-MAC: [15] names the frequency that did not lock, so
                         * the host's error names it rather than the frame it was reading. */
                        if (last_rc) { mbox[14] += 1u; mbox[15] = freq; }
                    }
                    uint32_t bad = 0u;
                    if (use_p28) icap0_capture_pack28(rate, nsamp, dst, &bad);
                    else icap0_capture_pack(rate, nsamp, dst, &bad);
                    mbox[10] += bad;
                    fence_rw();
                    prod++;
                    mbox[7] = prod;
                    fence_rw();
                    if (++rep >= fph) {
                        rep = 0u;
                        hop_i++;
                        if (hop_i >= nhops) hop_i = 0u;
                    }
                }
            }
            continue;
        } else if (cmd == 12u) {
            /* AGENT 1037-A9000-SDR: Zero-copy continuous circular ICAP0 -> PSE 256 KiB FIFO ring
             * -> USB 3.0 Bulk-IN (ep_in0 0x84).
             * arg0   = target_pkts (4 KiB PSE frames; 512 dense 20 Msps samples per packet)
             * mbox[4] = ring_pages (default 2048 = 256 KiB = 64 x 4 KiB FIFO frames)
             * mbox[5] = rate_code (default 3 = 20 Msps)
             * Host may set mbox[8] != 0 to cancel cleanly mid-dwell.
             */
            uint32_t target_pkts = mbox[2] ? mbox[2] : 4300u;
            uint32_t ring_pages  = mbox[4] ? mbox[4] : 2048u;
            uint32_t rate        = (mbox[5] & 0x100u) ? (mbox[5] & 3u) : (mbox[5] ? (mbox[5] & 3u) : 3u);
            uint32_t ring_4b     = ring_pages * 32u;
            uint32_t ring_mask   = ring_4b - 1u;
            uint32_t overrun_th  = ring_4b - 4096u;

            if (!g_icap_inited) icap0_init();

            uint32_t orig_pse_pbuf  = REG32(0x820c8004u);
            uint32_t orig_pse_cpu_q = REG32(0x820c8108u);

            /* Re-init PSE at PBUF_OFFSET=0 with ring_pages pages & open CPU group quota */
            REG32(0x820c8000u) |= 2u;
            fence_rw();
            REG32(0x820c8004u) = ring_pages & 0x1fffu;
            fence_rw();
            REG32(0x820c8000u) &= ~2u;
            fence_rw();
            for (uint32_t t = 0u; t < 200000u && !(REG32(0x820c8000u) & 4u); t++) {}
            REG32(0x820c8108u) = ((ring_pages - 1u) << 16);
            fence_rw();

            /* Route ICAP0 to UMAC shared pool (never touch 0x88009000 GRANT_A) */
            mmio_wr(0x88009004u, 0xff000000u);
            mmio_wr(0x8800900cu, 0x02249000u);
            mmio_wr(0x88009018u, 0x30001000u);
            mmio_wr(0x8800901cu, 0x70005000u);
            mmio_wr(0x88009020u, 0x00001000u);
            mmio_wr(0x88009024u, 0x02000000u);
            mmio_wr(0x88009028u, 0x0003c001u);
            mmio_wr(0x8800902cu, 0x00000180u);

            /* Set A-die analog baseband LPF to match Mode 2 bandwidth (0=20MHz, 1=40MHz, 2=80MHz, 3=160MHz) */
            uint32_t lpf_bw = 3u - rate;
            if (g_cur_band == 2u) {
                rf_xfer(0u, 0x100u, lpf_bw, 0u);
            } else {
                rf_xfer(0u, 0x100u, lpf_bw, 0u);
                rf_xfer(1u, 0x100u, lpf_bw, 0u);
            }
            /* rate==0 (160 Msps) / rate==1 (80 Msps) / rate==2 (40 Msps): single-chain Path 0 linear
             * 4 B/sample (d440=0x10, d448=0x00100014 | ((rate + 1) << 16), CR10=0x08000000,
             * CR12=0xa8027fff) -> 320/2=160 Msps (640 MB/s), 320/4=80 Msps (320 MB/s), or
             * 320/8=40 Msps (160 MB/s). d448 bits [17:16] are 2 bits so 20 Msps cannot use div=4.
             * rate==3 (20 Msps): 2-chain 64->128 8 B/sample (0x08010000, 160.0 MB/s). */
            if (rate <= 2u) {
                mmio_wr(0x830ad440u, (REG32(0x830ad440u) & ~0xffu) | 0x10u);
                mmio_wr(0x830ad448u, 0x00100014u | ((rate + 1u) << 16));
                mmio_wr(0x830ad464u, 0x00000010u);
                mmio_wr(0x830ad468u, 0x00000000u);
            } else {
                mmio_wr(0x830ad440u, (REG32(0x830ad440u) & ~0xffu) | 0x11u);
                mmio_wr(0x830ad468u, 0x00000100u);
                mmio_wr(0x830ad448u, 0x00200014u | (rate << 16));
            }
            uint32_t oneshot = (target_pkts <= 60u && (target_pkts + 1u) * 1024u <= ring_4b) ? 1u : 0u;
            uint32_t cap_4b  = oneshot ? ((target_pkts + 1u) * 1024u) : ring_4b;
            mmio_wr(0x83081000u, dfe_cbw_val(g_cur_band, rate));
            mmio_wr(0x82023090u, 0x00000000u);
            mmio_wr(0x82023090u, 0x00000400u);
            mmio_wr(0x820230b0u, 0x00000000u);
            mmio_wr(0x82023098u, 0x00000000u);
            mmio_wr(0x8202309cu, cap_4b - 4u);
            mmio_wr(0x820230a4u, cap_4b);
            mmio_wr(0x820230b8u, (rate <= 2u) ? 0x08000000u : 0x08010000u);
            if (rate <= 2u) mmio_wr(0x820230c0u, 0xa8027fffu);
            mmio_wr(0x82023090u, 0x00000401u);
            fence_rw();

            /* Bounded burst (<=60 pkts, e.g. 160 Msps sweep dwell) uses linear one-shot DMA into the
             * 256 KiB PSE SRAM so 640 MB/s never wraps before USB drains; continuous scan uses 0x2403. */
            mmio_wr(0x82023090u, oneshot ? 0x00000403u : 0x00002403u);
            fence_rw();
            for (uint32_t t = 0u; t < 100000u && ((REG32(0x820230b4u) & ring_mask) >= 512u); t++) {}

            uint32_t cons = 0u, sent = 0u, overruns = 0u, fid_miss = 0u, max_lag = 0u, stalls = 0u;
            while (sent < target_pkts && mbox[8] == 0u) {
                uint32_t cur = REG32(0x820230b4u) & ring_mask;
                uint32_t lag = oneshot ? ((cur >= cons) ? (cur - cons) : 0u) : ((cur - cons) & ring_mask);
                if (lag < 1024u) {
                    if (++stalls > 5000000u) break;
                    continue;
                }
                stalls = 0u;
                if (lag > max_lag) max_lag = lag;
                if (!oneshot && lag >= overrun_th) overruns++;

                uint32_t fid = 0x1fffu;
                for (uint32_t tries = 0u; tries < 50000u && mbox[8] == 0u; tries++) {
                    REG32(0x820c8350u) = 0x80000400u;
                    fence_rw();
                    for (uint32_t t = 0u; t < 20000u && (REG32(0x820c8350u) & 0x80000000u); t++) {}
                    REG32(0x820c8354u) = 0x80000000u;
                    fence_rw();
                    for (uint32_t t = 0u; t < 20000u && (REG32(0x820c8354u) & 0x80000000u); t++) {}
                    fid = REG32(0x820c8354u) & 0x1fffu;
                    if (fid != 0x1fffu) break;
                }
                if (fid == 0x1fffu) break;

                uint32_t exp_fid = (cons >> 5) & (ring_pages - 1u);
                if (fid != exp_fid) fid_miss++;

                /* Zero-copy: write only the 4-byte MCU event header word at ptr[0] */
                *(volatile uint32_t *)(0xb0000000u | (fid << 15)) = 0x38001000u;
                fence_rw();

                /* Enqueue to PSE HIF QID 2 -> USB Bulk-IN ep_in0 (0x84) */
                REG32(0x820c8324u) = (0x1fffu << 16) | fid;
                fence_rw();
                REG32(0x820c8320u) = 0x82010000u;
                fence_rw();
                for (uint32_t t = 0u; t < 20000u && (REG32(0x820c8320u) & 0x80000000u); t++) {}

                cons = (cons + 1024u) & ring_mask;
                sent++;
            }

            /* AGENT WC-A9000-USB2: let the last enqueued frames leave before the PSE is re-laid out.
             * On a USB 2 link a 4 KiB frame takes ~170 us on the wire; tearing the PSE down at once
             * lost every capture's last frame, and the orphaned queue entries wedged Bulk-IN after
             * ~46 captures (every later capture sent 2 frames). Host-set: mbox[20] =
             * 0xA5000000 | delay_loops; any other value (USB 3 hosts never write it) waits nothing. */
            {
                uint32_t tail = mbox[20];
                if ((tail & 0xff000000u) == 0xa5000000u && sent > 0u) delay_loops(tail & 0x00ffffffu);
            }

            /* Stop ICAP0, release capture route, and restore PSE boot layout */
            mmio_wr(0x82023090u, 0x00000400u);
            mmio_wr(0x88009004u, 0x00000000u);
            fence_rw();
            REG32(0x820c8000u) |= 2u;
            fence_rw();
            REG32(0x820c8004u) = orig_pse_pbuf;
            fence_rw();
            REG32(0x820c8000u) &= ~2u;
            fence_rw();
            for (uint32_t t = 0u; t < 200000u && !(REG32(0x820c8000u) & 4u); t++) {}
            REG32(0x820c8108u) = orig_pse_cpu_q;
            fence_rw();

            mbox[4] = sent;
            mbox[5] = (overruns << 16) | (fid_miss & 0xffffu);
            mbox[6] = max_lag;
        }

        fence_rw();
        last_seq = seq;
        mbox[3] = seq;
        fence_rw();
    }
}
