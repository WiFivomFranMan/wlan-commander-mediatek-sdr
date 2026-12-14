/* SPDX-License-Identifier: MIT */
#include "wideband_ofdm_core.h"

/* ---------------- Synthetic Multi-Rate 4-Channel Self-Test ---------------- */
static void encode_conv_bits(const uint8_t *in_bits, int n_in, uint8_t *out_c)
{
    int state = 0;
    for (int i = 0; i < n_in; ++i) {
        int u = (state << 1) | (in_bits[i] & 1);
        out_c[2 * i + 0] = (uint8_t)__builtin_parity(u & 0x6d);
        out_c[2 * i + 1] = (uint8_t)__builtin_parity(u & 0x4f);
        state = u & 0x3f;
    }
}

static void interleave_bits(const uint8_t *in, uint8_t *out, int n_cbps, int n_bpsc)
{
    int s = (n_bpsc / 2) > 1 ? (n_bpsc / 2) : 1;
    for (int k = 0; k < n_cbps; ++k) {
        int i = (n_cbps / 16) * (k % 16) + (k / 16);
        int j = s * (i / s) + ((i + n_cbps - (16 * i) / n_cbps) % s);
        out[j] = in[k];
    }
}

static int run_self_test(void)
{
    /* Build 3 synthetic 20 MHz 802.11a frames at 6, 18, and 24 Mbps,
     * place them simultaneously at -30 MHz (ch 36), -10 MHz (ch 40), and +30 MHz (ch 48)
     * inside an 80 MSps composite signal, then run the full channelizer + decoder!
     */
    const int rates[3] = {6, 18, 24};
    const uint8_t r4_codes[3] = {0x0b, 0x0e, 0x09};
    const double offsets_mhz[3] = {-30.0, -10.0, +30.0};
    const size_t n_80 = 160000; /* 2 ms @ 80 MSps */
    cpx_t *comp = (cpx_t *)calloc(n_80, sizeof(cpx_t));

    /* Build time-domain L-STF (160 samples) */
    cpx_t stf_freq[64], stf_t[64];
    memset(stf_freq, 0, sizeof(stf_freq));
    const int stf_sc[12] = {-24,-20,-16,-12,-8,-4,4,8,12,16,20,24};
    const float stf_re[12] = {1,-1,1,-1,-1,1,-1,-1,1,1,1,1};
    const float stf_im[12] = {1,-1,1,-1,-1,1,-1,-1,1,1,1,1};
    float stf_scale = sqrtf(13.0f / 6.0f);
    for (int i = 0; i < 12; ++i) {
        int b = (stf_sc[i] + 64) & 63;
        stf_freq[b] = (cpx_t){stf_re[i] * stf_scale, stf_im[i] * stf_scale};
    }
    fft64(stf_freq, stf_t, true);

    for (int fidx = 0; fidx < 3; ++fidx) {
        /* 28-byte dummy Beacon-like frame + 4-byte CRC */
        uint8_t mpdu[40];
        memset(mpdu, 0, sizeof(mpdu));
        mpdu[0] = 0x80; mpdu[1] = 0x00; /* Beacon */
        for (int i = 4; i < 10; ++i) mpdu[i] = 0xff;
        mpdu[10] = 0x02; mpdu[15] = (uint8_t)(0x10 + fidx);
        mpdu[36] = 0x00; mpdu[37] = 0x00; /* empty SSID */
        uint16_t mlen = 40;
        uint32_t crc = crc32_ieee(mpdu, mlen - 4);
        mpdu[mlen - 4] = (uint8_t)(crc & 0xff);
        mpdu[mlen - 3] = (uint8_t)((crc >> 8) & 0xff);
        mpdu[mlen - 2] = (uint8_t)((crc >> 16) & 0xff);
        mpdu[mlen - 1] = (uint8_t)((crc >> 24) & 0xff);

        rate_info_t ri = decode_lsig_rate(r4_codes[fidx]);
        int n_dbits = 16 + mlen * 8 + 6;
        int n_syms = (n_dbits + ri.n_dbps - 1) / ri.n_dbps;
        int n_total_bits = n_syms * ri.n_dbps;

        /* Scramble data bits (seed 0x5d) */
        uint8_t raw_bits[4096], scr_bits[4096], conv_bits[8192];
        memset(raw_bits, 0, (size_t)n_total_bits);
        for (int b = 0; b < mlen; ++b)
            for (int k = 0; k < 8; ++k) raw_bits[16 + b * 8 + k] = (mpdu[b] >> k) & 1;
        uint8_t reg = 0x5d;
        for (int i = 0; i < n_total_bits; ++i) {
            uint8_t fb = (uint8_t)(((reg >> 6) ^ (reg >> 3)) & 1);
            reg = (uint8_t)(((reg << 1) | fb) & 0x7f);
            scr_bits[i] = raw_bits[i] ^ fb;
        }
        /* Zero tail bits */
        for (int i = 16 + mlen * 8; i < 16 + mlen * 8 + 6; ++i) scr_bits[i] = 0;
        encode_conv_bits(scr_bits, n_total_bits, conv_bits);

        /* Puncture */
        uint8_t punc[8192];
        int punc_len = 0;
        if (ri.code_rate == 0) {
            memcpy(punc, conv_bits, (size_t)(2 * n_total_bits));
            punc_len = 2 * n_total_bits;
        } else { /* 3/4 */
            for (int i = 0; i < 2 * n_total_bits; i += 6) {
                punc[punc_len++] = conv_bits[i + 0];
                punc[punc_len++] = conv_bits[i + 1];
                punc[punc_len++] = conv_bits[i + 2];
                punc[punc_len++] = conv_bits[i + 5];
            }
        }

        /* Build 20 MSps baseband packet */
        size_t pkt20_len = (size_t)(320 + (1 + n_syms) * 80);
        cpx_t *pkt20 = (cpx_t *)calloc(pkt20_len, sizeof(cpx_t));
        /* L-STF (160) */
        for (int i = 0; i < 160; ++i) pkt20[i] = stf_t[i & 63];
        /* L-LTF (32 CP + 64 + 64) */
        for (int i = 0; i < 32; ++i) pkt20[160 + i] = g_ltf_time[32 + i];
        for (int i = 0; i < 64; ++i) pkt20[192 + i] = g_ltf_time[i];
        for (int i = 0; i < 64; ++i) pkt20[256 + i] = g_ltf_time[i];

        /* L-SIG */
        uint8_t lsig[24], lsig_c[48], lsig_i[48];
        memset(lsig, 0, sizeof(lsig));
        for (int i = 0; i < 4; ++i) lsig[i] = (r4_codes[fidx] >> i) & 1;
        for (int i = 0; i < 12; ++i) lsig[5 + i] = (mlen >> i) & 1;
        uint8_t par = 0; for (int i = 0; i < 17; ++i) par ^= lsig[i];
        lsig[17] = par;
        encode_conv_bits(lsig, 24, lsig_c);
        interleave_bits(lsig_c, lsig_i, 48, 1);

        cpx_t fd[64], td[64];
        memset(fd, 0, sizeof(fd));
        for (int i = 0; i < 48; ++i) fd[g_data_bins[i]].re = lsig_i[i] ? 1.0f : -1.0f;
        for (int pi = 0; pi < 4; ++pi) fd[(g_pilot_sc[pi] + 64) & 63].re = g_pilot_base[pi] * g_pilot_pol[0];
        fft64(fd, td, true);
        for (int i = 0; i < 16; ++i) pkt20[320 + i] = td[48 + i];
        for (int i = 0; i < 64; ++i) pkt20[336 + i] = td[i];

        /* DATA symbols */
        for (int s = 0; s < n_syms; ++s) {
            uint8_t ilv[288];
            interleave_bits(punc + s * ri.n_cbps, ilv, ri.n_cbps, ri.n_bpsc);
            memset(fd, 0, sizeof(fd));
            for (int i = 0; i < 48; ++i) {
                if (ri.n_bpsc == 1) {
                    fd[g_data_bins[i]].re = ilv[i] ? 1.0f : -1.0f;
                } else if (ri.n_bpsc == 2) {
                    float sc = 1.0f / sqrtf(2.0f);
                    fd[g_data_bins[i]].re = (ilv[2 * i] ? 1.0f : -1.0f) * sc;
                    fd[g_data_bins[i]].im = (ilv[2 * i + 1] ? 1.0f : -1.0f) * sc;
                } else { /* 16-QAM */
                    float sc = 1.0f / sqrtf(10.0f);
                    float re = (ilv[4 * i] ? 1.0f : -1.0f) * (ilv[4 * i + 1] ? 1.0f : 3.0f);
                    float im = (ilv[4 * i + 2] ? 1.0f : -1.0f) * (ilv[4 * i + 3] ? 1.0f : 3.0f);
                    fd[g_data_bins[i]] = (cpx_t){re * sc, im * sc};
                }
            }
            for (int pi = 0; pi < 4; ++pi)
                fd[(g_pilot_sc[pi] + 64) & 63].re = g_pilot_base[pi] * g_pilot_pol[(s + 1) % 127];
            fft64(fd, td, true);
            size_t base = 320 + (size_t)(1 + s) * 80;
            for (int i = 0; i < 16; ++i) pkt20[base + i] = td[48 + i];
            for (int i = 0; i < 64; ++i) pkt20[base + 16 + i] = td[i];
        }

        /* Upsample 4x with windowed-sinc anti-imaging filter and shift to offsets_mhz[fidx] */
        size_t start80 = 10000 + (size_t)fidx * 1000; /* overlapping in time across channels! */
        double df = offsets_mhz[fidx] / 80.0;
        for (size_t i = 0; i < pkt20_len * 4 && start80 + i < n_80; ++i) {
            cpx_t val = {0.0f, 0.0f};
            int center = (int)(i / 4);
            int phase = (int)(i & 3);
            for (int k = -4; k <= 4; ++k) {
                int idx20 = center + k;
                if (idx20 < 0 || (size_t)idx20 >= pkt20_len) continue;
                double x = (double)phase * 0.25 - (double)k;
                double sc = (fabs(x) < 1e-9) ? 1.0 : sin(M_PI * x) / (M_PI * x);
                double w = 0.54 + 0.46 * cos(M_PI * x / 4.5);
                float coeff = (float)(sc * w);
                val.re += pkt20[idx20].re * coeff;
                val.im += pkt20[idx20].im * coeff;
            }
            double ang = 2.0 * M_PI * df * (double)(start80 + i);
            cpx_t sh = cmul(val, (cpx_t){(float)cos(ang), (float)sin(ang)});
            comp[start80 + i].re += sh.re * 0.4f;
            comp[start80 + i].im += sh.im * 0.4f;
        }
        free(pkt20);
    }

    /* Quantize to raw14 int16 */
    int16_t *raw = (int16_t *)malloc(n_80 * 2 * sizeof(int16_t));
    for (size_t i = 0; i < n_80; ++i) {
        raw[2 * i]     = (int16_t)(comp[i].re * 8192.0f);
        raw[2 * i + 1] = (int16_t)(comp[i].im * 8192.0f);
    }
    free(comp);

    cpx_t *ch[4];
    size_t clen = 0;
    channelize_iq(raw, n_80, 4, ch, &clen);
    free(raw);

    pcap_writer_t pw;
    memset(&pw, 0, sizeof(pw));
    const uint16_t freqs[4] = {5180, 5200, 5220, 5240};
    int total_ok = 0;
    for (int c = 0; c < 4; ++c) {
        chan_stats_t st;
        memset(&st, 0, sizeof(st));
        decode_20mhz_channel(ch[c], clen, freqs[c], &pw, &st, true);
        printf("  selftest ch %d: trig=%u lsig=%u ok=%u fail=%u\n",
               freq_to_chan(freqs[c]), st.triggers, st.lsig_ok, st.crc_ok, st.crc_fail);
        total_ok += (int)st.crc_ok;
        free(ch[c]);
    }
    printf("Self-test decoded %d/3 simultaneous multi-rate frames (6, 18, 24 Mbps across ch 36, 40, 48)\n", total_ok);
    (void)rates;
    return total_ok == 3 ? 0 : 1;
}

int main(int argc, char **argv)
{
    wifi_tables_init();
    viterbi_init();

    if (argc == 2 && !strcmp(argv[1], "--selftest")) {
        return run_self_test();
    }
    if (argc < 4) {
        fprintf(stderr, "Usage:\n  %s --selftest\n  %s INPUT.iq16 CENTER_MHZ RATE_MSPS [OUT.pcap]\n",
                argv[0], argv[0]);
        return 2;
    }

    const char *in_path = argv[1];
    uint16_t center_mhz = (uint16_t)atoi(argv[2]);
    int rate_msps = atoi(argv[3]);
    const char *pcap_path = (argc >= 5) ? argv[4] : NULL;

    if (rate_msps != 20 && rate_msps != 40 && rate_msps != 80 && rate_msps != 160) {
        fprintf(stderr, "Unsupported rate %d MSps (use 20, 40, 80, or 160)\n", rate_msps);
        return 2;
    }
    int M = rate_msps / 20;

    FILE *fp = fopen(in_path, "rb");
    if (!fp) { perror("fopen"); return 1; }
    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    size_t n_in = (size_t)fsize / 4;
    int16_t *raw = (int16_t *)malloc(n_in * 4);
    if (!raw || fread(raw, 4, n_in, fp) != n_in) {
        fprintf(stderr, "Failed reading %s\n", in_path);
        free(raw); fclose(fp); return 1;
    }
    fclose(fp);

    printf("Loaded %zu complex samples (%.1f ms @ %d MSps, center %u MHz -> %d x 20 MHz channels)\n",
           n_in, (double)n_in / (rate_msps * 1e3), rate_msps, center_mhz, M);

    cpx_t *ch[8] = {NULL};
    size_t clen = 0;
    channelize_iq(raw, n_in, M, ch, &clen);
    free(raw);

    pcap_writer_t pw;
    memset(&pw, 0, sizeof(pw));
    if (pcap_path && !pcap_open(&pw, pcap_path)) {
        fprintf(stderr, "Failed to open PCAP %s\n", pcap_path);
        return 1;
    }

    uint32_t grand_ok = 0;
    for (int c = 0; c < M; ++c) {
        int offset_mhz = -10 * (M - 1) + c * 20;
        uint16_t f_mhz = (uint16_t)((int)center_mhz + offset_mhz);
        chan_stats_t st;
        memset(&st, 0, sizeof(st));
        decode_20mhz_channel(ch[c], clen, f_mhz, &pw, &st, true);
        printf("Summary ch %3d (%4u MHz): triggers=%u lsig_ok=%u crc_ok=%u crc_fail=%u\n",
               freq_to_chan(f_mhz), f_mhz, st.triggers, st.lsig_ok, st.crc_ok, st.crc_fail);
        grand_ok += st.crc_ok;
        free(ch[c]);
    }
    pcap_close(&pw);
    printf("Total CRC-valid 802.11a/g frames decoded across %d channels: %u%s%s\n",
           M, grand_ok, pcap_path ? " -> " : "", pcap_path ? pcap_path : "");
    return 0;
}
