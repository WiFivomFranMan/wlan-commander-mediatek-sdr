/* SPDX-License-Identifier: MIT
 *
 * Fast BSSID scan of all three bands from raw IQ (MT7927 at 160 Msps, MT7925 at 80 Msps).
 *
 * A normal scan listens to one 20 MHz channel at a time for a whole beacon interval. Here a whole
 * 160 MHz block is captured for one beacon interval and all eight of its 20 MHz channels are
 * decoded from the same samples, so 12 blocks cover the 87 channels of both bands. The MT7925 can
 * only stream 80 MHz without gaps; it needs 22 blocks. In 2.4 GHz one 80 MHz block holds all 13
 * channels, 802.11b beacons included; both chips record that one at 80 Msps.
 *
 * The radio is hardly ever idle: one core captures block after block, taking turns between file
 * handles whose buffers the driver keeps apart, while the other cores decode the finished blocks in
 * place. The samples are never copied: a copy beside a running capture costs that capture samples.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "wc_ofdm_demod.h"

#define SDR_DIR "/sys/kernel/debug/wc_mt7925_sdr/"
#define PARAM_DIR "/sys/module/mt7925e/parameters/"
#define CHUNK_BYTES 8192u
#define MAX_BLOCKS 48
#define MAX_JOBS (17 * MAX_BLOCKS)
#define BLOCK_2G 2442u
#define CAL_2G -107.5f
#define OVERLAP_US(center) ((center) == BLOCK_2G ? 6000u : 3000u) /* shared by parts of a burst: longer than any beacon */
#define MAX_BSS 1024
#define MAX_HANDLES 4              /* the driver keeps up to four bursts, 72 MB each */

/* Every 20 MHz channel of 5 GHz (5180-5320, 5500-5720, 5745-5885) and 6 GHz (5955-7115),
 * then channels 1-13 of 2.4 GHz. That block comes last because it takes the most decoding: on a 4-core board,
 * three decoders working on it while another block is captured spoil the samples of that block. */
static const uint16_t kBlocks160[] = { 5250, 5570, 5690, 5815,
                                       6025, 6185, 6345, 6505, 6665, 6825, 6985, 7045, BLOCK_2G };
static const uint16_t kBlocks80[] = { 5210, 5290, 5530, 5610, 5690, 5775, 5855,
                                      5985, 6065, 6145, 6225, 6305, 6385, 6465, 6545, 6625, 6705, 6785, 6865, 6945, 7025, 7085, BLOCK_2G };
static uint32_t rate_msps = 160;
static uint16_t blocks[MAX_BLOCKS];
static int n_centers, n_channels;

static uint32_t rate_of(unsigned center) { return center == BLOCK_2G ? 80u : rate_msps; }
/* Words per sample: the MT7927 leaves half of every memory line empty in 2.4 GHz. */
static uint32_t words_of(unsigned center) { return center == BLOCK_2G && rate_msps == 160 ? 2u : 1u; }

/* `bands` holds the digits 2, 5 and 6 of the bands to scan. */
static void plan_blocks(const char *bands) {
    const uint16_t *all = rate_msps == 80 ? kBlocks80 : kBlocks160;
    int n = (int)(rate_msps == 80 ? sizeof(kBlocks80) : sizeof(kBlocks160)) / 2;
    for (int i = 0; i < n; i++)
        if (strchr(bands, all[i] < 5000 ? '2' : all[i] < 5925 ? '5' : '6')) blocks[n_centers++] = all[i];
    n_channels = (strchr(bands, '2') ? 13 : 0) + (strchr(bands, '5') ? 28 : 0) + (strchr(bands, '6') ? 59 : 0);
}

struct burst {
    const uint32_t *words;  /* NULL until a decoder has mapped it */
    size_t n_samp;
    uint64_t ts_us;
    uint16_t center;
    uint8_t block, parts;
};

struct bss {
    uint8_t mac[6];
    uint16_t mhz;
    int8_t rssi;
    uint16_t frames, damaged;   /* damaged: identified by the beacon header alone */
};

static struct burst bursts[MAX_BLOCKS];
static int n_bursts;
static struct burst jobs[MAX_JOBS];   /* what the decoders work on: a burst to map, or a part of one */
static int n_jobs, next_job, jobs_closed;
static int parts_left[MAX_BLOCKS];    /* of each burst */
static int n_unfinished;              /* bursts handed over and not completely decoded */
static struct { int fd, busy; } handles[MAX_HANDLES]; /* burst k belongs to handle k % n_handles */
static int n_handles, replaying, failed;
static pthread_cond_t changed = PTHREAD_COND_INITIALIZER;
static struct bss table[MAX_BSS];
static int n_bss;
static uint64_t n_frames;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static double busy_s[MAX_BLOCKS];

static double now_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec * 1e-9;
}

static int put(const char *path, unsigned v) {
    FILE *f = fopen(path, "w");
    if (!f) { perror(path); return -1; }
    int bad = fprintf(f, "%u\n", v) < 0;
    return (fclose(f) || bad) ? -1 : 0;
}

static void on_frame(const wc_ofdm_frame_t *f, void *user) {
    (void)user;
    const uint8_t *m = f->mpdu;
    if (f->mpdu_len < 24u || (m[0] != 0x80 && m[0] != 0x50)) return; /* beacon, probe response */
    pthread_mutex_lock(&mu);
    n_frames++;
    int i = 0;
    while (i < n_bss && memcmp(table[i].mac, m + 16, 6)) i++;
    if (i == n_bss && n_bss < MAX_BSS) {
        memcpy(table[i].mac, m + 16, 6);
        table[i].rssi = -128;
        n_bss++;
    }
    if (i < n_bss) {
        table[i].frames++;
        table[i].damaged += f->header_only;
        if (f->rssi_dbm > table[i].rssi) { table[i].rssi = f->rssi_dbm; table[i].mhz = f->channel_mhz; }
    }
    pthread_mutex_unlock(&mu);
}

/* DC offset from a few thousand short runs; reading every sample would cost another pass over RAM. */
static void dc_mean(const uint32_t *w, size_t n, float *mi, float *mq) {
    int64_t si = 0, sq = 0;
    size_t c = 0, step = n / 1024u > 64u ? n / 1024u : 64u;
    for (size_t k = 0; k + 64u <= n; k += step, c += 64u)
        for (size_t j = k; j < k + 64u; j++) {
            si += (int32_t)(w[j] << 2) >> 18;
            sq += (int32_t)(w[j] << 18) >> 18;
        }
    *mi = c ? (float)si / (float)c : 0.0f;
    *mq = c ? (float)sq / (float)c : 0.0f;
}

/* Queue a burst in several overlapping parts, for when the decoders would otherwise be idle. */
static void add_parts(const struct burst *b) {
    int parts = b->parts;
    size_t len = b->n_samp / (size_t)parts & ~(size_t)255u;
    const size_t overlap = (size_t)rate_of(b->center) * OVERLAP_US(b->center);
    if (parts > 1 && len < overlap) { parts = 1; len = b->n_samp; }
    pthread_mutex_lock(&mu);
    parts_left[b->block] = parts;
    for (int i = 0; i < parts && n_jobs < MAX_JOBS; i++) {
        size_t at = (size_t)i * len, n = i == parts - 1 ? b->n_samp - at : len + overlap;
        if (at + n > b->n_samp) n = b->n_samp - at;
        jobs[n_jobs] = *b;
        jobs[n_jobs].words += at * words_of(b->center);
        jobs[n_jobs].n_samp = n;
        jobs[n_jobs++].ts_us += at / rate_of(b->center);
    }
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mu);
}

/* All of the burst is decoded (or could not be mapped): its buffers may be captured into again. */
static void finish(struct burst *b) {
    if (!replaying && b->words) munmap((void *)(uintptr_t)b->words, b->n_samp * 4u * words_of(b->center));
    pthread_mutex_lock(&mu);
    b->words = replaying ? b->words : NULL;
    handles[b->block % n_handles].busy = 0;
    n_unfinished--;
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mu);
}

static void submit(struct burst *b) {
    pthread_mutex_lock(&mu);
    n_unfinished++;
    if (!b->words) jobs[n_jobs++] = *b;
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mu);
    if (b->words) add_parts(b);
}

static void close_jobs(void) {
    pthread_mutex_lock(&mu);
    jobs_closed = 1;
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&mu);
}

static void *decode_worker(void *arg) {
    wc_ofdm_ctx_t **ctxs = arg; /* one for each sample rate */
    for (;;) {
        pthread_mutex_lock(&mu);
        while (next_job == n_jobs && !(jobs_closed && !n_unfinished)) pthread_cond_wait(&changed, &mu);
        const struct burst *b = next_job < n_jobs ? &jobs[next_job++] : NULL;
        pthread_mutex_unlock(&mu);
        if (!b) return NULL;
        struct burst *whole = &bursts[b->block];
        if (!b->words) {
            void *p = mmap(NULL, b->n_samp * 4u * words_of(b->center), PROT_READ, MAP_SHARED, handles[b->block % n_handles].fd, 0);
            if (p == MAP_FAILED) { perror("iq_burst: map"); failed = 1; finish(whole); continue; }
            whole->words = p;
            add_parts(whole);
            continue;
        }
        float mi, mq;
        double t = now_s();
        dc_mean(b->words, b->n_samp * words_of(b->center), &mi, &mq);
        mi *= (float)words_of(b->center); /* the empty words count as zeros */
        mq *= (float)words_of(b->center);
        const float cal = b->center == BLOCK_2G ? CAL_2G : b->center < 5925u ? -116.3f : -115.3f; /* spec/calibration.json */
        wc_ofdm_process_dense14(ctxs[b->center == BLOCK_2G], b->words, b->n_samp, mi, mq, 0, b->ts_us, b->center,
                                cal, on_frame, NULL);
        t = now_s() - t;
        pthread_mutex_lock(&mu);
        busy_s[b->block] += t;
        int last = --parts_left[b->block] == 0;
        pthread_mutex_unlock(&mu);
        if (last) finish(whole);
    }
}

/* 8 KiB pieces of a recording; the driver counts 4 KiB frames on the MT7925. */
static unsigned chunks_for(double ms, uint32_t rate) { return ((unsigned)ceil(ms * rate * 1000.0 / 2048.0) + 1u) & ~1u; }

static int set_burst(uint32_t rate, unsigned pieces) {
    return put(PARAM_DIR "wc_burst_bw", rate == 80 ? 2 : 3) || put(PARAM_DIR "wc_burst_chunks", pieces * (rate_msps == 80 ? 2u : 1u));
}

/* Tune, then record one block through the handle whose turn it is. */
static int capture_block(int freq_fd, int block, int parts, double listen_ms, double *tune_s) {
    static uint32_t first[CHUNK_BYTES / 4u];
    static uint32_t set_rate;
    char num[16];
    double t = now_s();
    const uint16_t center = blocks[block % n_centers];
    const uint32_t rate = rate_of(center);
    const unsigned chunks = chunks_for(listen_ms, rate);
    if (rate != set_rate && set_burst(rate, chunks * words_of(center))) return -1;
    set_rate = rate;
    int len = snprintf(num, sizeof(num), "%u\n", center), tries = 0, h = block % n_handles;
    while (pwrite(freq_fd, num, (size_t)len, 0) != len)
        if (errno != EAGAIN || ++tries > 3) { perror("tune"); return -1; }
    *tune_s = now_s() - t;

    pthread_mutex_lock(&mu);
    while (handles[h].busy) pthread_cond_wait(&changed, &mu);
    handles[h].busy = 1;
    pthread_mutex_unlock(&mu);

    double t0 = now_s();
    if (pread(handles[h].fd, first, CHUNK_BYTES, 0) != (ssize_t)CHUNK_BYTES) { perror("iq_burst"); return -1; }
    bursts[block] = (struct burst){ NULL, (size_t)chunks * CHUNK_BYTES / 4u, (uint64_t)(t0 * 1e6), center, (uint8_t)block, (uint8_t)parts };
    n_bursts++;
    return 0;
}

/* MT7925 streams 160 Msps for well under a millisecond only; 80 Msps has no gaps. */
static int chip_is_mt7925(void) {
    glob_t g = { 0 };
    int yes = 0;
    if (!glob("/sys/bus/pci/drivers/mt7925e/*/device", 0, NULL, &g))
        for (size_t i = 0; i < g.gl_pathc; i++) {
            unsigned id = 0;
            FILE *f = fopen(g.gl_pathv[i], "r");
            if (f && fscanf(f, "%x", &id) == 1 && id == 0x7925) yes = 1;
            if (f) fclose(f);
        }
    globfree(&g);
    return yes;
}

static int n_cpus(void) { return (int)sysconf(_SC_NPROCESSORS_ONLN); }

/* The capture has the last core to itself: away from the interrupts on CPU 0 and from the decoders. */
static void set_cpus(pthread_t t, int first, int last) {
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int c = first; c <= last; c++) CPU_SET(c, &set);
    pthread_setaffinity_np(t, sizeof(set), &set);
}

static void capture_priority(int on) {
    struct sched_param sp = { .sched_priority = on ? 50 : 0 };
    sched_setscheduler(0, on ? SCHED_FIFO : SCHED_OTHER, &sp);
    set_cpus(pthread_self(), on ? n_cpus() - 1 : 0, n_cpus() - 1);
}

/* Recording: for each burst a 24-byte header {n_samp u64, ts_us u64, center u32, block u32}, then its words. */
static int save_burst(FILE *f, const struct burst *b, int fd) {
    uint64_t h[2] = { b->n_samp, b->ts_us };
    uint32_t c[2] = { b->center, b->block };
    void *p = mmap(NULL, b->n_samp * 4u * words_of(b->center), PROT_READ, MAP_SHARED, fd, 0);
    if (p == MAP_FAILED) { perror("iq_burst: map"); return -1; }
    int bad = fwrite(h, 16, 1, f) != 1 || fwrite(c, 8, 1, f) != 1 || fwrite(p, 4u * words_of(b->center), b->n_samp, f) != b->n_samp;
    munmap(p, b->n_samp * 4u * words_of(b->center));
    return bad ? -1 : 0;
}

static int load_bursts(const char *path) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return -1; }
    uint64_t h[2];
    uint32_t c[2], *w;
    int bad = 0;
    while (!bad && n_bursts < MAX_BLOCKS && fread(h, 16, 1, f) == 1 && fread(c, 8, 1, f) == 1) {
        bad = h[0] < 4096u || h[0] > 1u << 28 || c[1] != (uint32_t)n_bursts || !(w = malloc(h[0] * 4u * words_of(c[0]))) || fread(w, 4u * words_of(c[0]), h[0], f) != h[0];
        if (!bad) { bursts[n_bursts] = (struct burst){ w, h[0], h[1], (uint16_t)c[0], (uint8_t)n_bursts, 1 }; n_bursts++; }
    }
    fclose(f);
    return bad || !n_bursts ? -1 : 0;
}

int main(int argc, char **argv) {
    const char *save = NULL, *replay = NULL, *bands = "256";
    double listen_ms = 108.0;
    int threads = n_cpus(), passes = 1, msps = 0, n_blocks;
    n_handles = 3;
    for (int i = 1; i < argc; i++) {
        int more = i + 1 < argc;
        if (!strcmp(argv[i], "--listen-ms") && more) listen_ms = atof(argv[++i]);
        else if (!strcmp(argv[i], "--passes") && more) passes = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--threads") && more) threads = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--msps") && more) msps = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--bands") && more) bands = argv[++i];
        else if (!strcmp(argv[i], "--buffers") && more) n_handles = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--save") && more) save = argv[++i];
        else if (!strcmp(argv[i], "--replay") && more) replay = argv[++i];
        else {
            fprintf(stderr, "usage: %s [--listen-ms MS] [--passes N] [--bands 256] [--msps 160|80] [--threads N] [--buffers N] [--save FILE | --replay FILE]\n"
                            "Prints one JSON object. It contains BSSIDs: keep it private.\n", argv[0]);
            return 2;
        }
    }
    if (!msps) msps = !replay && chip_is_mt7925() ? 80 : 160;
    rate_msps = (uint32_t)msps;
    plan_blocks(bands);
    if (!n_centers || (msps != 80 && msps != 160) || threads < 1 || threads > 16 || listen_ms < 27.0 || listen_ms > 111.0 || n_handles < 1 || n_handles > MAX_HANDLES || passes < 1 || passes * n_centers > MAX_BLOCKS) {
        fprintf(stderr, "value out of range\n");
        return 2;
    }

    n_blocks = passes * n_centers;
    double t0 = now_s();
    wc_ofdm_ctx_t *ctx[16][2]; /* per thread, for 5/6 and 2.4 GHz; made here because the first one also builds shared tables */
    for (int i = 0; i < threads * 2; i++) {
        if (!(ctx[i / 2][i % 2] = wc_ofdm_create(i % 2 ? 80u : rate_msps))) { fprintf(stderr, "out of memory\n"); return 1; }
        wc_ofdm_beacons_only(ctx[i / 2][i % 2], 1);
        if (i % 2) wc_ofdm_half_lines(ctx[i / 2][1], rate_msps == 160); /* how the MT7927 packs 80 Msps */
    }

    double tune[MAX_BLOCKS] = { 0 }, span[MAX_BLOCKS] = { 0 };
    int freq_fd = -1;
    FILE *rec = NULL;
    if (replay) {
        replaying = 1;
        if (load_bursts(replay)) { fprintf(stderr, "cannot replay %s\n", replay); return 1; }
        n_blocks = n_bursts;
    } else {
        for (int i = 0; i < n_handles; i++)
            if ((handles[i].fd = open(SDR_DIR "iq_burst", O_RDONLY)) < 0) { fprintf(stderr, "the radio is not in SDR mode (wc-mt7925-mode sdr)\n"); return 1; }
        if ((freq_fd = open(SDR_DIR "freq", O_WRONLY)) < 0) { perror("freq"); return 1; }
        if (flock(handles[0].fd, LOCK_EX | LOCK_NB)) { fprintf(stderr, "another reader owns the radio\n"); return 1; }
        struct stat st;
        if (fstat(handles[0].fd, &st) || st.st_size < (off_t)chunks_for(listen_ms, rate_msps) * (off_t)CHUNK_BYTES) { fprintf(stderr, "this driver cannot record a whole beacon interval; update it\n"); return 1; }
        if (put(PARAM_DIR "wc_burst_mimo", 0) || set_burst(rate_msps, rate_msps == 80 ? 2049 : 2048)) return 1;
        /* The driver allocates a handle's buffers on its first long burst; get that out of the way. */
        char first[CHUNK_BYTES];
        for (int i = 0; i < n_handles; i++)
            if (pread(handles[i].fd, first, CHUNK_BYTES, 0) != (ssize_t)CHUNK_BYTES) { perror("iq_burst"); return 1; }
        if (save && !(rec = fopen(save, "wb"))) { perror(save); return 1; }
    }
    double alloc_s = now_s() - t0;

    pthread_t th[16];
    const int early = replay || threads < n_cpus() || n_cpus() < 2 ? threads : n_cpus() - 1; /* decoders during the capture */
    /* Every core works on the last block, but only two on 2.4 GHz: 13 channels do not fit the cache, and more
     * decoders wait for memory longer than they help. Of those two, take the last cores: they are the fast ones. */
    const int last_2g = (replay ? bursts[n_blocks - 1].center : blocks[n_centers - 1]) == BLOCK_2G;
    const int last_parts = last_2g && threads > 2 ? 2 : threads;
    int started = 0;
    double t_scan0 = now_s();
    for (; started < early; started++) {
        if (pthread_create(&th[started], NULL, decode_worker, ctx[started])) { fprintf(stderr, "decoder could not start\n"); return 1; }
        if (!replay && n_cpus() > 1) set_cpus(th[started], 0, n_cpus() - 2);
    }
    if (!replay) capture_priority(1);
    for (int k = 0; k < n_blocks; k++) {
        double t = now_s();
        int parts = k == n_blocks - 1 ? last_parts : 1;
        if (replay) bursts[k].parts = (uint8_t)parts;
        else if (capture_block(freq_fd, k, parts, listen_ms, &tune[k])) return 1;
        if (rec && save_burst(rec, &bursts[k], handles[k % n_handles].fd)) { fprintf(stderr, "could not save %s\n", save); return 1; }
        submit(&bursts[k]);
        span[k] = now_s() - t;
    }
    if (!replay) capture_priority(0);
    double capture_s = now_s() - t_scan0;
    close_jobs();
    for (int i = 0; i < early; i++) set_cpus(th[i], last_2g && n_cpus() > 2 ? n_cpus() - 2 : 0, n_cpus() - 1);
    for (; started < threads; started++)
        if (pthread_create(&th[started], NULL, decode_worker, ctx[started])) break;
    for (int i = 0; i < started; i++) pthread_join(th[i], NULL);
    double wall_s = now_s() - t_scan0;
    if (rec && fclose(rec)) { perror(save); return 1; }
    if (failed) return 1;

    printf("{\"mode\":\"%s\",\"wall_s\":%.3f,\"capture_s\":%.3f,\"decode_s\":%.3f,\"alloc_s\":%.3f,\"channels\":%d,\"bursts\":%d,\"frames\":%llu,\"blocks\":[",
           replay ? "replay" : "sdr", wall_s, capture_s, wall_s - capture_s, alloc_s, n_channels, n_bursts, (unsigned long long)n_frames);
    for (int k = 0; k < n_blocks; k++)
        printf("%s{\"center\":%u,\"tune_s\":%.4f,\"span_s\":%.4f,\"air_s\":%.4f,\"decode_cpu_s\":%.3f}", k ? "," : "",
               bursts[k].center, tune[k], span[k], (double)bursts[k].n_samp / (rate_of(bursts[k].center) * 1e6), busy_s[k]);
    printf("],\"bssids\":{");
    for (int i = 0; i < n_bss; i++) {
        const uint8_t *m = table[i].mac;
        printf("%s\"%02x:%02x:%02x:%02x:%02x:%02x\":{\"freqs\":[%u],\"n\":%u,\"n_header_only\":%u,\"sig\":%d}", i ? "," : "",
               m[0], m[1], m[2], m[3], m[4], m[5], table[i].mhz, table[i].frames, table[i].damaged, table[i].rssi);
    }
    printf("}}\n");
    return 0;
}
