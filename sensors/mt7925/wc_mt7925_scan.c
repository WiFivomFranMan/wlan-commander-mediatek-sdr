/* SPDX-License-Identifier: MIT
 *
 * Fast 5/6 GHz BSSID scan from raw IQ (MT7927, 160 Msps).
 *
 * A normal scan listens to one 20 MHz channel at a time for a whole beacon interval. Here one
 * 160 MHz block is captured for one beacon interval and all eight of its 20 MHz channels are
 * decoded from the same samples, so 12 blocks cover the 84 channels of both bands.
 *
 * The radio is never idle: blocks are captured back to back to RAM on one core while the other
 * cores decode the blocks already there.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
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
#define RATE_MSPS 160u
#define RING_CHUNKS 2046u          /* longest burst of a driver without long bursts, 26 ms */
#define CHUNK_BYTES 8192u
#define MAX_BLOCKS 16
#define MAX_BURSTS 192
#define MAX_JOBS (MAX_BURSTS + 16)
#define OVERLAP (RATE_MSPS * 3000u)  /* parts of a burst share 3 ms: longer than any beacon */
#define MAX_BSS 1024

/* Every 20 MHz channel of 5 GHz (5180-5885) and 6 GHz (5955-7115), eight per block. */
static const uint16_t kBlocks[] = { 5250, 5570, 5690, 5815,
                                    6025, 6185, 6345, 6505, 6665, 6825, 6985, 7045 };

struct burst {
    const uint32_t *words;
    size_t n_samp;
    uint64_t ts_us;
    uint16_t center;
    uint8_t block;
};

struct bss {
    uint8_t mac[6];
    uint16_t mhz;
    int8_t rssi;
    uint16_t frames;
};

static struct burst bursts[MAX_BURSTS];
static int n_bursts;
static struct burst jobs[MAX_JOBS];   /* what the decoders work on: a burst or a part of one */
static int n_jobs, next_job, jobs_closed;
static pthread_cond_t more_jobs = PTHREAD_COND_INITIALIZER;
static struct bss table[MAX_BSS];
static int n_bss;
static uint64_t n_frames;
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static unsigned max_chunks = RING_CHUNKS;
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
    if (f->mpdu_len < 28u || (m[0] != 0x80 && m[0] != 0x50)) return; /* beacon, probe response */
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

/* Hand a burst to the decoders, in several overlapping parts when they would otherwise be idle. */
static void add_jobs(const struct burst *b, int parts) {
    size_t len = b->n_samp / (size_t)parts & ~(size_t)255u;
    if (parts > 1 && len < 2u * OVERLAP) { parts = 1; len = b->n_samp; }
    pthread_mutex_lock(&mu);
    for (int i = 0; i < parts && n_jobs < MAX_JOBS; i++) {
        size_t at = (size_t)i * len, n = i == parts - 1 ? b->n_samp - at : len + OVERLAP;
        jobs[n_jobs] = *b;
        jobs[n_jobs].words += at;
        jobs[n_jobs].n_samp = n;
        jobs[n_jobs++].ts_us += at / RATE_MSPS;
    }
    pthread_cond_broadcast(&more_jobs);
    pthread_mutex_unlock(&mu);
}

static void close_jobs(void) {
    pthread_mutex_lock(&mu);
    jobs_closed = 1;
    pthread_cond_broadcast(&more_jobs);
    pthread_mutex_unlock(&mu);
}

static void *decode_worker(void *arg) {
    wc_ofdm_ctx_t *ctx = arg;
    for (;;) {
        pthread_mutex_lock(&mu);
        while (next_job == n_jobs && !jobs_closed) pthread_cond_wait(&more_jobs, &mu);
        const struct burst *b = next_job < n_jobs ? &jobs[next_job++] : NULL;
        pthread_mutex_unlock(&mu);
        if (!b) break;
        float mi, mq;
        double t = now_s();
        dc_mean(b->words, b->n_samp, &mi, &mq);
        wc_ofdm_process_dense14(ctx, b->words, b->n_samp, mi, mq, 0, b->ts_us, b->center,
                                b->center < 5925u ? -95.0f : -97.0f, on_frame, NULL);
        t = now_s() - t;
        pthread_mutex_lock(&mu);
        busy_s[b->block] += t;
        pthread_mutex_unlock(&mu);
    }
    return NULL;
}

/* One block: bursts back to back until `listen_s` of air has been covered since the first sample. */
static int capture_block(int fd, int freq_fd, int block, int parts, double listen_s, uint8_t *pool, size_t pool_bytes,
                         size_t *used, double *tune_s, double *air_s) {
    char num[16];
    double t = now_s();
    int len = snprintf(num, sizeof(num), "%u\n", kBlocks[block]);
    int tries = 0;
    while (pwrite(freq_fd, num, (size_t)len, 0) != len)
        if (errno != EAGAIN || ++tries > 3) { perror("tune"); return -1; }
    *tune_s = now_s() - t;
    *air_s = 0.0;
    double end = now_s() + listen_s;
    while (now_s() < end) {
        if (n_bursts == MAX_BURSTS || *used + (size_t)max_chunks * CHUNK_BYTES > pool_bytes) { fprintf(stderr, "IQ buffer is full\n"); return -1; }
        double left = end - now_s();
        unsigned chunks = (unsigned)ceil(left * RATE_MSPS * 1e6 / 2048.0);
        chunks = chunks > max_chunks ? max_chunks : chunks < 128u ? 128u : (chunks + 1u) & ~1u;
        static unsigned last;
        if (chunks != last && put(PARAM_DIR "wc_burst_chunks", chunks)) return -1;
        last = chunks;
        double t0 = now_s();
        ssize_t got = pread(fd, pool + *used, (size_t)chunks * CHUNK_BYTES, 0);
        if (got < 4096) { perror("iq_burst"); return -1; }
        struct burst *b = &bursts[n_bursts++];
        *b = (struct burst){ (const uint32_t *)(pool + *used), (size_t)got / 4u, (uint64_t)(t0 * 1e6), kBlocks[block], (uint8_t)block };
        *used += (size_t)got;
        add_jobs(b, parts);
        *air_s += (double)b->n_samp / (RATE_MSPS * 1e6);
    }
    return 0;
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
static int save_raw(const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); return -1; }
    int bad = 0;
    for (int i = 0; i < n_bursts && !bad; i++) {
        uint64_t h[2] = { bursts[i].n_samp, bursts[i].ts_us };
        uint32_t c[2] = { bursts[i].center, bursts[i].block };
        bad = fwrite(h, 16, 1, f) != 1 || fwrite(c, 8, 1, f) != 1 || fwrite(bursts[i].words, 4, bursts[i].n_samp, f) != bursts[i].n_samp;
    }
    return (fclose(f) || bad) ? -1 : 0;
}

static int load_raw(const char *path, uint8_t *pool, size_t pool_bytes) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return -1; }
    size_t used = 0;
    uint64_t h[2];
    uint32_t c[2];
    while (n_bursts < MAX_BURSTS && fread(h, 16, 1, f) == 1 && fread(c, 8, 1, f) == 1) {
        if (h[0] > (pool_bytes - used) / 4u || c[1] >= MAX_BLOCKS || fread(pool + used, 4, h[0], f) != h[0]) { fclose(f); return -1; }
        bursts[n_bursts++] = (struct burst){ (const uint32_t *)(pool + used), h[0], h[1], (uint16_t)c[0], (uint8_t)c[1] };
        used += h[0] * 4u;
    }
    fclose(f);
    return 0;
}

int main(int argc, char **argv) {
    const char *save = NULL, *replay = NULL;
    double listen_ms = 108.0;
    int threads = n_cpus(), n_blocks = (int)(sizeof(kBlocks) / sizeof(kBlocks[0]));
    for (int i = 1; i < argc; i++) {
        int more = i + 1 < argc;
        if (!strcmp(argv[i], "--listen-ms") && more) listen_ms = atof(argv[++i]);
        else if (!strcmp(argv[i], "--threads") && more) threads = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--save") && more) save = argv[++i];
        else if (!strcmp(argv[i], "--replay") && more) replay = argv[++i];
        else {
            fprintf(stderr, "usage: %s [--listen-ms MS] [--threads N] [--save FILE | --replay FILE]\n"
                            "Prints one JSON object. It contains BSSIDs: keep it private.\n", argv[0]);
            return 2;
        }
    }
    if (threads < 1 || threads > 16 || listen_ms < 5.0 || listen_ms > 500.0) { fprintf(stderr, "value out of range\n"); return 2; }

    size_t pool_bytes = (size_t)(n_blocks * (listen_ms / 1000.0 + 0.03) * RATE_MSPS * 4e6) + 2u * 8704u * CHUNK_BYTES;
    double t0 = now_s();
    uint8_t *pool = mmap(NULL, pool_bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (pool == MAP_FAILED) { perror("IQ buffer"); return 1; }
    madvise(pool, pool_bytes, MADV_HUGEPAGE);
    for (size_t k = 0; k < pool_bytes; k += 4096) pool[k] = 1; /* no page faults during capture */
    wc_ofdm_ctx_t *ctx[16]; /* one per thread, made here because the first one also builds shared tables */
    for (int i = 0; i < threads; i++) {
        if (!(ctx[i] = wc_ofdm_create(RATE_MSPS))) { fprintf(stderr, "out of memory\n"); return 1; }
        wc_ofdm_beacons_only(ctx[i], 1);
    }
    double alloc_s = now_s() - t0;

    double tune[MAX_BLOCKS] = { 0 }, air[MAX_BLOCKS] = { 0 }, span[MAX_BLOCKS] = { 0 };
    size_t used = 0;
    int fd = -1, freq_fd = -1;
    if (replay) {
        if (load_raw(replay, pool, pool_bytes)) { fprintf(stderr, "cannot replay %s\n", replay); return 1; }
    } else {
        fd = open(SDR_DIR "iq_burst", O_RDONLY);
        freq_fd = open(SDR_DIR "freq", O_WRONLY);
        if (fd < 0 || freq_fd < 0) { fprintf(stderr, "the radio is not in SDR mode (wc-mt7925-mode sdr)\n"); return 1; }
        if (flock(fd, LOCK_EX | LOCK_NB)) { fprintf(stderr, "another reader owns the radio\n"); return 1; }
        struct stat st;
        if (!fstat(fd, &st) && st.st_size > 0) max_chunks = (unsigned)(st.st_size / CHUNK_BYTES) & ~1u;
        if (max_chunks <= 4096u) max_chunks = RING_CHUNKS;
        if (put(PARAM_DIR "wc_burst_mimo", 0) || put(PARAM_DIR "wc_burst_bw", 3)) return 1;
    }

    pthread_t th[16];
    const int early = replay || threads < n_cpus() || n_cpus() < 2 ? threads : n_cpus() - 1; /* decoders during the capture */
    int started = 0;
    double t_scan0 = now_s();
    for (; started < early; started++) {
        if (pthread_create(&th[started], NULL, decode_worker, ctx[started])) { fprintf(stderr, "decoder could not start\n"); return 1; }
        if (!replay && n_cpus() > 1) set_cpus(th[started], 0, n_cpus() - 2);
    }
    if (replay) {
        for (int i = 0; i < n_bursts; i++) add_jobs(&bursts[i], i == n_bursts - 1 ? threads : 1);
    } else {
        capture_priority(1);
        for (int k = 0; k < n_blocks; k++) {
            double t = now_s();
            if (capture_block(fd, freq_fd, k, k == n_blocks - 1 ? threads : 1, listen_ms / 1000.0, pool, pool_bytes, &used, &tune[k], &air[k])) return 1;
            span[k] = now_s() - t;
        }
        capture_priority(0);
        close(freq_fd);
        close(fd);
    }
    double capture_s = now_s() - t_scan0;
    close_jobs();
    for (int i = 0; i < early; i++) set_cpus(th[i], 0, n_cpus() - 1);
    for (; started < threads; started++)
        if (pthread_create(&th[started], NULL, decode_worker, ctx[started])) break;
    for (int i = 0; i < started; i++) pthread_join(th[i], NULL);
    double wall_s = now_s() - t_scan0;

    printf("{\"mode\":\"%s\",\"wall_s\":%.3f,\"capture_s\":%.3f,\"decode_s\":%.3f,\"alloc_s\":%.3f,\"channels\":84,\"bursts\":%d,\"frames\":%llu,\"blocks\":[",
           replay ? "replay" : "sdr", wall_s, capture_s, wall_s - capture_s, alloc_s, n_bursts, (unsigned long long)n_frames);
    for (int k = 0; k < n_blocks; k++)
        printf("%s{\"center\":%u,\"tune_s\":%.4f,\"span_s\":%.4f,\"air_s\":%.4f,\"decode_cpu_s\":%.3f}", k ? "," : "",
               kBlocks[k], tune[k], span[k], air[k], busy_s[k]);
    printf("],\"bssids\":{");
    for (int i = 0; i < n_bss; i++) {
        const uint8_t *m = table[i].mac;
        printf("%s\"%02x:%02x:%02x:%02x:%02x:%02x\":{\"freqs\":[%u],\"n\":%u,\"sig\":%d}", i ? "," : "",
               m[0], m[1], m[2], m[3], m[4], m[5], table[i].mhz, table[i].frames, table[i].rssi);
    }
    printf("}}\n");
    if (save && save_raw(save)) { fprintf(stderr, "could not save %s\n", save); return 1; }
    return 0;
}
