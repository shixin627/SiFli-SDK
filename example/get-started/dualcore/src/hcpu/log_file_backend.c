/**
 ******************************************************************************
 * @file   log_file_backend.c
 * @author Skaiwalk software development team
 * @brief  ulog backend that persists logs to the filesystem under /logs.
 *
 * Behavior:
 *   - Every boot opens a NEW file named by RTC time (log_YYYYMMDD_HHMMSS.log).
 *     Previous files are sealed and never written again. If the device
 *     crashes, the pre-crash file keeps the last messages (periodic fsync
 *     caps the loss at a few seconds of logs).
 *   - When the current file reaches LOG_FILE_MAX_SIZE (256 KB) a new
 *     timestamped file is opened and the old one is sealed mid-boot.
 *   - After every rotation the /logs directory is pruned down to at most
 *     LOG_DIR_MAX_SIZE (1 MB) by deleting the oldest files (by mtime).
 *
 * Thread model (single-producer / single-consumer ring buffer):
 *   - Producer: ulog's output callback (runs under ulog's output lock, may
 *     be called from thread or ISR context when ULOG_USING_ISR_LOG is on).
 *     Only copies bytes into the ring buffer.
 *   - Consumer: a dedicated low-priority thread that drains the ring buffer
 *     into the current file, rotates when full, and fsyncs periodically.
 ******************************************************************************
 */
#include <rtthread.h>
#include <rthw.h>
#include <rtdevice.h>
#include <dfs_file.h>
#include <dfs_posix.h>
#include <unistd.h>
#include <string.h>
#include <stdarg.h>
#include <stdlib.h>
#include <time.h>
#include <sys/stat.h>
#include <ulog.h>
#include <board.h>
#include "mem_section.h"   /* L1_NON_RET_BSS_SECT_* — noinit SRAM for the black box */
#include "communicate_update_image.h"
#include "bloc_filesystem.h"   /* watch -> phone file push (0x52/0x53/0x54) */
#include "watch_global_data.h" /* SkaiWatchSys.connected_to_phone */
#include "skai_trail.h"        /* pre-reboot event trail (TR_* ids) */

extern void rt_assert_set_hook(void (*hook)(const char *ex, const char *func,
                                            rt_size_t line));
extern void rt_hw_exception_install(rt_err_t (*handler)(void *context));

#define LOG_DIR                 "/logs"
#define LOG_FILE_EXT            ".log"
/* A crash log renamed to this has already been handed to the phone; it is
 * kept (not deleted) so it can still be pulled manually, and is reclaimed by
 * the normal prune along with ordinary .log files. */
#define LOG_SENT_EXT            ".sent"

#define LOG_FILE_MAX_SIZE       (256 * 1024)   /* per file cap: 256 KB */
#define LOG_DIR_MAX_SIZE        (1024 * 1024)  /* total folder cap: 1 MB */

#define LOG_RING_BUF_SIZE       8192           /* MUST be power of 2 */
#define LOG_RING_MASK           (LOG_RING_BUF_SIZE - 1)
#define LOG_FLUSH_THRESHOLD     512

#if kReleaseMode
/* Release units run this backend 24/7 on a sealed device, so the flush
 * cadence is a durability/evidence trade-off rather than a dev convenience:
 *   - too fast: the NAND gets hammered for the product's whole service life,
 *     and frequent flash writes can stall XIP -> GUI starves -> WDT reboot,
 *     i.e. the logger becomes a crash cause of its own.
 *   - too slow: a WDT reset loses whatever is still in the ring buffer, and
 *     unlike assert/HardFault there is no hook to rescue it.
 * 500 ms x fsync-every-2 lands physical writes ~1 s apart while capping the
 * WDT-case loss at ~1 s. Idle cycles cost nothing either way — flush_once()
 * returns early when the drain came back empty. */
#define LOG_FLUSH_INTERVAL_MS   500
#define LOG_FSYNC_EVERY_N       2
#else
#define LOG_FLUSH_INTERVAL_MS   100
#define LOG_FSYNC_EVERY_N       1              /* fsync on every non-empty flush */
#endif

#define LOG_FLUSH_STACK         2048
#define LOG_FLUSH_PRIO          28
#define LOG_FLUSH_TIMESLICE     10

#define LOG_PATH_MAX            96
#define LOG_DIR_SCAN_MAX        32             /* max files considered in prune */

static struct ulog_backend log_file_be;

/* ── Silent-reboot black box ───────────────────────────────────────────────
 * ring_buf + its head/tail live in RETAINED PSRAM (.l2_ret_bss_* -> scatter
 * region RW_PSRAM_RET, which is UNINIT: NOT zero-filled by C startup). Two
 * properties matter and only this region has both:
 *   - RETAINED: kept alive across the watch's normal light sleep. The on-chip
 *     .l1_non_ret_* SRAM is powered off in retention to save power, so a ring
 *     placed there is lost the first time the screen sleeps (measured: the
 *     magic word survived a warm reset there but the rest was already gone).
 *   - UNINIT: startup does not zero it, so the bytes survive a WARM reset — a
 *     WDT timeout, an LCPU-triggered reboot, or a plain NVIC reset — even when
 *     no assert/HardFault/WDT hook ran, or a hook ran but its file write lost
 *     the race to the stage-2 hard reset.
 * On the next boot bb_magic/bb_state tell us what happened: if the previous
 * session was still RUNNING (never cleanly ended, never marked handled by a
 * crash hook) the reset was involuntary, so the surviving ring holds the
 * pre-reboot log and we dump it to /logs for the phone. Path-agnostic net under
 * the WDT-only capture; only a cold power-on (PSRAM random -> magic mismatch)
 * is uncovered. */
#define BB_MAGIC            0x5A11B0C5u   /* fixed nonce: "survived a warm reset" */
#define BB_STATE_RUNNING    0x0000A11Eu   /* session live, not cleanly ended */
#define BB_STATE_CLEAN      0x0000C1EAu   /* intentional reboot / crash handled */

/* Event trail record (see skai_trail.h). 16 bytes x 128 = 2 KB in the same
 * retained region as the text ring, so it survives the same warm resets. */
#define TRAIL_MAGIC         0x7A11E5E7u   /* fixed nonce: trail layout is valid */
#define CRASHF_MAGIC        0xC4A5F11Eu   /* fixed nonce: crashf_path is valid */
#define TRAIL_N             128           /* MUST be power of 2 */
typedef struct
{
    rt_uint32_t tick;      /* ulog_get_tick(): the 32 kHz clock behind the "[tick]" in the log text */
    rt_uint8_t  evt;       /* TR_* */
    rt_uint8_t  rsv;
    rt_uint16_t arg;
    char        tag[8];    /* up to 8 chars, NOT necessarily NUL-terminated */
} trail_rec_t;
typedef char trail_rec_size_check[(sizeof(trail_rec_t) == 16) ? 1 : -1];

L2_RET_BSS_SECT_BEGIN(blackbox)
static rt_uint32_t bb_magic L2_RET_BSS_SECT(blackbox);
static rt_uint32_t bb_state L2_RET_BSS_SECT(blackbox);
static char ring_buf[LOG_RING_BUF_SIZE] L2_RET_BSS_SECT(blackbox);
static volatile rt_uint32_t ring_head L2_RET_BSS_SECT(blackbox);   /* producer */
static volatile rt_uint32_t ring_tail L2_RET_BSS_SECT(blackbox);   /* flush thread */
static rt_uint32_t trail_magic L2_RET_BSS_SECT(blackbox);
static volatile rt_uint32_t trail_head L2_RET_BSS_SECT(blackbox);  /* events ever recorded */
static trail_rec_t trail_buf[TRAIL_N] L2_RET_BSS_SECT(blackbox);
/* The file the last assert / HardFault / WDT hook wrote. The next boot pushes
   exactly that file first, without scanning /logs: the scan takes the first
   crash-marked readdir hit, so an older unsent file could win every boot and
   today's crash never went out, and reading every file to find the newest
   trips the 10 s WDT once /logs holds a few hundred files. */
static rt_uint32_t crashf_magic L2_RET_BSS_SECT(blackbox);
static char crashf_path[LOG_PATH_MAX] L2_RET_BSS_SECT(blackbox);
L2_RET_BSS_SECT_END

static volatile rt_uint32_t dropped_bytes;

/* trail_head as it stood right after this boot's TR_BOOT marker, when the
 * previous session ended in a silent reboot. The dump stops here so events the
 * new boot logs while the dump is pending do not leak in. */
static rt_uint32_t trail_dump_end;

/* Record one event. Any thread or ISR; ignored until log_file_backend_init has
 * validated the trail (a cold power-on leaves random PSRAM, so trail_magic
 * does not match yet). */
void skai_trail(uint8_t evt, uint16_t arg, const char *tag)
{
    if (trail_magic != TRAIL_MAGIC)
    {
        return;
    }

    rt_base_t flags = rt_hw_interrupt_disable();
    trail_rec_t *r = &trail_buf[trail_head & (TRAIL_N - 1)];
    int i = 0;

    r->tick = (rt_uint32_t)ulog_get_tick();   /* NOT rt_tick_get(): that one is 1 kHz */
    r->evt = evt;
    r->rsv = 0;
    r->arg = arg;
    if (tag != RT_NULL)
    {
        for (; i < 8 && tag[i] != '\0'; i++)
        {
            r->tag[i] = tag[i];
        }
    }
    for (; i < 8; i++)
    {
        r->tag[i] = '\0';
    }
    trail_head++;
    rt_hw_interrupt_enable(flags);
}

/* One record as a text line, e.g. "[275683302] APP    hid_mous R\n". */
static int trail_format(char *out, size_t n, const trail_rec_t *r)
{
    static const char *const dfu_op[]  = {"?", "start", "abort", "done", "failed"};
    static const char *const file_op[] = {"?", "start", "done", "failed"};
    char tag[9];
    unsigned t = (unsigned)r->tick;
    unsigned a = r->arg;
    unsigned op;

    memcpy(tag, r->tag, 8);
    tag[8] = '\0';

    switch (r->evt)
    {
    case TR_BOOT:
        return rt_snprintf(out, n, "[%u] BOOT   %s\n", t,
                           a ? "previous session ended in a silent reboot" : "normal boot");
    case TR_APP:
        return rt_snprintf(out, n, "[%u] APP    %s %c\n", t, tag, (char)a);
    case TR_GESTURE:
        return rt_snprintf(out, n, "[%u] GESTURE %s (0x%x)\n", t, tag, a);
    case TR_BLE:
        if (a & 0xff)
        {
            return rt_snprintf(out, n, "[%u] BLE    up\n", t);
        }
        return rt_snprintf(out, n, "[%u] BLE    down reason=0x%02x\n", t, a >> 8);
    case TR_SCREEN:
        return rt_snprintf(out, n, "[%u] SCREEN %s\n", t, a ? "on" : "off");
    case TR_DFU:
        op = a & 0xff;
        return rt_snprintf(out, n, "[%u] DFU    id=%u %s\n", t, a >> 8, dfu_op[op < 5 ? op : 0]);
    case TR_FILE:
        op = a & 0xff;
        return rt_snprintf(out, n, "[%u] FILE   %s %s\n", t, tag, file_op[op < 4 ? op : 0]);
    case TR_HOME:
    {
        static const char *const flag[] = {"inst", "msg", "cc", "mouse", "ai", "speech", "dev", "hosted"};
        size_t l;

        rt_snprintf(out, n, "[%u] HOME   %s", t, (a & 1) ? "face" : "left-face");
        l = strlen(out);
        for (unsigned b = 0; b < 8; b++)
        {
            if (a & (2u << b))
            {
                rt_snprintf(out + l, n - l, " %s", flag[b]);
                l = strlen(out);
            }
        }
        if (l + 1 < n)
        {
            out[l++] = '\n';
            out[l] = '\0';
        }
        return (int)l;
    }
    case TR_GSCORE:
    {
        static const char *const verdict[] = {"release", "tap", "unknown"};
        unsigned label = a >> 8;
        return rt_snprintf(out, n, "[%u] GSCORE %s rel%02u %s\n", t, tag, a & 0xff,
                           verdict[label < 3 ? label : 2]);
    }
    case TR_INST:
        return rt_snprintf(out, n, "[%u] INST   op=%u\n", t, a);
    case TR_MOTOR:
        return rt_snprintf(out, n, "[%u] MOTOR  duty=%u\n", t, a);
    default:
        return rt_snprintf(out, n, "[%u] ?%u arg=0x%x %s\n", t, (unsigned)r->evt, a, tag);
    }
}

/* Append the trail (oldest first) to `fd`: at most the TRAIL_N newest events
 * that are still intact and were recorded before `end`. Flush thread only (the
 * buffers are static, not on its small stack). */
static void trail_write_fd(int fd, rt_uint32_t end)
{
    static char blk[384];
    static char line[128];
    static const char hdr[] =
        "\n=== EVENT TRAIL (oldest first; [tick] is the same clock as the log above) ===\n";
    rt_uint32_t head_now = trail_head;
    rt_uint32_t start = (end > TRAIL_N) ? (end - TRAIL_N) : 0;
    rt_uint32_t oldest_intact = (head_now > TRAIL_N) ? (head_now - TRAIL_N) : 0;
    int used = 0;

    if (start < oldest_intact)
    {
        start = oldest_intact;   /* the new boot has already wrapped over the oldest few */
    }
    write(fd, hdr, sizeof(hdr) - 1);
    for (rt_uint32_t i = start; i != end && (rt_int32_t)(end - i) > 0; i++)
    {
        trail_rec_t r = trail_buf[i & (TRAIL_N - 1)];
        int l = trail_format(line, sizeof(line), &r);

        if (l <= 0)
        {
            continue;
        }
        if (l > (int)sizeof(line) - 1)
        {
            l = (int)sizeof(line) - 1;
        }
        if (used + l > (int)sizeof(blk))
        {
            write(fd, blk, used);
            used = 0;
        }
        memcpy(blk + used, line, (size_t)l);
        used += l;
    }
    if (used > 0)
    {
        write(fd, blk, used);
    }
}

static rt_sem_t flush_sem;
static rt_thread_t flush_tid;
static int current_fd = -1;
static rt_uint32_t current_file_size;
static char current_file_path[LOG_PATH_MAX];
static volatile int backend_ready;
static volatile int in_emergency_flush;

/* Silent-reboot deferred dump handoff (plain SRAM; set at boot, consumed by the
 * flush thread once the NAND write path is up at runtime). */
static int bb_dump_pending;

static void build_log_filename(char *out, size_t out_sz, int seq)
{
    time_t now = 0;
    time(&now);
    struct tm *tmi = localtime(&now);

    int year = (tmi != NULL) ? tmi->tm_year + 1900 : 0;

    if (tmi != NULL && year >= 2020)
    {
        if (seq == 0)
        {
            rt_snprintf(out, out_sz,
                        "%s/log_%04d%02d%02d_%02d%02d%02d" LOG_FILE_EXT,
                        LOG_DIR, year, tmi->tm_mon + 1, tmi->tm_mday,
                        tmi->tm_hour, tmi->tm_min, tmi->tm_sec);
        }
        else
        {
            rt_snprintf(out, out_sz,
                        "%s/log_%04d%02d%02d_%02d%02d%02d_%02d" LOG_FILE_EXT,
                        LOG_DIR, year, tmi->tm_mon + 1, tmi->tm_mday,
                        tmi->tm_hour, tmi->tm_min, tmi->tm_sec, seq);
        }
    }
    else
    {
        /* RTC not set yet: fall back to monotonic tick so names stay unique */
        rt_snprintf(out, out_sz, "%s/log_boot_%010u_%02d" LOG_FILE_EXT,
                    LOG_DIR, (unsigned)rt_tick_get(), seq);
    }
}

/* Scan /logs, delete oldest .log files (by mtime) until total bytes
 * are <= LOG_DIR_MAX_SIZE. Never deletes the file at `keep_path`. */
static void prune_log_dir(const char *keep_path)
{
    struct entry_info
    {
        char name[64];
        time_t mtime;
        off_t size;
    };
    /* Static, not on-stack: LOG_DIR_SCAN_MAX entries (~80 B each) is ~2.5 KB,
       which overflows the flush thread's LOG_FLUSH_STACK (2048 B) when a
       rotation triggers a prune. Pruning only runs on the flush thread (and
       rare shell rotate), so a single shared buffer is safe. */
    static struct entry_info entries[LOG_DIR_SCAN_MAX];
    int count = 0;

    DIR *dir = opendir(LOG_DIR);
    if (dir == NULL)
    {
        return;
    }

    struct dirent *de;
    while ((de = readdir(dir)) != NULL && count < LOG_DIR_SCAN_MAX)
    {
        const char *ext = strrchr(de->d_name, '.');
        /* .sent files count too — they are pushed crash logs kept for manual
         * retrieval, and would otherwise sit outside the folder cap forever. */
        if (ext == NULL || (strcmp(ext, LOG_FILE_EXT) != 0 &&
                            strcmp(ext, LOG_SENT_EXT) != 0))
        {
            continue;
        }
        char full[LOG_PATH_MAX];
        rt_snprintf(full, sizeof(full), "%s/%s", LOG_DIR, de->d_name);
        struct stat st;
        if (stat(full, &st) != 0)
        {
            continue;
        }
        rt_strncpy(entries[count].name, de->d_name,
                   sizeof(entries[count].name) - 1);
        entries[count].name[sizeof(entries[count].name) - 1] = '\0';
        entries[count].mtime = st.st_mtime;
        entries[count].size = st.st_size;
        count++;
    }
    closedir(dir);

    off_t total = 0;
    for (int i = 0; i < count; i++)
    {
        total += entries[i].size;
    }

    while (total > (off_t)LOG_DIR_MAX_SIZE && count > 0)
    {
        /* find oldest by mtime */
        int oldest = 0;
        for (int i = 1; i < count; i++)
        {
            if (entries[i].mtime < entries[oldest].mtime)
            {
                oldest = i;
            }
        }

        char path[LOG_PATH_MAX];
        rt_snprintf(path, sizeof(path), "%s/%s", LOG_DIR, entries[oldest].name);

        if (keep_path != NULL && strcmp(path, keep_path) == 0)
        {
            /* Cannot delete the currently-open file. Remove from list and
             * continue pruning others. */
            entries[oldest] = entries[count - 1];
            count--;
            continue;
        }

        if (unlink(path) == 0)
        {
            total -= entries[oldest].size;
            rt_kprintf("[log_file_be] pruned %s (%u bytes)\n", path,
                       (unsigned)entries[oldest].size);
        }
        entries[oldest] = entries[count - 1];
        count--;
    }
}

/* Close current fd, open a new timestamped file, prune folder. */
static int open_new_log_file(void)
{
    if (current_fd >= 0)
    {
        fsync(current_fd);
        close(current_fd);
        current_fd = -1;
    }

    char path[LOG_PATH_MAX];
    int fd = -1;
    for (int seq = 0; seq < 100; seq++)
    {
        build_log_filename(path, sizeof(path), seq);
        fd = open(path, O_WRONLY | O_CREAT | O_EXCL, 0666);
        if (fd >= 0)
        {
            break;
        }
    }
    if (fd < 0)
    {
        rt_kprintf("[log_file_be] open new log file failed\n");
        return -RT_ERROR;
    }

    rt_strncpy(current_file_path, path, sizeof(current_file_path) - 1);
    current_file_path[sizeof(current_file_path) - 1] = '\0';
    current_fd = fd;
    current_file_size = 0;

    prune_log_dir(current_file_path);

    rt_kprintf("[log_file_be] opened %s\n", current_file_path);
    return RT_EOK;
}

/* Drain the ring buffer into current_fd. Returns number of bytes written.
 * Callable from the flush thread (normal case) or an assert / exception
 * context (emergency case) — in the latter interrupts are already disabled
 * by the caller. The rotation path is skipped in emergency so we don't
 * touch the file system more than necessary right before reset. */
static rt_uint32_t drain_ring_to_fd(int allow_rotate)
{
    rt_uint32_t total_written = 0;
    if (current_fd < 0)
    {
        return 0;
    }

    for (;;)
    {
        rt_base_t flags = rt_hw_interrupt_disable();
        rt_uint32_t h = ring_head;
        rt_uint32_t t = ring_tail;
        rt_hw_interrupt_enable(flags);

        rt_uint32_t used = h - t;
        if (used == 0)
        {
            break;
        }

        rt_uint32_t t_idx = t & LOG_RING_MASK;
        rt_uint32_t contig = LOG_RING_BUF_SIZE - t_idx;
        rt_uint32_t chunk = used < contig ? used : contig;

        int w = write(current_fd, &ring_buf[t_idx], chunk);
        if (w <= 0)
        {
            ring_tail = t + chunk;
            break;
        }
        ring_tail = t + (rt_uint32_t)w;
        current_file_size += (rt_uint32_t)w;
        total_written += (rt_uint32_t)w;

        if (allow_rotate && current_file_size >= LOG_FILE_MAX_SIZE)
        {
            open_new_log_file();
            if (current_fd < 0)
            {
                break;
            }
        }
    }

    rt_uint32_t dropped = dropped_bytes;
    if (dropped > 0 && current_fd >= 0)
    {
        char msg[64];
        int n = rt_snprintf(msg, sizeof(msg),
                            "[log_file_be] dropped %u bytes\n",
                            (unsigned)dropped);
        if (n > 0)
        {
            int w = write(current_fd, msg, n);
            if (w > 0)
            {
                current_file_size += (rt_uint32_t)w;
                total_written += (rt_uint32_t)w;
            }
        }
        rt_base_t flags = rt_hw_interrupt_disable();
        dropped_bytes -= dropped;
        rt_hw_interrupt_enable(flags);
    }

    return total_written;
}

static void flush_once(int *fsync_ctr)
{
    rt_uint32_t wrote = drain_ring_to_fd(1 /* allow rotate */);
    if (wrote == 0)
    {
        /* Nothing to persist this cycle — skip fsync to avoid needless
         * NAND churn when the system is idle. */
        return;
    }
    if (++(*fsync_ctr) >= LOG_FSYNC_EVERY_N)
    {
        *fsync_ctr = 0;
        if (current_fd >= 0)
        {
            fsync(current_fd);
        }
    }
}

/* Best-effort synchronous flush for use from rt_assert_handler / HardFault /
 * shell. Interrupts may already be disabled by the caller; DFS / NAND
 * drivers that rely on IRQ may hang here, but that is no worse than not
 * attempting — WDT will reset the device and the most recent periodic
 * fsync (at most LOG_FLUSH_INTERVAL_MS old) is already on disk. */
static void log_file_emergency_flush(void)
{
    if (!backend_ready || current_fd < 0)
    {
        return;
    }
    if (in_emergency_flush)
    {
        return;
    }
    in_emergency_flush = 1;
    drain_ring_to_fd(0 /* no rotation during emergency */);
    fsync(current_fd);
    in_emergency_flush = 0;
}

/* Crash-log auto-push state, consumed by the flush thread below and defined
 * in full further down (next to the /logs scanning helpers). */
static char pending_crash_path[LOG_PATH_MAX];
static int pending_is_last_crash;   /* pending came from crashf_path (see set_enabled) */
static rt_tick_t crash_push_due_tick;
static void push_pending_crash_log(void);

/* Live crash-evidence push (no reboot needed). The FreeType double-free guard
 * (ft_sfree in app_mem.c) survives the fault instead of asserting, so the
 * boot-time crash scan never fires for it — the evidence would just sit on the
 * watch. ft_sfree calls log_file_report_crash_evidence() to raise this flag;
 * the flush thread then seals the current /logs file (which already holds the
 * [FT-DBLFREE] line) and pushes it to the phone. Latched to fire at most once
 * per boot so a burst of double-frees in one whole-clean doesn't push a storm. */
static volatile int crash_evidence_pending;
static int crash_evidence_handled;
static void push_ft_evidence_now(void);

/* Black-box recorder mode: the ulog backend IS registered so the continuous
 * log stream flows into the RAM ring (circular, overwrite-oldest), but the
 * flush thread does NOT drain it to NAND periodically — zero flash writes in
 * normal operation. The ring (the last LOG_RING_BUF_SIZE bytes of log = the
 * lead-up context) is written to /logs only at crash time by the assert /
 * HardFault hooks, then auto-pushed. This gives pre-crash context for
 * autonomous field crashes without the write load that starved the GUI into
 * the 2026-07-27 mailbox crash-loop. Set before set_enabled(1) in release.
 * Declared here (before flush_thread_entry / ring_write) so those earlier
 * users see it. */
static int blackbox_mode;

static void dump_survived_ring(rt_uint32_t tail, rt_uint32_t head);   /* defined below */

static void flush_thread_entry(void *param)
{
    (void)param;
    int fsync_ctr = 0;
    rt_tick_t interval = rt_tick_from_millisecond(LOG_FLUSH_INTERVAL_MS);

    while (1)
    {
        /* When the backend is disabled, block indefinitely with no periodic
         * wakeups. The producer naturally releases flush_sem once logs start
         * flowing again after re-enable. */
        if (!backend_ready)
        {
            rt_sem_take(flush_sem, RT_WAITING_FOREVER);
            continue;
        }

        rt_sem_take(flush_sem, interval);

        if (!backend_ready)
        {
            continue;
        }

        /* Silent-reboot black box: the previous session ended in an involuntary
         * reset and its pre-reboot log survived in the PSRAM ring. Now that we
         * run at runtime (NAND writes work — unlike INIT_APP_EXPORT), dump the
         * current ring (the last 8 KB of log) to /logs so the boot-time crash
         * scan pushes it. One shot; clearing the flag stops it repeating.
         * Snapshot the ring bounds with IRQs off so the producer can't tear. */
        if (bb_dump_pending)
        {
            rt_base_t f = rt_hw_interrupt_disable();
            rt_uint32_t dt = ring_tail, dh = ring_head;
            rt_hw_interrupt_enable(f);
            dump_survived_ring(dt, dh);
            bb_dump_pending = 0;
        }

        /* Black-box mode keeps the log in the RAM ring only — no periodic NAND
         * drain (that continuous write load starved the GUI into the 2026-07-27
         * mailbox crash-loop). The ring is dumped to /logs only at crash time
         * (log_file_assert_hook / _exception_hook -> emergency_flush). */
        if (!blackbox_mode)
        {
            flush_once(&fsync_ctr);
        }

        /* A crash log inherited from the previous boot waits here until BLE
         * has had time to reconnect — pushing it at boot just fails. The path
         * stays set while the phone is away or a transfer fails; it is cleared
         * once a push is handed to BLE (see crash_push_done()). */
        if (pending_crash_path[0] != '\0' &&
            rt_tick_get() >= crash_push_due_tick)
        {
            push_pending_crash_log();
        }

        /* A live FreeType double-free was caught this session. Seal + push the
         * current file now — but only once a boot-inherited push (if any) has
         * cleared, so we don't clobber pending_crash_path mid-transfer. */
        if (crash_evidence_pending && !crash_evidence_handled &&
            pending_crash_path[0] == '\0')
        {
            crash_evidence_handled = 1;
            crash_evidence_pending = 0;
            push_ft_evidence_now();
        }
    }
}

/* Copy `len` bytes into the ring buffer. Returns bytes used after the copy,
 * or 0 if the payload did not fit (counted into dropped_bytes instead).
 * Shared by the ulog backend callback and the crash-report writer. */
static rt_uint32_t ring_write(const char *log, size_t len)
{
    rt_base_t flags = rt_hw_interrupt_disable();

    rt_uint32_t h = ring_head;
    rt_uint32_t t = ring_tail;
    rt_uint32_t used = h - t;
    rt_uint32_t avail = LOG_RING_BUF_SIZE - used;

    if (len > avail)
    {
        if (!blackbox_mode)
        {
            dropped_bytes += (rt_uint32_t)len;
            rt_hw_interrupt_enable(flags);
            return 0;
        }
        /* Black-box recorder: never drop — keep the MOST RECENT bytes by
         * overwriting the oldest. A single chunk larger than the whole ring
         * keeps only its tail. The buffer therefore always holds the last
         * LOG_RING_BUF_SIZE bytes of log, ready to dump at crash time. */
        if (len > LOG_RING_BUF_SIZE)
        {
            log += (len - LOG_RING_BUF_SIZE);
            len = LOG_RING_BUF_SIZE;
        }
        ring_tail = t + (len - avail);   /* drop oldest to make exactly room */
        t = ring_tail;
        used = h - t;
    }

    rt_uint32_t h_idx = h & LOG_RING_MASK;
    rt_uint32_t first = LOG_RING_BUF_SIZE - h_idx;
    if (len <= first)
    {
        rt_memcpy(&ring_buf[h_idx], log, len);
    }
    else
    {
        rt_memcpy(&ring_buf[h_idx], log, first);
        rt_memcpy(&ring_buf[0], log + first, len - first);
    }
    ring_head = h + (rt_uint32_t)len;
    used += (rt_uint32_t)len;

    rt_hw_interrupt_enable(flags);
    return used;
}

static void log_file_output(struct ulog_backend *backend, rt_uint32_t level,
                            const char *tag, rt_bool_t is_raw, const char *log,
                            size_t len)
{
    (void)backend;
    (void)level;
    (void)is_raw;

    if (!backend_ready || len == 0 || log == NULL)
    {
        return;
    }

    /* Drop chatty BLE stack event logs (e.g. "sibles KE_EVT2: ...") —
     * they fire on every BLE packet and would otherwise fill the file
     * with transport-layer noise during BLE-heavy operations. Console
     * output is unaffected. */
    if (tag != NULL && rt_strncmp(tag, "sibles", 6) == 0)
    {
        return;
    }

    rt_uint32_t used = ring_write(log, len);

    if (used >= LOG_FLUSH_THRESHOLD && flush_sem != RT_NULL)
    {
        rt_sem_release(flush_sem);
    }
}

static void log_file_flush_cb(struct ulog_backend *backend)
{
    (void)backend;
    /* ulog_flush() is called from rt_assert_handler with interrupts disabled
     * and the scheduler frozen, so the periodic flush thread cannot run.
     * Do a best-effort synchronous drain here so asserts land on disk. */
    log_file_emergency_flush();
    if (flush_sem != RT_NULL)
    {
        rt_sem_release(flush_sem);
    }
}

/* ARM v8-M architectural exception stack frame. The SDK hands the exception
 * hook `&exception_info->stack_frame.exception_stack_frame`; the layout is
 * fixed by hardware, so mirror it here rather than reaching into cpuport.c's
 * private struct definitions. */
struct crash_exc_frame
{
    rt_uint32_t r0, r1, r2, r3, r12, lr, pc, psr;
};

#define CRASH_LINE_MAX 128

/* Write one formatted line straight into the ring buffer, bypassing ulog.
 * The SDK dumps the crash context with rt_kprintf, which reaches the console
 * only — on a sealed unit there is no console, so the registers would be lost
 * entirely. Called with interrupts already disabled by the fault path. */
static void crash_printf(const char *fmt, ...)
{
    /* static, not on-stack: the faulting thread's stack may be nearly
     * exhausted (stack overflow is itself a common crash cause). Only ever
     * reached from assert / exception context, which fires once. */
    static char line[CRASH_LINE_MAX];
    va_list args;

    va_start(args, fmt);
    rt_int32_t n = rt_vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);

    if (n <= 0)
    {
        return;
    }
    if (n > (rt_int32_t)sizeof(line) - 1)
    {
        n = (rt_int32_t)sizeof(line) - 1;   /* truncated */
    }
    ring_write(line, (size_t)n);
}

/* Crash-time lead-up: drain what the ring holds, then the event trail, so the
 * file reads "log -> what happened -> crash block". Must run BEFORE the crash
 * block is printed: the boot-time scan only finds "=== CRASH:" in the last
 * CRASH_TAIL_SCAN bytes, and a trail written after it would push it out. Fault
 * context (IRQ / scheduler frozen): trail_write_fd uses static buffers only. */
static void crash_flush_lead_up(void)
{
    log_file_emergency_flush();
    if (backend_ready && current_fd >= 0)
    {
        trail_write_fd(current_fd, trail_head);
        memcpy(crashf_path, current_file_path, sizeof(crashf_path));
        crashf_path[sizeof(crashf_path) - 1] = '\0';
        crashf_magic = CRASHF_MAGIC;
    }
}

/* Tail shared by both crash kinds: who was running and how much heap was
 * left. Heap exhaustion shows up as an allocation-failure assert somewhere
 * unrelated, so the numbers matter more than they look. */
static void crash_report_tail(void)
{
    rt_thread_t self = rt_thread_self();
    rt_uint32_t total = 0, used = 0, max_used = 0;

    crash_printf("thread : %s\n", (self != RT_NULL) ? self->name : "(none)");
    rt_memory_info(&total, &used, &max_used);
    crash_printf("heap   : total=%u used=%u max=%u\n",
                 (unsigned)total, (unsigned)used, (unsigned)max_used);
    crash_printf("=== CRASH END ===\n");
}

static rt_err_t log_file_exception_hook(void *context)
{
    const struct crash_exc_frame *f = (const struct crash_exc_frame *)context;

    /* This HardFault is captured into the current file below (registers +
     * emergency_flush drains the ring with it), so mark the session cleanly
     * handled: the boot-time silent-reboot net must not also dump the ring. */
    bb_state = BB_STATE_CLEAN;
    crash_flush_lead_up();

    if (f != RT_NULL)
    {
        crash_printf("\n=== CRASH: HARDFAULT ===\n");
        crash_printf("pc=%08x lr=%08x psr=%08x\n", f->pc, f->lr, f->psr);
        crash_printf("r0=%08x r1=%08x r2=%08x r3=%08x r12=%08x\n",
                     f->r0, f->r1, f->r2, f->r3, f->r12);
        crash_printf("cfsr=%08x hfsr=%08x mmfar=%08x bfar=%08x\n",
                     (unsigned)SCB->CFSR, (unsigned)SCB->HFSR,
                     (unsigned)SCB->MMFAR, (unsigned)SCB->BFAR);
        crash_report_tail();
    }

    log_file_emergency_flush();

    /* MUST NOT return RT_EOK. The SDK's handle_exception() bails out the
     * moment the hook reports RT_EOK (cortex-m33/cpuport.c), skipping the
     * whole register / thread / fault-status dump that follows — which
     * silently blinds the UART console too, not just this backend. */
    return -RT_ERROR;
}

static void log_file_assert_hook(const char *ex, const char *func,
                                 rt_size_t line)
{
    bb_state = BB_STATE_CLEAN;   /* captured here; keep the silent-reboot net quiet */
    crash_flush_lead_up();
    crash_printf("\n=== CRASH: ASSERT ===\n");
    if (func != RT_NULL)
    {
        crash_printf("at     : %s:%d (%s)\n", func, (int)line,
                     (ex != RT_NULL) ? ex : "?");
    }
    else
    {
        /* ASSERT_OPTIMIZE_1 builds pass the return address in `line` and
         * no function name — resolve the address against the .axf/.map. */
        crash_printf("at     : addr 0x%08x\n", (unsigned)line);
    }
    crash_report_tail();

    log_file_emergency_flush();
}

/* ---- crash log auto-push -------------------------------------------------
 * A crash the user hits in the field is only worth recording if it comes
 * back to us — a sealed unit has no console and no developer app. On boot we
 * look for a previous session's log whose tail carries a crash marker and
 * hand it to the phone over the existing file-sync path (0x52/0x53/0x54).
 *
 * The file is renamed to .sent *before* the push, not after: sync_file()
 * only queues the transfer, so renaming afterwards would pull the file out
 * from under the transfer thread. The rename is also what stops the next
 * boot from pushing the same crash again. */
#define CRASH_MARKER            "=== CRASH:"
#define CRASH_TAIL_SCAN         512      /* marker is always at end of file */
#define CRASH_PUSH_DELAY_MS     60000    /* give BLE time to reconnect */
#define CRASH_PUSH_RETRY_MS     30000    /* phone not connected / transfer failed: look again */
#define CRASH_PUSH_MAX_TRIES    10       /* failed transfers per boot; then it stays .log for the next boot's scan */

/* Read the tail of `path` and report whether an assert / HardFault marker is
 * in it. Only the last CRASH_TAIL_SCAN bytes are read — the device reset
 * immediately after the hooks wrote it, so it can only be at the very end. */
static int log_tail_has_crash_marker(const char *path)
{
    /* static: called from the flush thread, whose stack is only 2 KB. */
    static char tail[CRASH_TAIL_SCAN + 1];
    struct stat st;

    if (stat(path, &st) != 0 || st.st_size <= 0)
    {
        return 0;
    }

    int fd = open(path, O_RDONLY);
    if (fd < 0)
    {
        return 0;
    }

    off_t from = (st.st_size > CRASH_TAIL_SCAN)
                 ? (st.st_size - CRASH_TAIL_SCAN) : 0;
    lseek(fd, from, SEEK_SET);
    int n = read(fd, tail, CRASH_TAIL_SCAN);
    close(fd);

    if (n <= 0)
    {
        return 0;
    }
    tail[n] = '\0';
    return (strstr(tail, CRASH_MARKER) != NULL) ? 1 : 0;
}

/* Scan /logs for a sealed file that ended in a crash. `keep_path` is the file
 * this boot just opened and is never a candidate. */
static void find_crashed_log(const char *keep_path)
{
    DIR *dir = opendir(LOG_DIR);
    if (dir == NULL)
    {
        return;
    }

    struct dirent *de;
    while ((de = readdir(dir)) != NULL)
    {
        const char *ext = strrchr(de->d_name, '.');
        if (ext == NULL || strcmp(ext, LOG_FILE_EXT) != 0)
        {
            continue;   /* already-pushed files carry LOG_SENT_EXT */
        }

        char full[LOG_PATH_MAX];
        rt_snprintf(full, sizeof(full), "%s/%s", LOG_DIR, de->d_name);
        if (keep_path != NULL && strcmp(full, keep_path) == 0)
        {
            continue;
        }
        if (!log_tail_has_crash_marker(full))
        {
            continue;
        }

        rt_strncpy(pending_crash_path, full, sizeof(pending_crash_path) - 1);
        pending_crash_path[sizeof(pending_crash_path) - 1] = '\0';
        rt_kprintf("[log_file_be] crash log found: %s\n", pending_crash_path);
        break;
    }
    closedir(dir);
}

static char crash_retry_path[LOG_PATH_MAX];   /* .log name to restore if a push fails */
static int crash_push_tries;

/* Queue `path` for push_pending_crash_log() after the retry delay. The due tick
 * goes first: the flush thread polls pending_crash_path[0]. */
static void crash_push_rearm(const char *path)
{
    crash_push_due_tick = rt_tick_get() + rt_tick_from_millisecond(CRASH_PUSH_RETRY_MS);
    rt_strncpy(pending_crash_path, path, sizeof(pending_crash_path) - 1);
    pending_crash_path[sizeof(pending_crash_path) - 1] = '\0';
}

/* Runs on the file-system thread after the transfer. ok = BLE accepted every
 * frame (the phone sends no ack). A failed push goes back to its .log name, so
 * it is retried here after a delay and, once CRASH_PUSH_MAX_TRIES is used up,
 * by the next boot's crash scan -- instead of sitting as .sent forever. */
static void crash_push_done(const char *sent_path, int ok)
{
    if (ok)
    {
        crash_push_tries = 0;
        return;
    }
    if (rename(sent_path, crash_retry_path) != 0)
    {
        return;   /* can't restore it: leave it as .sent */
    }
    rt_kprintf("[log_file_be] crash log push failed, kept %s\n", crash_retry_path);
    if (++crash_push_tries < CRASH_PUSH_MAX_TRIES)
    {
        crash_push_rearm(crash_retry_path);
    }
}

static void push_pending_crash_log(void)
{
    char sent[LOG_PATH_MAX];
    char *ext = strrchr(pending_crash_path, '.');

    /* No phone to receive it: keep the .log name and look again later. */
    if (!SkaiWatchSys.connected_to_phone)
    {
        crash_push_due_tick = rt_tick_get() + rt_tick_from_millisecond(CRASH_PUSH_RETRY_MS);
        rt_kprintf("[log_file_be] phone not connected, %s waits\n", pending_crash_path);
        return;
    }

    if (ext != NULL)
    {
        int stem = (int)(ext - pending_crash_path);
        rt_snprintf(sent, sizeof(sent), "%.*s" LOG_SENT_EXT, stem,
                    pending_crash_path);
    }
    else
    {
        rt_snprintf(sent, sizeof(sent), "%s" LOG_SENT_EXT, pending_crash_path);
    }

    if (rename(pending_crash_path, sent) != 0)
    {
        /* Can't mark it — skip rather than risk pushing it on every boot. */
        rt_kprintf("[log_file_be] rename %s failed, skip push\n",
                   pending_crash_path);
        pending_crash_path[0] = '\0';
        return;
    }

    /* delete_after_sync = false on purpose: bloc_filesystem deletes the file
     * whether or not the transfer succeeded, which would throw the only copy
     * of the evidence away whenever BLE happened to be down. The .sent file
     * stays for manual retrieval and is reclaimed by the normal prune. */
    rt_strncpy(crash_retry_path, pending_crash_path, sizeof(crash_retry_path) - 1);
    crash_retry_path[sizeof(crash_retry_path) - 1] = '\0';
    pending_crash_path[0] = '\0';   /* before the post: crash_push_done() may re-arm it */

    rt_kprintf("[log_file_be] pushing crash log %s\n", sent);
    if (bloc_file_system.sync_file_notify == NULL ||
        bloc_file_system.sync_file_notify(sent, false, crash_push_done) != RT_EOK)
    {
        crash_push_done(sent, 0);   /* not queued: put the .log name back */
    }
}

/* Seal the CURRENT log file (it already contains the [FT-DBLFREE] line the FT
 * guard printed) and push it to the phone, then resume logging into a fresh
 * file. Runs on the flush thread. Order matters: close + hand the sealed path
 * to push_pending_crash_log (which renames it to .sent and syncs) BEFORE
 * opening the new file, so the subsequent prune can't target it (the .sent
 * copy is the newest by mtime and is skipped anyway). */
static void push_ft_evidence_now(void)
{
    if (current_fd < 0)
    {
        return;
    }
    drain_ring_to_fd(0);
    trail_write_fd(current_fd, trail_head);   /* what led up to it, not only W/E text */
    fsync(current_fd);
    close(current_fd);
    current_fd = -1;

    rt_strncpy(pending_crash_path, current_file_path,
               sizeof(pending_crash_path) - 1);
    pending_crash_path[sizeof(pending_crash_path) - 1] = '\0';

    push_pending_crash_log();   /* rename -> .sent + sync now */
    open_new_log_file();        /* keep logging after the evidence is sealed */
}

/* Raise the live-evidence flag and wake the flush thread. Safe from any
 * context: it only sets a flag and releases a semaphore (no file / BLE I/O
 * here — that all happens on the flush thread). Called by ft_sfree's
 * double-free guard via a weak symbol, so builds without this backend get a
 * no-op instead of a link error. */
void log_file_report_crash_evidence(void)
{
    crash_evidence_pending = 1;
    if (flush_sem != RT_NULL)
    {
        rt_sem_release(flush_sem);
    }
}

/* Render diagnostics (app_clock_earth_digita.c digit dump): text goes into the
 * RAM ring exactly like a crash report, then the live-evidence push is re-armed
 * (crash_evidence_handled normally latches it to once per boot) so every dump
 * reaches the phone. Call only from the GUI thread: the line buffer is static. */
void log_file_diag_printf(const char *fmt, ...)
{
    static char line[CRASH_LINE_MAX];
    va_list args;

    va_start(args, fmt);
    rt_int32_t n = rt_vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);

    if (n > 0)
    {
        ring_write(line, (size_t)(n > (rt_int32_t)sizeof(line) - 1 ? sizeof(line) - 1 : n));
    }
}

void log_file_diag_push(void)
{
    crash_evidence_handled = 0;
    log_file_report_crash_evidence();
}

/* Gesture field report (gesture_recognition_task.c): the user kept tapping and
 * the model kept answering "unknown". A worn release watch has no UART, so the
 * GSCORE / INST / MOTOR / FILE trail is how we see what was going on. Any
 * thread: ring_write is IRQ-safe and the push itself runs on the flush thread. */
void log_file_push_gesture_miss(void)
{
    static const char hdr[] =
        "\n=== GESTURE: 3 tap windows in a row came back unrecognised ===\n";
    ring_write(hdr, sizeof(hdr) - 1);
    log_file_diag_push();
}

/* Called from the HCPU WDT1 timeout handler (main.c: wdt_store_exception_
 * information) just before drv_reboot(), when a thread has monopolised the CPU
 * past the watchdog deadline. This is the SILENT reboot class: no RT_ASSERT and
 * no HardFault fires, so neither crash hook runs and — until now — nothing was
 * captured (the handler's own rt_kprintf reaches the UART console only, which a
 * sealed field unit cannot return). `detail` carries the culprit the handler
 * already identified (spinning thread, stack high-water / overflow flag, stacked
 * PC/LR). We write it into the current /logs file behind the same "=== CRASH:"
 * marker the assert/HardFault hooks use, and emergency_flush drains the RAM ring
 * with it — so the file also holds the pre-hang log lead-up. The boot-time
 * find_crashed_log + push path then delivers it to the phone, no new plumbing.
 *
 * Runs in WDT-IRQ context: crash_printf uses a static line buffer (no heap) and
 * emergency_flush is reentry-guarded and no-ops when no file is open (dev builds
 * with the logger off), so it is safe to call unconditionally. Only stage-1 WDT
 * timeouts that let this IRQ run are caught; a hang hard enough to force the
 * stage-2 reset before the IRQ dispatches still escapes (would need RAM-ring
 * survival across the reset — deferred until evidence shows it is needed). */
void log_file_report_wdt(const char *detail)
{
    crash_flush_lead_up();
    crash_printf("\n=== CRASH: WATCHDOG ===\n");
    if (detail != RT_NULL)
    {
        crash_printf("%s", detail);
    }
    crash_report_tail();
    log_file_emergency_flush();
}

static volatile int infra_ready;   /* dir + sem + flush thread + hooks ready */

int log_file_backend_set_enabled(int enable);   /* defined below */

/* Intentional reboots (OTA apply, factory reset, user-initiated) call this so
 * the next boot's silent-reboot detector does not mistake a planned restart for
 * an involuntary one. Weak-safe: only flips a word in the survivor SRAM. */
void log_file_mark_clean_reboot(void)
{
    bb_state = BB_STATE_CLEAN;
}

/* Write the ring that SURVIVED an involuntary reset (still in noinit SRAM) to a
 * fresh /logs file. The crash marker goes LAST because log_tail_has_crash_marker
 * only scans the final 512 bytes. Runs at init, before the ulog backend is
 * registered, so the ring is quiescent (nothing is writing into it yet). */
static void dump_survived_ring(rt_uint32_t tail, rt_uint32_t head)
{
    rt_uint32_t used = head - tail;
    if (used == 0)
    {
        return;
    }
    if (used > LOG_RING_BUF_SIZE)
    {
        tail = head - LOG_RING_BUF_SIZE;   /* keep only the most recent 8 KB */
        used = LOG_RING_BUF_SIZE;
    }

    char path[LOG_PATH_MAX];
    int fd = -1;
    for (int seq = 0; seq < 100; seq++)   /* don't clash with this boot's own file */
    {
        build_log_filename(path, sizeof(path), seq);
        fd = open(path, O_WRONLY | O_CREAT | O_EXCL, 0666);
        if (fd >= 0)
        {
            break;
        }
    }
    if (fd < 0)
    {
        return;
    }

    rt_uint32_t t_idx = tail & LOG_RING_MASK;
    rt_uint32_t contig = LOG_RING_BUF_SIZE - t_idx;
    if (used <= contig)
    {
        write(fd, &ring_buf[t_idx], used);
    }
    else
    {
        write(fd, &ring_buf[t_idx], contig);
        write(fd, &ring_buf[0], used - contig);
    }
    trail_write_fd(fd, trail_dump_end);
    static const char mk[] =
        "\n=== CRASH: SILENT-REBOOT (involuntary reset; ring above is pre-reboot) ===\n"
        "=== CRASH END ===\n";
    write(fd, mk, sizeof(mk) - 1);
    fsync(fd);
    close(fd);
    rt_kprintf("[log_file_be] silent-reboot ring dumped: %s (%u bytes)\n",
               path, (unsigned)used);

    /* Hand the file to the existing crash-push path so it reaches the phone THIS
     * boot: find_crashed_log already ran (in set_enabled) before this dump
     * existed, so it won't be picked up otherwise until the next reboot. The
     * flush thread's own push logic fires once BLE has had time to reconnect.
     * It also goes ahead of an OLD file the scan picked (that one stays .log
     * for a later boot); only the previous session's own crash-hook file,
     * which already holds this ring plus the fault details, keeps its place. */
    if (pending_crash_path[0] == '\0' || !pending_is_last_crash)
    {
        rt_strncpy(pending_crash_path, path, sizeof(pending_crash_path) - 1);
        pending_crash_path[sizeof(pending_crash_path) - 1] = '\0';
        crash_push_due_tick = rt_tick_get() +
                              rt_tick_from_millisecond(CRASH_PUSH_DELAY_MS);
    }
}

static int log_file_backend_init(void)
{
    struct stat st;
    if (stat(LOG_DIR, &st) != 0)
    {
        if (mkdir(LOG_DIR, 0777) != 0)
        {
            rt_kprintf("[log_file_be] mkdir %s failed\n", LOG_DIR);
            return -RT_ERROR;
        }
    }

    /* Silent-reboot detection (see the black-box note at ring_buf): if the
     * surviving PSRAM says the previous session was still RUNNING, the reset was
     * involuntary. Only RECORD it here — the actual /logs write is deferred to
     * set_enabled(), where the NAND write path is up (writing this early at
     * INIT_APP_EXPORT silently produced a 0-byte file). ring_buf keeps the
     * pre-reboot bytes: nothing writes into the ring between here and the dump
     * (the ulog backend registers only after it), and resetting the counters
     * below does not touch the buffer. A cold power-on leaves random PSRAM ->
     * bb_magic won't match -> treated as a fresh boot. */
    if (bb_magic == BB_MAGIC && bb_state == BB_STATE_RUNNING &&
        ring_head != ring_tail)
    {
        /* Involuntary reset with surviving pre-reboot log still in the ring.
         * Leave the ring LIVE (do not reset it): the flush thread dumps the
         * current ring on its first runtime pass, where NAND writes actually
         * work (init/set_enabled run at INIT_APP_EXPORT, too early — the write
         * there silently produced a 0-byte file). New boot lines push a few
         * hundred bytes onto the newest end before the dump, costing the tail of
         * the lead-up but keeping the crash-adjacent bulk of the last 8 KB. */
        bb_dump_pending = 1;
        /* Keep the event trail too: it is the "what was happening" half of the
         * dump. A trail left by a different firmware layout fails the magic
         * check and is dropped. */
        if (trail_magic != TRAIL_MAGIC)
        {
            trail_head = 0;
        }
        trail_magic = TRAIL_MAGIC;
        skai_trail(TR_BOOT, 1, RT_NULL);
        trail_dump_end = trail_head;
    }
    else
    {
        ring_head = 0;
        ring_tail = 0;
        trail_head = 0;
        trail_magic = TRAIL_MAGIC;
        skai_trail(TR_BOOT, 0, RT_NULL);
    }
    bb_magic = BB_MAGIC;
    bb_state = BB_STATE_RUNNING;
    dropped_bytes = 0;

    flush_sem = rt_sem_create("logfe", 0, RT_IPC_FLAG_FIFO);
    if (flush_sem == RT_NULL)
    {
        return -RT_ERROR;
    }

    flush_tid = rt_thread_create("logfe", flush_thread_entry, RT_NULL,
                                 LOG_FLUSH_STACK, LOG_FLUSH_PRIO,
                                 LOG_FLUSH_TIMESLICE);
    if (flush_tid == RT_NULL)
    {
        rt_sem_delete(flush_sem);
        flush_sem = RT_NULL;
        return -RT_ERROR;
    }
    rt_thread_startup(flush_tid);

    ulog_init();
    log_file_be.output = log_file_output;
    log_file_be.flush = log_file_flush_cb;

    /* Flush pending logs to disk on RT_ASSERT / HardFault so the last
     * messages before reset survive in the current log file. */
    rt_assert_set_hook(log_file_assert_hook);
    rt_hw_exception_install(log_file_exception_hook);

    infra_ready = 1;

#if kReleaseMode
    /* ── Minimal blackbox (2026-07-28) ──────────────────────────────────
     * The 2026-07-27 field build (full logger auto-on at DBG_INFO) held a
     * send_msg_to_gui_app_task mailbox-full assert crash-loop; the continuous
     * /logs NAND writes starved the GUI (a known failure mode on this HW).
     * The 2026-07-28 minimal build (no ulog capture) then ran crash-free but
     * caught autonomous HardFaults whose CAUSE it couldn't show — only the
     * corrupted register frame, no lead-up. Black-box mode fixes both: capture
     * the log stream into the RAM ring (zero NAND in normal operation) and
     * dump the last LOG_RING_BUF_SIZE bytes only at crash time -> pre-crash
     * context for autonomous field crashes, no GUI-starving write load. */
    blackbox_mode = 1;
    log_file_backend_set_enabled(1);
#else
    /* File log is DISABLED by default; user turns it on via the developer
     * app switch. Until then, no file is opened and the backend is not
     * registered with ulog — zero overhead. */
#endif
    return RT_EOK;
}
/* Runs after INIT_ENV_EXPORT where the root fs is mounted */
INIT_APP_EXPORT(log_file_backend_init);

int log_file_backend_is_enabled(void)
{
    return backend_ready ? 1 : 0;
}

int log_file_backend_set_enabled(int enable)
{
    if (!infra_ready)
    {
        return -RT_ERROR;
    }
    if (enable)
    {
        if (backend_ready)
        {
            return RT_EOK;
        }
        if (current_fd < 0)
        {
            if (open_new_log_file() != RT_EOK)
            {
                return -RT_ERROR;
            }
        }
        backend_ready = 1;
        /* Register the ulog backend in BOTH modes so the log stream is
         * captured. In black-box mode it flows into the RAM ring only (the
         * flush thread never drains it to NAND); in full mode the flush thread
         * also persists it periodically. */
        ulog_backend_register(&log_file_be, "filebe", RT_FALSE);
        rt_kprintf("[log_file_be] enabled (%s)\n",
                   blackbox_mode ? "blackbox/RAM-ring" : "full");

        /* First enable of this boot: look for a log the previous session
         * left behind with a crash marker in its tail. */
        static int crash_scan_done;
        if (!crash_scan_done)
        {
            crash_scan_done = 1;
            if (crashf_magic == CRASHF_MAGIC && crashf_path[0] != '\0' &&
                strcmp(crashf_path, current_file_path) != 0 &&
                log_tail_has_crash_marker(crashf_path))
            {
                rt_strncpy(pending_crash_path, crashf_path,
                           sizeof(pending_crash_path) - 1);
                pending_crash_path[sizeof(pending_crash_path) - 1] = '\0';
                rt_kprintf("[log_file_be] crash log found: %s (last crash)\n",
                           pending_crash_path);
                pending_is_last_crash = 1;
            }
            else
            {
                find_crashed_log(current_file_path);
            }
            crashf_magic = 0;
            crash_push_due_tick = rt_tick_get() +
                                  rt_tick_from_millisecond(CRASH_PUSH_DELAY_MS);
        }
        /* The flush thread parks on flush_sem with no timeout while the backend
           is off, and in black-box mode only log volume releases it. Without
           this kick the silent-reboot dump and the crash push waited for
           enough new log lines (none at all on a quiet watch), and by then the
           new boot had overwritten part of the pre-reboot ring. */
        rt_sem_release(flush_sem);
    }
    else
    {
        if (!backend_ready)
        {
            return RT_EOK;
        }
        /* Unregister first so ulog stops routing logs to us, then drain
         * whatever is already in the ring buffer and seal the file. */
        ulog_backend_unregister(&log_file_be);
        backend_ready = 0;
        if (current_fd >= 0)
        {
            drain_ring_to_fd(0);
            fsync(current_fd);
            close(current_fd);
            current_fd = -1;
        }
        rt_kprintf("[log_file_be] disabled\n");
    }
    return RT_EOK;
}

#if !kReleaseMode
/* Shell: force the ring buffer to drain and fsync so the current file on
 * disk is up to date (useful before copying it off via file browser). */
static void logfe_sync(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (!backend_ready)
    {
        rt_kprintf("[log_file_be] disabled\n");
        return;
    }
    if (flush_sem != RT_NULL)
    {
        rt_sem_release(flush_sem);
        rt_thread_mdelay(100);
    }
    if (current_fd >= 0)
    {
        fsync(current_fd);
        rt_kprintf("[log_file_be] synced %s (size=%u)\n", current_file_path,
                   (unsigned)current_file_size);
    }
}
MSH_CMD_EXPORT(logfe_sync, flush log file backend to disk);

/* Shell: force an immediate rotation to a new file (seals the current one). */
static void logfe_rotate(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    if (!backend_ready)
    {
        rt_kprintf("[log_file_be] disabled\n");
        return;
    }
    if (flush_sem != RT_NULL)
    {
        rt_sem_release(flush_sem);
        rt_thread_mdelay(100);
    }
    open_new_log_file();
}
MSH_CMD_EXPORT(logfe_rotate, seal current log file and open a new one);

/* Shell: toggle file logging on/off at runtime. Mirrors the developer
 * app switch. Usage: logfe_enable [0|1] */
static void logfe_enable(int argc, char **argv)
{
    if (argc < 2)
    {
        rt_kprintf("[log_file_be] %s\n",
                   log_file_backend_is_enabled() ? "enabled" : "disabled");
        return;
    }
    log_file_backend_set_enabled(atoi(argv[1]));
}
MSH_CMD_EXPORT(logfe_enable, enable or disable file log backend);

/* Shell: print the event trail, oldest first. Usage: trail_show [count] */
static void trail_show(int argc, char **argv)
{
    char line[128];
    rt_uint32_t head = trail_head;
    rt_uint32_t n = (argc >= 2) ? (rt_uint32_t)atoi(argv[1]) : 64;

    if (trail_magic != TRAIL_MAGIC)
    {
        rt_kprintf("trail: not initialised\n");
        return;
    }
    if (n == 0 || n > TRAIL_N)
    {
        n = TRAIL_N;
    }
    if (n > head)
    {
        n = head;
    }
    rt_kprintf("trail: %u events recorded, showing newest %u\n", (unsigned)head, (unsigned)n);
    for (rt_uint32_t i = head - n; i != head; i++)
    {
        trail_rec_t r = trail_buf[i & (TRAIL_N - 1)];
        trail_format(line, sizeof(line), &r);
        rt_kprintf("%s", line);
    }
}
MSH_CMD_EXPORT(trail_show, print the pre-reboot event trail [count]);

/* Shell: choose black-box mode (RAM ring only, no NAND drain -- what the
 * release build runs) for the NEXT enable, so the silent-reboot dump can be
 * exercised on a dev watch. Usage: logfe_bb 1 ; logfe_enable 1 ; ... ; reboot ;
 * (after boot) logfe_enable 1 -> the survived ring + trail is written to /logs. */
static void logfe_bb(int argc, char **argv)
{
    if (argc >= 2)
    {
        if (backend_ready)
        {
            rt_kprintf("[log_file_be] disable first (logfe_enable 0)\n");
            return;
        }
        blackbox_mode = atoi(argv[1]) ? 1 : 0;
    }
    rt_kprintf("[log_file_be] blackbox_mode=%d\n", blackbox_mode);
}
MSH_CMD_EXPORT(logfe_bb, select black-box (RAM ring only) mode for the next enable);

#endif /* !kReleaseMode — MSH dev commands only; the backend itself ships */
