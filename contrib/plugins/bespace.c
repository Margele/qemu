/*
 * bespace: hardware-speed cap and speed report for the Ninebot emulator.
 *
 * Virtual time in these machines follows host time, so firmware timers always
 * run in real time.  What can differ from the real chip is how much code a
 * core gets through in that time: TCG can run a tight loop many times faster
 * than a 240 MHz Cortex-M, and heavy code (rendering, MMIO) slower.
 *
 * For every vCPU this plugin
 *   - counts executed guest instructions (inline per-TB add),
 *   - caps them at the core's hardware rate (instructions per second) with a
 *     token bucket checked every 1024 instructions: a core that ran ahead
 *     waits in its own thread (spinning for short waits, so the cap also holds
 *     over sub-millisecond intervals such as the firmware's own clock
 *     calibration), so the emulation never runs faster than the hardware,
 *   - measures the time the core was runnable (not in WFI/idle),
 *   - reports per 500 ms window and core:
 *       load  = runnable time / window
 *       speed = 1.0 when the core had idle time left (it finished its work in
 *               time, as the hardware would), otherwise the hardware time the
 *               executed instructions need / the time the emulation took
 *               (0.8 = the core ran at 80 % of hardware speed).
 *     Wake-up overhead of a mostly idle core is emulator latency, not lost
 *     throughput, so it does not lower the figure.  Some firmware idles by
 *     polling instead of WFI (the TFT AP keeps polling in its sleep routine
 *     while the A7 holds a wake lock); code in the idle= ranges counts as
 *     idle, so a core that keeps returning there also counts as keeping up.
 *
 * SMP guests: two hardware cores advance together.  Here one core can stand still for a while with the
 * other running on: parked by this cap, waiting for the BQL after a kick (pending interrupt, queued
 * work), or its thread not scheduled by the host.  NuttX's cross-CPU pause handshake (up_cpu_pause /
 * up_cpu_paused / up_cpu_resume, which this firmware runs for every cross-core wake-up, several hundred
 * times a second while casting) is not safe against that.  The paused core releases g_cpu_paused (spin_unlock:
 * store, SEV) and a dozen instructions later takes g_cpu_resumed.  Held between the two, it lets the
 * requesting core find g_cpu_resumed free and finish its resume without waiting; the next pause request
 * for the same core then deadlocks both cores with interrupts masked (requester in
 * spin_lock(g_cpu_paused), paused core in spin_lock(g_cpu_wait)).  On hardware the requester needs a few
 * hundred instructions for that, the paused core a dozen, so it does not happen.  Here it did: the stock
 * firmware froze like that under monitor load.
 *
 * So every core has a window of SEV_WINDOW instructions from the start of each block that contains a SEV
 * (every NuttX spin_unlock is such a block: store, SEV), closed early when the core reaches WFE or WFI
 * or goes idle.  Inside its window
 *   - the core is not parked by the cap: the debt is paid at the next check outside the window;
 *   - no other core of its smp= group starts a block with a SEV: that core waits in front of the block,
 *     so before it releases its own lock, until the window is closed (GATE_MAX_NS at most).  A core
 *     that waits like this goes before a peer that arrives at such a block later.
 * In other words: while one core is within 64 instructions of releasing a lock, the other does not
 * release one.  The window always ends by the core's own progress (a core that finds its next lock
 * taken reaches WFE, or spins through the 64 instructions), and with both cores running such a wait
 * lasts well under a microsecond.  The report counts per core: sevGraced (cap waits put off), sevWaits
 * and sevWaitMs (waits in front of a SEV block), sevGaveUp (waits that ran into GATE_MAX_NS: the peer
 * stood still that long, and the protection ended there).
 * A core that goes idle while it owes time does not wait either: the idle callback runs with the BQL
 * held.  Idle time pays that debt, and if the core is woken earlier, its first block does.
 * (The other part is in target/arm/tcg/op_helper.c: SEV itself never waits for the BQL.)
 *
 * Arguments:
 *   cpuN=<name>:<instructions per second>   hardware rate of vCPU index N
 *   cap=on|off                              hold cores to that rate (default on);
 *                                           off = measure only
 *   idle=<start>-<end>[:<start>-<end>...]   guest code that only runs when idle
 *   out=<path>                              JSON report, rewritten every 500 ms
 *   smp=<i>+<j>[+...]                       vCPU indexes that run one SMP guest (see above)
 *   sevwindow=<instructions>                see above (default 64; 0 = no windows, for comparison)
 *
 * Copyright (c) 2026 Margele
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <glib.h>
#include <qemu-plugin.h>

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

#define MAX_CPUS     8
#define QUANTUM      1024           /* instructions between checks (~6 us of a 180 MIPS core) */
#define BURST_NS     2000           /* at most 2 us of saved-up hardware time: never ahead of it */
#define SPIN_NS      60000          /* shorter waits spin (precise); longer ones sleep, then spin */
#define SATURATED    0.9            /* load from which a core counts as busy the whole window */
#define REPORT_NS    500000000      /* report window */
#define SEV_WINDOW   64             /* instructions from a block with a SEV in which a core is not held back */
#define GRACE_MAX_NS 200000         /* ... by the cap, unless it already owes this much hardware time */
#define GATE_MAX_NS  20000000       /* longest wait of a core in front of a SEV block for a peer's window */
#define NO_SEV       (1ull << 40)   /* since_sev of a core that is not in a window */

typedef struct {
    uint64_t pending;               /* scoreboard: instructions since the last check */
    uint64_t idle_pending;          /* scoreboard: of those, in idle= code */
    uint64_t since_sev;             /* scoreboard: instructions of the blocks entered after the core's last
                                       block with a SEV; the other cores of its smp= group read it */
} Score;

#define MAX_IDLE 8
static uint64_t idle_lo[MAX_IDLE], idle_hi[MAX_IDLE];
static unsigned n_idle;

typedef struct {
    char name[32];
    double rate;                    /* hardware instructions per ns; 0 = uncapped */
    /* vCPU thread only */
    int64_t last_ns;
    double credit;                  /* instructions the hardware could still run now */
    /* shared with the reporter */
    _Atomic uint64_t insns;
    _Atomic uint64_t idle_insns;    /* executed in idle= code */
    _Atomic int64_t busy_ns;        /* runnable time, closed intervals */
    _Atomic int64_t run_start;      /* start of the open runnable interval, 0 = idle */
    _Atomic int64_t slept_ns;       /* time slept to hold the cap */
    uint64_t preload;               /* vCPU thread only: part of 'pending' that is not instructions (settle) */
    /* SEV windows */
    uint32_t peers;                 /* the other cores of this core's smp= group, as a bit mask */
    _Atomic uint64_t gate;          /* ticket while the core waits in front of a SEV block, else 0 */
    _Atomic uint64_t graced;        /* cap waits put off */
    _Atomic uint64_t sev_waits;     /* waits in front of a SEV block, */
    _Atomic int64_t sev_wait_ns;    /* their total time, */
    _Atomic uint64_t sev_gave_up;   /* and how many ended at GATE_MAX_NS */
} Core;

static struct qemu_plugin_scoreboard *score;
static qemu_plugin_u64 pending, idle_pending, since_sev;
static Core cores[MAX_CPUS];
static unsigned n_cores;
static char *out_path;
static bool cap = true;
static uint64_t sev_window = SEV_WINDOW;
static _Atomic uint64_t gate_ticket;

/*
 * profile=on: an instruction-weighted PC profile.  Each quantum check (every QUANTUM instructions of
 * a core) counts the translation block that triggered it, so a block's count is proportional to the
 * instructions run there.  Every report also writes <out>.prof: "core pc count" lines, cumulative
 * since start (take the difference of two snapshots for a window).  Only the core's own vCPU thread
 * writes its table; the reporter's reads may be a little stale, never torn (64-bit fields).
 */
#define PROF_SLOTS   (1u << 16)
typedef struct { uint64_t pc, count; } ProfSlot;
static bool profile;
static ProfSlot *prof[MAX_CPUS];
static _Atomic uint64_t prof_lost[MAX_CPUS];

static void prof_hit(unsigned int cpu, uint64_t pc)
{
    ProfSlot *t = cpu < MAX_CPUS ? prof[cpu] : NULL;
    if (!t) {
        return;
    }
    for (uint32_t i = (uint32_t)(pc >> 1) * 2654435761u >> 16, n = 0; n < 64; n++, i++) {
        ProfSlot *e = &t[i & (PROF_SLOTS - 1)];
        if (e->pc == pc) {
            e->count++;
            return;
        }
        if (!e->count) {
            e->pc = pc;
            e->count = 1;
            return;
        }
    }
    atomic_fetch_add(&prof_lost[cpu], 1);
}

static int64_t now_ns(void)
{
    struct timespec ts;
    /* CLOCK_MONOTONIC has 1 us resolution on macOS; a 1024-instruction quantum of a fast core is ~1 us. */
    clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static Core *core(unsigned int i)
{
    return i < MAX_CPUS ? &cores[i] : NULL;
}

/*
 * Account what the vCPU ran since the last check; sleep if it is ahead of the hardware.
 * entering: instructions of the block about to run (already counted in 'pending'), 0 when going idle.
 */
static void settle(unsigned int cpu_index, uint64_t entering)
{
    Core *c = core(cpu_index);
    uint64_t n = qemu_plugin_u64_get(pending, cpu_index);
    uint64_t ni = qemu_plugin_u64_get(idle_pending, cpu_index);
    int64_t now;

    qemu_plugin_u64_set(pending, cpu_index, 0);
    qemu_plugin_u64_set(idle_pending, cpu_index, 0);
    if (!c) {
        return;
    }
    n -= c->preload;
    c->preload = 0;
    atomic_fetch_add(&c->insns, n);
    atomic_fetch_add(&c->idle_insns, ni);
    if (!cap || c->rate <= 0) {
        return;
    }
    now = now_ns();
    c->credit += (double)(now - c->last_ns) * c->rate;
    if (c->credit > BURST_NS * c->rate) {
        c->credit = BURST_NS * c->rate;
    }
    c->last_ns = now;
    c->credit -= (double)n;
    if (c->credit < 0) {
        int64_t deadline = now + (int64_t)(-c->credit / c->rate);
        int64_t after;
        uint64_t since;

        if (!entering) {
            /*
             * Going idle, with the BQL held: a wait here would stall whoever needs the BQL next.  Have the
             * first block after the idle period come here instead; by then idle time has paid the debt,
             * or what is left of it is waited for there.
             */
            c->preload = QUANTUM;
            qemu_plugin_u64_set(pending, cpu_index, QUANTUM);
            return;
        }
        /* Instructions run after the block with the SEV: the blocks entered since, less this one. */
        since = qemu_plugin_u64_get(since_sev, cpu_index);
        if (since >= entering && since - entering < sev_window && deadline - now < GRACE_MAX_NS) {
            atomic_fetch_add(&c->graced, 1);    /* in its window: not here.  The debt stays. */
            return;
        }

        if (deadline - now > SPIN_NS) {
            int64_t ns = deadline - now - SPIN_NS / 2;
            struct timespec ts = { ns / 1000000000LL, ns % 1000000000LL };
            while (nanosleep(&ts, &ts) && errno == EINTR) {
            }
        }
        while ((after = now_ns()) < deadline) {
        }
        atomic_fetch_add(&c->slept_ns, after - now);
        c->credit += (double)(after - now) * c->rate;
        if (c->credit > BURST_NS * c->rate) {
            c->credit = BURST_NS * c->rate;
        }
        c->last_ns = after;
    }
}

/* udata of a block: guest pc (these machines are 32-bit) | instructions << 32. */
static void on_quantum(unsigned int cpu_index, void *udata)
{
    uint64_t u = (uint64_t)(uintptr_t)udata;
    Core *c = core(cpu_index);

    if (profile && !(c && c->preload)) {    /* a check brought forward after idling is not a quantum of code */
        prof_hit(cpu_index, u & 0xffffffffu);
    }
    settle(cpu_index, u >> 32);
}

static inline void relax(void)
{
#if defined(__aarch64__)
    __asm__ volatile("yield");
#elif defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#endif
}

/* Does this core have to wait in front of its SEV block?  ticket: its own while it waits, 0 on the first look. */
static bool sev_hold(Core *c, uint64_t ticket)
{
    for (uint32_t m = c->peers; m; m &= m - 1) {
        unsigned int p = __builtin_ctz(m);
        /* gate first, then the window: a core that stops waiting opens its window before it clears gate */
        uint64_t pg = atomic_load(&cores[p].gate);
        if (pg && (!ticket || pg < ticket)) {
            return true;                    /* the peer waits in front of a SEV block and was there first */
        }
        if (qemu_plugin_u64_get(since_sev, p) < sev_window) {
            return true;                    /* the peer is in its window */
        }
    }
    return false;
}

/*
 * The core enters a block that contains a SEV: it is about to release a lock.  Wait for the peers'
 * windows, then open its own.
 */
static void on_sev(unsigned int cpu_index, void *udata)
{
    Core *c = core(cpu_index);
    uint64_t ticket = 0;
    int64_t t0 = 0;

    if (!c) {
        return;
    }
    if (c->peers) {
        /* Not in a window while it stands here, or two cores would wait for each other. */
        qemu_plugin_u64_set(since_sev, cpu_index, NO_SEV);
        for (unsigned int spins = 1; sev_hold(c, ticket); spins++) {
            if (!ticket) {
                ticket = atomic_fetch_add(&gate_ticket, 1) + 1;
                atomic_store(&c->gate, ticket);
                t0 = now_ns();
            } else if (!(spins & 63) && now_ns() - t0 > GATE_MAX_NS) {
                atomic_fetch_add(&c->sev_gave_up, 1);
                break;
            }
            relax();
        }
    }
    qemu_plugin_u64_set(since_sev, cpu_index, 0);
    if (ticket) {
        atomic_store(&c->gate, 0);
        atomic_fetch_add(&c->sev_waits, 1);
        atomic_fetch_add(&c->sev_wait_ns, now_ns() - t0);
    }
}

/* The core is about to execute WFE or WFI: it is where it wants to wait, its window is over. */
static void on_wait(unsigned int cpu_index, void *udata)
{
    qemu_plugin_u64_set(since_sev, cpu_index, NO_SEV);
}

/*
 * The hint a T16 or T32 instruction is (2 WFE, 3 WFI, 4 SEV), else -1: bfX0, f3af 80XX.  A32 hints are
 * not looked for: as Thumb code their bytes are ordinary instructions (and.w rD, rN, #imm), and the
 * images these machines run take their locks in Thumb code.
 */
static int hint_of(struct qemu_plugin_insn *insn)
{
    uint8_t b[4] = { 0 };
    size_t size = qemu_plugin_insn_size(insn);

    if ((size != 2 && size != 4) || qemu_plugin_insn_data(insn, b, size) != size) {
        return -1;
    }
    if (size == 2) {
        return b[1] == 0xbf && !(b[0] & 0x0f) ? b[0] >> 4 : -1;
    }
    return b[0] == 0xaf && b[1] == 0xf3 && b[3] == 0x80 ? b[2] : -1;
}

static void on_idle(qemu_plugin_id_t id, unsigned int cpu_index)
{
    Core *c = core(cpu_index);
    int64_t start;

    settle(cpu_index, 0);
    qemu_plugin_u64_set(since_sev, cpu_index, NO_SEV);
    if (c && (start = atomic_exchange(&c->run_start, 0))) {
        atomic_fetch_add(&c->busy_ns, now_ns() - start);
    }
}

static void on_resume(qemu_plugin_id_t id, unsigned int cpu_index)
{
    Core *c = core(cpu_index);
    if (c) {
        int64_t expected = 0;
        atomic_compare_exchange_strong(&c->run_start, &expected, now_ns());
    }
}

static void on_vcpu_init(qemu_plugin_id_t id, unsigned int cpu_index)
{
    Core *c = core(cpu_index);

    qemu_plugin_u64_set(since_sev, cpu_index, NO_SEV);
    if (c) {
        c->last_ns = now_ns();
        c->credit = 0;
        atomic_store(&c->run_start, now_ns());
        if (!c->name[0]) {
            snprintf(c->name, sizeof(c->name), "cpu%u", cpu_index);
        }
        if (cpu_index + 1 > n_cores) {
            n_cores = cpu_index + 1;
        }
    }
}

static void on_tb_trans(qemu_plugin_id_t id, struct qemu_plugin_tb *tb)
{
    size_t n = qemu_plugin_tb_n_insns(tb);
    uint64_t pc = qemu_plugin_tb_vaddr(tb);
    bool sev = false;

    /* In this order: the check below has to see the block it is in already counted. */
    qemu_plugin_register_vcpu_tb_exec_inline_per_vcpu(tb, QEMU_PLUGIN_INLINE_ADD_U64, pending, n);
    if (sev_window) {
        qemu_plugin_register_vcpu_tb_exec_inline_per_vcpu(tb, QEMU_PLUGIN_INLINE_ADD_U64, since_sev, n);
    }
    for (unsigned i = 0; i < n_idle; i++) {
        if (pc >= idle_lo[i] && pc < idle_hi[i]) {
            qemu_plugin_register_vcpu_tb_exec_inline_per_vcpu(tb, QEMU_PLUGIN_INLINE_ADD_U64,
                                                              idle_pending, n);
            break;
        }
    }
    qemu_plugin_register_vcpu_tb_exec_cond_cb(tb, on_quantum, QEMU_PLUGIN_CB_NO_REGS,
                                              QEMU_PLUGIN_COND_GE, pending, QUANTUM,
                                              (void *)(uintptr_t)((pc & 0xffffffffu) | (uint64_t)n << 32));
    for (size_t i = 0; sev_window && i < n; i++) {
        struct qemu_plugin_insn *insn = qemu_plugin_tb_get_insn(tb, i);
        int hint = hint_of(insn);
        if (hint == 4 && !sev) {
            /* At the start of the block, after the check above: the store that releases the lock comes before the SEV. */
            qemu_plugin_register_vcpu_tb_exec_cb(tb, on_sev, QEMU_PLUGIN_CB_NO_REGS, NULL);
            sev = true;
        } else if (hint == 2 || hint == 3) {
            qemu_plugin_register_vcpu_insn_exec_cb(insn, on_wait, QEMU_PLUGIN_CB_NO_REGS, NULL);
        }
    }
}

typedef struct {
    uint64_t insns, idle, graced, sev_waits, sev_gave_up;
    int64_t busy, slept, sev_wait_ns;
} Snap;

static Snap snapshot(Core *c, int64_t now)
{
    Snap s;
    int64_t start = atomic_load(&c->run_start);
    s.insns = atomic_load(&c->insns);
    s.idle = atomic_load(&c->idle_insns);
    s.busy = atomic_load(&c->busy_ns) + (start ? now - start : 0);
    s.slept = atomic_load(&c->slept_ns);
    s.graced = atomic_load(&c->graced);
    s.sev_waits = atomic_load(&c->sev_waits);
    s.sev_wait_ns = atomic_load(&c->sev_wait_ns);
    s.sev_gave_up = atomic_load(&c->sev_gave_up);
    return s;
}

static void *reporter(void *opaque)
{
    Snap prev[MAX_CPUS] = { 0 };
    int64_t prev_t = now_ns();
    double smooth[MAX_CPUS];
    bool have[MAX_CPUS] = { false };

    for (unsigned i = 0; i < MAX_CPUS; i++) {
        prev[i] = snapshot(&cores[i], prev_t);
        smooth[i] = 1.0;
    }
    for (;;) {
        struct timespec ts = { 0, REPORT_NS };
        GString *js = g_string_new("{\"cores\": [");
        double worst = 1.0;
        int64_t now, dt;

        nanosleep(&ts, NULL);
        now = now_ns();
        dt = now - prev_t;
        prev_t = now;
        for (unsigned i = 0; i < n_cores; i++) {
            Core *c = &cores[i];
            Snap s = snapshot(c, now);
            uint64_t di = s.insns - prev[i].insns, didle = s.idle - prev[i].idle;
            double idle_share = di ? (double)didle / di : 0;
            int64_t db = s.busy - prev[i].busy, ds = s.slept - prev[i].slept;
            double load = dt > 0 ? (double)db / dt : 0;
            prev[i] = s;
            g_string_append_printf(js, "%s{\"name\": \"%s\", \"hz\": %.0f, \"mips\": %.1f, "
                                   "\"load\": %.3f, \"idleLoop\": %.3f, \"held\": %.3f, "
                                   "\"sevGraced\": %" PRIu64 ", \"sevWaits\": %" PRIu64 ", "
                                   "\"sevWaitMs\": %.3f, \"sevGaveUp\": %" PRIu64 ", \"speed\": ",
                                   i ? ", " : "", c->name, c->rate * 1e9,
                                   dt > 0 ? di * 1e3 / dt : 0, load, idle_share,
                                   db > 0 ? (double)ds / db : 0, s.graced, s.sev_waits,
                                   s.sev_wait_ns / 1e6, s.sev_gave_up);
            if (c->rate > 0 && dt > 0) {
                double sp = 1.0;
                if (load >= SATURATED && idle_share < 0.01 && db > 0) {
                    sp = di / c->rate / db;
                    if (sp > 1.0) {
                        sp = 1.0;
                    }
                }
                smooth[i] = have[i] ? 0.5 * smooth[i] + 0.5 * sp : sp;
                have[i] = true;
                if (smooth[i] < worst) {
                    worst = smooth[i];
                }
                g_string_append_printf(js, "%.3f}", smooth[i]);
            } else {
                g_string_append(js, "null}");
            }
        }
        g_string_append_printf(js, "], \"window\": %.3f, \"speed\": ", dt / 1e9);
        g_string_append_printf(js, "%.3f", worst);
        g_string_append_printf(js, ", \"cap\": %s, \"pid\": %d, \"unix\": %.3f}\n",
                               cap ? "true" : "false", (int)getpid(), g_get_real_time() / 1e6);
        if (out_path) {
            g_autofree char *tmp = g_strdup_printf("%s.tmp", out_path);
            if (g_file_set_contents(tmp, js->str, js->len, NULL)) {
                rename(tmp, out_path);
            }
        }
        g_string_free(js, TRUE);
        if (profile && out_path) {
            GString *pf = g_string_new("");
            g_autofree char *path = g_strdup_printf("%s.prof", out_path);
            g_autofree char *tmp = g_strdup_printf("%s.prof.tmp", out_path);
            for (unsigned i = 0; i < n_cores && i < MAX_CPUS; i++) {
                if (!prof[i]) {
                    continue;
                }
                g_string_append_printf(pf, "# %u lost %" PRIu64 "\n", i, atomic_load(&prof_lost[i]));
                for (uint32_t k = 0; k < PROF_SLOTS; k++) {
                    ProfSlot e = prof[i][k];
                    if (e.count) {
                        g_string_append_printf(pf, "%u %" PRIx64 " %" PRIu64 "\n", i, e.pc, e.count);
                    }
                }
            }
            if (g_file_set_contents(tmp, pf->str, pf->len, NULL)) {
                rename(tmp, path);
            }
            g_string_free(pf, TRUE);
        }
    }
    return NULL;
}

static void on_exit_plugin(qemu_plugin_id_t id, void *p)
{
    if (out_path) {
        unlink(out_path);
    }
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id, const qemu_info_t *info,
                                           int argc, char **argv)
{
    pthread_t th;

    if (!info->system_emulation) {
        fprintf(stderr, "bespace: system emulation only\n");
        return -1;
    }
    for (int i = 0; i < argc; i++) {
        g_auto(GStrv) kv = g_strsplit(argv[i], "=", 2);
        unsigned idx;
        if (!kv[0] || !kv[1]) {
            fprintf(stderr, "bespace: bad argument %s\n", argv[i]);
            return -1;
        }
        if (!strcmp(kv[0], "out")) {
            out_path = g_strdup(kv[1]);
        } else if (!strcmp(kv[0], "idle")) {
            g_auto(GStrv) ranges = g_strsplit(kv[1], ":", -1);
            for (int r = 0; ranges[r] && n_idle < MAX_IDLE; r++) {
                g_auto(GStrv) lohi = g_strsplit(ranges[r], "-", 2);
                if (!lohi[0] || !lohi[1]) {
                    fprintf(stderr, "bespace: idle=<start>-<end>[:...]\n");
                    return -1;
                }
                idle_lo[n_idle] = g_ascii_strtoull(lohi[0], NULL, 0);
                idle_hi[n_idle] = g_ascii_strtoull(lohi[1], NULL, 0);
                n_idle++;
            }
        } else if (!strcmp(kv[0], "cap")) {
            cap = strcmp(kv[1], "off") != 0;
        } else if (!strcmp(kv[0], "profile")) {
            profile = strcmp(kv[1], "off") != 0;
        } else if (!strcmp(kv[0], "sevwindow")) {
            sev_window = g_ascii_strtoull(kv[1], NULL, 0);
        } else if (!strcmp(kv[0], "smp")) {
            g_auto(GStrv) members = g_strsplit(kv[1], "+", -1);
            uint32_t mask = 0;
            for (int m = 0; members[m]; m++) {
                guint64 v = g_ascii_strtoull(members[m], NULL, 10);
                if (!g_ascii_isdigit(members[m][0]) || v >= MAX_CPUS) {
                    fprintf(stderr, "bespace: smp=<i>+<j>[+...]\n");
                    return -1;
                }
                mask |= 1u << v;
            }
            for (unsigned k = 0; k < MAX_CPUS; k++) {
                if (mask & (1u << k)) {
                    cores[k].peers = mask & ~(1u << k);
                }
            }
        } else if (sscanf(kv[0], "cpu%u", &idx) == 1 && idx < MAX_CPUS) {
            g_auto(GStrv) nr = g_strsplit(kv[1], ":", 2);
            if (!nr[0] || !nr[1]) {
                fprintf(stderr, "bespace: cpuN=<name>:<instructions per second>\n");
                return -1;
            }
            g_strlcpy(cores[idx].name, nr[0], sizeof(cores[idx].name));
            cores[idx].rate = g_ascii_strtod(nr[1], NULL) / 1e9;
            if (idx + 1 > n_cores) {
                n_cores = idx + 1;
            }
        } else {
            fprintf(stderr, "bespace: unknown argument %s\n", argv[i]);
            return -1;
        }
    }
    if (profile) {
        for (unsigned i = 0; i < MAX_CPUS; i++) {
            prof[i] = g_new0(ProfSlot, PROF_SLOTS);
        }
    }
    score = qemu_plugin_scoreboard_new(sizeof(Score));
    pending = qemu_plugin_scoreboard_u64_in_struct(score, Score, pending);
    idle_pending = qemu_plugin_scoreboard_u64_in_struct(score, Score, idle_pending);
    since_sev = qemu_plugin_scoreboard_u64_in_struct(score, Score, since_sev);
    qemu_plugin_register_vcpu_init_cb(id, on_vcpu_init);
    qemu_plugin_register_vcpu_idle_cb(id, on_idle);
    qemu_plugin_register_vcpu_resume_cb(id, on_resume);
    qemu_plugin_register_vcpu_tb_trans_cb(id, on_tb_trans);
    qemu_plugin_register_atexit_cb(id, on_exit_plugin, NULL);
    pthread_create(&th, NULL, reporter, NULL);
    pthread_detach(th);
    return 0;
}
