/*
 * Ninebot TFT dashboard (BES2003 / best2003) board.
 *
 * AP: Cortex-M33 (armv7m container, own CPU cluster)
 * A7: 2x Cortex-A7 SMP (GICv2 via a15mpcore_priv, own CPU cluster)
 *
 * Peripheral behaviour is ported from an earlier (unpublished) Python/Unicorn
 * emulator of the same board (bes.py, bes_flash.py, spi_nor.py, psram.py,
 * bes_dma.py, transq.py, trng.py, boot_probe.py); the *.py names in comments
 * below refer to it.  Unknown MMIO is logged (RAZ/WI) instead of stopping,
 * so a single run lists what still needs modelling.
 *
 * Time base: QEMU_CLOCK_VIRTUAL.  Without -icount this follows host time,
 * so firmware timers run in real time and idle CPUs sleep in WFI.
 *
 * Copyright (c) 2026 Margele
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/boards.h"
#include "hw/loader.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-clock.h"
#include "hw/arm/armv7m.h"
#include "hw/arm/boot.h"
#include "hw/cpu/cluster.h"
#include "hw/cpu/a15mpcore.h"
#include "hw/char/pl011.h"
#include "chardev/char-fe.h"
#include "ui/console.h"
#include "ui/input.h"
#include "net/net.h"
#include "qemu/notify.h"
#include "qemu/thread.h"
#include "qemu/main-loop.h"
#ifdef __APPLE__
#include <pthread/qos.h>
#endif
#include "system/system.h"
#include "system/reset.h"
#include "hw/intc/arm_gic_common.h"
#include "system/system.h"
#include "system/address-spaces.h"
#include "system/runstate.h"
#include "system/cpus.h"
#include "target/arm/cpu.h"
#include "target/arm/arm-powerctl.h"
#include "exec/cpu-common.h"
#include "crypto/aes.h"
#include "hw/intc/armv7m_nvic.h"
#include "bes2003_regs.h"

#define TYPE_BES2003_MACHINE MACHINE_TYPE_NAME("bes2003-tft")
OBJECT_DECLARE_SIMPLE_TYPE(BesTFTState, BES2003_MACHINE)

#define AP_CLK_HZ 240000000ULL
#define NUM_A7 2

/* Hidden physical aliases of backing stores, used for device writes so that
 * QEMU invalidates translated code correctly. Not used by firmware. */
#define HIDDEN_FLASH0 0xF0000000u
#define HIDDEN_FLASH1 0xF1000000u

typedef struct BesTFTState BesTFTState;

/* ------------------------------------------------------------------ */
/* Diagnostics                                                         */
/* ------------------------------------------------------------------ */
static GHashTable *bes_unknown_seen;
static int bes_unknown_count;

static uint32_t bes_cur_pc(void)
{
    if (current_cpu) {
        CPUARMState *env = cpu_env(current_cpu);
        return env->regs[15];
    }
    return 0;
}

static void bes_unknown(const char *dev, hwaddr addr, bool write,
                        unsigned size, uint64_t val)
{
    uintptr_t key = (uintptr_t)(addr | (write ? 1ull << 40 : 0));
    if (!bes_unknown_seen) {
        bes_unknown_seen = g_hash_table_new(g_direct_hash, g_direct_equal);
    }
    if (g_hash_table_contains(bes_unknown_seen, (gpointer)key)) {
        return;
    }
    g_hash_table_add(bes_unknown_seen, (gpointer)key);
    if (++bes_unknown_count <= 400) {
        fprintf(stderr, "[bes] unmodeled %s %s 0x%08" PRIx64 " size=%u val=0x%" PRIx64
                " cpu=%d pc=0x%08x\n", dev, write ? "W" : "R", (uint64_t)addr,
                size, val, current_cpu ? current_cpu->cpu_index : -1,
                bes_cur_pc());
    }
}

/* ------------------------------------------------------------------ */
/* Reset registry: device state is cleared on system reset, RAM is not */
/* ------------------------------------------------------------------ */
typedef struct BesResetEntry {
    void (*fn)(void *opaque);
    void *opaque;
} BesResetEntry;
static GArray *bes_resets;

static void bes_on_reset(void (*fn)(void *), void *opaque)
{
    BesResetEntry e = { fn, opaque };
    if (!bes_resets) {
        bes_resets = g_array_new(false, false, sizeof(BesResetEntry));
    }
    g_array_append_val(bes_resets, e);
}

/* ------------------------------------------------------------------ */
/* Generic register file (RegisterSubset / plain DWARF register sets)  */
/* ------------------------------------------------------------------ */
typedef struct BesRegFile BesRegFile;
struct BesRegFile {
    MemoryRegion mr;
    BesTFTState *s;
    const char *name;
    hwaddr base;
    uint32_t v[0x400];
    uint32_t *v_init;          /* snapshot taken at the end of machine init */
    bool keep_bootmode;        /* AON: BOOTMODE (0x38) survives a soft reset */
    uint8_t known[0x400];
    uint8_t kind[0x400];
    uint16_t peer[0x400];
    bool clock_semantics;
    uint64_t (*read_hook)(BesRegFile *r, hwaddr off, bool *handled);
    void (*write_hook)(BesRegFile *r, hwaddr off, uint32_t value);
};

static uint64_t regfile_read(void *opaque, hwaddr off, unsigned size)
{
    BesRegFile *r = opaque;
    unsigned i = off >> 2;
    bool handled = false;
    uint64_t value;

    if (!r->known[i]) {
        bes_unknown(r->name, r->base + off, false, size, 0);
        return 0;
    }
    if (r->read_hook) {
        value = r->read_hook(r, off, &handled);
        if (handled) {
            return value;
        }
    }
    if (!r->clock_semantics) {
        return r->v[i];
    }
    switch (r->kind[i]) {
    case BES_REG_CLR:
        return r->v[r->peer[i] >> 2];
    case BES_REG_WAKEUP:
        /* READY26/READYPLL mirror AUTO bits: clocks settle immediately. */
        return (r->v[i] & ~0xC000u) | ((r->v[i] & 0x3000u) << 2);
    case BES_REG_MEMSC: {
        uint32_t old = r->v[i];
        r->v[i] = 1;
        return !old;
    }
    case BES_REG_MEMSC_STATUS: {
        uint32_t st = 0;
        for (int k = 0; k < 4; k++) {
            st |= (!r->v[i - 4 + k]) << k;
        }
        return st;
    }
    default:
        return r->v[i];
    }
}

static void regfile_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesRegFile *r = opaque;
    unsigned i = off >> 2;

    if (!r->known[i]) {
        bes_unknown(r->name, r->base + off, true, size, value);
        return;
    }
    if (!r->clock_semantics) {
        r->v[i] = value;
    } else {
        switch (r->kind[i]) {
        case BES_REG_CLR:
        case BES_REG_PULSE:
            r->v[r->peer[i] >> 2] &= ~(uint32_t)value;
            break;
        case BES_REG_MEMSC:
            r->v[i] = 0;
            break;
        case BES_REG_WAKEUP:
            r->v[i] = value & ~0xC000u;
            break;
        case BES_REG_SET:
            r->v[i] |= value;
            break;
        default:
            r->v[i] = value;
        }
    }
    if (r->write_hook) {
        r->write_hook(r, off, value);
    }
}

static const MemoryRegionOps regfile_ops = {
    .read = regfile_read,
    .write = regfile_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static GPtrArray *g_regfiles;

static void regfile_reset(void *opaque)
{
    BesRegFile *r = opaque;
    uint32_t bootmode = r->v[0x38 >> 2];
    if (r->v_init) {
        memcpy(r->v, r->v_init, sizeof(r->v));
    }
    if (r->keep_bootmode) {
        r->v[0x38 >> 2] = bootmode;
    }
}

static void regfiles_snapshot(void)
{
    for (unsigned i = 0; g_regfiles && i < g_regfiles->len; i++) {
        BesRegFile *r = g_ptr_array_index(g_regfiles, i);
        r->v_init = g_memdup2(r->v, sizeof(r->v));
    }
}

static BesRegFile *regfile_new(BesTFTState *s, const char *name, hwaddr base)
{
    BesRegFile *r = g_new0(BesRegFile, 1);
    if (!g_regfiles) {
        g_regfiles = g_ptr_array_new();
    }
    g_ptr_array_add(g_regfiles, r);
    bes_on_reset(regfile_reset, r);
    r->s = s;
    r->name = name;
    r->base = base;
    memory_region_init_io(&r->mr, NULL, &regfile_ops, r, name, 0x1000);
    memory_region_add_subregion(get_system_memory(), base, &r->mr);
    return r;
}

static void regfile_allow_range(BesRegFile *r, unsigned lo, unsigned hi)
{
    for (unsigned o = lo; o < hi; o += 4) {
        r->known[o >> 2] = 1;
    }
}

static void regfile_allow_defs(BesRegFile *r, const BesRegDef *d, bool clock)
{
    r->clock_semantics = clock;
    for (; d->name; d++) {
        r->known[d->off >> 2] = 1;
        r->kind[d->off >> 2] = d->kind;
        r->peer[d->off >> 2] = d->peer;
    }
}

static BesRegFile *regfile_range(BesTFTState *s, const char *name, hwaddr base,
                                 unsigned lo, unsigned hi)
{
    BesRegFile *r = regfile_new(s, name, base);
    regfile_allow_range(r, lo, hi);
    return r;
}

static uint64_t gpio_read_hook(BesRegFile *r, hwaddr off, bool *handled)
{
    if (off == 0x50) {
        /* Unconnected inputs are pulled high.  GPIO30 (media amplifier enable) is pulled down on
         * the board: audio_set_pa(1) releases it to an input and checks that it reads 0. */
        const uint32_t pulled_down = 1u << 30;
        *handled = true;
        return (r->v[0] & r->v[1]) | (~pulled_down & ~r->v[1]);
    }
    return 0;
}

static void gpio_write_hook(BesRegFile *r, hwaddr off, uint32_t value)
{
    if (off == 0x4C) {
        r->v[0x40 >> 2] &= ~value;
        r->v[0x44 >> 2] &= ~value;
        r->v[0x4C >> 2] = 0;
    }
}

static void cache_write_hook(BesRegFile *r, hwaddr off, uint32_t value)
{
    switch (off) {
    case 4: case 12: case 24: case 52: case 56: case 64: case 0x80: case 0x84: case 0x88:
        r->v[off >> 2] = 0; /* self-clearing maintenance operations */
    }
}

/* ------------------------------------------------------------------ */
/* Analog register file behind ISPI                                    */
/* ------------------------------------------------------------------ */
typedef struct BesAnalog {
    int padding;
    bool phy;
    GHashTable *values; /* key (cs<<16|addr)+1 -> value+1 */
    /* PMU GPADC (cs 0 of the non-PHY ISPI): conversion-complete interrupt, AP NVIC 60. */
    qemu_irq gpadc_irq;
    QEMUTimer *gpadc_timer;
    uint64_t gpadc_conversions;
    /* DSI PHY (chip select 2 of the PHY ISPI): the PLL divider word in effect, 0 = never written */
    uint32_t dsi_pll;
} BesAnalog;

/*
 * PMU general-purpose ADC, as driven by hal_gpadc_* (AP 3.0.6.5):
 *   reg 29 (0x1D)  channel enables, bit i = channel 0..6
 *   reg 79 (0x4F)  bit 5 = start the enabled channels, bit 4 = start channel 7 (VBAT)
 *   reg 31 (0x1F)  interrupt enables (the driver's shadow is word_340706FA); 32 = second copy
 *   reg 81 (0x51)  conversion-done status, bit i; the handler writes back the enabled bits it
 *                  consumed to clear them
 *   reg 86+i       channel i result, reg 93 channel 7 result
 * A start completes 1 ms later with every enabled channel done and raises NVIC 60 until the
 * enabled status bits are cleared.  Results are a fixed mid-scale reading (0x200): the firmware only uses
 * these channels for slow board measurements (hardware-version strap, NTC, battery divider).
 */
#define GPADC_CHAN_EN   29
#define GPADC_IRQ_EN    31
#define GPADC_START     79
#define GPADC_STATUS    81
#define GPADC_DATA0     86
#define GPADC_DATA7     93
#define GPADC_READING   0x200

static void analog_set(BesAnalog *a, uint32_t cs, uint32_t addr, uint32_t v);
static uint32_t analog_get(BesAnalog *a, uint32_t cs, uint32_t addr);

static void gpadc_update_irq(BesAnalog *a)
{
    if (a->gpadc_irq) {
        qemu_set_irq(a->gpadc_irq,
                     (analog_get(a, 0, GPADC_STATUS) & analog_get(a, 0, GPADC_IRQ_EN) & 0x1FFF) != 0);
    }
}

static void gpadc_done_cb(void *opaque)
{
    BesAnalog *a = opaque;
    uint32_t start = analog_get(a, 0, GPADC_START);
    uint32_t status = analog_get(a, 0, GPADC_STATUS);
    if (start & 0x20) {
        uint32_t en = analog_get(a, 0, GPADC_CHAN_EN) & 0x7F;
        for (int i = 0; i < 7; i++) {
            if (en & (1u << i)) {
                analog_set(a, 0, GPADC_DATA0 + i, GPADC_READING);
                status |= 1u << i;
            }
        }
    }
    if (start & 0x10) {
        analog_set(a, 0, GPADC_DATA7, GPADC_READING);
        status |= 0x80;
    }
    analog_set(a, 0, GPADC_STATUS, status);
    a->gpadc_conversions++;
    gpadc_update_irq(a);
}

static uint32_t analog_get(BesAnalog *a, uint32_t cs, uint32_t addr)
{
    gpointer p = g_hash_table_lookup(a->values, GUINT_TO_POINTER(((cs << 16) | addr) + 1));
    return p ? GPOINTER_TO_UINT(p) - 1 : 0;
}

static void analog_set(BesAnalog *a, uint32_t cs, uint32_t addr, uint32_t v)
{
    g_hash_table_insert(a->values, GUINT_TO_POINTER(((cs << 16) | addr) + 1),
                        GUINT_TO_POINTER(v + 1));
}

static void analog_reset(BesAnalog *a)
{
    g_hash_table_remove_all(a->values);
    a->dsi_pll = 0;
    analog_set(a, 0, 0, 0x2030); /* chip identity */
}

static uint32_t analog_xfer(BesAnalog *a, uint32_t value, uint32_t cs_reg)
{
    uint32_t cs = (cs_reg >> 7) & 15;
    uint32_t addr = (value >> (16 + a->padding)) & 0x3FF;

    if (value & (1u << (26 + a->padding))) {
        uint32_t data = analog_get(a, cs, addr);
        if (a->phy && cs == 1 && addr == 3) {
            data = (data & ~0x7E40u) | 0x2040u;
        }
        return data << a->padding;
    }
    uint32_t data = (value >> a->padding) & 0xFFFF;
    if (cs == 0 && addr == 0 && data == 0x5FEE) {
        analog_reset(a);
    } else if (cs == 0 && addr == 0 && data == 0xCAFE) {
        /* no-op */
    } else if (a->gpadc_timer && cs == 0 && addr == GPADC_STATUS) {
        /* the handler writes the bits it consumed: clear them */
        analog_set(a, cs, addr, analog_get(a, cs, addr) & ~data);
        gpadc_update_irq(a);
    } else {
        analog_set(a, cs, addr, data);
        if (a->gpadc_timer && cs == 0 && addr == GPADC_START && (data & 0x30)) {
            timer_mod(a->gpadc_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 1000000);
        }
    }
    if (a->phy && cs == 2 && (addr == 0x0F || addr == 0x10 || addr == 0x1A) &&
        !(analog_get(a, 2, 0x1A) & 0x1000)) {
        /*
         * DSI PHY PLL: fractional-N, VCO = crystal x the 8.24 word in registers 0x0F (low) and
         * 0x10 (high).  The AP's pmu_open writes it before the PLL runs; its run-time retune
         * (dsi_pll_config) holds the word with register 0x1A bit 12 while it writes the two halves.
         */
        uint32_t word = analog_get(a, 2, 0x10) << 16 | analog_get(a, 2, 0x0F);
        if (word != a->dsi_pll) {
            a->dsi_pll = word;
            fprintf(stderr, "[bes] DSI PLL word 0x%08x: VCO %.1f MHz, %.1f Mbit/s a lane, pixel clock %.2f MHz / divider\n",
                    word, 24.0 * word / (1 << 24), 24.0 * word / (1 << 24) / 15, 24.0 * word / (1 << 24) / 20);
        }
    }
    if (cs == 3) {
        if (addr == 0x113 && (data & 1)) {
            analog_set(a, 3, 0x1B2, 0x400 | 512);
            analog_set(a, 3, 0x1B3, 512);
        } else if (addr == 0x112) {
            analog_set(a, 3, 0x1B2, 0);
        }
        if (addr == 0x110 && (data & 0x800)) {
            analog_set(a, 3, 0x1AF, 0x1000);
            analog_set(a, 3, 0x1B0, 0x1000);
        }
    }
    return 0;
}

typedef struct BesISPI {
    BesRegFile *rf;
    BesAnalog analog;
    uint32_t rx[64];
    unsigned rx_head, rx_count;
} BesISPI;

/* ISPI uses its own ops for clarity. */
static uint64_t ispi_mmio_read(void *opaque, hwaddr off, unsigned size)
{
    BesISPI *p = opaque;
    if (!p->rf->known[off >> 2]) {
        bes_unknown("ISPI", p->rf->base + off, false, size, 0);
        return 0;
    }
    switch (off) {
    case 0xC:
        return 3 | (p->rx_count ? 4 : 0);
    case 0x8:
        if (p->rx_count) {
            uint32_t v = p->rx[p->rx_head];
            p->rx_head = (p->rx_head + 1) % 64;
            p->rx_count--;
            return v;
        }
        return 0;
    case 0x34:
        return 0;
    case 0x38:
        return p->rx_count;
    default:
        return p->rf->v[off >> 2];
    }
}

static void ispi_mmio_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesISPI *p = opaque;
    if (!p->rf->known[off >> 2]) {
        bes_unknown("ISPI", p->rf->base + off, true, size, value);
        return;
    }
    p->rf->v[off >> 2] = value;
    if (off == 8) {
        uint32_t res = analog_xfer(&p->analog, value, p->rf->v[1]);
        if (p->rx_count < 64) {
            p->rx[(p->rx_head + p->rx_count) % 64] = res;
            p->rx_count++;
        }
    }
}

static const MemoryRegionOps ispi_ops = {
    .read = ispi_mmio_read,
    .write = ispi_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void ispi_reset(void *opaque)
{
    BesISPI *p = opaque;
    memset(p->rf->v, 0, sizeof(p->rf->v));
    p->rx_head = p->rx_count = 0;
    analog_reset(&p->analog);
    if (p->analog.gpadc_timer) {
        timer_del(p->analog.gpadc_timer);
        gpadc_update_irq(&p->analog);
    }
}

static BesISPI *ispi_new(BesTFTState *s, hwaddr base, int padding, bool phy)
{
    BesISPI *p = g_new0(BesISPI, 1);
    p->rf = g_new0(BesRegFile, 1);
    p->rf->base = base;
    p->rf->name = "ISPI";
    regfile_allow_defs(p->rf, bes_spi_regs, false);
    p->analog.padding = padding;
    p->analog.phy = phy;
    p->analog.values = g_hash_table_new(g_direct_hash, g_direct_equal);
    analog_reset(&p->analog);
    memory_region_init_io(&p->rf->mr, NULL, &ispi_ops, p, "bes.ispi", 0x1000);
    memory_region_add_subregion(get_system_memory(), base, &p->rf->mr);
    bes_on_reset(ispi_reset, p);
    return p;
}

/* ------------------------------------------------------------------ */
/* Dual timer (SP804-like), real-time on QEMU_CLOCK_VIRTUAL            */
/* ------------------------------------------------------------------ */
typedef struct BesTimerCh {
    uint32_t load, control, bg, raw;
    int64_t start_ns;
    uint64_t epochs;
} BesTimerCh;

typedef struct BesDualTimer {
    MemoryRegion mr;
    hwaddr base;
    uint64_t rate;
    BesTimerCh ch[2];
    QEMUTimer *timer;
    qemu_irq irq[2];      /* per channel; may be same line */
    bool combined;
} BesDualTimer;

static uint64_t dt_prescale(const BesTimerCh *t)
{
    static const uint64_t ps[4] = { 1, 16, 256, 256 };
    return ps[(t->control >> 2) & 3];
}

static uint64_t dt_elapsed(BesDualTimer *d, BesTimerCh *t, int64_t now)
{
    uint64_t ticks = muldiv64(now - t->start_ns, d->rate, NANOSECONDS_PER_SECOND);
    return ticks / dt_prescale(t);
}

static void dt_update_irq(BesDualTimer *d)
{
    if (d->combined) {
        bool lvl = false;
        for (int i = 0; i < 2; i++) {
            lvl |= d->ch[i].raw && (d->ch[i].control & 0x20);
        }
        qemu_set_irq(d->irq[0], lvl);
    } else {
        for (int i = 0; i < 2; i++) {
            qemu_set_irq(d->irq[i], d->ch[i].raw && (d->ch[i].control & 0x20));
        }
    }
}

static void dt_tick(BesDualTimer *d)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t next = INT64_MAX;

    for (int i = 0; i < 2; i++) {
        BesTimerCh *t = &d->ch[i];
        if (!(t->control & 0x80)) {
            continue;
        }
        uint64_t period = (uint64_t)t->load + 1;
        uint64_t count = dt_elapsed(d, t, now) / period;
        bool oneshot = t->control & 1;
        if (count > t->epochs && (!oneshot || !t->epochs)) {
            t->raw = 1;
            t->epochs = count;
        }
        if (!oneshot || !t->epochs) {
            uint64_t ticks = (t->epochs + 1) * period * dt_prescale(t);
            int64_t when = t->start_ns + muldiv64(ticks, NANOSECONDS_PER_SECOND, d->rate);
            if (when <= now) {
                when = now + 1;
            }
            next = MIN(next, when);
        }
    }
    dt_update_irq(d);
    if (next != INT64_MAX) {
        timer_mod(d->timer, next);
    } else {
        timer_del(d->timer);
    }
}

static void dt_cb(void *opaque)
{
    dt_tick(opaque);
}

static uint64_t dt_read(void *opaque, hwaddr off, unsigned size)
{
    BesDualTimer *d = opaque;
    unsigned idx = off / 0x20, reg = off % 0x20;
    if (idx >= 2 || reg > 24) {
        bes_unknown("TIMER", d->base + off, false, size, 0);
        return 0;
    }
    dt_tick(d);
    BesTimerCh *t = &d->ch[idx];
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t elapsed = (t->control & 0x80) ? dt_elapsed(d, t, now) : 0;
    uint64_t period = (uint64_t)t->load + 1;
    switch (reg) {
    case 0: return t->load;
    case 4:
        if (t->control & 1) {
            return elapsed >= t->load ? 0 : t->load - elapsed;
        }
        return ((uint64_t)t->load + period - (elapsed % period)) % period;
    case 8: return t->control;
    case 12: return 0;
    case 16: return t->raw;
    case 20: return (t->control & 0x20) ? t->raw : 0;
    case 24: return t->bg;
    }
    return 0;
}

static void dt_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesDualTimer *d = opaque;
    unsigned idx = off / 0x20, reg = off % 0x20;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (idx >= 2 || (reg != 0 && reg != 8 && reg != 12 && reg != 24)) {
        bes_unknown("TIMER", d->base + off, true, size, value);
        return;
    }
    BesTimerCh *t = &d->ch[idx];
    switch (reg) {
    case 0:
        t->load = value;
        t->start_ns = now;
        t->epochs = 0;
        break;
    case 8:
        if ((value & 0x80) && !(t->control & 0x80)) {
            t->start_ns = now;
            t->epochs = 0;
        }
        t->control = value;
        break;
    case 12:
        t->raw = 0;
        break;
    case 24:
        t->bg = value;
        break;
    }
    dt_tick(d);
}

static const MemoryRegionOps dt_ops = {
    .read = dt_read,
    .write = dt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void dt_reset(void *opaque)
{
    BesDualTimer *d = opaque;
    for (int i = 0; i < 2; i++) {
        memset(&d->ch[i], 0, sizeof(d->ch[i]));
        d->ch[i].load = 0xFFFFFFFF;
    }
    timer_del(d->timer);
    dt_update_irq(d);
}

static BesDualTimer *dualtimer_new(hwaddr base, uint64_t rate)
{
    BesDualTimer *d = g_new0(BesDualTimer, 1);
    d->base = base;
    d->rate = rate;
    for (int i = 0; i < 2; i++) {
        d->ch[i].load = 0xFFFFFFFF;
    }
    d->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, dt_cb, d);
    bes_on_reset(dt_reset, d);
    memory_region_init_io(&d->mr, NULL, &dt_ops, d, "bes.timer", 0x1000);
    memory_region_add_subregion(get_system_memory(), base, &d->mr);
    return d;
}

/* ------------------------------------------------------------------ */
/* SP805-style watchdog (never resets; reports RIS only)               */
/* ------------------------------------------------------------------ */
typedef struct BesWdt {
    MemoryRegion mr;
    hwaddr base;
    uint32_t load, control;
    bool locked;
    int64_t start_ns;
} BesWdt;

static uint64_t wdt_ticks(BesWdt *w)
{
    if (!(w->control & 1)) {
        return 0;
    }
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - w->start_ns,
                    AP_CLK_HZ, NANOSECONDS_PER_SECOND);
}

static uint64_t wdt_read(void *opaque, hwaddr off, unsigned size)
{
    BesWdt *w = opaque;
    uint64_t e = wdt_ticks(w);
    switch (off) {
    case 0: return w->load;
    case 4: return e >= w->load ? 0 : w->load - e;
    case 8: return w->control;
    case 12: return 0;
    case 16: return e > w->load;
    case 20: return e > w->load && (w->control & 1);
    case 0xC00: return w->locked;
    }
    bes_unknown("WDT", w->base + off, false, size, 0);
    return 0;
}

static void wdt_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesWdt *w = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    if (off == 0xC00) {
        w->locked = value != 0x1ACCE551;
    } else if (off == 0 || off == 8 || off == 12) {
        if (!w->locked) {
            if (off == 0) {
                w->load = value;
            } else if (off == 8) {
                w->control = value & 3;
            }
            w->start_ns = now;
        }
    } else {
        bes_unknown("WDT", w->base + off, true, size, value);
    }
}

static const MemoryRegionOps wdt_ops = {
    .read = wdt_read, .write = wdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void wdt_reset(void *opaque)
{
    BesWdt *w = opaque;
    w->load = 0xFFFFFFFF;
    w->control = 0;
    w->locked = true;
}

static void wdt_new(hwaddr base)
{
    BesWdt *w = g_new0(BesWdt, 1);
    w->base = base;
    w->load = 0xFFFFFFFF;
    w->locked = true;
    bes_on_reset(wdt_reset, w);
    memory_region_init_io(&w->mr, NULL, &wdt_ops, w, "bes.wdt", 0x1000);
    memory_region_add_subregion(get_system_memory(), base, &w->mr);
}

/* ------------------------------------------------------------------ */
/* Serial NOR (GD25Q128 profile) + BES NOR controller with remap       */
/* ------------------------------------------------------------------ */
typedef struct BesNOR {
    uint8_t *image;          /* host pointer to backing RAM */
    hwaddr hidden;           /* hidden physical alias for writes */
    bool selected;
    int command;             /* -1 none */
    uint8_t data[300];
    unsigned ndata;
    uint8_t status[3];
    uint64_t writes;
} BesNOR;

static const uint8_t nor_sfdp[] = {
    'S', 'F', 'D', 'P', 1, 1, 0, 0xff, 0, 1, 1, 9, 0x10, 0, 0, 0xff,
    0x01, 0x20, 0, 0, 0xff, 0xff, 0xff, 0x07, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0c, 0x20, 0x10, 0xd8, 0, 0, 0, 0,
};

static void nor_commit(BesNOR *n, uint32_t start, uint32_t len)
{
    /* Re-write through the hidden alias so translated code is invalidated. */
    address_space_write(&address_space_memory, n->hidden + start,
                        MEMTXATTRS_UNSPECIFIED, n->image + start, len);
}

static void nor_finish(BesNOR *n)
{
    int cmd = n->command;
    uint8_t *d = n->data;
    if (cmd < 0) {
        return;
    }
    if (cmd == 6) {
        n->status[0] |= 2;
    } else if (cmd == 4) {
        n->status[0] &= ~2;
    } else if (cmd == 0x99) {
        memset(n->status, 0, 3);
    } else if (cmd == 1 && (n->status[0] & 2)) {
        if (n->ndata) {
            n->status[0] = d[0] & 0xFC;
        }
        if (n->ndata > 1) {
            n->status[1] = d[1];
        }
    } else if ((cmd == 2 || cmd == 0x20 || cmd == 0x52 || cmd == 0xD8 ||
                cmd == 0xC7 || cmd == 0x60)
               && (n->status[0] & 2)) {
        if (cmd == 0xC7 || cmd == 0x60) {
            memset(n->image, 0xFF, 16 * MiB);
            nor_commit(n, 0, 16 * MiB);
        } else if (n->ndata >= 3) {
            uint32_t addr = ((d[0] << 16) | (d[1] << 8) | d[2]) % (16 * MiB);
            if (cmd == 2) {
                uint32_t page = addr & ~0xFFu;
                for (unsigned k = 3; k < n->ndata; k++) {
                    n->image[page | ((addr + k - 3) & 0xFF)] &= d[k];
                }
                nor_commit(n, page, 256);
            } else {
                uint32_t sz = cmd == 0x20 ? 4 * KiB : cmd == 0x52 ? 32 * KiB : 64 * KiB;
                addr &= ~(sz - 1);
                memset(n->image + addr, 0xFF, sz);
                nor_commit(n, addr, sz);
            }
        }
        n->writes++;
        n->status[0] &= ~2;
    }
}

static void nor_select(BesNOR *n, bool active)
{
    if (n->selected && !active) {
        nor_finish(n);
    }
    if (active && !n->selected) {
        n->command = -1;
        n->ndata = 0;
    }
    n->selected = active;
}

static uint8_t nor_exchange(BesNOR *n, uint8_t v)
{
    if (!n->selected) {
        return 0xFF;
    }
    if (n->command < 0) {
        n->command = v;
        return 0xFF;
    }
    unsigned idx = n->ndata;
    if (n->ndata < sizeof(n->data)) {
        n->data[n->ndata++] = v;
    } else {
        n->ndata++;
    }
    switch (n->command) {
    case 0x9F: { static const uint8_t id[3] = { 0xC8, 0x40, 0x18 }; return id[idx % 3]; }
    case 5: return n->status[0];
    case 0x35: return n->status[1];
    case 0x15: return n->status[2];
    case 0xAB: return idx >= 3 ? 0x17 : 0xFF;
    case 0x90: return idx >= 3 ? ((idx - 3) % 2 ? 0x17 : 0xC8) : 0xFF;
    case 3: case 0x0B: case 0x5A: {
        unsigned hdr = n->command == 3 ? 3 : 4;
        if (idx < hdr) {
            return 0xFF;
        }
        uint32_t addr = ((n->data[0] << 16) | (n->data[1] << 8) | n->data[2]) + idx - hdr;
        if (n->command == 0x5A) {
            return addr < sizeof(nor_sfdp) ? nor_sfdp[addr] : 0xFF;
        }
        return n->image[addr % (16 * MiB)];
    }
    }
    return 0xFF;
}

typedef struct BesNorCtl {
    MemoryRegion mr;
    hwaddr base;
    BesRegFile rf;            /* storage + known offsets */
    BesNOR nor;
    GByteArray *tx, *rx;
    unsigned rx_pos;
    int address_bytes;
    bool vwe;
    bool prog_active;
    uint32_t prog_addr, prog_left;
    /* remap */
    MemoryRegion *backing;    /* 16 MiB RAM */
    MemoryRegion view;        /* logical view container */
    MemoryRegion pieces[9];
    int npieces;
    uint32_t sec[4][3];
    int nsec;
} BesNorCtl;

static void norctl_build_view(BesNorCtl *c)
{
    uint32_t cuts[16];
    int ncuts = 0;

    memory_region_transaction_begin();
    for (int i = 0; i < c->npieces; i++) {
        memory_region_del_subregion(&c->view, &c->pieces[i]);
        object_unparent(OBJECT(&c->pieces[i]));
    }
    c->npieces = 0;
    cuts[ncuts++] = 0;
    cuts[ncuts++] = 16 * MiB;
    for (int i = 0; i < c->nsec; i++) {
        cuts[ncuts++] = c->sec[i][0];
        cuts[ncuts++] = c->sec[i][1] + 1;
    }
    /* sort + uniq */
    for (int i = 0; i < ncuts; i++) {
        for (int j = i + 1; j < ncuts; j++) {
            if (cuts[j] < cuts[i]) {
                uint32_t t = cuts[i]; cuts[i] = cuts[j]; cuts[j] = t;
            }
        }
    }
    for (int i = 0; i + 1 < ncuts; i++) {
        uint32_t lo = cuts[i], hi = cuts[i + 1], target = lo;
        if (hi <= lo) {
            continue;
        }
        for (int k = 0; k < c->nsec; k++) {
            if (c->sec[k][0] <= lo && lo <= c->sec[k][1]) {
                target = c->sec[k][2] + lo - c->sec[k][0];
            }
        }
        MemoryRegion *p = &c->pieces[c->npieces++];
        memory_region_init_alias(p, NULL, "bes.nor.piece", c->backing, target, hi - lo);
        memory_region_add_subregion(&c->view, lo, p);
    }
    memory_region_transaction_commit();
}

static void norctl_update_remap(BesNorCtl *c)
{
    uint32_t flags = c->rf.v[0xB0 >> 2];
    uint32_t sec[4][3];
    int nsec = 0;
    if (flags & 1) {
        for (int n = 0; n < 4; n++) {
            if (flags & (2 << n)) {
                sec[nsec][0] = c->rf.v[(0x70 + 4 * n) >> 2];
                sec[nsec][1] = c->rf.v[(0x80 + 4 * n) >> 2];
                sec[nsec][2] = c->rf.v[(0x90 + 4 * n) >> 2];
                if (sec[nsec][0] % 4096 || (sec[nsec][1] + 1) % 4096 ||
                    sec[nsec][1] >= 16 * MiB || sec[nsec][0] > sec[nsec][1] ||
                    sec[nsec][2] + (sec[nsec][1] - sec[nsec][0]) >= 16 * MiB) {
                    return; /* incomplete programming: keep old view */
                }
                nsec++;
            }
        }
    }
    if (nsec == c->nsec && !memcmp(sec, c->sec, sizeof(sec[0]) * nsec)) {
        return;
    }
    memcpy(c->sec, sec, sizeof(sec));
    c->nsec = nsec;
    fprintf(stderr, "[bes] NOR 0x%08" PRIx64 " remap: %d section(s)\n", (uint64_t)c->base, nsec);
    norctl_build_view(c);
}

static uint32_t norctl_addr(BesNorCtl *c, uint32_t v)
{
    for (int k = 0; k < c->nsec; k++) {
        if (c->sec[k][0] <= v && v <= c->sec[k][1]) {
            return c->sec[k][2] + v - c->sec[k][0];
        }
    }
    return v;
}

static void norctl_feed_program(BesNorCtl *c)
{
    if (!c->prog_active) {
        return;
    }
    unsigned avail = c->tx->len;
    unsigned k = 0;
    while (k < avail && c->prog_left) {
        nor_exchange(&c->nor, c->tx->data[k++]);
        c->prog_left--;
    }
    g_byte_array_remove_range(c->tx, 0, k);
    if (!c->prog_left) {
        nor_select(&c->nor, false);
        c->prog_active = false;
    }
}

static void rx_push(BesNorCtl *c, uint8_t b)
{
    g_byte_array_append(c->rx, &b, 1);
}

static void norctl_execute(BesNorCtl *c, uint32_t value)
{
    uint8_t op = value & 255;
    bool ext = c->rf.v[1] & 1;
    uint32_t txc = (c->rf.v[1] >> 12) & 0x1FFF;
    uint32_t count = ext ? (value >> 13) & 0x1FFF : txc;
    uint8_t sent[0x2000];
    uint32_t nsent = 0;

    if (ext) {
        nsent = MIN(txc, c->tx->len);
        memcpy(sent, c->tx->data, nsent);
        g_byte_array_remove_range(c->tx, 0, nsent);
    }
    if ((op == 2 || op == 0x32) && !ext) {
        uint32_t a = norctl_addr(c, value >> 8);
        c->prog_active = true;
        c->prog_addr = a;
        c->prog_left = count;
        nor_select(&c->nor, true);
        nor_exchange(&c->nor, 2);
        nor_exchange(&c->nor, a >> 16);
        nor_exchange(&c->nor, a >> 8);
        nor_exchange(&c->nor, a);
        norctl_feed_program(c);
        return;
    }
    if (op == 0x3B || op == 0x6B || op == 0xBB || op == 0xEB) {
        uint32_t a;
        if (ext) {
            a = 0;
            for (int i = 0; i < c->address_bytes && i < (int)nsent; i++) {
                a = (a << 8) | sent[i];
            }
        } else {
            a = value >> 8;
        }
        a = norctl_addr(c, a);
        for (uint32_t i = 0; i < count; i++) {
            rx_push(c, c->nor.image[(a + i) % (16 * MiB)]);
        }
        return;
    }
    if (op == 0x4B) {
        for (uint32_t i = 0; i < count; i++) {
            rx_push(c, 0);
        }
        return;
    }
    if (op == 0xFF || op == 0xF5 || op == 0x38) {
        return;
    }
    if (op == 0xB7 || op == 0xE9) {
        c->address_bytes = op == 0xB7 ? 4 : 3;
        return;
    }
    if (op == 0x50) {
        c->vwe = true;
        return;
    }
    if (op == 0x77 || op == 0xC0) {
        g_byte_array_set_size(c->tx, 0);
        return;
    }
    if (op == 0x31 || op == 0x11) {
        if (nsent && (c->vwe || (c->nor.status[0] & 2))) {
            c->nor.status[op == 0x31 ? 1 : 2] = sent[0];
            c->vwe = false;
            c->nor.status[0] &= ~2;
        }
        return;
    }
    if (op == 1 && c->vwe) {
        c->nor.status[0] |= 2;
        c->vwe = false;
    }
    nor_select(&c->nor, true);
    nor_exchange(&c->nor, op);
    bool addr_op = op == 3 || op == 0xB || op == 2 || op == 0x20 ||
                   op == 0x52 || op == 0xD8;
    if (ext) {
        if (addr_op && (int)nsent >= c->address_bytes) {
            uint32_t a = 0;
            for (int i = 0; i < c->address_bytes; i++) {
                a = (a << 8) | sent[i];
            }
            a = norctl_addr(c, a);
            for (int i = c->address_bytes - 1; i >= 0; i--) {
                sent[c->address_bytes - 1 - i] = a >> (8 * i);
            }
        }
        for (uint32_t i = 0; i < nsent; i++) {
            nor_exchange(&c->nor, sent[i]);
        }
    } else if (addr_op) {
        uint32_t a = norctl_addr(c, value >> 8);
        nor_exchange(&c->nor, a >> 16);
        nor_exchange(&c->nor, a >> 8);
        nor_exchange(&c->nor, a);
        if (op == 0xB) {
            nor_exchange(&c->nor, 0);
        }
    }
    for (uint32_t i = 0; i < count; i++) {
        rx_push(c, nor_exchange(&c->nor, 0));
    }
    nor_select(&c->nor, false);
}

static unsigned norctl_rx_avail(BesNorCtl *c)
{
    return c->rx->len - c->rx_pos;
}

static uint64_t norctl_read(void *opaque, hwaddr off, unsigned size)
{
    BesNorCtl *c = opaque;
    if (!c->rf.known[off >> 2]) {
        bes_unknown("NORCTL", c->base + off, false, size, 0);
        return 0;
    }
    if (off == 0xC) {
        unsigned width = 1u << ((c->rf.v[0x204 >> 2] >> 17) & 3);
        unsigned cnt = MIN(15, (norctl_rx_avail(c) + width - 1) / width);
        return (31 << 8) | (cnt << 4) | (norctl_rx_avail(c) ? 0 : 8);
    }
    if (off == 0x10) {
        unsigned width = 1u << ((c->rf.v[0x204 >> 2] >> 17) & 3);
        uint32_t v = 0;
        for (unsigned i = 0; i < width; i++) {
            uint8_t b = 0;
            if (norctl_rx_avail(c)) {
                b = c->rx->data[c->rx_pos++];
            }
            v |= (uint32_t)b << (8 * i);
        }
        if (c->rx_pos == c->rx->len) {
            g_byte_array_set_size(c->rx, 0);
            c->rx_pos = 0;
        }
        return v;
    }
    return c->rf.v[off >> 2];
}

static void norctl_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesNorCtl *c = opaque;
    if (!c->rf.known[off >> 2]) {
        bes_unknown("NORCTL", c->base + off, true, size, value);
        return;
    }
    if (off == 8) {
        uint8_t b[4];
        for (unsigned i = 0; i < size; i++) {
            b[i] = value >> (8 * i);
        }
        g_byte_array_append(c->tx, b, size);
        norctl_feed_program(c);
    } else if (off == 0x18) {
        if (value & 1) {
            g_byte_array_set_size(c->rx, 0);
            c->rx_pos = 0;
        }
        if (value & 2) {
            g_byte_array_set_size(c->tx, 0);
        }
    } else {
        c->rf.v[off >> 2] = value;
        if (off == 0xB0 || (off >= 0x70 && off <= 0x9C)) {
            norctl_update_remap(c);
        }
        if (off == 0) {
            norctl_execute(c, value);
        }
    }
}

static const MemoryRegionOps norctl_ops = {
    .read = norctl_read, .write = norctl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ */
/* PSRAM / UHS controller + PHY                                        */
/* ------------------------------------------------------------------ */
typedef struct BesPsram {
    MemoryRegion mr, phy_mr;
    hwaddr base, phy_base;
    bool uhs;
    unsigned fifo_cap;
    BesRegFile rf, phy;
    uint32_t tx[64]; unsigned ntx;
    uint32_t rx[4096]; unsigned rx_head, nrx;
    GHashTable *mode;
    MemoryRegion *bank;
    hwaddr bank_phys;
    bool sleeping;
} BesPsram;

static void ps_rx_push(BesPsram *p, uint32_t v)
{
    if (p->nrx < 4096) {
        p->rx[(p->rx_head + p->nrx++) % 4096] = v;
    }
}

static uint32_t ps_tx_pop(BesPsram *p)
{
    uint32_t v = p->tx[0];
    memmove(p->tx, p->tx + 1, (p->ntx - 1) * 4);
    p->ntx--;
    return v;
}

static void psram_command(BesPsram *p, uint32_t cmd)
{
    uint32_t addr = p->rf.v[8 >> 2], len = p->rf.v[12 >> 2];
    switch (cmd) {
    case 0: case 32: case 255: case 64: case 128: case 8: case 9: case 16:
        if (cmd == 9 || cmd == 16) {
            p->sleeping = true;
        } else if (cmd == 32 || cmd == 255 || cmd == 64) {
            p->sleeping = false;
        }
        return;
    case 5: case 37: case 69: case 133:
        if (p->ntx) {
            g_hash_table_insert(p->mode, GUINT_TO_POINTER(addr + 1),
                                GUINT_TO_POINTER(ps_tx_pop(p) + 1ull));
        }
        return;
    case 6: {
        gpointer v = g_hash_table_lookup(p->mode, GUINT_TO_POINTER(addr + 1));
        for (uint32_t i = 0; i < len; i++) {
            ps_rx_push(p, v ? GPOINTER_TO_UINT(v) - 1 : 0);
        }
        return;
    }
    case 1: case 2: {
        uint32_t off = addr & 0x3FFFFFF;
        if (off + len * 4 > memory_region_size(p->bank)) {
            bes_unknown("PSRAM-xfer-range", addr, cmd == 1, len, cmd);
            return;
        }
        for (uint32_t i = 0; i < len; i++) {
            uint32_t w;
            if (cmd == 1) {
                if (!p->ntx) {
                    return;
                }
                w = cpu_to_le32(ps_tx_pop(p));
                address_space_write(&address_space_memory, p->bank_phys + off + i * 4,
                                    MEMTXATTRS_UNSPECIFIED, &w, 4);
            } else {
                address_space_read(&address_space_memory, p->bank_phys + off + i * 4,
                                   MEMTXATTRS_UNSPECIFIED, &w, 4);
                ps_rx_push(p, le32_to_cpu(w));
            }
        }
        return;
    }
    default:
        bes_unknown("PSRAM-cmd", p->base, true, 4, cmd);
    }
}

static uint64_t psram_read(void *opaque, hwaddr off, unsigned size)
{
    BesPsram *p = opaque;
    if (!p->rf.known[off >> 2]) {
        bes_unknown(p->uhs ? "UHS" : "PSRAM", p->base + off, false, size, 0);
        return 0;
    }
    if (off == 0x404) {
        return ((uint32_t)!p->nrx << 1) | (MIN(15, p->nrx) << 2) |
               ((p->fifo_cap > p->ntx ? p->fifo_cap - p->ntx : 0) << 7) |
               (p->sleeping ? 0x20000 : 0);
    }
    if (off == 0x18) {
        if (p->nrx) {
            uint32_t v = p->rx[p->rx_head];
            p->rx_head = (p->rx_head + 1) % 4096;
            p->nrx--;
            return v;
        }
        return 0;
    }
    return p->rf.v[off >> 2];
}

static void psram_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesPsram *p = opaque;
    if (!p->rf.known[off >> 2]) {
        bes_unknown(p->uhs ? "UHS" : "PSRAM", p->base + off, true, size, value);
        return;
    }
    p->rf.v[off >> 2] = value;
    if (off == 0x14) {
        if (p->ntx < 64) {
            p->tx[p->ntx++] = value;
        }
    } else if (off == 0x1C) {
        if (value & 1) {
            p->nrx = 0;
        }
        if (value & 2) {
            p->ntx = 0;
        }
    } else if (off == 4) {
        psram_command(p, value);
    }
}

static uint64_t psphy_read(void *opaque, hwaddr off, unsigned size)
{
    BesPsram *p = opaque;
    if (!p->phy.known[off >> 2]) {
        bes_unknown("PSRAM-PHY", p->phy_base + off, false, size, 0);
        return 0;
    }
    return p->phy.v[off >> 2];
}

static void psphy_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesPsram *p = opaque;
    if (!p->phy.known[off >> 2]) {
        bes_unknown("PSRAM-PHY", p->phy_base + off, true, size, value);
        return;
    }
    p->phy.v[off >> 2] = value;
    if (off == 0x50 && (value & 1)) {
        p->phy.v[0x58 >> 2] = 0x60;
    }
}

static const MemoryRegionOps psram_ops = {
    .read = psram_read, .write = psram_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static const MemoryRegionOps psphy_ops = {
    .read = psphy_read, .write = psphy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void psram_reset(void *opaque)
{
    BesPsram *p = opaque;
    memset(p->rf.v, 0, sizeof(p->rf.v));
    memset(p->phy.v, 0, sizeof(p->phy.v));
    p->ntx = p->nrx = p->rx_head = 0;
    p->sleeping = false;
    g_hash_table_remove_all(p->mode);
    if (p->uhs) {
        g_hash_table_insert(p->mode, GUINT_TO_POINTER(33), GUINT_TO_POINTER(0x00FF00FF + 1));
        g_hash_table_insert(p->mode, GUINT_TO_POINTER(41), GUINT_TO_POINTER(0xFFFF0000u + 1));
    }
}

static BesPsram *psram_new(hwaddr base, hwaddr phy_base, bool uhs,
                           MemoryRegion *bank, hwaddr bank_phys)
{
    BesPsram *p = g_new0(BesPsram, 1);
    p->base = base;
    p->phy_base = phy_base;
    p->uhs = uhs;
    p->fifo_cap = uhs ? 4 : 8;
    p->bank = bank;
    p->bank_phys = bank_phys;
    p->mode = g_hash_table_new(g_direct_hash, g_direct_equal);
    if (uhs) {
        g_hash_table_insert(p->mode, GUINT_TO_POINTER(33), GUINT_TO_POINTER(0x00FF00FF + 1));
        g_hash_table_insert(p->mode, GUINT_TO_POINTER(41), GUINT_TO_POINTER(0xFFFF0000u + 1));
    }
    regfile_allow_defs(&p->rf, uhs ? bes_uhs_regs : bes_psram_regs, false);
    regfile_allow_defs(&p->phy, bes_psram_phy_regs, false);
    bes_on_reset(psram_reset, p);
    memory_region_init_io(&p->mr, NULL, &psram_ops, p, "bes.psram", 0x1000);
    memory_region_add_subregion(get_system_memory(), base, &p->mr);
    if (phy_base) {
        memory_region_init_io(&p->phy_mr, NULL, &psphy_ops, p, "bes.psram-phy", 0x1000);
        memory_region_add_subregion(get_system_memory(), phy_base, &p->phy_mr);
    }
    return p;
}

/* ------------------------------------------------------------------ */
/* PL080-like DMA (memory/memory and memory->peripheral)               */
/* ------------------------------------------------------------------ */
typedef struct BesDMA {
    MemoryRegion mr;
    hwaddr base;
    qemu_irq irq;
    uint32_t v[0x400];
    QEMUTimer *nc_timer;
} BesDMA;

#define DV(o) d->v[(o) >> 2]

static void dma_service_rx(BesDMA *d);

static void dma_update_irq(BesDMA *d)
{
    qemu_set_irq(d->irq, (DV(4) | DV(12)) != 0);
}

/* Internal codec + its DMA channels, for audio tests only.
 * Enabled by BES2003_QA_MIC_INPUT (raw 16 kHz S16 mono, looped) and BES2003_QA_SPEAKER_OUTPUT
 * (raw samples the AP plays); without them the codec stays unmodelled as before. */
#define NC_CODEC_BASE 0x40380000u
#define NC_CODEC_FIFO (NC_CODEC_BASE + 0x1cu)
#define NC_SAMPLE_NS (SCALE_MS / 16)   /* 16 kHz S16 mono: one halfword per sample */
#define NC_CHUNK_NS (10 * SCALE_MS)     /* first tick after a channel starts */
static uint8_t nc_codec_regs[0x1000];
static FILE *nc_mic_source;
static FILE *nc_speaker_sink;
static bool nc_model_enabled;

static bool nc_audio_channel(BesDMA *d, hwaddr b)
{
    uint32_t cfg = DV(b + 0x10);
    uint32_t flow = (cfg >> 11) & 7;
    return nc_model_enabled && d->base == 0x40120000 &&
           ((flow == 1 && DV(b + 4) == NC_CODEC_FIFO) ||
            (flow == 2 && DV(b) == NC_CODEC_FIFO));
}

static bool nc_read_input(uint8_t *dst, size_t n)
{
    size_t used = 0;
    while (used < n) {
        size_t got = fread(dst + used, 1, n - used, nc_mic_source);
        used += got;
        if (!got) {
            if (!feof(nc_mic_source) || ftell(nc_mic_source) <= 0) {
                return false;
            }
            rewind(nc_mic_source);
        }
    }
    return true;
}

static void nc_audio_tick(void *opaque)
{
    BesDMA *d = opaque;
    bool active = false;
    int64_t period = 0;
    for (int ch = 0; ch < 8; ++ch) {
        hwaddr b = 0x100 + ch * 0x20;
        uint32_t cfg = DV(b + 16);
        if (!(cfg & 1) || (cfg & (1u << 18)) || !nc_audio_channel(d, b))
            continue;
        uint32_t ctl = DV(b + 12);
        uint32_t count = ctl & 0xfff;
        uint8_t bytes[4096];
        if (!count || count > sizeof(bytes)/2 || ((ctl >> 18) & 7) != 1 || ((ctl >> 21) & 7) != 1) {
            fprintf(stderr, "[nc-codec] unsupported DMA frame count=%u sourceWidth=%u destWidth=%u\n",
                    count, (ctl >> 18) & 7, (ctl >> 21) & 7);
            DV(b + 16) &= ~1u;
            continue;
        }
        bool capture = DV(b) == NC_CODEC_FIFO;
        if (!period || (int64_t)count * NC_SAMPLE_NS < period)
            period = (int64_t)count * NC_SAMPLE_NS;
        if (capture) {
            if (!nc_read_input(bytes, count * 2)) {
                fprintf(stderr, "[nc-codec] synthetic microphone input unavailable\n");
                DV(b+16) &= ~1u;
                continue;
            }
            address_space_write(&address_space_memory, DV(b + 4), MEMTXATTRS_UNSPECIFIED,
                                bytes, count * 2);
        } else {
            address_space_read(&address_space_memory, DV(b), MEMTXATTRS_UNSPECIFIED,
                               bytes, count * 2);
            if (fwrite(bytes, 1, count * 2, nc_speaker_sink) != count * 2) {
                fprintf(stderr, "[nc-codec] synthetic speaker sink unavailable\n");
                DV(b+16) &= ~1u;
                continue;
            }
            fflush(nc_speaker_sink);
        }
        uint32_t next = DV(b+8);
        if (next) {
            uint32_t desc[4];
            address_space_read(&address_space_memory, next & ~3u, MEMTXATTRS_UNSPECIFIED,
                               desc, sizeof(desc));
            for (int i = 0; i < 4; ++i) DV(b + 4*i) = le32_to_cpu(desc[i]);
            active = true;
        } else {
            DV(b+16) &= ~1u;
        }
        if (ctl & (1u << 31)) {
            DV(0x14) |= 1u << ch;
            if (cfg & (1u << 15)) DV(4) |= 1u << ch;
        }
    }
    dma_update_irq(d);
    if (active)
        timer_mod(d->nc_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + (period ? period : NC_CHUNK_NS));
}

static void nc_audio_init(BesDMA *d)
{
    if (d->base != 0x40120000) return;
    const char *source = getenv("BES2003_QA_MIC_INPUT");
    const char *sink = getenv("BES2003_QA_SPEAKER_OUTPUT");
    if (!source || !sink) return;
    if (strcmp(source, sink) == 0)
        error_report("the BES fixture needs separate microphone and speaker files");
    else {
        nc_mic_source = fopen(source, "rb");
        nc_speaker_sink = fopen(sink, "wb");
        nc_model_enabled = nc_mic_source && nc_speaker_sink;
    }
    if (!nc_model_enabled)
        exit(EXIT_FAILURE);
    d->nc_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, nc_audio_tick, d);
}

static void dma_execute(BesDMA *d, int ch)
{
    hwaddr b = 0x100 + ch * 0x20;
    uint32_t config = DV(b + 16);
    uint32_t flow = (config >> 11) & 7;
    if (nc_audio_channel(d, b)) {
        if (!timer_pending(d->nc_timer))
            timer_mod(d->nc_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + NC_CHUNK_NS);
        return;
    }
    if (flow == 2 || flow == 6) {
        return; /* peripheral RX: not yet modelled */
    }
    for (int guard = 0; guard < 100000; guard++) {
        uint32_t src = DV(b), dst = DV(b + 4), lli = DV(b + 8), control = DV(b + 12);
        uint32_t count = control & 0xFFF;
        uint32_t sw = 1u << ((control >> 18) & 7), dw = 1u << ((control >> 21) & 7);
        bool sinc = control & (1u << 26), dinc = control & (1u << 27);
        if (sw > 4 || dw > 4) {
            bes_unknown("DMA-width", d->base + b, true, 4, control);
            return;
        }
        if (flow == 0 && sw == dw && sinc && dinc) {
            g_autofree uint8_t *buf = g_malloc(count * sw);
            address_space_read(&address_space_memory, src, MEMTXATTRS_UNSPECIFIED, buf, count * sw);
            address_space_write(&address_space_memory, dst, MEMTXATTRS_UNSPECIFIED, buf, count * sw);
        } else if (flow == 0 || flow == 1 || flow == 5) {
            for (uint32_t i = 0; i < count; i++) {
                uint32_t val = 0;
                address_space_read(&address_space_memory, src + (sinc ? i * sw : 0),
                                   MEMTXATTRS_UNSPECIFIED, &val, sw);
                address_space_write(&address_space_memory, dst + (dinc ? i * dw : 0),
                                    MEMTXATTRS_UNSPECIFIED, &val, dw);
            }
        } else {
            bes_unknown("DMA-flow", d->base + b, true, 4, flow);
            return;
        }
        DV(b) = src + (sinc ? count * sw : 0);
        DV(b + 4) = dst + (dinc ? count * dw : 0);
        DV(b + 12) = control & ~0xFFFu;
        if (control & (1u << 31)) {
            DV(0x14) |= 1u << ch;
            if (config & (1u << 15)) {
                DV(4) |= 1u << ch;
            }
        }
        if (!lli) {
            DV(b + 16) &= ~1u;
            break;
        }
        uint32_t desc[4];
        address_space_read(&address_space_memory, lli & ~3u, MEMTXATTRS_UNSPECIFIED, desc, 16);
        for (int i = 0; i < 4; i++) {
            DV(b + i * 4) = le32_to_cpu(desc[i]);
        }
    }
    dma_update_irq(d);
}

static uint64_t dma_read(void *opaque, hwaddr off, unsigned size)
{
    BesDMA *d = opaque;
    if (off == 0) {
        return DV(4) | DV(12);
    }
    if (off == 0x1C) {
        uint32_t v = 0;
        for (int i = 0; i < 8; i++) {
            v |= (DV(0x110 + i * 0x20) & 1) << i;
        }
        return v;
    }
    if (off < 0x38 || (off >= 0x100 && off < 0x200 && (off & 0x1F) < 0x14) ||
        (off >= 0x200 && off < 0x300)) {
        return DV(off);
    }
    bes_unknown("DMA", d->base + off, false, size, 0);
    return 0;
}

static void dma_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesDMA *d = opaque;
    if (off == 8) {
        DV(4) &= ~value;
        DV(0x14) &= ~value;
    } else if (off == 16) {
        DV(12) &= ~value;
        DV(0x18) &= ~value;
    } else if (off < 0x38 || (off >= 0x100 && off < 0x200 && (off & 0x1F) < 0x14) ||
               (off >= 0x200 && off < 0x300)) {
        DV(off) = value;
        if (off >= 0x110 && off <= 0x1F0 && (off - 0x110) % 0x20 == 0 && (value & 1)) {
            dma_execute(d, (off - 0x110) / 0x20);
            dma_service_rx(d);
        }
    } else {
        bes_unknown("DMA", d->base + off, true, size, value);
    }
    dma_update_irq(d);
}

static const MemoryRegionOps dma_ops = {
    .read = dma_read, .write = dma_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void dma_reset(void *opaque)
{
    BesDMA *d = opaque;
    memset(d->v, 0, sizeof(d->v));
    dma_update_irq(d);
}

static BesDMA *dma_new(hwaddr base, qemu_irq irq)
{
    BesDMA *d = g_new0(BesDMA, 1);
    bes_on_reset(dma_reset, d);
    d->base = base;
    d->irq = irq;
    nc_audio_init(d);
    memory_region_init_io(&d->mr, NULL, &dma_ops, d, "bes.dma", 0x1000);
    memory_region_add_subregion(get_system_memory(), base, &d->mr);
    return d;
}

/* ------------------------------------------------------------------ */
/* BES UART (PL011-like register profile from bes.py) + RX DMA         */
/* ------------------------------------------------------------------ */
#define UART_RXBUF 4096

typedef struct BesUart {
    MemoryRegion mr;
    hwaddr base;
    CharBackend chr;
    qemu_irq irq;
    uint32_t v[0x16];          /* offsets 0..0x54 */
    uint8_t rx[UART_RXBUF];
    unsigned rx_head, rx_count;
    unsigned avail;            /* bytes already clocked in at the baud rate */
    int64_t line_ns;           /* virtual time up to which the line was sampled */
    QEMUTimer *rto;            /* receive timeout */
    QEMUTimer *line;           /* serial line pacing */
    uint64_t tx_bytes, rx_bytes;
} BesUart;

#define UV(o) u->v[(o) >> 2]

static BesUart *g_uarts[4];
static void (*bes_uart_baud_hook)(int index, uint32_t ibrd, uint32_t fbrd);
static BesDMA *g_dmas[2];

static bool uart_known(hwaddr off)
{
    return off <= 0x54 && (off <= 4 || off >= 0x18) && off != 0x1C;
}

static void uart_update(BesUart *u)
{
    qemu_set_irq(u->irq, (UV(0x38) & UV(0x3C)) != 0);
}

static int uart_rx_pop(BesUart *u)
{
    if (!u->avail) {
        return -1;
    }
    int b = u->rx[u->rx_head];
    u->rx_head = (u->rx_head + 1) % UART_RXBUF;
    u->rx_count--;
    u->avail--;
    if (!u->avail) {
        UV(0x3C) &= ~0x10u;
    }
    return b;
}

static double uart_baud(BesUart *u)
{
    double div = UV(0x24) + UV(0x28) / 64.0;
    return div ? 24000000.0 / (16 * div) : 115200;
}

static uint64_t uart_read(void *opaque, hwaddr off, unsigned size)
{
    BesUart *u = opaque;
    if (!uart_known(off)) {
        bes_unknown("UART", u->base + off, false, size, 0);
        return 0;
    }
    switch (off) {
    case 0x18:
        return 0x80 | (u->avail ? 0 : 0x10);
    case 0x00: {
        int b = uart_rx_pop(u);
        uart_update(u);
        qemu_chr_fe_accept_input(&u->chr);
        return b < 0 ? 0 : b;
    }
    case 0x40:
        return UV(0x38) & UV(0x3C);
    }
    return UV(off);
}

static void uart_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesUart *u = opaque;
    if (!uart_known(off)) {
        bes_unknown("UART", u->base + off, true, size, value);
        return;
    }
    switch (off) {
    case 0x00: {
        uint8_t c = value;
        qemu_chr_fe_write_all(&u->chr, &c, 1);
        u->tx_bytes++;
        break;
    }
    case 0x04:
        UV(4) = 0;
        break;
    case 0x44:
        UV(0x3C) &= ~(uint32_t)value;
        break;
    default:
        UV(off) = value;
    }
    if (off == 0x38) {
        if (value & 0x20) {
            UV(0x3C) |= 0x20;
        } else {
            UV(0x3C) &= ~0x20u;
        }
    }
    if (off == 0x48 && (value & 1)) {
        for (int i = 0; i < 2; i++) {
            if (g_dmas[i]) {
                dma_service_rx(g_dmas[i]);
            }
        }
    }
    if ((off == 0x24 || off == 0x28) && bes_uart_baud_hook) {
        for (int i = 0; i < 4; i++) {
            if (g_uarts[i] == u) {
                bes_uart_baud_hook(i, UV(0x24), UV(0x28));
            }
        }
    }
    uart_update(u);
}

static const MemoryRegionOps uart_ops = {
    .read = uart_read, .write = uart_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static int uart_can_receive(void *opaque)
{
    BesUart *u = opaque;
    return UART_RXBUF - u->rx_count;
}

static void uart_rto_cb(void *opaque)
{
    BesUart *u = opaque;
    UV(0x3C) |= 0x40;
    uart_update(u);
}

/*
 * Bytes from the chardev sit "on the wire" and reach the receiver at the baud
 * rate the firmware programmed, in guest virtual time.  A host-side burst (or
 * a stalled emulator thread) therefore cannot overrun the firmware's DMA ring.
 */
static void uart_line_cb(void *opaque)
{
    BesUart *u = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    double byte_ns = 1e10 / uart_baud(u);
    unsigned n = (now - u->line_ns) / byte_ns;

    if (n > u->rx_count - u->avail) {
        n = u->rx_count - u->avail;
        u->line_ns = now;
    } else {
        u->line_ns += (int64_t)(n * byte_ns);
    }
    if (n) {
        u->avail += n;
        u->rx_bytes += n;
        UV(0x3C) |= 0x10;
        timer_mod(u->rto, now + (int64_t)(3.2 * byte_ns) + 1);   /* 32 bit times idle */
        for (int i = 0; i < 2; i++) {
            if (g_dmas[i]) {
                dma_service_rx(g_dmas[i]);
            }
        }
        uart_update(u);
    }
    if (u->rx_count > u->avail) {
        timer_mod(u->line, now + MAX((int64_t)byte_ns, 200 * SCALE_US));
    }
    qemu_chr_fe_accept_input(&u->chr);
}

static void uart_receive(void *opaque, const uint8_t *buf, int size)
{
    BesUart *u = opaque;
    bool idle = u->rx_count == u->avail;
    for (int i = 0; i < size && u->rx_count < UART_RXBUF; i++) {
        u->rx[(u->rx_head + u->rx_count++) % UART_RXBUF] = buf[i];
    }
    if (idle) {
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        u->line_ns = now;
        timer_mod(u->line, now + (int64_t)(1e10 / uart_baud(u)));
    }
}

static void uart_reset(void *opaque)
{
    BesUart *u = opaque;
    memset(u->v, 0, sizeof(u->v));
    u->rx_head = u->rx_count = u->avail = 0;
    timer_del(u->rto);
    timer_del(u->line);
    uart_update(u);
}

static BesUart *uart_new(hwaddr base, qemu_irq irq, Chardev *chr)
{
    BesUart *u = g_new0(BesUart, 1);
    bes_on_reset(uart_reset, u);
    u->base = base;
    u->irq = irq;
    u->rto = timer_new_ns(QEMU_CLOCK_VIRTUAL, uart_rto_cb, u);
    u->line = timer_new_ns(QEMU_CLOCK_VIRTUAL, uart_line_cb, u);
    memory_region_init_io(&u->mr, NULL, &uart_ops, u, "bes.uart", 0x1000);
    memory_region_add_subregion(get_system_memory(), base, &u->mr);
    if (chr) {
        qemu_chr_fe_init(&u->chr, chr, &error_abort);
        qemu_chr_fe_set_handlers(&u->chr, uart_can_receive, uart_receive, NULL, NULL,
                                 u, NULL, true);
    }
    return u;
}

/* Peripheral-to-memory DMA from a BES UART (port of bes_dma.py service_rx). */
static void dma_service_rx(BesDMA *d)
{
    for (int ch = 0; ch < 8; ch++) {
        hwaddr b = 0x100 + ch * 0x20;
        uint32_t config = DV(b + 16);
        uint32_t flow = (config >> 11) & 7;
        if (!(config & 1) || (flow != 2 && flow != 6)) {
            continue;
        }
        BesUart *u = NULL;
        for (int i = 0; i < 4; i++) {
            if (g_uarts[i] && g_uarts[i]->base == DV(b)) {
                u = g_uarts[i];
            }
        }
        if (!u || !(UV(0x48) & 1)) {
            continue;
        }
        for (int steps = 0; u->avail && (DV(b + 12) & 0xFFF) && steps < 4096; steps++) {
            uint32_t control = DV(b + 12);
            uint32_t dw = 1u << ((control >> 21) & 7);
            uint32_t dst = DV(b + 4);
            uint32_t val = uart_rx_pop(u);
            address_space_write(&address_space_memory, dst, MEMTXATTRS_UNSPECIFIED, &val, dw);
            if (control & (1u << 27)) {
                DV(b + 4) += dw;
            }
            DV(b + 12) = control - 1;
            if (!(DV(b + 12) & 0xFFF)) {
                if (control & (1u << 31)) {
                    DV(0x14) |= 1u << ch;
                    if (config & (1u << 15)) {
                        DV(4) |= 1u << ch;
                    }
                }
                uint32_t lli = DV(b + 8);
                if (!lli) {
                    DV(b + 16) &= ~1u;
                    break;
                }
                uint32_t desc[4];
                address_space_read(&address_space_memory, lli & ~3u, MEMTXATTRS_UNSPECIFIED, desc, 16);
                for (int i = 0; i < 4; i++) {
                    DV(b + i * 4) = le32_to_cpu(desc[i]);
                }
            }
        }
        uart_update(u);
        qemu_chr_fe_accept_input(&u->chr);
    }
    dma_update_irq(d);
}

/* ------------------------------------------------------------------ */
/* TRANSQ mailbox endpoint                                             */
/* ------------------------------------------------------------------ */
typedef struct BesTransq BesTransq;
struct BesTransq {
    MemoryRegion mr;
    hwaddr base;
    const char *label;
    int slots;
    uint32_t regs[0x210 / 4];
    uint32_t ws[64][2], rs[64][2];
    uint64_t raw, done, error;
    uint64_t tx_count, ack_count;
    qemu_irq remote_irq, local_irq;
    void (*kick)(struct BesTransq *t);
};

#define TQ(o) t->regs[(o) >> 2]

static uint64_t tq_mask(BesTransq *t, hwaddr lo, hwaddr hi)
{
    return TQ(lo) | ((uint64_t)TQ(hi) << 32);
}

static void tq_signal(BesTransq *t)
{
    uint32_t control = TQ(0);
    qemu_set_irq(t->remote_irq, (control & 4) && (t->raw & tq_mask(t, 4, 0x1D0)));
    qemu_set_irq(t->local_irq,
                 ((control & 2) && (t->done & tq_mask(t, 12, 0x1D8))) ||
                 ((control & 1) && (t->error & tq_mask(t, 20, 0x1E0))));
}

static bool tq_plain(hwaddr off)
{
    static const uint16_t list[] = { 0, 4, 8, 12, 16, 20, 24, 0x20, 0x24, 0x1D0, 0x1D4,
        0x1D8, 0x1DC, 0x1E0, 0x1E4, 0x1E8, 0x1EC, 0x1F0, 0x1F4, 0x200, 0x204 };
    for (unsigned i = 0; i < ARRAY_SIZE(list); i++) {
        if (list[i] == off) {
            return true;
        }
    }
    return false;
}

static uint64_t tq_read(void *opaque, hwaddr off, unsigned size)
{
    BesTransq *t = opaque;
    if (off >= 0x30 && off < 0x30 + t->slots * 8) {
        return t->ws[(off - 0x30) / 8][((off - 0x30) % 8) / 4];
    }
    if (off >= 0x230 && off < 0x230 + t->slots * 8) {
        return t->rs[(off - 0x230) / 8][((off - 0x230) % 8) / 4];
    }
    switch (off) {
    case 0x200: return (uint32_t)t->raw;
    case 0x1F0: return t->raw >> 32;
    case 0x204: return (uint32_t)(t->raw & tq_mask(t, 4, 0x1D0));
    case 0x1F4: return (t->raw & tq_mask(t, 4, 0x1D0)) >> 32;
    case 0x10: return (uint32_t)t->done;
    case 0x1DC: return t->done >> 32;
    case 0x20: return (uint32_t)(t->done & tq_mask(t, 12, 0x1D8));
    case 0x1E8: return (t->done & tq_mask(t, 12, 0x1D8)) >> 32;
    case 0x18: return (uint32_t)t->error;
    case 0x1E4: return t->error >> 32;
    case 0x24: return (uint32_t)(t->error & tq_mask(t, 20, 0x1E0));
    case 0x1EC: return (t->error & tq_mask(t, 20, 0x1E0)) >> 32;
    }
    if (tq_plain(off)) {
        return TQ(off);
    }
    bes_unknown(t->label, t->base + off, false, size, 0);
    return 0;
}

static void tq_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesTransq *t = opaque;
    if (off >= 0x30 && off < 0x30 + t->slots * 8) {
        t->ws[(off - 0x30) / 8][((off - 0x30) % 8) / 4] = value;
    } else if (off == 8 || off == 0x1D4) {
        uint64_t bits = (uint64_t)value << (off == 0x1D4 ? 32 : 0);
        t->error |= bits & t->raw;
        for (int s = 0; s < t->slots; s++) {
            if ((bits & (1ull << s)) && !(t->raw & (1ull << s))) {
                t->rs[s][0] = t->ws[s][0];
                t->rs[s][1] = t->ws[s][1];
                t->tx_count++;
            }
        }
        t->raw |= bits;
    } else if (off == 0x200 || off == 0x1F0) {
        uint64_t bits = (uint64_t)value << (off == 0x1F0 ? 32 : 0);
        uint64_t ack = t->raw & bits;
        t->raw &= ~bits;
        t->done |= ack;
        t->ack_count += ctpop64(ack);
    } else if (off == 16 || off == 0x1DC) {
        t->done &= ~((uint64_t)value << (off == 0x1DC ? 32 : 0));
    } else if (off == 24 || off == 0x1E4) {
        t->error &= ~((uint64_t)value << (off == 0x1E4 ? 32 : 0));
    } else if (tq_plain(off)) {
        TQ(off) = value;
    } else {
        bes_unknown(t->label, t->base + off, true, size, value);
        return;
    }
    tq_signal(t);
    if (t->kick) {
        t->kick(t);
    }
}

static const MemoryRegionOps tq_ops = {
    .read = tq_read, .write = tq_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static BesTransq *g_tq[4];

static void tq_reset(void *opaque)
{
    BesTransq *t = opaque;
    memset(t->regs, 0, sizeof(t->regs));
    memset(t->ws, 0, sizeof(t->ws));
    memset(t->rs, 0, sizeof(t->rs));
    t->raw = t->done = t->error = 0;
    qemu_set_irq(t->remote_irq, 0);
    qemu_set_irq(t->local_irq, 0);
}

static BesTransq *transq_new(hwaddr base, const char *label, int slots)
{
    BesTransq *t = g_new0(BesTransq, 1);
    bes_on_reset(tq_reset, t);
    t->base = base;
    t->label = label;
    t->slots = slots;
    memory_region_init_io(&t->mr, NULL, &tq_ops, t, label, 0x1000);
    memory_region_add_subregion(get_system_memory(), base, &t->mr);
    return t;
}

/* ------------------------------------------------------------------ */
/* TRNG                                                                */
/* ------------------------------------------------------------------ */
typedef struct BesTRNG {
    MemoryRegion mr;
    BesRegFile rf;
    qemu_irq irq;
    uint32_t seed;
} BesTRNG;

static uint32_t trng_rand(BesTRNG *t)
{
    t->seed = t->seed * 1103515245u + 12345u;
    return (t->seed >> 1) ^ (t->seed << 7);
}

static uint64_t trng_read(void *opaque, hwaddr off, unsigned size)
{
    BesTRNG *t = opaque;
    if (!t->rf.known[off >> 2]) {
        bes_unknown("TRNG", 0x40013000 + off, false, size, 0);
        return 0;
    }
    return t->rf.v[off >> 2];
}

static void trng_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesTRNG *t = opaque;
    uint32_t *v = t->rf.v;
    if (!t->rf.known[off >> 2]) {
        bes_unknown("TRNG", 0x40013000 + off, true, size, value);
        return;
    }
    if (off == 0x108) {
        v[0x104 >> 2] &= ~value;
    } else {
        v[off >> 2] = value;
    }
    if (off == 0x12C && (value & 1)) {
        for (int w = 0; w < 6; w++) {
            v[(0x114 >> 2) + w] = trng_rand(t);
        }
        v[0x104 >> 2] |= 1;
    }
    qemu_set_irq(t->irq, (v[0x104 >> 2] & ~v[0x100 >> 2] & 15) != 0);
}

static void trng_reset(void *opaque)
{
    BesTRNG *t = opaque;
    memset(t->rf.v, 0, sizeof(t->rf.v));
    t->rf.v[0x100 >> 2] = 15;
    qemu_set_irq(t->irq, 0);
}

static const MemoryRegionOps trng_ops = {
    .read = trng_read, .write = trng_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/* ------------------------------------------------------------------ */
/* Bluetooth intersystem transport + minimal HCI controller           */
/* (port of tft-emulator bluetooth.py Intersys; no BT ROM execution)   */
/* ------------------------------------------------------------------ */
typedef struct BesBtPkt {
    int ch;
    uint16_t len;
    uint8_t data[300];
} BesBtPkt;

typedef struct BesBt {
    CharBackend chr;          /* external HCI controller (optional) */
    bool ext;
    uint8_t rxbuf[4200];
    unsigned rxlen;
    uint32_t control, done, rx;
    bool hci_ready, scan_enabled;
    uint64_t rand_counter;
    GQueue *responses;
    qemu_irq irq[4]; /* 53,54 tx-done ; 55,56 rx */
    uint64_t cmds, events;
} BesBt;

static void bt_signal(BesBt *b)
{
    for (int ch = 0; ch < 2; ch++) {
        qemu_set_irq(b->irq[ch], (b->done & (1u << ch)) && (b->control & (0x8000u << ch)));
        qemu_set_irq(b->irq[2 + ch], (b->rx & (1u << ch)) && (b->control & (0x2000u << ch)));
    }
}

static void bt_push(BesBt *b, int ch, const uint8_t *p, unsigned len)
{
    BesBtPkt *k = g_new0(BesBtPkt, 1);
    k->ch = ch;
    k->len = MIN(len, sizeof(k->data));
    memcpy(k->data, p, k->len);
    g_queue_push_tail(b->responses, k);
}

static void bt_cmd_complete(BesBt *b, int ch, uint16_t op, uint8_t status,
                            const uint8_t *res, unsigned rlen)
{
    uint8_t pkt[300];
    unsigned n = 0;
    pkt[n++] = 4; pkt[n++] = 0x0E; pkt[n++] = 4 + rlen;
    pkt[n++] = 1; pkt[n++] = op; pkt[n++] = op >> 8; pkt[n++] = status;
    memcpy(pkt + n, res, rlen);
    bt_push(b, ch, pkt, n + rlen);
}

static void bt_cmd_status(BesBt *b, int ch, uint16_t op, uint8_t status)
{
    uint8_t pkt[] = { 4, 0x0F, 4, status, 1, op & 0xFF, op >> 8 };
    bt_push(b, ch, pkt, sizeof(pkt));
}

static void bt_hci_command(BesBt *b, int ch, const uint8_t *p, unsigned len)
{
    uint8_t res[256];
    unsigned rl = 0;
    uint8_t status = 0;
    if (len < 4 || p[0] != 1) {
        return;
    }
    uint16_t op = p[1] | (p[2] << 8);
    const uint8_t *prm = p + 4;
    unsigned plen = len - 4;
    b->cmds++;
    if (op == 0x0C03) {
        b->hci_ready = true;
        b->scan_enabled = false;
    }
    if (!b->hci_ready) {
        return; /* vendor pre-host configuration: transport TX-done only */
    }
    memset(res, 0, sizeof(res));
    switch (op) {
    case 0x1001: { uint8_t r[] = { 8, 1, 0, 8, 0xFF, 0xFF, 1, 0 }; memcpy(res, r, 8); rl = 8; break; }
    case 0x1002:
        rl = 64; res[14] = 0x80; res[25] = 0xF7; res[26] = 0x0F; res[27] = 0xE8; res[28] = 8;
        res[34] = 6; res[36] = 0xFE; res[37] = 0x63;
        break;
    case 0x1003: { uint8_t r[] = { 0xff, 0xfe, 0x8f, 0xfe, 0xda, 0x3f, 0x5b, 0x87 }; memcpy(res, r, 8); rl = 8; break; }
    case 0x1004: res[0] = plen ? prm[0] : 0; rl = 10; break;
    case 0x1005: { uint8_t r[] = { 0xFD, 0x03, 60, 8, 0, 4, 0 }; memcpy(res, r, 7); rl = 7; break; }
    case 0x1009: { uint8_t r[] = { 0x55, 0x44, 0x33, 0x22, 0x11, 0x00 }; memcpy(res, r, 6); rl = 6; break; }
    case 0x0406: bt_cmd_status(b, ch, op, plen != 3 ? 0x12 : 2); return;
    case 0x041D: case 0x2016: case 0x2013: bt_cmd_status(b, ch, op, 2); return;
    case 0x1405:
        if (plen == 2) { res[0] = prm[0]; res[1] = prm[1]; res[2] = (uint8_t)-42; rl = 3; } else { status = 0x12; }
        break;
    case 0x0C14: strcpy((char *)res, "BES virtual disconnected controller"); rl = 248; break;
    case 0x2002: res[0] = 251; res[1] = 0; res[2] = 8; rl = 3; break;
    case 0x2003: res[0] = 1; res[1] = 0x10; rl = 8; break;
    case 0x2007: res[0] = 0; rl = 1; break;
    case 0x200F: res[0] = 8; rl = 1; break;
    case 0x2017:
        if (plen != 32) {
            status = 0x12;
        } else {
            AES_KEY k;
            uint8_t key[16], in[16], out[16];
            for (int i = 0; i < 16; i++) { key[i] = prm[15 - i]; in[i] = prm[31 - i]; }
            AES_set_encrypt_key(key, 128, &k);
            AES_encrypt(in, out, &k);
            for (int i = 0; i < 16; i++) { res[i] = out[15 - i]; }
            rl = 16;
        }
        break;
    case 0x2018:
        b->rand_counter++;
        for (int i = 0; i < 8; i++) { res[i] = (uint8_t)((b->rand_counter * 0x9E3779B97F4A7C15ull) >> (8 * i)); }
        rl = 8;
        break;
    case 0x201C: { uint64_t v = 0x3FFFFFFFFFFull; memcpy(res, &v, 8); rl = 8; break; }
    case 0x2025: {
        /* P-256 generator as the virtual controller public key (scalar 1). */
        static const char *gx = "6b17d1f2e12c4247f8bce6e563a440f277037d812deb33a0f4a13945d898c296";
        static const char *gy = "4fe342e2fe1a7f9b8ee7eb4a7c0f9e162bce33576b315ececbb6406837bf51f5";
        uint8_t ev[69] = { 4, 0x3E, 0x42, 0x08, 0 };
        for (int i = 0; i < 32; i++) {
            unsigned x, y;
            sscanf(gx + 2 * (31 - i), "%2x", &x);
            sscanf(gy + 2 * (31 - i), "%2x", &y);
            ev[5 + i] = x; ev[37 + i] = y;
        }
        bt_cmd_status(b, ch, op, 0);
        bt_push(b, ch, ev, sizeof(ev));
        return;
    }
    case 0x2026: {
        /* DH key with private scalar 1 is the peer's X coordinate. */
        if (plen != 64) { bt_cmd_status(b, ch, op, 0x12); return; }
        uint8_t ev[37] = { 4, 0x3E, 0x22, 0x09, 0 };
        memcpy(ev + 5, prm, 32);
        bt_cmd_status(b, ch, op, 0);
        bt_push(b, ch, ev, sizeof(ev));
        return;
    }
    case 0x202F: { uint16_t r[] = { 251, 2120, 251, 2120 }; memcpy(res, r, 8); rl = 8; break; }
    case 0x2042: if (plen == 6) { b->scan_enabled = prm[0]; } break;
    case 0x200C: if (plen == 2) { b->scan_enabled = prm[0]; } break;
    case 0x2036: res[0] = 0; rl = 1; break;
    case 0x203A: res[0] = 1650 & 0xFF; res[1] = 1650 >> 8; rl = 2; break;
    case 0x203B: res[0] = 5; rl = 1; break;
    case 0x2005: case 0x2006: case 0x2008: case 0x2009: case 0x200A: case 0x200B:
    case 0x2035: case 0x2037: case 0x2038: case 0x2039: case 0x203C: case 0x203D: case 0x2041:
    case 0x080F:
        break; /* radio/advertising configuration accepted (no radio peer) */
    default:
        if (!((op >> 10) == 3 || (op >> 10) == 8 || (op >> 10) == 0x3F)) {
            status = 1; /* Unknown HCI Command */
            fprintf(stderr, "[bes] BT: unknown HCI opcode 0x%04x\n", op);
        }
    }
    bt_cmd_complete(b, ch, op, status, res, rl);
}

static void bt_deliver(BesBt *b)
{
    BesBtPkt *k = g_queue_peek_head(b->responses);
    if (!k) {
        return;
    }
    if ((b->rx & (1u << k->ch)) || !(b->control & (0x2000u << k->ch))) {
        return;
    }
    g_queue_pop_head(b->responses);
    uint32_t node = 0xC001F000 + k->ch * 0x400, data = node + 16;
    uint32_t hdr[4] = { 0, 0, cpu_to_le32(k->len), cpu_to_le32(data) };
    uint32_t nodele = cpu_to_le32(node);
    address_space_write(&address_space_memory, data, MEMTXATTRS_UNSPECIFIED, k->data, k->len);
    address_space_write(&address_space_memory, node, MEMTXATTRS_UNSPECIFIED, hdr, 16);
    address_space_write(&address_space_memory, 0xC0004000 + k->ch * 8, MEMTXATTRS_UNSPECIFIED, &nodele, 4);
    b->rx |= 1u << k->ch;
    b->events++;
    g_free(k);
    bt_signal(b);
}

static void bt_transmit(BesBt *b, int ch)
{
    uint32_t pp = 0, node = 0;
    address_space_read(&address_space_memory, 0xC0004004 + ch * 8, MEMTXATTRS_UNSPECIFIED, &pp, 4);
    pp = le32_to_cpu(pp);
    if (!pp) {
        fprintf(stderr, "[bes] BT: missing TX list ch%d\n", ch);
        return;
    }
    address_space_read(&address_space_memory, pp, MEMTXATTRS_UNSPECIFIED, &node, 4);
    node = le32_to_cpu(node);
    for (int guard = 0; node && guard < 256; guard++) {
        uint32_t d[4];
        address_space_read(&address_space_memory, node, MEMTXATTRS_UNSPECIFIED, d, 16);
        uint32_t next = le32_to_cpu(d[0]), kind = le32_to_cpu(d[1]);
        uint32_t len = le32_to_cpu(d[2]), data = le32_to_cpu(d[3]);
        if (len > 4096) {
            fprintf(stderr, "[bes] BT: bad TX length %u\n", len);
            return;
        }
        g_autofree uint8_t *p = g_malloc(len + 1);
        address_space_read(&address_space_memory, data, MEMTXATTRS_UNSPECIFIED, p, len);
        if ((kind & 255) == 0 && len) {
            if (b->ext) {
                /* Frame: A5, channel, length (LE16), HCI packet. */
                uint8_t hdr[4] = { 0xA5, ch, len & 0xFF, len >> 8 };
                qemu_chr_fe_write_all(&b->chr, hdr, 4);
                qemu_chr_fe_write_all(&b->chr, p, len);
                b->cmds++;
            } else if (p[0] == 2) {
                fprintf(stderr, "[bes] BT: ACL without peer (ignored)\n");
            } else {
                bt_hci_command(b, ch, p, len);
            }
        }
        node = next;
    }
    b->done |= 1u << ch;
}

static uint32_t bt_read(BesBt *b)
{
    return b->control | (b->done << 23) | (b->rx << 21);
}

static void bt_write(BesBt *b, bool clear, uint32_t value)
{
    if (clear) {
        b->control &= ~value;
        b->done &= ~(value & 3);
        b->rx &= ~((value >> 2) & 3);
    } else {
        b->control |= value & ~12u;
        for (int ch = 0; ch < 2; ch++) {
            if (value & (4u << ch)) {
                bt_transmit(b, ch);
            }
        }
    }
    bt_deliver(b);
    bt_signal(b);
}

static BesBt *g_bt;

static int bt_chr_can_receive(void *opaque)
{
    BesBt *b = opaque;
    return sizeof(b->rxbuf) - b->rxlen;
}

static void bt_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    BesBt *b = opaque;
    memcpy(b->rxbuf + b->rxlen, buf, size);
    b->rxlen += size;
    for (;;) {
        unsigned skip = 0;
        while (skip < b->rxlen && b->rxbuf[skip] != 0xA5) {
            skip++;
        }
        if (skip) {
            memmove(b->rxbuf, b->rxbuf + skip, b->rxlen - skip);
            b->rxlen -= skip;
        }
        if (b->rxlen < 4) {
            break;
        }
        unsigned len = b->rxbuf[2] | (b->rxbuf[3] << 8);
        if (len > 4096) {
            b->rxlen = 0;
            break;
        }
        if (b->rxlen < 4 + len) {
            break;
        }
        bt_push(b, b->rxbuf[1] & 1, b->rxbuf + 4, len);
        memmove(b->rxbuf, b->rxbuf + 4 + len, b->rxlen - 4 - len);
        b->rxlen -= 4 + len;
    }
    bt_deliver(b);
    bt_signal(b);
}

static void bt_reset(void *opaque)
{
    BesBt *b = opaque;
    b->control = b->done = b->rx = 0;
    b->hci_ready = b->scan_enabled = false;
    g_queue_clear_full(b->responses, g_free);
    bt_signal(b);
}

/* ---- DWT / ITM (not modelled by QEMU's armv7m) ---- */
typedef struct BesDwt {
    MemoryRegion dwt_mr, itm_mr;
    uint32_t dwt[0x400];
    int64_t cyc_base;      /* cycle count = now_cycles - cyc_base */
    uint32_t itm_ter, itm_tpr, itm_tcr, itm_lsr;
} BesDwt;

static int64_t dwt_now_cycles(void)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), AP_CLK_HZ, NANOSECONDS_PER_SECOND);
}

static uint64_t dwt_read(void *o, hwaddr off, unsigned size)
{
    BesDwt *d = o;
    if (off == 4) {
        return (d->dwt[0] & 1) ? (uint32_t)(dwt_now_cycles() - d->cyc_base) : d->dwt[1];
    }
    if (off < 0x20 || off == 0xFB0 || off == 0xFB4) {
        return d->dwt[off >> 2];
    }
    bes_unknown("DWT", 0xE0001000 + off, false, size, 0);
    return 0;
}

static void dwt_write(void *o, hwaddr off, uint64_t v, unsigned size)
{
    BesDwt *d = o;
    if (off == 0) {
        if ((v & 1) && !(d->dwt[0] & 1)) {
            d->cyc_base = dwt_now_cycles() - d->dwt[1];
        } else if (!(v & 1) && (d->dwt[0] & 1)) {
            d->dwt[1] = dwt_now_cycles() - d->cyc_base;
        }
        d->dwt[0] = v;
    } else if (off == 4) {
        d->dwt[1] = v;
        d->cyc_base = dwt_now_cycles() - (uint32_t)v;
    } else if (off < 0x20 || off == 0xFB0) {
        d->dwt[off >> 2] = v;
    } else {
        bes_unknown("DWT", 0xE0001000 + off, true, size, v);
    }
}

static uint64_t itm_read(void *o, hwaddr off, unsigned size)
{
    BesDwt *d = o;
    if (off < 0x80) {
        return (d->itm_ter >> (off / 4)) & 1;
    }
    switch (off) {
    case 0xE00: return d->itm_ter;
    case 0xE40: return d->itm_tpr;
    case 0xE80: return d->itm_tcr;
    case 0xFB0: return 0;
    case 0xFB4: return d->itm_lsr;
    }
    bes_unknown("ITM", 0xE0000000 + off, false, size, 0);
    return 0;
}

static void itm_write(void *o, hwaddr off, uint64_t v, unsigned size)
{
    BesDwt *d = o;
    switch (off) {
    case 0xE00: d->itm_ter = v; return;
    case 0xE40: d->itm_tpr = v; return;
    case 0xE80: d->itm_tcr = v; return;
    case 0xFB0: d->itm_lsr = v == 0xC5ACCE55 ? 1 : 3; return;
    }
    if (off >= 0x80) {
        bes_unknown("ITM", 0xE0000000 + off, true, size, v);
    }
}

static void dwt_reset(void *opaque)
{
    BesDwt *d = opaque;
    memset(d->dwt, 0, sizeof(d->dwt));
    d->cyc_base = 0;
    d->itm_ter = d->itm_tpr = d->itm_tcr = 0;
    d->itm_lsr = 3;
}

static const MemoryRegionOps dwt_ops = {
    .read = dwt_read, .write = dwt_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};
static const MemoryRegionOps itm_ops = {
    .read = itm_read, .write = itm_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void rfcap_write_hook(BesRegFile *r, hwaddr off, uint32_t value)
{
    if (off == 0x40 || off == 0x4C) {
        r->v[0x60 >> 2] = ((r->v[0x40 >> 2] | r->v[0x4C >> 2]) & 1) ? 2 : 0;
    }
}

static uint64_t cmu_read_hook(BesRegFile *r, hwaddr off, bool *handled)
{
    if (off == 0xA0 && g_bt) {
        *handled = true;
        return bt_read(g_bt);
    }
    return 0;
}

static void cmu_write_hook(BesRegFile *r, hwaddr off, uint32_t value)
{
    if ((off == 0xA0 || off == 0xA4) && g_bt) {
        bt_write(g_bt, off == 0xA4, value);
    }
}

static void btcmu_write_hook(BesRegFile *r, hwaddr off, uint32_t value)
{
    if (off == 0x54 && g_bt) {
        g_bt->rx &= ~((value >> 2) & 3);
        bt_deliver(g_bt);
        bt_signal(g_bt);
    }
}

/* ------------------------------------------------------------------ */
/* Virtual disconnected WSM radio behind TRANSQ (port of wlan.py)      */
/* ------------------------------------------------------------------ */
typedef struct BesWlan {
    BesTransq *host, *dev;
    NVICState *nvic;
    QEMUBH *bh;
    QEMUTimer *timer;
    bool started;
    unsigned sequence, slot;
    GQueue *queue;            /* GByteArray* */
    GHashTable *mibs;         /* mib -> GByteArray* */
    int64_t ap_due[16];       /* 0 = inactive */
    uint32_t reset_mask;
    uint64_t commands, tx_frames, resets, startups;
    /* virtual air interface */
    CharBackend chr;
    bool ext;
    uint8_t rxbuf[8192];
    unsigned rxlen;
    NICState *nic;
    NICConf nic_conf;
    MemReentrancyGuard nic_guard;
    bool sta_known, link_up;
    uint8_t link_if, link_id, link_prot;
    uint8_t sta_mac[6], bssid[6];
    uint16_t seq;
    uint64_t pn;
    uint64_t rx_frames, to_nic, from_nic, unacked, seen_cmds;
} BesWlan;

static BesWlan *g_wlan;

static void wlan_enqueue(BesWlan *w, uint32_t id, const uint8_t *p, unsigned len)
{
    GByteArray *a = g_byte_array_sized_new(len + 4);
    uint16_t hdr[2];
    id = (id & 0x1FFF) | (w->sequence << 13);
    w->sequence = (w->sequence + 1) % 8;
    hdr[0] = cpu_to_le16(len + 4);
    hdr[1] = cpu_to_le16(id);
    g_byte_array_append(a, (uint8_t *)hdr, 4);
    g_byte_array_append(a, p, len);
    g_queue_push_tail(w->queue, a);
}

/* ---- Virtual air interface: external station model + IP data plane ---- */
/*
 * Frames the firmware transmits (management, EAPOL) go to an external
 * station model over a chardev; that model answers with frames that are
 * delivered as WSM receive indications.  Once it reports the link up,
 * ordinary data frames are converted to/from Ethernet and exchanged with a
 * QEMU netdev (e.g. user-mode networking), i.e. the "phone" side IP stack.
 *
 * Chardev framing (both directions): A6, type, length (LE16), payload.
 *   QEMU -> model  1: if_id, queue/link byte, wsm flags, 0, 802.11 frame
 *                  2: 'C', WSM id (LE16), command payload   (every command but TX)
 *                     'R'                                    (radio reset)
 *   model -> QEMU  1: if_id, link_id, encryption (0/3), rssi(int8), 802.11 frame
 *                  3: flags (bit0 station known, bit1 link up), if_id, link_id,
 *                     protection (bit0 strip 8-byte IV, bit1 strip 8-byte ICV),
 *                     station MAC (6), BSSID (6)
 */
static void wlan_ext_send(BesWlan *w, uint8_t type, const uint8_t *head, unsigned hlen,
                          const uint8_t *body, unsigned blen)
{
    uint8_t hdr[4] = { 0xA6, type, (hlen + blen) & 0xFF, (hlen + blen) >> 8 };
    if (!w->ext) {
        return;
    }
    qemu_chr_fe_write_all(&w->chr, hdr, 4);
    if (hlen) {
        qemu_chr_fe_write_all(&w->chr, head, hlen);
    }
    if (blen) {
        qemu_chr_fe_write_all(&w->chr, body, blen);
    }
}

#define WSM_RX_HDR 28   /* BES WSM: 12-byte cw1200 header + 16 further bytes before the MPDU */

static void wlan_rx_indication(BesWlan *w, unsigned if_id, unsigned link_id, unsigned enc,
                               int rssi, const uint8_t *frame, unsigned len)
{
    uint8_t buf[2048];
    if (len + WSM_RX_HDR > sizeof(buf) - 8) {
        return;
    }
    memset(buf, 0, WSM_RX_HDR);
    stw_le_p(buf + 4, 36);                       /* channel */
    buf[6] = 12;                                 /* rate index */
    buf[7] = (uint8_t)((rssi + 110) * 2);        /* RCPI */
    stl_le_p(buf + 8, (enc & 7) | ((link_id & 15) << 25));
    memcpy(buf + WSM_RX_HDR, frame, len);
    wlan_enqueue(w, 0x804 | ((if_id & 15) << 6), buf, len + WSM_RX_HDR);
    w->rx_frames++;
    qemu_bh_schedule(w->bh);
}

static unsigned wlan_hdrlen(const uint8_t *f)
{
    unsigned fc = f[0] | (f[1] << 8);
    unsigned len = 24;
    if ((fc & 0x0300) == 0x0300) {
        len += 6;
    }
    if (((fc >> 2) & 3) == 2 && (fc & 0x0080)) {
        len += 2;                                /* QoS control */
    }
    return len;
}

/* Returns true when the frame was consumed by the IP data plane. */
static bool wlan_data_to_nic(BesWlan *w, const uint8_t *f, unsigned len)
{
    unsigned fc = f[0] | (f[1] << 8);
    unsigned hl = wlan_hdrlen(f);
    uint8_t eth[1600];
    const uint8_t *p;
    unsigned plen;

    if (!w->link_up || !w->nic || ((fc >> 2) & 3) != 2 || (fc & 0x0040) || len < hl + 8) {
        return false;                            /* not data, or null-function */
    }
    p = f + hl;
    plen = len - hl;
    if (fc & 0x4000) {
        if (w->link_prot & 1) {
            p += 8;
            plen -= 8;
        }
        if ((w->link_prot & 2) && plen > 8) {
            plen -= 8;
        }
    }
    if (plen < 8 || memcmp(p, "\xaa\xaa\x03\x00\x00\x00", 6)) {
        return false;
    }
    if (p[6] == 0x88 && p[7] == 0x8E) {
        return false;                            /* EAPOL belongs to the station model */
    }
    if (plen - 8 + 14 > sizeof(eth)) {
        return true;
    }
    /* FromDS: addr1 = DA, addr2 = BSSID, addr3 = SA */
    memcpy(eth, f + 4, 6);
    memcpy(eth + 6, f + 16, 6);
    memcpy(eth + 12, p + 6, 2);
    memcpy(eth + 14, p + 8, plen - 8);
    qemu_send_packet(qemu_get_queue(w->nic), eth, plen - 8 + 14);
    w->to_nic++;
    return true;
}

static bool wlan_nic_can_receive(NetClientState *nc)
{
    BesWlan *w = qemu_get_nic_opaque(nc);
    return w->link_up && w->started;
}

static ssize_t wlan_nic_receive(NetClientState *nc, const uint8_t *buf, size_t size)
{
    BesWlan *w = qemu_get_nic_opaque(nc);
    uint8_t f[1700];
    unsigned n = 0;
    bool prot = w->link_prot & 1;

    if (!w->link_up || size < 14 || size > 1514) {
        return size;
    }
    /* Only the virtual station's own traffic crosses this link. */
    if (memcmp(buf + 6, w->sta_mac, 6)) {
        return size;
    }
    f[n++] = 0x08;                               /* data */
    f[n++] = 0x01 | (prot ? 0x40 : 0);           /* ToDS (+Protected) */
    f[n++] = 0; f[n++] = 0;                      /* duration */
    memcpy(f + n, w->bssid, 6); n += 6;          /* addr1 = BSSID */
    memcpy(f + n, buf + 6, 6); n += 6;           /* addr2 = SA */
    memcpy(f + n, buf, 6); n += 6;               /* addr3 = DA */
    stw_le_p(f + n, (w->seq++ & 0xFFF) << 4); n += 2;
    if (prot) {
        uint64_t pn = ++w->pn;
        f[n++] = pn; f[n++] = pn >> 8; f[n++] = 0; f[n++] = 0x20;
        f[n++] = pn >> 16; f[n++] = pn >> 24; f[n++] = pn >> 32; f[n++] = pn >> 40;
    }
    memcpy(f + n, "\xaa\xaa\x03\x00\x00\x00", 6); n += 6;
    memcpy(f + n, buf + 12, size - 12); n += size - 12;
    if (prot) {
        memset(f + n, 0, 8); n += 8;             /* MIC placeholder (hardware decrypts) */
    }
    wlan_rx_indication(w, w->link_if, w->link_id, prot ? 3 : 0, -45, f, n);
    w->from_nic++;
    return size;
}

static NetClientInfo wlan_nic_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .can_receive = wlan_nic_can_receive,
    .receive = wlan_nic_receive,
};

static int wlan_chr_can_receive(void *opaque)
{
    BesWlan *w = opaque;
    return sizeof(w->rxbuf) - w->rxlen;
}

static void wlan_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    BesWlan *w = opaque;
    memcpy(w->rxbuf + w->rxlen, buf, size);
    w->rxlen += size;
    for (;;) {
        unsigned skip = 0;
        while (skip < w->rxlen && w->rxbuf[skip] != 0xA6) {
            skip++;
        }
        if (skip) {
            memmove(w->rxbuf, w->rxbuf + skip, w->rxlen - skip);
            w->rxlen -= skip;
        }
        if (w->rxlen < 4) {
            break;
        }
        unsigned type = w->rxbuf[1], len = w->rxbuf[2] | (w->rxbuf[3] << 8);
        const uint8_t *p = w->rxbuf + 4;
        if (len > 4000) {
            w->rxlen = 0;
            break;
        }
        if (w->rxlen < 4 + len) {
            break;
        }
        if (type == 1 && len > 4 + 10) {
            wlan_rx_indication(w, p[0], p[1], p[2], (int8_t)p[3], p + 4, len - 4);
        } else if (type == 3 && len >= 16) {
            w->sta_known = p[0] & 1;
            w->link_up = p[0] & 2;
            w->link_if = p[1];
            w->link_id = p[2];
            w->link_prot = p[3];
            memcpy(w->sta_mac, p + 4, 6);
            memcpy(w->bssid, p + 10, 6);
            /* The station model numbers its own frames from 1; stay above them
             * so the firmware's CCMP replay check accepts the data plane. */
            w->pn = 0x100000;
            fprintf(stderr, "[bes] WLAN: station %02x:%02x:%02x:%02x:%02x:%02x known=%d link=%d "
                    "if=%u link_id=%u prot=%u\n", p[4], p[5], p[6], p[7], p[8], p[9],
                    w->sta_known, w->link_up, w->link_if, w->link_id, w->link_prot);
            if (w->link_up && w->nic) {
                qemu_flush_queued_packets(qemu_get_queue(w->nic));
            }
        }
        memmove(w->rxbuf, w->rxbuf + 4 + len, w->rxlen - 4 - len);
        w->rxlen -= 4 + len;
    }
}

/* WSM transmit request: returns the confirmation length written to resp. */
static unsigned wlan_tx(BesWlan *w, unsigned itf, const uint8_t *p, unsigned plen, uint8_t *resp)
{
    uint8_t flags = p[7];
    const uint8_t *frame = p + 20 + ((flags & 0x80) ? 2 : 0);
    unsigned flen = plen - 20 - ((flags & 0x80) ? 2 : 0);
    bool group = frame[4] & 1;
    bool to_sta = w->sta_known && !memcmp(frame + 4, w->sta_mac, 6);
    uint32_t status = 0;

    memcpy(resp, p, 4);                          /* packet id */
    resp[8] = p[4];                              /* rate */
    if (group) {
        resp[10] = 4;                            /* no ACK required */
    } else if (!to_sta) {
        status = 1;                              /* nobody acknowledged it */
        resp[9] = 7;
        if (w->unacked++ < 16) {
            fprintf(stderr, "[bes] WSM: unicast TX to %02x:%02x:%02x:%02x:%02x:%02x not acknowledged "
                    "(no such station)\n", frame[4], frame[5], frame[6], frame[7], frame[8], frame[9]);
        }
    }
    stl_le_p(resp + 4, status);
    w->tx_frames++;
    if (w->ext && (group || to_sta) && !wlan_data_to_nic(w, frame, flen)) {
        uint8_t head[4] = { itf, p[5], flags, 0 };
        wlan_ext_send(w, 1, head, 4, frame, flen);
    }
    return 20;
}

static void wlan_reset(BesWlan *w)
{
    w->link_up = false;
    wlan_ext_send(w, 2, (const uint8_t *)"R", 1, NULL, 0);
    BesTransq *d = w->dev;
    w->resets++;
    w->started = false;
    w->sequence = w->slot = 0;
    g_queue_clear_full(w->queue, (GDestroyNotify)g_byte_array_unref);
    g_hash_table_remove_all(w->mibs);
    memset(w->ap_due, 0, sizeof(w->ap_due));
    memset(d->regs, 0, sizeof(d->regs));
    d->raw = d->done = d->error = 0;
    memset(d->ws, 0, sizeof(d->ws));
    memset(d->rs, 0, sizeof(d->rs));
    tq_signal(d);
}

static void wlan_aon_write(BesWlan *w, hwaddr off, uint32_t value)
{
    uint32_t bits = value & 0x90;
    if (!bits) {
        return;
    }
    if (off == 0xA4) {
        if (!w->reset_mask) {
            wlan_reset(w);
        }
        w->reset_mask |= bits;
    } else if (off == 0xA8) {
        w->reset_mask &= ~bits;
    } else if (off == 0xA0) {
        wlan_reset(w);
    }
    qemu_bh_schedule(w->bh);
}

static void wlan_command(BesWlan *w, const uint8_t *data, unsigned avail)
{
    uint8_t resp[64];
    unsigned rl = 4;
    bool ind = false;
    uint32_t ind_id = 0;

    if (avail < 4) {
        return;
    }
    unsigned length = data[0] | (data[1] << 8);
    uint32_t ident = (data[2] | (data[3] << 8)) & 0x1FFF;
    if (length < 4 || length > avail) {
        fprintf(stderr, "[bes] WSM: bad length %u/%u\n", length, avail);
        return;
    }
    const uint8_t *p = data + 4;
    unsigned plen = length - 4;
    unsigned cmd = ident & 0x3F, itf = (ident >> 6) & 15;
    memset(resp, 0, sizeof(resp));
    w->commands++;
    if (cmd != 4 && w->ext) {
        uint8_t head[3] = { 'C', ident & 0xFF, ident >> 8 };
        wlan_ext_send(w, 2, head, 3, p, plen);
    }

    switch (cmd) {
    case 4:
        if (plen < 20 + 24) {
            return;
        }
        rl = wlan_tx(w, itf, p, plen, resp);
        break;
    case 6:
        if (plen >= 4) {
            unsigned mib = p[0] | (p[1] << 8), size = p[2] | (p[3] << 8);
            GByteArray *v = g_byte_array_new();
            g_byte_array_append(v, p + 4, MIN(size, plen - 4));
            g_hash_table_replace(w->mibs, GUINT_TO_POINTER(mib + 1), v);
        }
        break;
    case 5:
        if (plen >= 2) {
            unsigned mib = p[0] | (p[1] << 8);
            GByteArray *v = g_hash_table_lookup(w->mibs, GUINT_TO_POINTER(mib + 1));
            unsigned vl = v ? MIN(v->len, sizeof(resp) - 8) : 0;
            resp[4] = mib; resp[5] = mib >> 8; resp[6] = vl; resp[7] = vl >> 8;
            if (vl) {
                memcpy(resp + 8, v->data, vl);
            }
            rl = 8 + vl;
        }
        break;
    case 9:
        if (plen >= 22) {
            int32_t pw[6] = { 0, 200, 10, 0, 200, 10 };
            memcpy(resp + 4, p + 16, 6);
            resp[10] = 2;
            stl_le_p(resp + 12, 0xFFF);
            memcpy(resp + 16, pw, sizeof(pw));
            rl = 40;
        }
        break;
    case 0x17:
        w->ap_due[itf] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 100 * SCALE_MS;
        break;
    case 10:
        w->ap_due[itf] = 0;
        break;
    case 0x0C: case 0x0D:
        break; /* key install/remove: accepted, contents not retained */
    case 0x16:
        ind = true;
        ind_id = 0x80A | (itf << 6);
        break;
    case 11: case 16: case 17: case 18: case 19: case 20: case 21:
    case 24: case 25: case 26: case 41:
        break;
    default:
        /* Configuration without radio-visible effect here: plain success. */
        if (!(w->seen_cmds & (1ull << cmd))) {
            w->seen_cmds |= 1ull << cmd;
            fprintf(stderr, "[bes] WSM: command 0x%02x (id=0x%x len=%u) confirmed generically\n",
                    cmd, ident, plen);
        }
        break;
    }
    wlan_enqueue(w, ident | 0x400, resp, rl);
    if (ind) {
        uint8_t z[4] = { 0 };
        wlan_enqueue(w, ind_id, z, 4);
    }
}

static void wlan_tick(BesWlan *w)
{
    BesTransq *h = w->host, *d = w->dev;
    if (w->reset_mask || !(h->regs[0] & 4)) {
        return;
    }
    if (!w->started) {
        if (!w->nvic->vectors[67].enabled) {
            return;
        }
        w->started = true;
        w->startups++;
        d->regs[0] = 7;
        d->regs[1] = (1u << 30) - 1;
        d->regs[0x1D0 >> 2] = 0xC0000;
        uint8_t su[20 + 128 + 8] = { 0 };
        static const uint16_t f[10] = { 29, 2048, 20, 0, 0, 0x10, 0, 1, 1, 1 };
        for (int i = 0; i < 10; i++) {
            stw_le_p(su + 2 * i, f[i]);
        }
        strcpy((char *)su + 20, "BES virtual disconnected radio");
        wlan_enqueue(w, 0x801, su, sizeof(su));
    }
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    for (int i = 0; i < 16; i++) {
        if (w->ap_due[i] && now >= w->ap_due[i]) {
            uint8_t ev[8] = { 10, 0, 0, 0, 0, 0, 0, 0 };
            wlan_enqueue(w, 0x805 | (i << 6), ev, 8);
            w->ap_due[i] = now + 100 * SCALE_MS;
        }
    }
    uint64_t pending = h->raw & ((1ull << h->slots) - 1);
    while (pending) {
        int slot = ctz64(pending);
        pending &= pending - 1;
        uint32_t addr = h->rs[slot][0], len = h->rs[slot][1];
        if (len > 4096) {
            fprintf(stderr, "[bes] WSM: bad transfer len %u\n", len);
            return;
        }
        g_autofree uint8_t *buf = g_malloc(len + 4);
        address_space_read(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, buf, len);
        wlan_command(w, buf, len);
        tq_write(h, slot < 32 ? 0x200 : 0x1F0, 1u << (slot % 32), 4);
    }
    if (!g_queue_is_empty(w->queue) && !(d->raw & (1ull << w->slot))) {
        GByteArray *a = g_queue_pop_head(w->queue);
        uint32_t addr = 0x80020000 + w->slot * 2048;
        address_space_write(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, a->data, a->len);
        tq_write(d, 0x30 + w->slot * 8, addr, 4);
        tq_write(d, 0x34 + w->slot * 8, a->len, 4);
        tq_write(d, 8, 1u << w->slot, 4);
        w->slot = (w->slot + 1) % 30;
        g_byte_array_unref(a);
        if (!g_queue_is_empty(w->queue)) {
            qemu_bh_schedule(w->bh);
        }
    }
    tq_signal(d);
    tq_signal(h);
}

static void wlan_machine_reset(void *opaque)
{
    BesWlan *w = opaque;
    w->reset_mask = 0;
    wlan_reset(w);
}

static void wlan_bh(void *opaque)
{
    wlan_tick(opaque);
}

static void wlan_timer_cb(void *opaque)
{
    BesWlan *w = opaque;
    wlan_tick(w);
    timer_mod(w->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SCALE_MS);
}

static void wlan_tq_kick(BesTransq *t)
{
    if (g_wlan) {
        qemu_bh_schedule(g_wlan->bh);
    }
}

/* ------------------------------------------------------------------ */
/* MIPI DSI command transport + virtual DCS panel (port of dsi.py)     */
/* ------------------------------------------------------------------ */
typedef struct BesDisplay BesDisplay;

typedef struct BesDSI {
    MemoryRegion mr;
    BesDisplay *disp;
    uint32_t v[0x88 / 4];
    uint8_t payload[1024];
    unsigned npayload;
    uint8_t rx[64];
    unsigned rx_head, rx_count;
    uint32_t status;
    uint32_t max_return;
    bool sleeping, display_on;
    uint8_t pixfmt, madctl;
    uint8_t panel_id;
    QEMUTimer *te;
    uint64_t commands;
} BesDSI;

/* ------------------------------------------------------------------ */
/* LCDC scanout (port of lcdc.py) -> QEMU graphic console              */
/* ------------------------------------------------------------------ */
struct BesDisplay {
    MemoryRegion mr;
    uint32_t v[0x720 / 4];
    qemu_irq irq;            /* GIC SPI 95, shared by LCDC and DSI */
    BesDSI dsi;
    QEMUTimer *scan_timer, *video_timer;
    BesRegFile *aon;         /* AONCMU: MIPI_CLK holds the pixel clock divider */
    BesAnalog *phy;          /* PHY register file: the DSI PLL divider word */
    bool link_overrun;       /* the pixel stream does not fit the DSI lanes: the panel shows nothing */
    int64_t frame_due;       /* when the video-mode frame in flight completes */
    bool scan_pending;
    QemuConsole *con;
    uint32_t *panel;          /* composed native panel, w*h ARGB */
    unsigned pw, ph;
    uint8_t *fbbuf;
    size_t fbbuf_len;
    uint64_t frames, scans_changed;
    bool rotate;
};

#define LV(o) d->v[(o) >> 2]

static void disp_update_irq(BesDisplay *d)
{
    bool lcdc = (LV(0x1C0) & LV(0x1C4)) != 0;
    bool dsi = (d->dsi.status & 0x800000) && (d->dsi.v[0x10 >> 2] & 0x80000000u);
    qemu_set_irq(d->irq, lcdc || dsi);
}

/* --- DSI --- */
static void dsi_rx_push(BesDSI *s, uint8_t b)
{
    if (s->rx_count < sizeof(s->rx)) {
        s->rx[(s->rx_head + s->rx_count++) % sizeof(s->rx)] = b;
    }
}

static void dsi_transfer(BesDSI *s)
{
    uint32_t header = s->v[0x18 >> 2];
    uint32_t kind = header & 0x3F, command = (header >> 8) & 255;
    uint8_t data[2];
    unsigned dlen = 1;

    if (kind == 0x37) {
        s->max_return = (header >> 8) & 0xFFFF;
        return;
    }
    if (kind == 6) {
        switch (command) {
        case 0xDA: data[0] = 0x01; break;
        case 0xDB: data[0] = 0x01; break;
        case 0xDC: data[0] = s->panel_id; break;
        case 0x0A: data[0] = 0x88 | (s->sleeping ? 0 : 0x10) | (s->display_on ? 4 : 0); break;
        case 0x0C: data[0] = s->pixfmt; break;
        case 0x0B: data[0] = s->madctl; break;
        default:
            bes_unknown("DSI-DCS-read", command, false, s->max_return, 0);
            return;
        }
        (void)dlen;
        dsi_rx_push(s, 0);
        dsi_rx_push(s, 0x21);
        dsi_rx_push(s, data[0]);
        dsi_rx_push(s, 0);
        dsi_rx_push(s, 0);
        s->status |= 0x80000;
        return;
    }
    uint8_t params0 = 0;
    bool have_param = false;
    if (kind == 5) {
        /* no params */
    } else if (kind == 0x15) {
        params0 = (header >> 16) & 255;
        have_param = true;
    } else if (kind == 0x39) {
        unsigned len = MIN((header >> 8) & 0xFFFF, s->npayload);
        if (!len) {
            s->npayload = 0;
            return;
        }
        command = s->payload[0];
        if (len > 1) {
            params0 = s->payload[1];
            have_param = true;
        }
        s->npayload = 0;
    } else {
        return;
    }
    s->commands++;
    if (command == 0x3A && have_param) {
        s->pixfmt = params0;
    } else if (command == 0x36 && have_param) {
        s->madctl = params0;
    } else if (command == 0x11) {
        s->sleeping = false;
    } else if (command == 0x10) {
        s->sleeping = true;
    } else if (command == 0x29) {
        s->display_on = true;
    } else if (command == 0x28) {
        s->display_on = false;
    }
}

static uint64_t dsi_read(void *opaque, hwaddr off, unsigned size)
{
    BesDSI *s = opaque;
    if (off >= 0x88) {
        bes_unknown("DSI", 0x58005000 + off, false, size, 0);
        return 0;
    }
    uint32_t value = s->v[off >> 2];
    if (off == 0x10) {
        unsigned count = MIN(31, s->rx_count);
        uint8_t byte = 0;
        if (s->rx_count) {
            byte = s->rx[s->rx_head];
            s->rx_head = (s->rx_head + 1) % sizeof(s->rx);
            s->rx_count--;
        }
        value = (value & 0xFF00E000u) | s->status | (count << 8) | byte;
    } else if (off == 0x14) {
        value &= ~0x10u;
    }
    return value;
}

static void dsi_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesDSI *s = opaque;
    if (off >= 0x88) {
        bes_unknown("DSI", 0x58005000 + off, true, size, value);
        return;
    }
    if (off == 0x10) {
        s->status &= ~(value & 0xFF0000u);
        s->v[off >> 2] = value & 0xFF00FFFFu;
    } else {
        s->v[off >> 2] = value;
    }
    if (off >= 0x1C && off <= 0x2C) {
        unsigned len = off == 0x1C ? 4 : (off - 0x1C) / 4;
        for (unsigned i = 0; i < len && s->npayload < sizeof(s->payload); i++) {
            s->payload[s->npayload++] = value >> (8 * i);
        }
    }
    if (off == 0x14 && (value & 4)) {
        dsi_transfer(s);
        s->v[0x14 >> 2] &= ~4u;
    }
    disp_update_irq(s->disp);
}

static const MemoryRegionOps dsi_ops = {
    .read = dsi_read, .write = dsi_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * Panel refresh period.  The panel runs in DSI video mode off the LCDC pixel clock.  Pixel clock and
 * DSI lane clock both come from the PLL in the DSI PHY: VCO = crystal x the 8.24 divider word (the
 * AP's pmu_open writes 187.5 for the 24 MHz crystal: 4500 MHz).  A lane carries VCO / 15 bits a
 * second (300 Mbit/s, what hal_dsi_init reports), and the pixel clock is VCO / 20 (the 225 MHz of
 * hal_cmu_dsi_set_pixel_clock: "900 MHz / 4") divided by AONCMU MIPI_CLK[8:4] + 2, enabled with
 * bits 0 and 2.  Stock 3.0.6.5 asks for 20 MHz: 225 / 11 = 20.45 MHz.
 *
 * A frame is htotal x vtotal pixel clocks by the registers (LCDC 0x114 [11:0] and [27:16], from the
 * panel's porch table: 533 x 893), which would be 42.97 Hz.  The vehicle refreshes 40.8 times a
 * second, and 45.2 / 50.2 with the divider at 10 / 9 where the registers give 47.27 / 52.52: a
 * frame takes 4.8 % longer than the registers say, at every pixel clock tried (measured 2026-12-03
 * with the frame-done interrupt count).  Where the extra time goes is not known; the frame is
 * stretched by that factor.  60 Hz until the firmware has set both.
 */
#define DSI_CRYSTAL_HZ 24000000ULL
#define DSI_PLL_STOCK 0xBB800000u
#define PANEL_STRETCH_PERMILLE 1048

static uint64_t dsi_vco_hz(BesDisplay *d)
{
    uint32_t word = d->phy && d->phy->dsi_pll ? d->phy->dsi_pll : DSI_PLL_STOCK;

    return (DSI_CRYSTAL_HZ * word) >> 24;
}

static int64_t lcdc_frame_ns(BesDisplay *d)
{
    uint32_t total = d->v[0x114 >> 2], ht = total & 0xFFF, vt = (total >> 16) & 0xFFF;
    uint32_t clk = d->aon ? d->aon->v[0x9C >> 2] : 0;
    uint64_t pixel_hz = dsi_vco_hz(d) / 20 / (((clk >> 4) & 0x1F) + 2);

    if (ht < 64 || vt < 64 || (clk & 5) != 5 || !pixel_hz) {
        return NANOSECONDS_PER_SECOND / 60;
    }
    return (uint64_t)ht * vt * PANEL_STRETCH_PERMILLE / 1000 * NANOSECONDS_PER_SECOND / pixel_hz;
}

/*
 * In video mode the lanes have to carry a line's pixels within the line.  The pixel stream is
 * pixel clock x bits a pixel, the link lanes x VCO / 15: both scale with the PLL, so only the pixel
 * clock divider decides how full the link is (2 lanes, 24 bits: 9 / divider).  On the vehicle 90 %
 * (divider 10) shows a clean picture, 100 % (divider 9) squeezes it to half width with two frames
 * side by side and 112 % (divider 8) gives a black screen, while the LCDC goes on counting frames
 * and the DSI host flags no FIFO error.  Modelled: from 97 % on the panel shows nothing.
 */
static bool dsi_link_overrun(BesDisplay *d)
{
    uint32_t clk = d->aon ? d->aon->v[0x9C >> 2] : 0;
    unsigned divider = ((clk >> 4) & 0x1F) + 2;
    unsigned lanes = (d->dsi.v[0] & 1) ? 2 : 1;
    unsigned bits = (d->dsi.v[0x0C >> 2] & 0x3F) == 0x0E ? 16 : 24;

    if ((clk & 5) != 5 || !(d->dsi.v[0] & 0x800)) {
        return false;                       /* pixel clock off, or the DSI host is not in video mode */
    }
    return bits * 15 * 100 >= 97 * 20 * divider * lanes;
}

static void dsi_te_cb(void *opaque)
{
    BesDSI *s = opaque;
    if (!s->sleeping && (s->v[0x48 >> 2] & 2) && (s->v[0x10 >> 2] & 0x80000000u)) {
        s->status |= 0x800000;
        disp_update_irq(s->disp);
    }
    timer_mod(s->te, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + lcdc_frame_ns(s->disp));
}

/* --- LCDC --- */
static const struct { uint16_t addr, pitch, pos, size, zoom, ctrl; } lcdc_layers[4] = {
    { 0xF4, 0xFC, 0x100, 0x104, 0x108, 0x264 },
    { 0xC0, 0xE0, 0xE8, 0xEC, 0xF0, 0x190 },
    { 0x34, 0x3C, 0x40, 0x44, 0x48, 0x80 },
    { 0, 0x20, 0x28, 0x2C, 0x30, 0x260 },
};

static inline uint32_t blend(uint32_t dst, uint32_t src)
{
    uint32_t a = src >> 24;
    if (a == 255) {
        return src;
    }
    if (a == 0) {
        return dst;
    }
    uint32_t r = (((src >> 16) & 255) * a + ((dst >> 16) & 255) * (255 - a)) / 255;
    uint32_t g = (((src >> 8) & 255) * a + ((dst >> 8) & 255) * (255 - a)) / 255;
    uint32_t b = ((src & 255) * a + (dst & 255) * (255 - a)) / 255;
    return 0xFF000000u | (r << 16) | (g << 8) | b;
}

static void lcdc_present(BesDisplay *d)
{
    unsigned ow = d->rotate ? d->ph : d->pw, oh = d->rotate ? d->pw : d->ph;
    DisplaySurface *surf = qemu_console_surface(d->con);
    if (!surf || surface_width(surf) != (int)ow || surface_height(surf) != (int)oh) {
        surf = qemu_create_displaysurface(ow, oh);
        dpy_gfx_replace_surface(d->con, surf);
    }
    uint32_t *out = surface_data(surf);
    unsigned ostride = surface_stride(surf) / 4;
    if (d->rotate) {
        /* 90 degrees clockwise (PIL ROTATE_270): out(x,y) = in(y, H-1-x). */
        for (unsigned y = 0; y < oh; y++) {
            for (unsigned x = 0; x < ow; x++) {
                out[y * ostride + x] = d->panel[(d->ph - 1 - x) * d->pw + y];
            }
        }
    } else {
        for (unsigned y = 0; y < oh; y++) {
            memcpy(out + y * ostride, d->panel + y * d->pw, ow * 4);
        }
    }
    if (getenv("BES_DUMP_FB") && d->frames == 1201) {
        g_autofree char *pn = g_strdup_printf("%s.panel", getenv("BES_DUMP_FB"));
        g_autofree char *sn = g_strdup_printf("%s.surf", getenv("BES_DUMP_FB"));
        FILE *f = fopen(pn, "wb");
        fwrite(d->panel, 4, d->pw * d->ph, f);
        fclose(f);
        f = fopen(sn, "wb");
        fwrite(out, 1, surface_stride(surf) * oh, f);
        fclose(f);
        fprintf(stderr, "[bes] dumped panel %ux%u surface %dx%d stride=%d fmt=%x\n", d->pw, d->ph,
                surface_width(surf), surface_height(surf), surface_stride(surf), surface_format(surf));
    }
    dpy_gfx_update_full(d->con);
}

/*
 * The video (DMA) layer showing planar I420 over the graphics layer.
 *
 * The controller is of the Marvell/Armada kind: registers as in Linux' armada_overlay.c and the
 * vendor's public reg_lcdc.h.  Planes 0xC0 / 0xC4 / 0xC8, pitches 0xE0 [15:0] and 0xE4
 * (U low half, V high half).  Mix (0x194), per pixel: output = graphics x alpha + video x (1 - alpha).
 *   0x194 [17:16] where alpha comes from: 1 the graphics pixel (255 for a format without alpha),
 *         2 the constant in [15:8], 0 the video pixel (opaque here: the video shows)
 *   0x194 [26:24] colour key mode (3 = RGB), 0x84 bit 19 the key applies to the graphics layer:
 *         a graphics pixel inside 0x130 / 0x134 / 0x138 [31:24] max .. [23:16] min (R / G / B) is
 *         replaced by [15:8] and gets the alpha in [7:0]
 * Seen on the vehicle (photo, 2026-12-19): format 7, a constant alpha of 0 shows the video, and the
 * colours of ctrl 0x70B (YUV2RGB, SWAPUV) are off.  The graphics layer runs without SWAPRB on
 * B, G, R bytes, so the path behind the mixer crosses R and B; a converted video pixel is R, G, B
 * and needs SWAPRB (bit 4) to come out right.  The colour key itself has NOT been seen on a vehicle.
 */
static void lcdc_video_layer(BesDisplay *d, unsigned width, unsigned height)
{
    uint32_t cfg = LV(0x190), mix = LV(0x194), sz = LV(0xEC), zoom = LV(0xF0), pos = LV(0xE8);
    unsigned w = sz & 0xFFF, h = (sz >> 16) & 0xFFF;
    unsigned zw = zoom & 0xFFF, zh = (zoom >> 16) & 0xFFF;
    unsigned px = pos & 0xFFF, py = (pos >> 16) & 0xFFF;
    unsigned pitch[3] = { LV(0xE0) & 0xFFFF, LV(0xE4) & 0xFFFF, LV(0xE4) >> 16 };
    unsigned rows[3] = { h, (h + 1) / 2, (h + 1) / 2 };
    uint32_t addr[3] = { LV(0xC0), LV(0xC4), LV(0xC8) };
    uint8_t *plane[3];
    size_t len = 0;

    if (!w || !h) {
        return;
    }
    if (!(cfg & 2) || w > 2048 || h > 2048 || pitch[0] < w || pitch[1] < (w + 1) / 2 || pitch[2] < (w + 1) / 2) {
        bes_unknown("LCDC-video-layer", cfg, false, w, pitch[0]);
        return;
    }
    if (!zw || !zh) {
        zw = w;
        zh = h;
    }
    for (int i = 0; i < 3; i++) {
        len += (size_t)pitch[i] * rows[i];
    }
    if (d->fbbuf_len < len) {
        d->fbbuf = g_realloc(d->fbbuf, len);
        d->fbbuf_len = len;
    }
    len = 0;
    for (int i = 0; i < 3; i++) {
        plane[i] = d->fbbuf + len;
        address_space_read(&address_space_memory, addr[i], MEMTXATTRS_UNSPECIFIED, plane[i],
                           (size_t)pitch[i] * rows[i]);
        len += (size_t)pitch[i] * rows[i];
    }
    if (cfg & 8) {                                      /* SWAPUV */
        uint8_t *t = plane[1];
        unsigned p = pitch[1];
        plane[1] = plane[2];
        plane[2] = t;
        pitch[1] = pitch[2];
        pitch[2] = p;
    }
    bool key = ((mix >> 24) & 7) == 3 && (LV(0x84) & (1u << 19));
    unsigned source = (mix >> 16) & 3, constant = (mix >> 8) & 255;
    uint32_t k[3] = { LV(0x130), LV(0x134), LV(0x138) };

    for (unsigned y = 0; y < zh && py + y < height; y++) {
        unsigned sy = y * h / zh;
        const uint8_t *ly = plane[0] + (size_t)sy * pitch[0];
        const uint8_t *lu = plane[1] + (size_t)(sy / 2) * pitch[1];
        const uint8_t *lv = plane[2] + (size_t)(sy / 2) * pitch[2];
        for (unsigned x = 0; x < zw && px + x < width; x++) {
            uint32_t *dst = &d->panel[(py + y) * width + px + x];
            int g[3] = { (*dst >> 16) & 255, (*dst >> 8) & 255, *dst & 255 };
            int a = source == 2 ? (int)constant : source == 1 ? 255 : 0;
            if (key && g[0] >= (int)((k[0] >> 16) & 255) && g[0] <= (int)(k[0] >> 24)
                && g[1] >= (int)((k[1] >> 16) & 255) && g[1] <= (int)(k[1] >> 24)
                && g[2] >= (int)((k[2] >> 16) & 255) && g[2] <= (int)(k[2] >> 24)) {
                for (int i = 0; i < 3; i++) {
                    g[i] = (k[i] >> 8) & 255;
                }
                a = k[0] & 255;
            }
            if (a == 255) {
                continue;
            }
            unsigned sx = x * w / zw;
            int c = 298 * (ly[sx] - 16), u = lu[sx / 2] - 128, v = lv[sx / 2] - 128;   /* BT.601 */
            int r = MIN(255, MAX(0, (c + 409 * v + 128) >> 8));
            int gr = MIN(255, MAX(0, (c - 100 * u - 208 * v + 128) >> 8));
            int b = MIN(255, MAX(0, (c + 516 * u + 128) >> 8));
            if (!(cfg & 16)) {                          /* without SWAPRB: crossed, see above */
                int t = r;
                r = b;
                b = t;
            }
            r = (g[0] * a + r * (255 - a)) / 255;
            gr = (g[1] * a + gr * (255 - a)) / 255;
            b = (g[2] * a + b * (255 - a)) / 255;
            *dst = 0xFF000000u | ((uint32_t)r << 16) | ((uint32_t)gr << 8) | (uint32_t)b;
        }
    }
}

static void lcdc_scanout(BesDisplay *d)
{
    uint32_t dims = LV(0x118);
    unsigned width = dims & 0xFFF, height = (dims >> 16) & 0xFFF;
    if (!(LV(0x188) & 16)) {
        width -= 1;
        height -= 1;
    }
    if (!(width > 0 && width <= 2048 && height > 0 && height <= 2048)) {
        return;
    }
    if (width != d->pw || height != d->ph) {
        g_free(d->panel);
        d->panel = g_new(uint32_t, width * height);
        d->pw = width;
        d->ph = height;
    }
    uint32_t bg = 0xFF000000u | (LV(0x124) & 0xFFFFFF);
    for (unsigned i = 0; i < width * height; i++) {
        d->panel[i] = bg;
    }
    bool any = false;
    static const int order[2] = { 1, 0 };   /* back layer first */
    for (int li = 0; li < 2; li++) {
        int lid = order[li];
        uint32_t cfg = LV(lcdc_layers[lid].ctrl);
        if (!(cfg & 1)) {
            continue;
        }
        unsigned fmt = (cfg >> 8) & 15;
        bool swap = cfg & 16;
        if (lid == 1 && fmt == 7) {
            continue;                                   /* after the graphics layer, below */
        }
        uint32_t sz = LV(lcdc_layers[lid].size);
        unsigned w = sz & 0xFFF, h = (sz >> 16) & 0xFFF;
        unsigned stride = LV(lcdc_layers[lid].pitch) & 0xFFFF;
        unsigned bpp = fmt <= 1 ? 2 : fmt == 2 ? 3 : (fmt == 4 || fmt == 11) ? 4 : 0;
        if (!w || !h) {
            continue;
        }
        if (!bpp || stride < w * bpp || w > 2048 || h > 2048) {
            bes_unknown("LCDC-layer", lid, false, fmt, stride);
            continue;
        }
        size_t len = (size_t)stride * h;
        if (d->fbbuf_len < len) {
            d->fbbuf = g_realloc(d->fbbuf, len);
            d->fbbuf_len = len;
        }
        address_space_read(&address_space_memory, LV(lcdc_layers[lid].addr),
                           MEMTXATTRS_UNSPECIFIED, d->fbbuf, len);
        if (getenv("BES_DUMP_FB") && d->frames == 1200) {
            FILE *f = fopen(getenv("BES_DUMP_FB"), "wb");
            fwrite(d->fbbuf, 1, len, f);
            fclose(f);
            fprintf(stderr, "[bes] dumped fb addr=%08x len=%zu fmt=%u w=%u h=%u stride=%u zw=%u zh=%u bpp=%u\n",
                    LV(lcdc_layers[lid].addr), len, fmt, w, h, stride, 0u, 0u, bpp);
        }
        uint32_t zoom = LV(lcdc_layers[lid].zoom);
        unsigned zw = zoom & 0xFFF, zh = (zoom >> 16) & 0xFFF;
        if (!zw || !zh) {
            zw = w;
            zh = h;
        }
        uint32_t pos = LV(lcdc_layers[lid].pos);
        unsigned px = pos & 0xFFF, py = (pos >> 16) & 0xFFF;
        for (unsigned y = 0; y < zh && py + y < height; y++) {
            const uint8_t *row = d->fbbuf + (size_t)(y * h / zh) * stride;
            for (unsigned x = 0; x < zw && px + x < width; x++) {
                const uint8_t *p = row + (x * w / zw) * bpp;
                uint32_t r, g, b, a = 255;
                switch (fmt) {
                case 0: { uint16_t v = p[0] | (p[1] << 8);
                    r = ((v >> 11) & 31) * 255 / 31; g = ((v >> 5) & 63) * 255 / 63; b = (v & 31) * 255 / 31; break; }
                case 1: { uint16_t v = p[0] | (p[1] << 8);
                    r = ((v >> 10) & 31) * 255 / 31; g = ((v >> 5) & 31) * 255 / 31; b = (v & 31) * 255 / 31; break; }
                case 2: r = p[2]; g = p[1]; b = p[0]; break;
                case 4: r = p[0]; g = p[1]; b = p[2]; a = p[3]; break;
                default: r = p[2]; g = p[1]; b = p[0]; a = p[3]; break;
                }
                if (swap) {
                    uint32_t t = r; r = b; b = t;
                }
                uint32_t *dst = &d->panel[(py + y) * width + px + x];
                *dst = blend(*dst, (a << 24) | (r << 16) | (g << 8) | b);
            }
        }
        any = true;
    }
    if ((LV(0x190) & 1) && ((LV(0x190) >> 8) & 15) == 7) {
        lcdc_video_layer(d, width, height);
        any = true;
    }
    if (any) {
        bool overrun = (LV(0x188) & 16) && dsi_link_overrun(d);

        if (overrun != d->link_overrun) {
            d->link_overrun = overrun;
            fprintf(stderr, "[bes] DSI link %s (pixel clock divider %u)\n",
                    overrun ? "overrun: the panel shows nothing" : "carries the pixel stream again",
                    ((d->aon->v[0x9C >> 2] >> 4) & 0x1F) + 2);
        }
        if (overrun) {
            for (unsigned i = 0; i < width * height; i++) {
                d->panel[i] = 0xFF000000u;
            }
        }
        d->frames++;
        lcdc_present(d);
    }
}

static void lcdc_complete(BesDisplay *d)
{
    lcdc_scanout(d);
    LV(0x1C4) |= ((LV(0x188) & 16) ? 0x400000u : 0x200000u) | 0xCC004C00u;
    LV(0x224) = 0;
    disp_update_irq(d);
}

static void lcdc_scan_cb(void *opaque)
{
    BesDisplay *d = opaque;
    d->scan_pending = false;
    lcdc_complete(d);
}

static bool lcdc_video_active(BesDisplay *d)
{
    if (!(LV(0x188) & 16)) {
        return false;
    }
    for (int i = 0; i < 4; i++) {
        if (LV(lcdc_layers[i].ctrl) & 1) {
            return true;
        }
    }
    return false;
}

/* Video mode: frames follow each other at the panel's pace, however late a callback ran. */
static void lcdc_video_arm(BesDisplay *d)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), period = lcdc_frame_ns(d);

    d->frame_due = d->frame_due <= now && d->frame_due + period > now ? d->frame_due + period : now + period;
    timer_mod(d->video_timer, d->frame_due);
}

static void lcdc_video_cb(void *opaque)
{
    BesDisplay *d = opaque;
    if (lcdc_video_active(d)) {
        lcdc_complete(d);
        lcdc_video_arm(d);
    }
}

static uint64_t lcdc_read(void *opaque, hwaddr off, unsigned size)
{
    BesDisplay *d = opaque;
    if (off >= 0x720) {
        bes_unknown("LCDC", 0x58100000 + off, false, size, 0);
        return 0;
    }
    return LV(off);
}

static void lcdc_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    BesDisplay *d = opaque;
    if (off >= 0x720) {
        bes_unknown("LCDC", 0x58100000 + off, true, size, value);
        return;
    }
    LV(off) = value;
    if ((off == 0x224 && (value & 1)) || off == 0x258) {
        if (!d->scan_pending) {
            d->scan_pending = true;
            timer_mod(d->scan_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + 8 * SCALE_US);
        }
    }
    if (lcdc_video_active(d) && !timer_pending(d->video_timer)) {
        lcdc_video_arm(d);
    }
    disp_update_irq(d);
}

static const MemoryRegionOps lcdc_ops = {
    .read = lcdc_read, .write = lcdc_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void disp_gfx_update(void *opaque)
{
    /* Frames are pushed on each LCDC scan; nothing to poll here. */
}

static const GraphicHwOps disp_gfx_ops = {
    .gfx_update = disp_gfx_update,
};

static void display_reset(void *opaque)
{
    BesDisplay *d = opaque;
    BesDSI *s = &d->dsi;
    memset(d->v, 0, sizeof(d->v));
    memset(s->v, 0, sizeof(s->v));
    s->npayload = s->rx_head = s->rx_count = 0;
    s->status = 0;
    s->max_return = 1;
    s->sleeping = true;
    s->display_on = false;
    s->pixfmt = 0x77;
    s->madctl = 0;
    d->scan_pending = false;
    timer_del(d->scan_timer);
    timer_del(d->video_timer);
    disp_update_irq(d);
}

static BesDisplay *display_new(qemu_irq irq, bool rotate)
{
    BesDisplay *d = g_new0(BesDisplay, 1);
    bes_on_reset(display_reset, d);
    d->irq = irq;
    d->rotate = rotate;
    d->dsi.disp = d;
    d->dsi.sleeping = true;
    d->dsi.pixfmt = 0x77;
    d->dsi.panel_id = 0x13;
    d->dsi.max_return = 1;
    d->dsi.te = timer_new_ns(QEMU_CLOCK_VIRTUAL, dsi_te_cb, &d->dsi);
    timer_mod(d->dsi.te, NANOSECONDS_PER_SECOND / 60);
    d->scan_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, lcdc_scan_cb, d);
    d->video_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, lcdc_video_cb, d);
    memory_region_init_io(&d->mr, NULL, &lcdc_ops, d, "bes.lcdc", 0x1000);
    memory_region_add_subregion(get_system_memory(), 0x58100000, &d->mr);
    memory_region_init_io(&d->dsi.mr, NULL, &dsi_ops, &d->dsi, "bes.dsi", 0x1000);
    memory_region_add_subregion(get_system_memory(), 0x58005000, &d->dsi.mr);
    d->con = graphic_console_init(NULL, 0, &disp_gfx_ops, d);
    dpy_gfx_replace_surface(d->con, qemu_create_displaysurface(rotate ? 854 : 480, rotate ? 480 : 854));
    return d;
}

/* ------------------------------------------------------------------ */
/* Machine                                                             */
/* ------------------------------------------------------------------ */
struct BesTFTState {
    MachineState parent;

    char *flash0_path, *flash1_path;
    char *bt_chardev, *ctl_chardev, *wifi_chardev, *wifi_netdev;
    CharBackend ctl_chr;
    bool ctl_connected;
    uint64_t resets;
    bool persist;
    bool pacer;
    QemuThread pacer_thread;
    Notifier exit_notifier;

    CPUClusterState ap_cluster, a7_cluster;
    ARMv7MState armv7m;
    ARMCPU *a7[NUM_A7];
    A15MPPrivState gic;
    Clock *sysclk, *refclk;

    MemoryRegion boot_rom, flash0, flash1, sram, psram, uhs, a7sram,
                 a7win, bt_ram, bt_exchange, wifi_ram, catchall;
    MemoryRegion aliases[32];
    int naliases;

    BesRegFile *cmu, *aon;
    BesNorCtl norctl[2];
    BesDisplay *display;
    bool a7_started;
    int64_t t0_realtime;
    QEMUTimer *status_timer;
    uint64_t status_ticks;
};

static qemu_irq ap_irq(BesTFTState *s, int n)
{
    return qdev_get_gpio_in(DEVICE(&s->armv7m), n);
}

static qemu_irq gic_spi(BesTFTState *s, int intid)
{
    return qdev_get_gpio_in(DEVICE(&s->gic), intid - 32);
}

static void add_alias(BesTFTState *s, const char *name, MemoryRegion *mr,
                      hwaddr addr, uint64_t size)
{
    MemoryRegion *a = &s->aliases[s->naliases++];
    assert(s->naliases <= ARRAY_SIZE(s->aliases));
    memory_region_init_alias(a, NULL, name, mr, 0, size);
    memory_region_add_subregion(get_system_memory(), addr, a);
}

static void ram_at(BesTFTState *s, MemoryRegion *mr, const char *name,
                   uint64_t size, const hwaddr *addrs, int n)
{
    memory_region_init_ram(mr, NULL, name, size, &error_fatal);
    memory_region_add_subregion(get_system_memory(), addrs[0], mr);
    for (int i = 1; i < n; i++) {
        add_alias(s, name, mr, addrs[i], size);
    }
}

/* Catch-all for unknown peripheral space: log once per address, RAZ/WI. */
static uint64_t catchall_read(void *opaque, hwaddr off, unsigned size)
{
    hwaddr addr = 0x40000000 + off;
    if (nc_model_enabled && addr >= NC_CODEC_BASE && addr <= NC_CODEC_BASE + sizeof(nc_codec_regs) - size) {
        uint32_t value = 0;
        memcpy(&value, nc_codec_regs + (addr - NC_CODEC_BASE), size);
        return value;
    }
    bes_unknown("catchall", 0x40000000 + off, false, size, 0);
    return 0;
}

static void catchall_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    hwaddr addr = 0x40000000 + off;
    if (nc_model_enabled && addr >= NC_CODEC_BASE && addr <= NC_CODEC_BASE + sizeof(nc_codec_regs) - size) {
        memcpy(nc_codec_regs + (addr - NC_CODEC_BASE), &v, size);
        return;
    }
    bes_unknown("catchall", 0x40000000 + off, true, size, v);
}

static const MemoryRegionOps catchall_ops = {
    .read = catchall_read, .write = catchall_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* Debug: vector-table write watch (BES_WATCH_VT=1). */
static uint8_t *vt_ram;
static uint64_t vtw_read(void *o, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    memcpy(&v, vt_ram + off, size);
    return v;
}
static void vtw_write(void *o, hwaddr off, uint64_t v, unsigned size)
{
    uint32_t old = 0;
    memcpy(&old, vt_ram + (off & ~3), 4);
    memcpy(vt_ram + off, &v, size);
    if (off >= 0x40 && old) {
        CPUARMState *env = current_cpu ? cpu_env(current_cpu) : NULL;
        fprintf(stderr, "[bes] VT write 0x%08x <= 0x%08" PRIx64 " (old %08x) size=%u pc=%08x lr=%08x\n",
                (unsigned)(0x20000000 + off), v, old, size, env ? env->regs[15] : 0, env ? env->regs[14] : 0);
    }
}
static const MemoryRegionOps vtw_ops = {
    .read = vtw_read, .write = vtw_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static double elapsed_real(BesTFTState *s)
{
    return (qemu_clock_get_ns(QEMU_CLOCK_REALTIME) - s->t0_realtime) / 1e9;
}

static void a7_release(BesTFTState *s)
{
    uint32_t entry = 0, vec = 0;
    address_space_read(&address_space_memory, 0x58000020, MEMTXATTRS_UNSPECIFIED, &entry, 4);
    address_space_read(&address_space_memory, 0x58000000, MEMTXATTRS_UNSPECIFIED, &vec, 4);
    fprintf(stderr, "[bes] %.3fs real / %.3fs virt: AP released A7 reset, vector=%08x entry=%08x\n",
            elapsed_real(s), qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9, vec, entry);
    s->a7_started = true;
    for (int i = 0; i < NUM_A7; i++) {
        int ret = arm_set_cpu_on(i, 0x58000000, 0, 1, false);
        if (ret != QEMU_ARM_POWERCTL_RET_SUCCESS) {
            fprintf(stderr, "[bes] arm_set_cpu_on(%d) failed: %d\n", i, ret);
        }
    }
}

/* Control channel: newline-terminated text events to the companion process. */
static void G_GNUC_PRINTF(2, 3) ctl_printf(BesTFTState *s, const char *fmt, ...)
{
    va_list ap;
    g_autofree char *line = NULL;
    if (!s->ctl_connected) {
        return;
    }
    va_start(ap, fmt);
    line = g_strdup_vprintf(fmt, ap);
    va_end(ap);
    qemu_chr_fe_write_all(&s->ctl_chr, (const uint8_t *)line, strlen(line));
}

static BesTFTState *g_machine;

/* Debug commands from the companion: "poke <addr> <u32>" / "peek <addr> [words]". */
static char ctl_line[128];
static unsigned ctl_len;

static int ctl_can_receive(void *opaque)
{
    return 64;
}

static void ctl_receive(void *opaque, const uint8_t *buf, int size)
{
    BesTFTState *s = opaque;
    for (int i = 0; i < size; i++) {
        if (buf[i] != '\n') {
            if (ctl_len < sizeof(ctl_line) - 1) {
                ctl_line[ctl_len++] = buf[i];
            }
            continue;
        }
        ctl_line[ctl_len] = 0;
        ctl_len = 0;
        unsigned long addr = 0, value = 0;
        if (sscanf(ctl_line, "poke %lx %lx", &addr, &value) == 2) {
            uint32_t v = cpu_to_le32(value);
            address_space_write(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, &v, 4);
            ctl_printf(s, "poked %08lx %08lx\n", addr, value);
        } else if (sscanf(ctl_line, "peek %lx %lu", &addr, &value) >= 1) {
            unsigned n = value ? MIN(value, 16) : 1;
            g_autoptr(GString) out = g_string_new("peek");
            g_string_append_printf(out, " %08lx", addr);
            for (unsigned k = 0; k < n; k++) {
                uint32_t v = 0;
                address_space_read(&address_space_memory, addr + 4 * k, MEMTXATTRS_UNSPECIFIED, &v, 4);
                g_string_append_printf(out, " %08x", le32_to_cpu(v));
            }
            ctl_printf(s, "%s\n", out->str);
        }
    }
}

static void bes_key_event(DeviceState *dev, QemuConsole *src, InputEvent *evt)
{
    if (evt->type == INPUT_EVENT_KIND_KEY && g_machine) {
        InputKeyEvent *key = evt->u.key.data;
        int qcode = qemu_input_key_value_to_qcode(key->key);
        ctl_printf(g_machine, "key %s %s\n", QKeyCode_str(qcode), key->down ? "down" : "up");
    }
}

static void bes_uart_baud(int index, uint32_t ibrd, uint32_t fbrd)
{
    if (g_machine) {
        ctl_printf(g_machine, "uart %d %u %u\n", index, ibrd, fbrd);
    }
}

static const QemuInputHandler bes_key_handler = {
    .name = "bes2003-keys",
    .mask = INPUT_EVENT_MASK_KEY,
    .event = bes_key_event,
};

/*
 * Soft reset / ROM handoff model (port of reset_state.py).  The on-chip ROM
 * is not available: the entry and flash bank are chosen explicitly from the
 * state the original firmware left behind.  RAM and NOR contents survive.
 */
#define OTA_BOOT_BIT 0x800000u

/*
 * Host timer pacer.  Without ppoll() (macOS) QEMU's main loop rounds every
 * timer deadline up to a whole millisecond, which delays the scheduler tick,
 * the 60 Hz panel timing and UART byte pacing.  This thread sleeps until the
 * next QEMU_CLOCK_VIRTUAL deadline and wakes the main loop on time.
 * Guest-visible behaviour is unchanged; only host latency shrinks.
 */
static void *bes_pacer_thread(void *opaque)
{
#ifdef __APPLE__
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
    for (;;) {
        int64_t d = timerlist_deadline_ns(main_loop_tlg.tl[QEMU_CLOCK_VIRTUAL]);
        if (d == 0) {
            qemu_notify_event();
            g_usleep(40);
            continue;
        }
        struct timespec ts = { 0, (d < 0 || d > 250000) ? 250000 : d };
        nanosleep(&ts, NULL);
    }
    return NULL;
}

/* persist=on: NOR contents are written back to the image files. */
static void bes_save_flash(BesTFTState *s)
{
    if (!s->persist) {
        return;
    }
    if (s->flash0_path) {
        g_file_set_contents(s->flash0_path, memory_region_get_ram_ptr(&s->flash0), 16 * MiB, NULL);
    }
    if (s->flash1_path) {
        g_file_set_contents(s->flash1_path, memory_region_get_ram_ptr(&s->flash1), 16 * MiB, NULL);
    }
}

static void bes_exit_notify(Notifier *n, void *data)
{
    bes_save_flash(container_of(n, BesTFTState, exit_notifier));
}

static void bes_machine_reset(void *opaque)
{
    BesTFTState *s = opaque;
    uint32_t bootmode, entry;
    const uint8_t *flash = memory_region_get_ram_ptr(&s->flash0);
    uint32_t *vec = memory_region_get_ram_ptr(&s->boot_rom);
    bool ota, updated;

    for (unsigned i = 0; bes_resets && i < bes_resets->len; i++) {
        BesResetEntry *e = &g_array_index(bes_resets, BesResetEntry, i);
        e->fn(e->opaque);
    }
    s->a7_started = false;
    if (s->resets) {
        bes_save_flash(s);
    }
    bootmode = s->aon->v[0x38 >> 2];
    ota = bootmode & OTA_BOOT_BIT;
    entry = ota ? 0x0C040011 : 0x0C0C0011;
    vec[0] = cpu_to_le32(0x201FFF00);
    vec[1] = cpu_to_le32(entry);
    updated = !ota && !memcmp(flash + 0xFC0000, "ZZZZ", 4) &&
              !memcmp(flash + 0x880000, "\x1c\xec\x57\xbe", 4);
    if (updated) {
        /* Committed candidate bank: logical 0x40000..0x7FFFFF -> physical 0x800000. */
        BesNorCtl *c = &s->norctl[0];
        c->rf.v[0x70 >> 2] = 0x40000;
        c->rf.v[0x80 >> 2] = 0x7FFFFF;
        c->rf.v[0x90 >> 2] = 0x800000;
        c->rf.v[0xB0 >> 2] = 3;
        norctl_update_remap(c);
    }
    fprintf(stderr, "[bes] reset #%" PRIu64 ": bootmode=0x%08x image=%s bank=%s entry=0x%08x "
            "(explicit ROM handoff model)\n", s->resets, bootmode, ota ? "ota" : "ap",
            updated ? "installed-candidate" : "original", entry);
    ctl_printf(s, "reset %" PRIu64 " %s 0x%08x %s\n", s->resets, ota ? "ota" : "ap", bootmode,
               updated ? "candidate" : "original");
    s->resets++;
}

static void a7_cpu_reset(void *opaque)
{
    cpu_reset(CPU(opaque));
}

static void aon_write_hook(BesRegFile *r, hwaddr off, uint32_t value)
{
    BesTFTState *s = r->s;
    if (off == 0xA4 && (value & 0x200)) {
        fprintf(stderr, "[bes] %.3fs: guest requested system reset (AON SOFT_RSTN_SET bit9)\n",
                elapsed_real(s));
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
    }
    if (g_wlan) {
        wlan_aon_write(g_wlan, off, value);
    }
    if (off == 0xA8 && (value & 2) && !s->a7_started) {
        a7_release(s);
    }
}

static uint32_t cpu_pc(CPUState *cs)
{
    return cpu_env(cs)->regs[15];
}

static void status_cb(void *opaque)
{
    BesTFTState *s = opaque;
    CPUState *cs;
    double virt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 1e9;
    fprintf(stderr, "[bes] t=%.1fs real virt=%.2fs frames=%" PRIu64 " pcs:", elapsed_real(s), virt,
            s->display ? s->display->frames : 0);
    CPU_FOREACH(cs) {
        fprintf(stderr, " %d:%08x%s", cs->cpu_index, cpu_pc(cs), cs->halted ? "(h)" : "");
    }
    for (int i = 0; i < 2; i++) {
        BesTransq *t = g_tq[i];
        fprintf(stderr, " | %s tx=%" PRIu64 " ack=%" PRIu64 " raw=%" PRIx64,
                i ? "a7>ap" : "ap>a7", t->tx_count, t->ack_count, t->raw);
    }
    if (g_bt) {
        fprintf(stderr, " | bt cmd=%" PRIu64 " evt=%" PRIu64, g_bt->cmds, g_bt->events);
    }
    if (g_wlan) {
        fprintf(stderr, " | wsm cmd=%" PRIu64 " tx=%" PRIu64 " rx=%" PRIu64 " ip:host>tft=%" PRIu64
                " tft>host=%" PRIu64, g_wlan->commands, g_wlan->tx_frames, g_wlan->rx_frames,
                g_wlan->from_nic, g_wlan->to_nic);
    }
    fprintf(stderr, "\n");
    timer_mod(s->status_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 5000);
}

static void load_flash(MemoryRegion *mr, const char *path)
{
    uint8_t *p = memory_region_get_ram_ptr(mr);
    memset(p, 0xFF, 16 * MiB);
    if (path) {
        g_autofree gchar *data = NULL;
        gsize len;
        if (!g_file_get_contents(path, &data, &len, NULL)) {
            error_report("bes2003: cannot read %s", path);
            exit(1);
        }
        memcpy(p, data, MIN(len, 16 * MiB));
    }
}

static void norctl_reset(void *opaque)
{
    BesNorCtl *c = opaque;
    memset(c->rf.v, 0, sizeof(c->rf.v));
    g_byte_array_set_size(c->tx, 0);
    g_byte_array_set_size(c->rx, 0);
    c->rx_pos = 0;
    c->address_bytes = 3;
    c->vwe = false;
    c->prog_active = false;
    c->nor.selected = false;
    c->nor.command = -1;
    c->nor.ndata = 0;
    memset(c->nor.status, 0, sizeof(c->nor.status));
    if (c->nsec) {
        c->nsec = 0;
        norctl_build_view(c);
    }
}

static void norctl_init(BesTFTState *s, BesNorCtl *c, hwaddr base, MemoryRegion *backing,
                        hwaddr hidden, const hwaddr *addrs, int n)
{
    c->base = base;
    c->backing = backing;
    c->tx = g_byte_array_new();
    c->rx = g_byte_array_new();
    c->address_bytes = 3;
    c->nor.image = memory_region_get_ram_ptr(backing);
    c->nor.hidden = hidden;
    c->nor.command = -1;
    bes_on_reset(norctl_reset, c);
    regfile_allow_defs(&c->rf, bes_nor_regs, false);
    memory_region_init_io(&c->mr, NULL, &norctl_ops, c, "bes.norctl", 0x1000);
    memory_region_add_subregion(get_system_memory(), base, &c->mr);
    memory_region_init(&c->view, NULL, "bes.nor.view", 16 * MiB);
    norctl_build_view(c);
    for (int i = 0; i < n; i++) {
        add_alias(s, "bes.nor.alias", &c->view, addrs[i], 16 * MiB);
    }
    add_alias(s, "bes.nor.hidden", backing, hidden, 16 * MiB);
}

static void bes2003_init(MachineState *machine)
{
    BesTFTState *s = BES2003_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();

    s->t0_realtime = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);

    /* ---------------- memories ---------------- */
    static const hwaddr sram_a[] = { 0x00200000, 0x20000000 };
    static const hwaddr psram_a[] = { 0x14000000, 0x30000000, 0x34000000 };
    static const hwaddr uhs_a[] = { 0x1C000000, 0x38000000, 0x3C000000 };
    static const hwaddr fl0_a[] = { 0x0C000000, 0x28000000, 0x2C000000 };
    static const hwaddr fl1_a[] = { 0x0E000000, 0x2A000000, 0x2E000000 };
    static const hwaddr a7s_a[] = { 0x50000000 };
    static const hwaddr bt_a[] = { 0xC0000000 };
    static const hwaddr btx_a[] = { 0xD0380000 };
    static const hwaddr wifi_a[] = { 0x80000000 };

    ram_at(s, &s->sram, "bes.sram", 2 * MiB, sram_a, 2);
    ram_at(s, &s->psram, "bes.psram", 8 * MiB, psram_a, 3);
    ram_at(s, &s->uhs, "bes.uhs", 32 * MiB, uhs_a, 3);
    ram_at(s, &s->a7sram, "bes.a7sram", 2 * MiB, a7s_a, 1);
    memory_region_init_alias(&s->a7win, NULL, "bes.a7vec", &s->a7sram, 0, 0x1000);
    memory_region_add_subregion(sysmem, 0x58000000, &s->a7win);
    ram_at(s, &s->bt_ram, "bes.bt_ram", 0x20000, bt_a, 1);
    ram_at(s, &s->bt_exchange, "bes.bt_exchange", 0x10000, btx_a, 1);
    ram_at(s, &s->wifi_ram, "bes.wifi_ram", 0x40000, wifi_a, 1);

    memory_region_init_ram(&s->flash0, NULL, "bes.flash0", 16 * MiB, &error_fatal);
    memory_region_init_ram(&s->flash1, NULL, "bes.flash1", 16 * MiB, &error_fatal);
    load_flash(&s->flash0, s->flash0_path);
    load_flash(&s->flash1, s->flash1_path);

    /* Boot stub: initial MSP + ROM handoff entry 0x0C0C0011. */
    memory_region_init_rom(&s->boot_rom, NULL, "bes.bootstub", 0x1000, &error_fatal);
    memory_region_add_subregion(sysmem, 0, &s->boot_rom);
    /* The vector is (re)written by bes_machine_reset() before each CPU reset. */

    memory_region_init_io(&s->catchall, NULL, &catchall_ops, s, "bes.catchall", 0xA0000000ull);
    memory_region_add_subregion_overlap(sysmem, 0x40000000, &s->catchall, -1000);

    /* ---------------- A7 cluster (created first: cpu_index 0..1, as a15mpcore expects) ---------------- */
    object_initialize_child(OBJECT(machine), "a7-cluster", &s->a7_cluster, TYPE_CPU_CLUSTER);
    qdev_prop_set_uint32(DEVICE(&s->a7_cluster), "cluster-id", 1);
    for (int i = 0; i < NUM_A7; i++) {
        Object *o = object_new(ARM_CPU_TYPE_NAME("cortex-a7"));
        object_property_add_child(OBJECT(&s->a7_cluster), "cpu[*]", o);
        object_property_set_int(o, "mp-affinity", i, &error_abort);
        object_property_set_bool(o, "has_el3", false, &error_abort);
        object_property_set_bool(o, "has_el2", false, &error_abort);
        object_property_set_bool(o, "start-powered-off", true, &error_abort);
        object_property_set_int(o, "reset-cbar", 0x58300000, &error_abort);
        qdev_realize(DEVICE(o), NULL, &error_fatal);
        s->a7[i] = ARM_CPU(o);
        qemu_register_reset(a7_cpu_reset, o);
        object_unref(o);
    }
    qdev_realize(DEVICE(&s->a7_cluster), NULL, &error_fatal);

    object_initialize_child(OBJECT(machine), "gic", &s->gic, TYPE_A15MPCORE_PRIV);
    qdev_prop_set_uint32(DEVICE(&s->gic), "num-cpu", NUM_A7);
    qdev_prop_set_uint32(DEVICE(&s->gic), "num-irq", 128);
    sysbus_realize(SYS_BUS_DEVICE(&s->gic), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(&s->gic), 0, 0x58300000);
    for (int i = 0; i < NUM_A7; i++) {
        DeviceState *cpu = DEVICE(s->a7[i]);
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->gic), i, qdev_get_gpio_in(cpu, ARM_CPU_IRQ));
        sysbus_connect_irq(SYS_BUS_DEVICE(&s->gic), i + NUM_A7, qdev_get_gpio_in(cpu, ARM_CPU_FIQ));
    }
    /* ---------------- AP: Cortex-M33 ---------------- */
    s->sysclk = clock_new(OBJECT(machine), "sysclk");
    clock_set_hz(s->sysclk, AP_CLK_HZ);
    s->refclk = clock_new(OBJECT(machine), "refclk");
    clock_set_hz(s->refclk, 32000);

    object_initialize_child(OBJECT(machine), "ap-cluster", &s->ap_cluster, TYPE_CPU_CLUSTER);
    qdev_prop_set_uint32(DEVICE(&s->ap_cluster), "cluster-id", 0);
    object_initialize_child(OBJECT(&s->ap_cluster), "armv7m", &s->armv7m, TYPE_ARMV7M);
    {
        DeviceState *d = DEVICE(&s->armv7m);
        qdev_prop_set_uint32(d, "num-irq", 96);
        qdev_prop_set_uint8(d, "num-prio-bits", 3);
        qdev_prop_set_string(d, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m33"));
        qdev_prop_set_uint32(d, "init-svtor", 0);
        qdev_connect_clock_in(d, "cpuclk", s->sysclk);
        qdev_connect_clock_in(d, "refclk", s->refclk);
        object_property_set_link(OBJECT(d), "memory", OBJECT(sysmem), &error_abort);
        sysbus_realize(SYS_BUS_DEVICE(d), &error_fatal);
    }
    qdev_realize(DEVICE(&s->ap_cluster), NULL, &error_fatal);
    s->armv7m.cpu->mp_affinity = 0xFF00; /* not addressable by PSCI/powerctl */
    {
        BesDwt *d = g_new0(BesDwt, 1);
        d->itm_lsr = 3;
        bes_on_reset(dwt_reset, d);
        memory_region_init_io(&d->dwt_mr, NULL, &dwt_ops, d, "bes.dwt", 0x1000);
        memory_region_init_io(&d->itm_mr, NULL, &itm_ops, d, "bes.itm", 0x1000);
        memory_region_add_subregion_overlap(&s->armv7m.container, 0xE0001000, &d->dwt_mr, 0);
        memory_region_add_subregion_overlap(&s->armv7m.container, 0xE0000000, &d->itm_mr, 0);
    }

    {
        /* SCU register subset at the MPCore base (offset 0 is not part of the GIC). */
        BesRegFile *scu = regfile_range(s, "SCU", 0x58300000, 0, 0x10);
        memory_region_del_subregion(sysmem, &scu->mr);
        memory_region_add_subregion_overlap(sysmem, 0x58300000, &scu->mr, 1);
        scu->v[1] = 1; /* SCU_CONFIG: 2 CPUs */
    }

    /* ---------------- clocks, power, misc register files ---------------- */
    s->cmu = regfile_new(s, "CMU", 0x40000000);
    regfile_allow_defs(s->cmu, bes_cmu_regs, true);
    g_bt = g_new0(BesBt, 1);
    g_bt->responses = g_queue_new();
    bes_on_reset(bt_reset, g_bt);
    if (s->bt_chardev) {
        Chardev *chr = qemu_chr_find(s->bt_chardev);
        if (!chr) {
            error_report("bes2003: bt-chardev '%s' not found", s->bt_chardev);
            exit(1);
        }
        qemu_chr_fe_init(&g_bt->chr, chr, &error_abort);
        qemu_chr_fe_set_handlers(&g_bt->chr, bt_chr_can_receive, bt_chr_receive, NULL, NULL,
                                 g_bt, NULL, true);
        g_bt->ext = true;
    }
    for (int i = 0; i < 4; i++) {
        g_bt->irq[i] = ap_irq(s, 53 + i);
    }
    s->cmu->read_hook = cmu_read_hook;
    s->cmu->write_hook = cmu_write_hook;
    s->aon = regfile_new(s, "AONCMU", 0x40080000);
    s->aon->keep_bootmode = true;
    regfile_allow_defs(s->aon, bes_aon_regs, true);
    s->aon->write_hook = aon_write_hook;
    regfile_allow_defs(regfile_new(s, "PSC", 0x40088000), bes_psc_regs, false);
    regfile_range(s, "IOMUX", 0x40086000, 0, 0x98);
    regfile_range(s, "PWM0", 0x40083000, 0, 0x24);
    regfile_range(s, "PWM1", 0x40089000, 0, 0x24);
    {
        BesRegFile *g = regfile_range(s, "GPIO", 0x40081000, 0, 0x68);
        g->read_hook = gpio_read_hook;
        g->write_hook = gpio_write_hook;
    }
    for (int i = 0; i < 2; i++) {
        hwaddr b = i ? 0x27FFA000 : 0x27FFC000;
        BesRegFile *c = regfile_range(s, i ? "CACHE1" : "CACHE0", b, 0, 0x78);
        regfile_allow_range(c, 0x80, 0x8C);
        c->write_hook = cache_write_hook;
    }
    regfile_range(s, "BT-patch", 0xA01FF000, 0xE00, 0x1000);
    regfile_range(s, "BT-baseband", 0xD0220000, 0, 0x1000);
    regfile_range(s, "BT-CMU", 0xD0330000, 0, 0x100)->write_hook = btcmu_write_hook;
    regfile_range(s, "BT-RF", 0xD0350000, 0, 0x1000);
    regfile_range(s, "BT-modem", 0xD0340000, 0, 0x1000);
    {
        static const hwaddr phy[] = { 0x90100000, 0x90108000, 0x90110000, 0x90118000, 0x90120000,
                                      0x90128000, 0x90130000, 0x90138000, 0x90150000 };
        for (unsigned i = 0; i < ARRAY_SIZE(phy); i++) {
            regfile_range(s, "WiFi-PHY", phy[i], 0, 0x1000);
        }
    }
    regfile_range(s, "WiFi-sysdbg", 0x82C00000, 0, 0x1000);
    regfile_range(s, "WiFi-dbg", 0x82C01000, 0, 0x1000);
    regfile_range(s, "WiFi-cnt", 0x82C60000, 0, 0x1000);
    regfile_range(s, "WiFi-LUT", 0x90139000, 0, 0x600);
    regfile_range(s, "WiFi-coef0", 0x9010A000, 0x400, 0x700);
    regfile_range(s, "WiFi-coef1", 0x9010C000, 0, 0x300);
    regfile_range(s, "WiFi-CMU", 0x90000000, 0, 0x150);
    regfile_range(s, "RF-capture", 0x90008000, 0x40, 0x64)->write_hook = rfcap_write_hook;
    regfile_range(s, "UHS-PHY-clk", 0x50442000, 0x20, 0x24);
    regfile_range(s, "busmatrix0", 0x50306000, 0x44, 0x48);
    regfile_range(s, "busmatrix1", 0x50307000, 0x44, 0x48);
    s->display = display_new(gic_spi(s, 95), true);
    s->display->aon = s->aon;

    {
        BesISPI *pmu = ispi_new(s, 0x40009000, 2, false);
        pmu->analog.gpadc_irq = ap_irq(s, 60);
        pmu->analog.gpadc_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, gpadc_done_cb, &pmu->analog);
    }
    s->display->phy = &ispi_new(s, 0x4000A000, 0, true)->analog;

    /* Timers: 32 kHz system timer and 6 MHz fast timer, AP and A7 copies. */
    {
        BesDualTimer *t0 = dualtimer_new(0x40002000, 32000);
        BesDualTimer *t1 = dualtimer_new(0x40003000, 6000000);
        t0->irq[0] = ap_irq(s, 15); t0->irq[1] = ap_irq(s, 16);
        t1->irq[0] = ap_irq(s, 17); t1->irq[1] = ap_irq(s, 18);
        BesDualTimer *a0 = dualtimer_new(0x58002000, 32000);
        BesDualTimer *a1 = dualtimer_new(0x58003000, 6000000);
        a0->combined = a1->combined = true;
        a0->irq[0] = gic_spi(s, 87);
        a1->irq[0] = gic_spi(s, 88);
    }
    wdt_new(0x40082000);
    wdt_new(0x58001000);

    /* UARTs (PL011-compatible) */
    {
        static const struct { hwaddr base; int irq; } u[] = {
            { 0x4000B000, 27 }, { 0x4000C000, 28 }, { 0x4000D000, 29 }, { 0x40016000, 26 } };
        for (int i = 0; i < 4; i++) {
            g_uarts[i] = uart_new(u[i].base, ap_irq(s, u[i].irq), serial_hd(i));
        }
    }

    /* NOR controllers + flash windows (with remap) */
    norctl_init(s, &s->norctl[0], 0x40140000, &s->flash0, HIDDEN_FLASH0, fl0_a, 3);
    norctl_init(s, &s->norctl[1], 0x40148000, &s->flash1, HIDDEN_FLASH1, fl1_a, 3);

    psram_new(0x40150000, 0x40158000, false, &s->psram, 0x14000000);
    psram_new(0x401F0000, 0, true, &s->uhs, 0x1C000000);

    g_dmas[0] = dma_new(0x40120000, ap_irq(s, 5));
    g_dmas[1] = dma_new(0x40130000, ap_irq(s, 6));

    {
        BesTRNG *t = g_new0(BesTRNG, 1);
        static const uint16_t offs[] = { 0x100, 0x104, 0x108, 0x10C, 0x110, 0x114, 0x118, 0x11C,
                                         0x120, 0x124, 0x128, 0x12C, 0x130, 0x140, 0x1BC };
        for (unsigned i = 0; i < ARRAY_SIZE(offs); i++) {
            t->rf.known[offs[i] >> 2] = 1;
        }
        t->rf.v[0x100 >> 2] = 15;
        t->seed = 0x2003;
        t->irq = ap_irq(s, 33);
        bes_on_reset(trng_reset, t);
        memory_region_init_io(&t->mr, NULL, &trng_ops, t, "bes.trng", 0x1000);
        memory_region_add_subregion(sysmem, 0x40013000, &t->mr);
    }

    /* TRANSQ mailboxes */
    {
        BesTransq *ap = transq_new(0x40012000, "TRANSQ AP->A7", 32);
        BesTransq *a7 = transq_new(0x58004000, "TRANSQ A7->AP", 32);
        g_tq[0] = ap;
        g_tq[1] = a7;
        BesTransq *wap = transq_new(0x40011000, "TRANSQ AP->WiFi", 52);
        BesTransq *wf = transq_new(0x9000A000, "TRANSQ WiFi->AP", 52);
        ap->remote_irq = gic_spi(s, 83);
        ap->local_irq = ap_irq(s, 47);
        a7->remote_irq = ap_irq(s, 48);
        a7->local_irq = gic_spi(s, 82);
        wf->remote_irq = ap_irq(s, 51);
        wap->local_irq = ap_irq(s, 50);
        g_wlan = g_new0(BesWlan, 1);
        g_wlan->host = wap;
        g_wlan->dev = wf;
        g_wlan->nvic = &s->armv7m.nvic;
        g_wlan->queue = g_queue_new();
        g_wlan->mibs = g_hash_table_new_full(g_direct_hash, g_direct_equal, NULL,
                                             (GDestroyNotify)g_byte_array_unref);
        g_wlan->bh = qemu_bh_new(wlan_bh, g_wlan);
        bes_on_reset(wlan_machine_reset, g_wlan);
        if (s->wifi_chardev) {
            Chardev *chr = qemu_chr_find(s->wifi_chardev);
            if (!chr) {
                error_report("bes2003: wifi-chardev '%s' not found", s->wifi_chardev);
                exit(1);
            }
            qemu_chr_fe_init(&g_wlan->chr, chr, &error_abort);
            qemu_chr_fe_set_handlers(&g_wlan->chr, wlan_chr_can_receive, wlan_chr_receive, NULL, NULL,
                                     g_wlan, NULL, true);
            g_wlan->ext = true;
        }
        if (s->wifi_netdev) {
            NetClientState *peer = qemu_find_netdev(s->wifi_netdev);
            if (!peer) {
                error_report("bes2003: wifi-netdev '%s' not found", s->wifi_netdev);
                exit(1);
            }
            g_wlan->nic_conf.peers.ncs[0] = peer;
            g_wlan->nic_conf.peers.queues = 1;
            g_wlan->nic = qemu_new_nic(&wlan_nic_info, &g_wlan->nic_conf, "bes-wlan", "bes-wlan0",
                                       &g_wlan->nic_guard, g_wlan);
        }
        g_wlan->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, wlan_timer_cb, g_wlan);
        timer_mod(g_wlan->timer, SCALE_MS);
        wap->kick = wlan_tq_kick;
        wf->kick = wlan_tq_kick;
    }

    if (getenv("BES_WATCH_VT")) {
        MemoryRegion *w = g_new0(MemoryRegion, 1);
        vt_ram = memory_region_get_ram_ptr(&s->sram);
        memory_region_init_io(w, NULL, &vtw_ops, s, "bes.vtwatch", 0x400);
        memory_region_add_subregion_overlap(sysmem, 0x20000000, w, 10);
    }

    s->status_timer = timer_new_ms(QEMU_CLOCK_REALTIME, status_cb, s);
    timer_mod(s->status_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 5000);

    g_machine = s;
    bes_uart_baud_hook = bes_uart_baud;
    if (s->ctl_chardev) {
        Chardev *chr = qemu_chr_find(s->ctl_chardev);
        if (!chr) {
            error_report("bes2003: ctl-chardev '%s' not found", s->ctl_chardev);
            exit(1);
        }
        qemu_chr_fe_init(&s->ctl_chr, chr, &error_abort);
        qemu_chr_fe_set_handlers(&s->ctl_chr, ctl_can_receive, ctl_receive, NULL, NULL, s, NULL, true);
        s->ctl_connected = true;
    }
    qemu_input_handler_activate(qemu_input_handler_register(NULL, &bes_key_handler));
    if (s->pacer) {
        qemu_thread_create(&s->pacer_thread, "bes-pacer", bes_pacer_thread, s, QEMU_THREAD_DETACHED);
    }
    s->exit_notifier.notify = bes_exit_notify;
    qemu_add_exit_notifier(&s->exit_notifier);
    regfiles_snapshot();
    /* Registered before the CPU reset so the boot vector is in place first. */
    qemu_register_reset(bes_machine_reset, s);
    armv7m_load_kernel(s->armv7m.cpu, NULL, 0, 0);
}

static char *get_flash0(Object *o, Error **e) { return g_strdup(BES2003_MACHINE(o)->flash0_path); }
static void set_flash0(Object *o, const char *v, Error **e)
{
    g_free(BES2003_MACHINE(o)->flash0_path);
    BES2003_MACHINE(o)->flash0_path = g_strdup(v);
}
static char *get_flash1(Object *o, Error **e) { return g_strdup(BES2003_MACHINE(o)->flash1_path); }
static void set_flash1(Object *o, const char *v, Error **e)
{
    g_free(BES2003_MACHINE(o)->flash1_path);
    BES2003_MACHINE(o)->flash1_path = g_strdup(v);
}

static char *get_btchr(Object *o, Error **e) { return g_strdup(BES2003_MACHINE(o)->bt_chardev); }
static void set_btchr(Object *o, const char *v, Error **e)
{
    g_free(BES2003_MACHINE(o)->bt_chardev);
    BES2003_MACHINE(o)->bt_chardev = g_strdup(v);
}
static char *get_ctlchr(Object *o, Error **e) { return g_strdup(BES2003_MACHINE(o)->ctl_chardev); }
static void set_ctlchr(Object *o, const char *v, Error **e)
{
    g_free(BES2003_MACHINE(o)->ctl_chardev);
    BES2003_MACHINE(o)->ctl_chardev = g_strdup(v);
}

static bool get_pacer(Object *o, Error **e) { return BES2003_MACHINE(o)->pacer; }
static void set_pacer(Object *o, bool v, Error **e) { BES2003_MACHINE(o)->pacer = v; }
static bool get_persist(Object *o, Error **e) { return BES2003_MACHINE(o)->persist; }
static void set_persist(Object *o, bool v, Error **e) { BES2003_MACHINE(o)->persist = v; }
static char *get_wifichr(Object *o, Error **e) { return g_strdup(BES2003_MACHINE(o)->wifi_chardev); }
static void set_wifichr(Object *o, const char *v, Error **e)
{
    g_free(BES2003_MACHINE(o)->wifi_chardev);
    BES2003_MACHINE(o)->wifi_chardev = g_strdup(v);
}
static char *get_wifinet(Object *o, Error **e) { return g_strdup(BES2003_MACHINE(o)->wifi_netdev); }
static void set_wifinet(Object *o, const char *v, Error **e)
{
    g_free(BES2003_MACHINE(o)->wifi_netdev);
    BES2003_MACHINE(o)->wifi_netdev = g_strdup(v);
}

static void bes2003_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    mc->desc = "Ninebot TFT dashboard (BES2003: Cortex-M33 AP + 2x Cortex-A7)";
    mc->init = bes2003_init;
    mc->max_cpus = 1 + NUM_A7;
    mc->min_cpus = 1 + NUM_A7;
    mc->default_cpus = 1 + NUM_A7;
    mc->ignore_memory_transaction_failures = false;
    object_class_property_add_str(oc, "flash0", get_flash0, set_flash0);
    object_class_property_add_str(oc, "flash1", get_flash1, set_flash1);
    object_class_property_add_str(oc, "bt-chardev", get_btchr, set_btchr);
    object_class_property_add_str(oc, "ctl-chardev", get_ctlchr, set_ctlchr);
    object_class_property_add_str(oc, "wifi-chardev", get_wifichr, set_wifichr);
    object_class_property_add_bool(oc, "persist", get_persist, set_persist);
    object_class_property_add_bool(oc, "pacer", get_pacer, set_pacer);
    object_class_property_add_str(oc, "wifi-netdev", get_wifinet, set_wifinet);
}

static void bes2003_instance_init(Object *obj)
{
    BES2003_MACHINE(obj)->pacer = true;
}

static const TypeInfo bes2003_info = {
    .name = TYPE_BES2003_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(BesTFTState),
    .instance_init = bes2003_instance_init,
    .class_init = bes2003_class_init,
};

static void bes2003_register(void)
{
    type_register_static(&bes2003_info);
}
type_init(bes2003_register)
