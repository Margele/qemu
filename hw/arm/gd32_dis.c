/*
 * Ninebot "DIS" board (GD32F460-class Cortex-M4) running the original
 * 0115 application image (build id "VCU_..._GD32F460", bus node 0x01).
 *
 * Peripheral behaviour is a C port of an earlier (unpublished) Python/Unicorn
 * reference (gd32.py, usart.py, timers.py, canbus.py, adc.py, imu.py,
 * spi_nor.py, boot_probe.py:probe_dis).  NVIC, SysTick, FPU and exception
 * handling come from QEMU's armv7m container (mprofile.py is not needed).
 * Unknown MMIO is logged once per address (RAZ/WI) instead of stopping.
 *
 * Boot: no resident bootloader dump exists.  Like the Python loader the
 * application is placed at 0x08010400 and started from its own vector table
 * (VTOR preset, SP/PC loaded by the architectural reset).  The 0115
 * application verifies its 1 KiB package header at 0x08010000; without it
 * the firmware skips its own configuration and faults, so pass either
 *     -kernel <decrypted "RAW " package>             (header + application)
 * or  -kernel dis_app.bin -M gd32-dis,header=<package or 1 KiB header>
 *
 * Time base: QEMU_CLOCK_VIRTUAL without icount, i.e. wall-clock rate.  The
 * firmware programs SysTick for a 240 MHz core clock (reload 239999 = 1 ms);
 * that is also the "functional clock" of the Python model, whose
 * time_scale=20 instruction clock is not needed here.
 *
 * Typical invocation:
 *   qemu-system-arm -M gd32-dis,header=PKG.bin -kernel dis_app.bin \
 *       -display none -monitor none \
 *       -serial tcp:127.0.0.1:7001,server=on,wait=off,nodelay=on   (handlebars)
 *       -serial tcp:127.0.0.1:7002,server=on,wait=off,nodelay=on   (TFT link)
 *       -serial tcp:127.0.0.1:7003,server=on,wait=off,nodelay=on   (CAN)
 *       -serial tcp:127.0.0.1:7004,server=on,wait=off,nodelay=on   (control)
 *
 * External buses (every -serial is optional; peers must keep reading):
 *   serial0  UART4  0x40005000  handlebar bus, raw bytes (19200 baud).  The
 *                               firmware (node 0x01) polls nodes 0x13/0x14
 *                               with frames 5A A5 len src dst cmd idx data..
 *                               ck16 (ck16 = ~sum(len..data), little endian)
 *   serial1  USART5 0x40011400  link to the TFT, raw bytes (115200 baud),
 *                               same framing; TFT is node 0x23.  The 16-bit
 *                               key word leaves here as a write-without-ack
 *                               of TFT register 0x61:
 *                                   5A A5 02 01 23 03 61 lo hi ck_lo ck_hi
 *   serial2  CAN0 + CAN1        13-byte records, see the CAN section
 *   serial3  control/observation line protocol, see the ctl section
 *   serial4  USART2 0x40004800  raw bytes (115200 baud; node 0x09/0x08 traffic)
 *   serial5  UART3  0x40004C00  raw bytes (9600 baud)
 *   serial6  USART0 0x40011000  raw bytes (9600 baud, half duplex)
 *
 * Machine properties: header=<file>, pd2=<bool> (PD2 input level, also
 * settable at run time with qom-set), idle-fold=<bool>, pacer=<bool>,
 * status=<bool> (5 s status line on stderr).
 *
 * Copyright (c) 2026 Margele
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/bcd.h"
#include "qemu/cutils.h"
#include "qemu/error-report.h"
#include "qemu/units.h"
#include "qemu/main-loop.h"
#include "qemu/thread.h"
#include "qapi/error.h"
#include "hw/boards.h"
#include "hw/loader.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-clock.h"
#include "hw/arm/armv7m.h"
#include "hw/arm/boot.h"
#include "chardev/char-fe.h"
#include "system/system.h"
#include "system/address-spaces.h"
#include "system/runstate.h"
#include "system/reset.h"
#include "system/cpus.h"
#include "hw/core/cpu.h"
#include "target/arm/cpu.h"
#include "exec/cpu-common.h"
#ifdef __APPLE__
#include <pthread/qos.h>
#endif

#define TYPE_GD32_DIS_MACHINE MACHINE_TYPE_NAME("gd32-dis")
OBJECT_DECLARE_SIMPLE_TYPE(GD32DisState, GD32_DIS_MACHINE)

#define GD_CPU_HZ       240000000ULL
#define GD_FLASH_BASE   0x08000000u
#define GD_FLASH_SIZE   (1 * MiB)
#define GD_APP_HEADER   0x08010000u   /* 1 KiB "RAW " package header */
#define GD_APP_BASE     0x08010400u   /* application vector table */
#define GD_SRAM_BASE    0x20000000u
#define GD_SRAM_SIZE    (512 * KiB)
#define GD_NOR_SIZE     (16 * MiB)
#define GD_NUM_IRQ      96

/* Firmware 0115 FreeRTOS facts (status line and idle folding only). */
#define FW0115_ENTRY            0x080105ADu
#define FW0115_NUM_TASKS        0x2001D244u   /* uxCurrentNumberOfTasks */
#define FW0115_TERMINATION      0x2001D248u   /* uxDeletedTasksWaitingCleanUp */
#define FW0115_READY_PRIO0      0x2001D1C8u   /* pxReadyTasksLists[0].uxNumberOfItems */
#define FW0115_CURRENT_TCB      0x2001D1BCu   /* pxCurrentTCB (name at +52) */
#define FW0115_IDLE_LOOP_LO     0x08052A10u   /* idle task loop (signature check) */

typedef struct GD32DisState GD32DisState;
static GD32DisState *gd;

static inline int64_t gd_now_ns(void)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

static inline uint64_t gd_now_cycles(void)
{
    return muldiv64(gd_now_ns(), GD_CPU_HZ, NANOSECONDS_PER_SECOND);
}

static qemu_irq gd_irq(int n);

/* ------------------------------------------------------------------ */
/* Diagnostics                                                         */
/* ------------------------------------------------------------------ */
static GHashTable *gd_unknown_seen;
static int gd_unknown_count;

static uint32_t gd_cur_pc(void)
{
    if (current_cpu) {
        CPUARMState *env = cpu_env(current_cpu);
        return env->regs[15];
    }
    return 0;
}

static void gd_unknown(const char *dev, hwaddr addr, bool write,
                       unsigned size, uint64_t val)
{
    uintptr_t key = (uintptr_t)(addr | (write ? 1ull << 40 : 0));
    if (!gd_unknown_seen) {
        gd_unknown_seen = g_hash_table_new(g_direct_hash, g_direct_equal);
    }
    if (g_hash_table_contains(gd_unknown_seen, (gpointer)key)) {
        return;
    }
    g_hash_table_add(gd_unknown_seen, (gpointer)key);
    if (++gd_unknown_count <= 400) {
        fprintf(stderr, "[dis] unmodeled %s %s 0x%08" PRIx64 " size=%u val=0x%" PRIx64
                " pc=0x%08x\n", dev, write ? "W" : "R", (uint64_t)addr, size, val,
                gd_cur_pc());
    }
}

/* ------------------------------------------------------------------ */
/* Register page: word storage + explicit list of modelled offsets      */
/* (port of gd32.py RegisterPeripheral: 1/2/4 byte access inside a word)*/
/* ------------------------------------------------------------------ */
typedef struct GdPage GdPage;
struct GdPage {
    MemoryRegion mr;
    const char *name;
    hwaddr base;
    uint32_t size;
    uint32_t *v;
    uint8_t *known;
    uint32_t (*rd)(GdPage *p, hwaddr a);            /* word read, side effects */
    void (*wr)(GdPage *p, hwaddr a, uint32_t v);    /* word write */
};

#define PV(p, o) ((p)->v[(o) >> 2])

static uint64_t page_read(void *opaque, hwaddr off, unsigned size)
{
    GdPage *p = opaque;
    hwaddr a = off & ~3ull;
    if (!p->known[a >> 2] || (off & 3) + size > 4) {
        gd_unknown(p->name, p->base + off, false, size, 0);
        return 0;
    }
    uint32_t w = p->rd ? p->rd(p, a) : PV(p, a);
    return (w >> ((off & 3) * 8)) & MAKE_64BIT_MASK(0, size * 8);
}

static void page_write(void *opaque, hwaddr off, uint64_t value, unsigned size)
{
    GdPage *p = opaque;
    hwaddr a = off & ~3ull;
    if (!p->known[a >> 2] || (off & 3) + size > 4) {
        gd_unknown(p->name, p->base + off, true, size, value);
        return;
    }
    unsigned sh = (off & 3) * 8;
    uint32_t m = (uint32_t)MAKE_64BIT_MASK(0, size * 8) << sh;
    uint32_t nv = (PV(p, a) & ~m) | (((uint32_t)value << sh) & m);
    if (p->wr) {
        p->wr(p, a, nv);
    } else {
        PV(p, a) = nv;
    }
}

static const MemoryRegionOps page_ops = {
    .read = page_read, .write = page_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4, .unaligned = true },
    .impl = { .min_access_size = 1, .max_access_size = 4, .unaligned = true },
};

static void page_init(GdPage *p, MemoryRegion *parent, const char *name,
                      hwaddr base, uint32_t size,
                      uint32_t (*rd)(GdPage *, hwaddr),
                      void (*wr)(GdPage *, hwaddr, uint32_t))
{
    p->name = name;
    p->base = base;
    p->size = size;
    p->v = g_new0(uint32_t, size / 4);
    p->known = g_new0(uint8_t, size / 4);
    p->rd = rd;
    p->wr = wr;
    memory_region_init_io(&p->mr, NULL, &page_ops, p, name, size);
    memory_region_add_subregion(parent, base, &p->mr);
}

static void page_allow(GdPage *p, hwaddr lo, hwaddr hi_excl)
{
    for (hwaddr o = lo; o < hi_excl; o += 4) {
        p->known[o >> 2] = 1;
    }
}

static void page_clear(GdPage *p)
{
    memset(p->v, 0, p->size);
}

/* ------------------------------------------------------------------ */
/* Serial NOR (spi_nor.py: GD25Q128 profile, RAM backed)               */
/* ------------------------------------------------------------------ */
typedef struct GdNor {
    uint8_t *image;
    bool selected;
    int command;                /* -1: none */
    GByteArray *data;           /* bytes kept for the current command */
    uint32_t index;             /* bytes received after the opcode */
    uint8_t status[3];
    uint64_t transactions, write_count;
} GdNor;

static GdNor g_nor;

static const uint8_t nor_sfdp[52] = {
    0x53, 0x46, 0x44, 0x50, 0x01, 0x01, 0x00, 0xff, 0x00, 0x01, 0x01, 0x09, 0x10,
    0x00, 0x00, 0xff, 0x01, 0x20, 0x00, 0x00, 0xff, 0xff, 0xff, 0x07, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x20, 0x10, 0xd8, 0x00, 0x00, 0x00, 0x00,
};

static void nor_finish(GdNor *n)
{
    int cmd = n->command;
    const uint8_t *d = n->data->data;
    unsigned len = n->data->len;
    if (cmd < 0) {
        return;
    }
    n->transactions++;
    if (cmd == 6) {
        n->status[0] |= 2;
    } else if (cmd == 4) {
        n->status[0] &= ~2;
    } else if (cmd == 0x99) {
        memset(n->status, 0, sizeof(n->status));
    } else if (cmd == 1 && (n->status[0] & 2)) {
        if (len) {
            n->status[0] = d[0] & 0xFC;
        }
        if (len > 1) {
            n->status[1] = d[1];
        }
    } else if ((cmd == 2 || cmd == 0x20 || cmd == 0xD8 || cmd == 0xC7 || cmd == 0x60) &&
               (n->status[0] & 2)) {
        if (cmd == 0xC7 || cmd == 0x60) {
            memset(n->image, 0xFF, GD_NOR_SIZE);
        } else if (len >= 3) {
            uint32_t addr = ((d[0] << 16) | (d[1] << 8) | d[2]) % GD_NOR_SIZE;
            if (cmd == 2) {
                uint32_t page = addr & ~0xFFu;
                for (unsigned i = 3; i < len; i++) {
                    n->image[page | ((addr + i - 3) & 0xFF)] &= d[i];
                }
            } else {
                uint32_t size = cmd == 0x20 ? 4096 : 65536;
                addr &= ~(size - 1);
                memset(n->image + addr, 0xFF, size);
            }
        }
        n->write_count++;
        n->status[0] &= ~2;
    }
}

static void nor_select(GdNor *n, bool active)
{
    if (n->selected && !active) {
        nor_finish(n);
    }
    if (active && !n->selected) {
        n->command = -1;
        n->index = 0;
        g_byte_array_set_size(n->data, 0);
    }
    n->selected = active;
}

static uint8_t nor_exchange(GdNor *n, uint8_t value)
{
    if (!n->selected) {
        return 0xFF;
    }
    if (n->command < 0) {
        static const uint8_t ok[] = { 3, 0x0B, 0x9F, 0x90, 0xAB, 5, 0x35, 0x15, 6, 4, 0x66,
                                      0x99, 0xB9, 0x5A, 1, 2, 0x20, 0xD8, 0xC7, 0x60 };
        n->command = value;
        if (!memchr(ok, value, sizeof(ok))) {
            gd_unknown("SPI NOR opcode", value, true, 1, value);
        }
        return 0xFF;
    }
    uint32_t index = n->index++;
    int cmd = n->command;
    if (cmd == 1 || cmd == 2 || index < 4) {
        g_byte_array_append(n->data, &value, 1);
    }
    switch (cmd) {
    case 0x9F: {
        static const uint8_t id[3] = { 0xC8, 0x40, 0x18 };
        return id[index % 3];
    }
    case 5:
        return n->status[0];
    case 0x35:
        return n->status[1];
    case 0x15:
        return n->status[2];
    case 0xAB:
        return index >= 3 ? 0x17 : 0xFF;
    case 0x90:
        return index >= 3 ? (((index - 3) & 1) ? 0x17 : 0xC8) : 0xFF;
    case 3:
    case 0x0B:
    case 0x5A: {
        uint32_t header = cmd == 3 ? 3 : 4;
        if (index < header) {
            return 0xFF;
        }
        const uint8_t *d = n->data->data;
        uint32_t addr = ((d[0] << 16) | (d[1] << 8) | d[2]) + index - header;
        if (cmd == 0x5A) {
            return addr < sizeof(nor_sfdp) ? nor_sfdp[addr] : 0xFF;
        }
        return n->image[addr % GD_NOR_SIZE];
    }
    }
    return 0xFF;
}

/* ------------------------------------------------------------------ */
/* Stationary LSM6DSL-compatible IMU (imu.py)                          */
/* ------------------------------------------------------------------ */
typedef struct GdImu {
    uint8_t reg[128];
    bool selected, reading;
    int address;                /* -1: none */
    bool tilt;                  /* accel override active (e.g. rider sits -> board tilts) */
    int16_t ax, ay, az;         /* overridden raw accel counts */
    int16_t gx, gy, gz;         /* overridden raw gyro counts (motion of the sit) */
} GdImu;

static GdImu g_imu;

static void imu_reset(GdImu *m)
{
    memset(m, 0, sizeof(*m));
    m->reg[0x0F] = 0x6A;
    m->reg[0x12] = 4;
    m->address = -1;
}

static void imu_select(GdImu *m, bool selected)
{
    if (selected && !m->selected) {
        m->address = -1;
    }
    m->selected = selected;
}

static void imu_sample(GdImu *m)
{
    static const uint16_t scales[4] = { 16384, 2048, 8192, 4096 };
    uint16_t scale = scales[(m->reg[0x10] >> 2) & 3];
    m->reg[0x1E] = 3;
    memset(&m->reg[0x20], 0, 8);          /* temperature, gyro = 0 */
    int16_t ax = 0, ay = 0, az = (int16_t)scale;   /* upright: x,y = 0, z = +1 g */
    if (m->tilt) {                        /* rider sits: board pitches over */
        ax = m->ax;
        ay = m->ay;
        az = m->az;
        m->reg[0x22] = m->gx & 0xFF; m->reg[0x23] = (m->gx >> 8) & 0xFF;   /* gyro x */
        m->reg[0x24] = m->gy & 0xFF; m->reg[0x25] = (m->gy >> 8) & 0xFF;   /* gyro y */
        m->reg[0x26] = m->gz & 0xFF; m->reg[0x27] = (m->gz >> 8) & 0xFF;   /* gyro z */
    }
    m->reg[0x28] = ax & 0xFF; m->reg[0x29] = (ax >> 8) & 0xFF;
    m->reg[0x2A] = ay & 0xFF; m->reg[0x2B] = (ay >> 8) & 0xFF;
    m->reg[0x2C] = az & 0xFF; m->reg[0x2D] = (az >> 8) & 0xFF;
}

static uint8_t imu_exchange(GdImu *m, uint8_t value)
{
    uint8_t result = 0xFF;
    if (!m->selected) {
        return 0xFF;
    }
    if (m->address < 0) {
        m->address = value & 0x7F;
        m->reading = value & 0x80;
        return 0xFF;
    }
    if (m->reading) {
        imu_sample(m);
        result = m->reg[m->address];
    } else {
        m->reg[m->address] = value;
        if (m->address == 0x12) {
            m->reg[0x12] &= ~0x81;
        }
    }
    if (m->reg[0x12] & 4) {
        m->address = (m->address + 1) & 0x7F;
    }
    return result;
}

/* ------------------------------------------------------------------ */
/* Forward declarations between DMA / UART / timers / ADC               */
/* ------------------------------------------------------------------ */
static void dma_process(void);
static void dma_timer_requests(int timer, uint64_t requests);

/* ------------------------------------------------------------------ */
/* USART bank (usart.py)                                               */
/* ------------------------------------------------------------------ */
#define GD_NUART 8
#define UART_BUF 4096

static const hwaddr uart_bases[GD_NUART] = {
    0x40011000, 0x40004400, 0x40004800, 0x40004C00,
    0x40005000, 0x40011400, 0x40007800, 0x40007C00,
};
static const uint8_t uart_irqs[GD_NUART] = { 37, 38, 39, 52, 53, 71, 82, 83 };

typedef struct GdUart {
    GdPage p;
    int index;
    CharBackend chr;
    bool has_chr;
    uint8_t rx[UART_BUF];       /* bytes visible in the data register */
    unsigned rx_head, rx_count;
    uint8_t wire[UART_BUF];     /* bytes still "on the wire" (baud pacing) */
    unsigned wire_head, wire_count;
    QEMUTimer *wire_timer, *idle_timer;
    int64_t wire_due, idle_due;
    GByteArray *txbuf;          /* batched chardev output */
    int tx_hold;
    uint64_t tx_bytes, rx_bytes;
    /* observation of 5A A5 frames in the TX stream */
    uint8_t fr[9 + 255];
    unsigned fr_len;
} GdUart;

static GdUart g_uart[GD_NUART];

#define UR(u, o) PV(&(u)->p, o)

static void ctl_key_event(uint16_t word);

static uint32_t gd_pclk_hz(bool apb2);
static bool uart_rx_pin_asleep(unsigned index);

static int64_t uart_byte_ns(GdUart *u)
{
    /* 8N1 character time = 10 * BRR / PCLK (oversampling by 16).  usart.py
     * uses max(40, 40 * BRR) cycles of its 240 MHz clock, i.e. a 60 MHz UART
     * clock for every port.  That equals PCLK1 as the firmware programs it;
     * USART0/USART5 sit on APB2 (120 MHz), where the firmware's BRR values
     * mean 9600 / 115200 baud, so the bus clock is taken from RCU_CFG0. */
    uint64_t brr = MAX(1u, UR(u, 8));
    return MAX(1, muldiv64(10 * brr, NANOSECONDS_PER_SECOND,
                           gd_pclk_hz(uart_bases[u->index] >= 0x40010000)));
}

/* usart.py update(): TBE/TC always set, RBNE follows the queue.  Python
 * re-adds the interrupt to its pending set on every register access while
 * the condition holds; a level-triggered NVIC input is the same thing. */
static void uart_update(GdUart *u)
{
    uint32_t stat = (UR(u, 0) | 0xC0) & ~0x20u;
    if (u->rx_count) {
        stat |= 0x20;
    }
    UR(u, 0) = stat;
    uint32_t ctl0 = UR(u, 12);
    bool level = (ctl0 & 0x80) || ((ctl0 & 0x40) && (stat & 0x40)) ||
                 ((ctl0 & 0x20) && u->rx_count) || ((ctl0 & 0x10) && (stat & 0x10));
    qemu_set_irq(gd_irq(uart_irqs[u->index]), level);
}

static void uart_tx_flush(GdUart *u)
{
    if (u->txbuf->len) {
        if (u->has_chr) {
            qemu_chr_fe_write_all(&u->chr, u->txbuf->data, u->txbuf->len);
        }
        g_byte_array_set_size(u->txbuf, 0);
    }
}

/* Watch complete bus frames leaving on a UART (observation only). */
static void uart_tx_observe(GdUart *u, uint8_t b)
{
    if (u->fr_len == 0 && b != 0x5A) {
        return;
    }
    if (u->fr_len == 1 && b != 0xA5) {
        u->fr_len = b == 0x5A ? 1 : 0;
        return;
    }
    u->fr[u->fr_len++] = b;
    if (u->fr_len < 3 || u->fr_len < u->fr[2] + 9u) {
        return;
    }
    unsigned n = u->fr_len;
    uint32_t sum = 0;
    for (unsigned i = 2; i < n - 2; i++) {
        sum += u->fr[i];
    }
    u->fr_len = 0;
    if (((~sum) & 0xFFFF) != (u->fr[n - 2] | (u->fr[n - 1] << 8))) {
        return;
    }
    /* src=fr[3] dst=fr[4] cmd=fr[5] idx=fr[6] */
    if (u->index == 5 && u->fr[4] == 0x23 && u->fr[6] == 0x61 && u->fr[2] == 2) {
        ctl_key_event(u->fr[7] | (u->fr[8] << 8));
    }
}

static void uart_tx_byte(GdUart *u, uint8_t b)
{
    u->tx_bytes++;
    g_byte_array_append(u->txbuf, &b, 1);
    uart_tx_observe(u, b);
    if (!u->tx_hold) {
        uart_tx_flush(u);
    }
}

static uint32_t uart_read_register(GdUart *u, unsigned reg)
{
    if (reg == 0) {
        uart_update(u);
    }
    if (reg == 4) {
        uint32_t value = 0;
        if (u->rx_count) {
            value = u->rx[u->rx_head];
            u->rx_head = (u->rx_head + 1) % UART_BUF;
            u->rx_count--;
        }
        UR(u, 0) &= ~0x10u;
        uart_update(u);
        return value;
    }
    return UR(u, reg);
}

static void uart_write_register(GdUart *u, unsigned reg, uint32_t value)
{
    if (reg == 4) {
        uart_tx_byte(u, value);
    } else {
        UR(u, reg) = value;
    }
    uart_update(u);
}

static uint32_t uart_rd(GdPage *p, hwaddr a)
{
    return uart_read_register(container_of(p, GdUart, p), a);
}

static void uart_wr(GdPage *p, hwaddr a, uint32_t v)
{
    uart_write_register(container_of(p, GdUart, p), a, v);
}

static int uart_decode(uint32_t address, unsigned *reg)
{
    for (int i = 0; i < GD_NUART; i++) {
        if (address >= uart_bases[i] && address < uart_bases[i] + 0x1C) {
            *reg = address - uart_bases[i];
            return i;
        }
    }
    return -1;
}

/* usart.py advance(): one byte per byte-time from the wire queue into the
 * data register; IDLE is flagged one byte-time after the last byte. */
static void uart_wire_cb(void *opaque)
{
    GdUart *u = opaque;
    int64_t now = gd_now_ns();
    while (u->wire_count && u->wire_due <= now) {
        int64_t byte = uart_byte_ns(u);
        if (u->rx_count < UART_BUF) {
            u->rx[(u->rx_head + u->rx_count++) % UART_BUF] = u->wire[u->wire_head];
        }
        u->wire_head = (u->wire_head + 1) % UART_BUF;
        u->wire_count--;
        UR(u, 0) &= ~0x10u;
        u->idle_due = u->wire_due + byte;
        u->wire_due += byte;
        dma_process();
        uart_update(u);
    }
    if (u->wire_count) {
        timer_mod_ns(u->wire_timer, u->wire_due);
    } else {
        timer_mod_ns(u->idle_timer, u->idle_due);
    }
    if (u->has_chr) {
        qemu_chr_fe_accept_input(&u->chr);
    }
}

static void uart_idle_cb(void *opaque)
{
    GdUart *u = opaque;
    if (u->wire_count) {
        return;
    }
    UR(u, 0) |= 0x10;
    uart_update(u);
}

static void uart_inject(GdUart *u, const uint8_t *buf, int size)
{
    if (!u->wire_count && size > 0) {
        u->wire_due = gd_now_ns() + uart_byte_ns(u);
        timer_mod_ns(u->wire_timer, u->wire_due);
    }
    for (int i = 0; i < size && u->wire_count < UART_BUF; i++) {
        u->wire[(u->wire_head + u->wire_count++) % UART_BUF] = buf[i];
        u->rx_bytes++;
    }
}

static int uart_can_receive(void *opaque)
{
    GdUart *u = opaque;
    return UART_BUF - u->wire_count;
}

static void uart_receive(void *opaque, const uint8_t *buf, int size)
{
    GdUart *u = opaque;
    if (size > 0 && uart_rx_pin_asleep(u->index)) {
        return;             /* the start bit was an EXTI edge, the byte itself is lost */
    }
    uart_inject(u, buf, size);
}

static void uart_reset(GdUart *u)
{
    page_clear(&u->p);
    UR(u, 0) = 0xC0;
    u->rx_head = u->rx_count = 0;
    u->wire_head = u->wire_count = 0;
    u->fr_len = 0;
    timer_del(u->wire_timer);
    timer_del(u->idle_timer);
}

/* ------------------------------------------------------------------ */
/* ADC (adc.py)                                                        */
/* ------------------------------------------------------------------ */
typedef struct GdAdc {
    GdPage p;
    uint16_t inputs[19];
    unsigned seq_pos[3];
    uint32_t generation;
    bool started;
} GdAdc;

static GdAdc g_adc;

static uint32_t adc_sample(GdAdc *a, int index)
{
    uint32_t control = PV(&a->p, index * 0x100 + 0x2C);
    unsigned length = ((control >> 20) & 15) + 1;
    unsigned position = a->seq_pos[index] % length;
    uint32_t reg = PV(&a->p, index * 0x100 + (position < 6 ? 0x34 : position < 12 ? 0x30 : 0x2C));
    unsigned shift = (position < 6 ? position : position < 12 ? position - 6 : position - 12) * 5;
    unsigned channel = (reg >> shift) & 31;
    a->seq_pos[index] = (position + 1) % length;
    return channel < ARRAY_SIZE(a->inputs) ? a->inputs[channel] : 0;
}

static bool adc_is_data(uint32_t address)
{
    return address == 0x4001204C || address == 0x4001214C || address == 0x4001224C ||
           address == 0x40012308;
}

static uint32_t adc_data(GdAdc *a, uint32_t address)
{
    uint32_t off = address - 0x40012000;
    if (off == 0x308) {
        uint32_t lo = adc_sample(a, 0);
        return lo | (adc_sample(a, 1) << 16);
    }
    return adc_sample(a, off / 0x100);
}

/*
 * ADC0..2 share IRQ 18.  The 0115 firmware converts one regular channel at a
 * time with EOCIE set and blocks until its ISR reads RDATA, so the end of a
 * software-started conversion must raise the interrupt (STAT.EOC && CTL0.EOCIE).
 */
#define GD_ADC_IRQ 18

static void adc_update_irq(GdAdc *a)
{
    bool level = false;
    for (unsigned i = 0; i < 3; i++) {
        level |= (PV(&a->p, i * 0x100) & 2) && (PV(&a->p, i * 0x100 + 4) & (1u << 5));
    }
    qemu_set_irq(gd_irq(GD_ADC_IRQ), level);
}

static uint32_t adc_rd(GdPage *p, hwaddr a)
{
    GdAdc *adc = container_of(p, GdAdc, p);
    if (adc_is_data(0x40012000 + a)) {
        uint32_t value = adc_data(adc, 0x40012000 + a);
        if (a < 0x300) {
            PV(p, a & 0x300) &= ~2u;           /* reading RDATA clears EOC */
            adc_update_irq(adc);
        }
        return value;
    }
    return PV(p, a);
}

static void adc_wr(GdPage *p, hwaddr a, uint32_t value)
{
    GdAdc *adc = container_of(p, GdAdc, p);
    PV(p, a) = value;
    if (a == 0 || a == 0x100 || a == 0x200 || a == 4 || a == 0x104 || a == 0x204) {
        adc_update_irq(adc);                    /* STAT flags cleared or EOCIE changed */
    }
    if (a == 8 || a == 0x108 || a == 0x208) {
        /* Calibration and software-start bits self-clear on completion. */
        PV(p, a) &= ~(12u | (1u << 30) | (1u << 22));
        if ((value & (1u << 30)) && (value & 1)) {
            adc->generation++;
            adc->started = true;
            PV(p, a - 8) |= 2;
            dma_process();
            adc_update_irq(adc);
        }
    }
}

static void adc_reset(GdAdc *a)
{
    page_clear(&a->p);
    for (unsigned i = 0; i < ARRAY_SIZE(a->inputs); i++) {
        a->inputs[i] = 2048;
    }
    a->inputs[17] = 1500;
    memset(a->seq_pos, 0, sizeof(a->seq_pos));
    a->generation = 0;
    a->started = false;
}

/* ------------------------------------------------------------------ */
/* General timers (timers.py)                                          */
/* Counter clock = 240 MHz / (PSC + 1) as in the Python model.  Only   */
/* free-running up/down counting, update events and timer-clocked DMA  */
/* requests are modelled (the firmware uses TIMER3 + DMA0 ch6 for the  */
/* LED strip and programs TIMER5).  Counters are advanced lazily on    */
/* register access and by a 200 us tick while any timer is enabled.    */
/* ------------------------------------------------------------------ */
#define GD_NTIMER 14
#define TIMER_TICK_NS 200000

static const hwaddr timer_bases[GD_NTIMER] = {
    0x40010000, 0x40000000, 0x40000400, 0x40000800, 0x40000C00, 0x40001000, 0x40001400,
    0x40010400, 0x40014000, 0x40014400, 0x40014800, 0x40001800, 0x40001C00, 0x40002000,
};
static const uint8_t timer_update_irq[GD_NTIMER] = {
    25, 28, 29, 30, 50, 54, 55, 44, 24, 25, 26, 43, 44, 45,
};

typedef struct GdTimer {
    GdPage p;
    int index;
    uint64_t fraction;
} GdTimer;

typedef struct GdTimers {
    GdTimer t[GD_NTIMER];
    uint64_t last_cycles;
    QEMUTimer *tick;
} GdTimers;

static GdTimers g_timers;

#define TR(t, o) PV(&(t)->p, o)

static int64_t floordiv(int64_t a, int64_t b)
{
    int64_t q = a / b;
    if ((a % b) && ((a < 0) != (b < 0))) {
        q--;
    }
    return q;
}

static int64_t floormod(int64_t a, int64_t b)
{
    return a - floordiv(a, b) * b;
}

static int timer_decode(uint32_t address, unsigned *reg)
{
    for (int i = 0; i < GD_NTIMER; i++) {
        if (address >= timer_bases[i] && address < timer_bases[i] + 0x400) {
            *reg = address - timer_bases[i];
            return i;
        }
    }
    return -1;
}

static bool timer_free_running(GdTimer *t)
{
    return (TR(t, 0) & 1) && !(TR(t, 0) & 0x60) && !(TR(t, 8) & 7);
}

static void timer_set_update(GdTimer *t)
{
    if (!(TR(t, 0) & 2)) {
        TR(t, 0x10) |= 1;
    }
}

static void timers_refresh_irqs(void);
static void timers_rearm(void);

static void timers_advance(void)
{
    GdTimers *ts = &g_timers;
    uint64_t now = gd_now_cycles();
    uint64_t elapsed = now - ts->last_cycles;
    ts->last_cycles = now;
    for (int i = 0; i < GD_NTIMER; i++) {
        GdTimer *t = &ts->t[i];
        if (!timer_free_running(t)) {
            continue;   /* Non-free-running modes are not modelled (as in Python). */
        }
        uint64_t divisor = (TR(t, 0x28) & 0xFFFF) + 1;
        uint64_t total = elapsed + t->fraction;
        int64_t steps = total / divisor;
        t->fraction = total % divisor;
        int64_t period = (int64_t)TR(t, 0x2C) + 1;
        int64_t previous = TR(t, 0x24), count = previous;
        bool down = TR(t, 0) & 0x10;
        bool overflow;
        int64_t updates;
        if (down) {
            overflow = steps > count;
            updates = floordiv(steps + period - 1 - count, period);
            count = floormod(count - steps, period);
        } else {
            overflow = count + steps >= period;
            updates = floordiv(count + steps, period);
            count = floormod(count + steps, period);
        }
        TR(t, 0x24) = count;
        if (overflow) {
            timer_set_update(t);
            if (TR(t, 0) & 8) {
                TR(t, 0) &= ~1u;
            }
        }
        int64_t requests = (TR(t, 0x0C) & 0x100) ? updates : 0;
        for (int ch = 0; ch < 4; ch++) {
            int64_t compare = TR(t, 0x34 + 4 * ch);
            if (!(TR(t, 0x0C) & (0x200u << ch)) || compare >= period) {
                continue;
            }
            if (down) {
                requests += floordiv(previous - 1 - compare, period) -
                            floordiv(previous - steps - 1 - compare, period);
            } else {
                requests += floordiv(previous + steps - compare, period) -
                            floordiv(previous - compare, period);
            }
        }
        if (requests > 0) {
            dma_timer_requests(i, requests);
        }
    }
    timers_refresh_irqs();
}

static void timers_refresh_irqs(void)
{
    GdTimers *ts = &g_timers;
    bool level[GD_NUM_IRQ] = { false };
    for (int i = 0; i < GD_NTIMER; i++) {
        GdTimer *t = &ts->t[i];
        if (TR(t, 0x0C) & TR(t, 0x10) & 1) {
            level[timer_update_irq[i]] = true;
        }
    }
    for (int i = 0; i < GD_NTIMER; i++) {
        qemu_set_irq(gd_irq(timer_update_irq[i]), level[timer_update_irq[i]]);
    }
}

static void timers_rearm(void)
{
    GdTimers *ts = &g_timers;
    for (int i = 0; i < GD_NTIMER; i++) {
        if (timer_free_running(&ts->t[i])) {
            if (!timer_pending(ts->tick)) {
                timer_mod_ns(ts->tick, gd_now_ns() + TIMER_TICK_NS);
            }
            return;
        }
    }
}

static void timers_tick_cb(void *opaque)
{
    timers_advance();
    timers_rearm();
}

static uint32_t timer_rd(GdPage *p, hwaddr a)
{
    timers_advance();
    return PV(p, a);
}

static void timer_wr(GdPage *p, hwaddr a, uint32_t value)
{
    GdTimer *t = container_of(p, GdTimer, p);
    timers_advance();
    if (a == 0x10) {
        TR(t, a) &= value;      /* status bits clear on writing zero */
    } else if (a == 0x14) {
        if (value & 1) {
            TR(t, 0x24) = (TR(t, 0) & 0x10) ? TR(t, 0x2C) : 0;
            t->fraction = 0;
            if (!(TR(t, 0) & 4)) {
                timer_set_update(t);
            }
        }
        TR(t, a) = 0;
    } else {
        TR(t, a) = value;
    }
    timers_refresh_irqs();
    timers_rearm();
}

static void timers_reset(void)
{
    GdTimers *ts = &g_timers;
    for (int i = 0; i < GD_NTIMER; i++) {
        page_clear(&ts->t[i].p);
        TR(&ts->t[i], 0x2C) = 0xFFFF;
        ts->t[i].fraction = 0;
    }
    ts->last_cycles = gd_now_cycles();
    timer_del(ts->tick);
}

/* ------------------------------------------------------------------ */
/* DMA0/DMA1 (gd32.py DMA)                                             */
/* ------------------------------------------------------------------ */
typedef struct GdDma {
    GdPage p;
    bool busy;
    uint32_t pos[16], reload[16];
    uint32_t adc_gen[16];
    bool adc_gen_valid[16];
    uint64_t transfers;
} GdDma;

static GdDma g_dma;

#define DV(o) PV(&g_dma.p, o)

static const uint8_t dma_shift[4] = { 0, 6, 16, 22 };
static const uint8_t dma_irqn[2][8] = {
    { 11, 12, 13, 14, 15, 16, 17, 47 },
    { 56, 57, 58, 59, 60, 68, 69, 70 },
};

static inline int dma_idx(int c, int ch)
{
    return c * 8 + ch;
}

/* Transfer-complete / half-transfer interrupts are edge events (the Python
 * model pends them once per completion, independent of stale flags). */
static void dma_complete(int c, int ch, hwaddr base, uint32_t control, bool circular)
{
    GdDma *d = &g_dma;
    hwaddr ctl = c * 0x400;
    DV(ctl + (ch < 4 ? 0 : 4)) |= 1u << (dma_shift[ch % 4] + 5);
    if (circular) {
        DV(base + 4) = d->reload[dma_idx(c, ch)];
        d->pos[dma_idx(c, ch)] = 0;
    } else {
        DV(base) &= ~1u;
        DV(base + 4) = 0;
    }
    if (control & 0x10) {
        qemu_irq_pulse(gd_irq(dma_irqn[c][ch]));
    }
}

static void dma_half_complete(int c, int ch, hwaddr base, uint32_t control)
{
    GdDma *d = &g_dma;
    hwaddr ctl = c * 0x400;
    if (d->pos[dma_idx(c, ch)] != d->reload[dma_idx(c, ch)] / 2) {
        return;
    }
    DV(ctl + (ch < 4 ? 0 : 4)) |= 1u << (dma_shift[ch % 4] + 4);
    if (control & 8) {
        qemu_irq_pulse(gd_irq(dma_irqn[c][ch]));
    }
}

static void spi3_data_write(uint32_t value);
static uint32_t spi3_data_read(void);

static void dma_process(void)
{
    GdDma *d = &g_dma;
    if (d->busy) {
        return;
    }
    d->busy = true;
    for (int c = 0; c < 2; c++) {
        hwaddr ctl = c * 0x400;
        for (int ch = 0; ch < 8; ch++) {
            hwaddr base = ctl + 0x10 + ch * 0x18;
            uint32_t control = DV(base), count = DV(base + 4);
            int idx = dma_idx(c, ch);
            if (!(control & 1) || !count) {
                continue;
            }
            unsigned direction = (control >> 6) & 3;
            uint32_t peripheral = DV(base + 8);
            unsigned reg = 0;
            int timer = timer_decode(peripheral, &reg);
            if (timer >= 0 && direction == 1 && reg >= 0x34 && reg < 0x44 && !(reg & 3)) {
                continue;   /* Requests are clocked by the timer, not DMA enable. */
            }
            if (adc_is_data(peripheral) && direction == 0) {
                GdAdc *adc = &g_adc;
                if (!adc->started) {
                    continue;
                }
                if (d->adc_gen_valid[idx] && d->adc_gen[idx] == adc->generation) {
                    continue;
                }
                d->adc_gen_valid[idx] = true;
                d->adc_gen[idx] = adc->generation;
                unsigned width = 1u << ((control >> 13) & 3);
                for (uint32_t i = 0; i < count; i++) {
                    uint32_t value = cpu_to_le32(adc_data(adc, peripheral));
                    cpu_physical_memory_write(DV(base + 12) + ((control & 0x400) ? i * width : 0),
                                              &value, MIN(width, 4u));
                }
                dma_complete(c, ch, base, control, control & 0x100);
                continue;
            }
            int ui = uart_decode(peripheral, &reg);
            if (ui >= 0 && reg == 4 && direction <= 1) {
                GdUart *u = &g_uart[ui];
                if (((control >> 11) & 3) || ((control >> 13) & 3)) {
                    gd_unknown("DMA width (UART)", 0x40026000 + base, true, 4, control);
                    continue;
                }
                if (direction == 0) {
                    while (u->rx_count && DV(base + 4)) {
                        uint8_t value = uart_read_register(u, 4);
                        uint32_t pos = d->pos[idx];
                        cpu_physical_memory_write(DV(base + 12) + ((control & 0x400) ? pos : 0),
                                                  &value, 1);
                        d->pos[idx] = pos + 1;
                        DV(base + 4) -= 1;
                        dma_half_complete(c, ch, base, control);
                        if (DV(base + 4) == 0) {
                            dma_complete(c, ch, base, control, control & 0x100);
                        }
                    }
                } else {
                    if (control & 0x100) {
                        gd_unknown("DMA circular UART TX", 0x40026000 + base, true, 4, control);
                        continue;
                    }
                    u->tx_hold++;
                    for (uint32_t i = 0; i < count; i++) {
                        uint8_t value;
                        cpu_physical_memory_read(DV(base + 12) + ((control & 0x400) ? i : 0),
                                                 &value, 1);
                        uart_write_register(u, 4, value);
                    }
                    u->tx_hold--;
                    uart_tx_flush(u);
                    dma_complete(c, ch, base, control, false);
                }
                continue;
            }
            if (peripheral != 0x4001340C || direction > 1 || (control & 0x100)) {
                gd_unknown("DMA transfer (peripheral address)", peripheral, direction == 1, 4, control);
                continue;
            }
            if (direction == 0) {
                continue;   /* Armed RX waits for matching TX clocks. */
            }
            if (((control >> 11) & 3) || ((control >> 13) & 3)) {
                gd_unknown("DMA width (SPI3)", 0x40026000 + base, true, 4, control);
                continue;
            }
            int rxch[8], nrx = 0;
            for (int rc = 0; rc < 8; rc++) {
                hwaddr rb = ctl + 0x10 + rc * 0x18;
                uint32_t ctrl = DV(rb);
                if ((ctrl & 1) && ((ctrl >> 6) & 3) == 0 && DV(rb + 8) == peripheral) {
                    rxch[nrx++] = rc;
                }
            }
            uint32_t address = DV(base + 12);
            for (uint32_t index = 0; index < count; index++) {
                uint8_t value;
                cpu_physical_memory_read(address + ((control & 0x400) ? index : 0), &value, 1);
                spi3_data_write(value);
                for (int k = 0; k < nrx; k++) {
                    int rc = rxch[k];
                    hwaddr rb = ctl + 0x10 + rc * 0x18;
                    uint32_t ctrl = DV(rb);
                    if (DV(rb + 4)) {
                        uint8_t response = spi3_data_read();
                        uint32_t position = d->pos[dma_idx(c, rc)];
                        cpu_physical_memory_write(DV(rb + 12) + ((ctrl & 0x400) ? position : 0),
                                                  &response, 1);
                        d->pos[dma_idx(c, rc)] = position + 1;
                        DV(rb + 4) -= 1;
                    }
                }
            }
            /* Python captured the RX control words before the transfer. */
            uint32_t rxctrl[8];
            for (int k = 0; k < nrx; k++) {
                rxctrl[k] = DV(ctl + 0x10 + rxch[k] * 0x18);
            }
            dma_complete(c, ch, base, control, false);
            for (int k = 0; k < nrx; k++) {
                hwaddr rb = ctl + 0x10 + rxch[k] * 0x18;
                if (DV(rb + 4) == 0) {
                    dma_complete(c, rxch[k], rb, rxctrl[k], false);
                }
            }
            d->transfers++;
        }
    }
    d->busy = false;
}

static void dma_timer_requests(int timer, uint64_t requests)
{
    GdDma *d = &g_dma;
    for (int c = 0; c < 2; c++) {
        hwaddr ctl = c * 0x400;
        for (int ch = 0; ch < 8; ch++) {
            hwaddr base = ctl + 0x10 + ch * 0x18;
            uint32_t control = DV(base);
            int idx = dma_idx(c, ch);
            unsigned reg = 0;
            int target = timer_decode(DV(base + 8), &reg);
            if (!(control & 1) || ((control >> 6) & 3) != 1 || target != timer) {
                continue;
            }
            if (reg < 0x34 || reg >= 0x44 || (reg & 3)) {
                gd_unknown("timer DMA target", DV(base + 8), true, 4, control);
                return;
            }
            unsigned pwidth = 1u << ((control >> 11) & 3), mwidth = 1u << ((control >> 13) & 3);
            if (pwidth > 4 || mwidth > 4) {
                gd_unknown("DMA width (timer)", 0x40026000 + base, true, 4, control);
                return;
            }
            uint64_t n = MIN(requests, (uint64_t)DV(base + 4));
            for (uint64_t k = 0; k < n; k++) {
                uint32_t pos = d->pos[idx], value = 0;
                cpu_physical_memory_read(DV(base + 12) + ((control & 0x400) ? pos * mwidth : 0),
                                         &value, mwidth);
                value = le32_to_cpu(value);
                if (pwidth < 4) {
                    value &= (1u << (8 * pwidth)) - 1;
                }
                TR(&g_timers.t[timer], reg) = value;
                d->pos[idx] = pos + 1;
                DV(base + 4) -= 1;
                if (DV(base + 4) == 0) {
                    dma_complete(c, ch, base, control, control & 0x100);
                    d->transfers++;
                    break;
                }
            }
        }
    }
}

static void dma_wr(GdPage *p, hwaddr a, uint32_t value)
{
    GdDma *d = &g_dma;
    hwaddr ctl = a & 0x400, off = a - ctl;
    if (off == 8 || off == 12) {
        DV(ctl + off - 8) &= ~value;
        return;
    }
    DV(a) = value;
    if (off >= 0x10 && (off - 0x10) % 0x18 == 0 && (value & 1)) {
        int idx = dma_idx(ctl ? 1 : 0, (off - 0x10) / 0x18);
        d->pos[idx] = 0;
        d->reload[idx] = DV(a + 4);
        dma_process();
    }
}

static void dma_reset(void)
{
    GdDma *d = &g_dma;
    page_clear(&d->p);
    for (int c = 0; c < 2; c++) {
        for (int ch = 0; ch < 8; ch++) {
            DV(c * 0x400 + 0x10 + ch * 0x18 + 20) = 0x21;
        }
    }
    d->busy = false;
    memset(d->pos, 0, sizeof(d->pos));
    memset(d->reload, 0, sizeof(d->reload));
    memset(d->adc_gen_valid, 0, sizeof(d->adc_gen_valid));
}

/* ------------------------------------------------------------------ */
/* GPIO (gd32.py GPIO): unconnected inputs read high                   */
/* ------------------------------------------------------------------ */
#define GD_NPORT 11

typedef struct GdGpio {
    GdPage p;
    uint16_t input[GD_NPORT];
} GdGpio;

static GdGpio g_gpio;

static void exti_pin_edge(unsigned port, unsigned pin, bool rising);
static bool exti_pin_selected(unsigned port, unsigned pin);

#define GP(port, reg) PV(&g_gpio.p, (port) * 0x400 + (reg))

static uint32_t gpio_rd(GdPage *p, hwaddr a)
{
    unsigned port = a / 0x400, reg = a % 0x400;
    if (reg == 16) {
        uint32_t mode = GP(port, 0), outputs = 0;
        for (int pin = 0; pin < 16; pin++) {
            if (((mode >> (2 * pin)) & 3) == 1) {
                outputs |= 1u << pin;
            }
        }
        return (g_gpio.input[port] & ~outputs) | (GP(port, 20) & outputs);
    }
    return PV(p, a);
}

static void gpio_wr(GdPage *p, hwaddr a, uint32_t value)
{
    unsigned port = a / 0x400, reg = a % 0x400;
    if (reg == 16) {
        gd_unknown("GD32 GPIO (ISTAT write)", p->base + a, true, 4, value);
        return;
    }
    if (reg == 24) {
        GP(port, 20) = (GP(port, 20) | (value & 0xFFFF)) & ~(value >> 16);
    } else if (reg == 40) {
        GP(port, 20) &= ~value;
    } else {
        PV(p, a) = value;
    }
    if (reg == 20 || reg == 24 || reg == 40) {
        if (port == 0) {
            nor_select(&g_nor, !(GP(0, 20) & 0x8000));     /* PA15: NOR chip select */
        } else if (port == 3) {
            imu_select(&g_imu, !(GP(3, 20) & 0x80));       /* PD7: IMU chip select */
        }
    }
}

static void gpio_reset(void)
{
    page_clear(&g_gpio.p);
    GP(0, 0) = 0xA8000000;
    GP(1, 0) = 0x280;
}

static void gpio_set_pin(unsigned port, unsigned pin, bool high)
{
    if (port >= GD_NPORT || pin >= 16) {
        return;
    }
    bool was = g_gpio.input[port] >> pin & 1;
    if (high) {
        g_gpio.input[port] |= 1u << pin;
    } else {
        g_gpio.input[port] &= ~(1u << pin);
    }
    if (was != high) {
        exti_pin_edge(port, pin, high);
    }
}

/* Before it sleeps the firmware takes the receive pins of the cloud box (USART2, PB11) and the TFT
 * (USART5, PC7) away from the USART and makes them EXTI inputs: traffic then wakes it by the falling
 * edge of the start bit, and what arrives until the pin is switched back is not received. */
static bool uart_rx_pin_asleep(unsigned index)
{
    static const struct { uint8_t uart, port, pin; } rx[] = { { 2, 1, 11 }, { 5, 2, 7 } };
    for (unsigned i = 0; i < ARRAY_SIZE(rx); i++) {
        if (rx[i].uart == index && ((GP(rx[i].port, 0) >> (2 * rx[i].pin)) & 3) == 0 &&
            exti_pin_selected(rx[i].port, rx[i].pin)) {
            exti_pin_edge(rx[i].port, rx[i].pin, false);
            return true;
        }
    }
    return false;
}

/* ------------------------------------------------------------------ */
/* RCU: oscillator/PLL ready + clock mux acknowledge, immediate         */
/* ------------------------------------------------------------------ */
static GdPage g_rcu;

static void rcu_wr(GdPage *p, hwaddr a, uint32_t value)
{
    if (a == 0) {
        static const uint8_t pairs[][2] = { {0, 1}, {16, 17}, {24, 25}, {26, 27}, {28, 29} };
        for (unsigned i = 0; i < ARRAY_SIZE(pairs); i++) {
            if (value & (1u << pairs[i][0])) {
                value |= 1u << pairs[i][1];
            } else {
                value &= ~(1u << pairs[i][1]);
            }
        }
    } else if (a == 8) {
        value = (value & ~0xCu) | ((value & 3) << 2);
    } else if (a == 0x70 || a == 0x74) {        /* LXTAL / IRC32K: stable as soon as enabled */
        value = (value & ~2u) | ((value & 1) << 1);
    }
    PV(p, a) = value;
}

/* AHB is the 240 MHz core clock the firmware's SysTick setup assumes. */
static uint32_t gd_pclk_hz(bool apb2)
{
    uint32_t psc = (PV(&g_rcu, 8) >> (apb2 ? 13 : 10)) & 7;
    return GD_CPU_HZ >> (psc < 4 ? 0 : psc - 3);
}

static void rcu_reset(void)
{
    page_clear(&g_rcu);
    PV(&g_rcu, 0) = 0x83;
    PV(&g_rcu, 4) = 0x24003010;
}

/* ------------------------------------------------------------------ */
/* PMU (0x000) + DAC (0x400): voltage scaling / high-drive handshake    */
/* ------------------------------------------------------------------ */
static GdPage g_pmu;

static void pmu_wr(GdPage *p, hwaddr a, uint32_t value)
{
    if (a == 0x434) {
        PV(p, a) &= ~value;
        return;
    }
    PV(p, a) = value;
    if (a == 0) {
        PV(p, 4) = (PV(p, 4) & ~0x30000u) | (value & 0x30000);
    } else if (a >= 0x400 && a < 0x434) {
        /* Right/left aligned holding registers refer to the same channels. */
        for (unsigned channel = 0; channel < 2; channel++) {
            hwaddr first = 0x408 + 12 * channel;
            if (a == first || a == first + 4 || a == first + 8) {
                uint32_t sample = a == first ? value : a == first + 4 ? value >> 4 : value << 4;
                PV(p, first) = sample & 0xFFF;
            }
            uint32_t enabled = PV(p, 0x400) >> (16 * channel);
            if ((enabled & 1) && (!(enabled & 4) || (a == 0x404 && (value & (1u << channel))))) {
                PV(p, 0x42C + 4 * channel) = PV(p, first);
            }
        }
        if (a == 0x404) {
            PV(p, a) = 0;
        }
    }
}

/* ------------------------------------------------------------------ */
/* 0x40013000 page: SPI3 (+0x400, external NOR), SYSCFG (+0x800),       */
/* EXTI (+0xC00)                                                       */
/* ------------------------------------------------------------------ */
static GdPage g_syscfg;

#define EXTI_INTEN  0xC00
#define EXTI_RTEN   0xC08
#define EXTI_FTEN   0xC0C
#define EXTI_SWIEV  0xC10
#define EXTI_PD     0xC14
#define EXTI_RTC_WAKEUP 22

/* Lines 0..15 are GPIO pins, 22 is the RTC wake-up timer; the other internal lines have no source here. */
static void exti_update(void)
{
    static const struct { uint32_t lines; uint8_t irq; } group[] = {
        { 1u << 0, 6 }, { 1u << 1, 7 }, { 1u << 2, 8 }, { 1u << 3, 9 }, { 1u << 4, 10 },
        { 0x3E0, 23 }, { 0xFC00, 40 }, { 1u << EXTI_RTC_WAKEUP, 3 },
    };
    uint32_t active = PV(&g_syscfg, EXTI_PD) & PV(&g_syscfg, EXTI_INTEN);
    for (unsigned i = 0; i < ARRAY_SIZE(group); i++) {
        qemu_set_irq(gd_irq(group[i].irq), (active & group[i].lines) != 0);
    }
}

static void exti_edge(unsigned line, bool rising)
{
    if (PV(&g_syscfg, rising ? EXTI_RTEN : EXTI_FTEN) & (1u << line)) {
        PV(&g_syscfg, EXTI_PD) |= 1u << line;
        exti_update();
    }
}

/* SYSCFG_EXTISS0..3 (0x808..0x814): which port drives EXTI line <pin>. */
static bool exti_pin_selected(unsigned port, unsigned pin)
{
    return ((PV(&g_syscfg, 0x808 + (pin & ~3u)) >> (4 * (pin & 3))) & 15) == port;
}

static void exti_pin_edge(unsigned port, unsigned pin, bool rising)
{
    if (g_syscfg.v && exti_pin_selected(port, pin)) {   /* pd2=<bool> is set before the pages exist */
        exti_edge(pin, rising);
    }
}

static void spi3_data_write(uint32_t value)
{
    PV(&g_syscfg, 0x40C) = nor_exchange(&g_nor, value & 0xFF);
    PV(&g_syscfg, 0x408) |= 1;
    dma_process();
}

static uint32_t spi3_data_read(void)
{
    uint32_t value = PV(&g_syscfg, 0x40C);
    PV(&g_syscfg, 0x408) &= ~1u;
    return value;
}

static uint32_t syscfg_rd(GdPage *p, hwaddr a)
{
    if (a == 0x40C) {
        return spi3_data_read();
    }
    return PV(p, a);
}

static void syscfg_wr(GdPage *p, hwaddr a, uint32_t value)
{
    if (a == 0x40C) {
        spi3_data_write(value);
    } else if (a == EXTI_PD) {
        PV(p, a) &= ~value;
        PV(p, EXTI_SWIEV) &= ~value;
        exti_update();
    } else if (a == EXTI_SWIEV) {
        PV(p, EXTI_PD) |= value & ~PV(p, a) & PV(p, EXTI_INTEN);
        PV(p, a) = value;
        exti_update();
    } else {
        PV(p, a) = value;
        if (a == EXTI_INTEN) {
            exti_update();
        }
    }
}

static void syscfg_reset(void)
{
    page_clear(&g_syscfg);
    PV(&g_syscfg, 0x408) = 2;
    PV(&g_syscfg, 0x410) = 7;
    PV(&g_syscfg, 0x420) = 2;
    exti_update();
}

/* ------------------------------------------------------------------ */
/* RTC (0x40002800): calendar and wake-up timer.                        */
/* The 0115 firmware sleeps in WFI with SysTick off and lets the        */
/* wake-up timer (1 Hz, EXTI line 22) wake it to feed the FWDGT.        */
/* Backup domain: a system reset leaves it alone.  Not modelled: the    */
/* write protection key, alarms, sub-seconds, tamper, calibration.      */
/* ------------------------------------------------------------------ */
#define RTC_TIME    0x00
#define RTC_DATE    0x04
#define RTC_CTL     0x08        /* 2..0 WTCS, 10 WTEN, 14 WTIE */
#define RTC_STAT    0x0C        /* 2 WTWF, 5 RSYNF, 6 INITF, 7 INITM, 10 WTF */
#define RTC_PSC     0x10
#define RTC_WUT     0x14
#define RTC_CTL_WTEN   (1u << 10)
#define RTC_CTL_WTIE   (1u << 14)
#define RTC_STAT_READY 0x27u    /* ALRM0WF, ALRM1WF, WTWF, RSYNF: this model has no write latency */
#define RTC_STAT_INITF (1u << 6)
#define RTC_STAT_INITM (1u << 7)
#define RTC_STAT_WTF   (1u << 10)
#define RTC_STAT_FLAGS 0x3F00u  /* alarm, wake-up, timestamp and tamper flags: cleared by writing 0 */

typedef struct GdRtc {
    GdPage p;
    QEMUTimer *wakeup;
    int64_t wakeup_due;
    int64_t clock_at;           /* virtual time up to which TIME / DATE have been advanced */
} GdRtc;

static GdRtc g_rtc;

static uint32_t rtc_clock_hz(void)
{
    return ((PV(&g_rcu, 0x70) >> 8) & 3) == 1 ? 32768 : 32000;      /* RCU_BDCTL RTCSRC: LXTAL, else IRC32K */
}

static int64_t rtc_second_ns(void)
{
    uint32_t psc = PV(&g_rtc.p, RTC_PSC);
    uint64_t ticks = (uint64_t)(((psc >> 16) & 0x7F) + 1) * ((psc & 0x7FFF) + 1);
    return muldiv64(ticks, NANOSECONDS_PER_SECOND, rtc_clock_hz());
}

static void rtc_advance(void)
{
    GdPage *p = &g_rtc.p;
    int64_t second = rtc_second_ns(), n = (gd_now_ns() - g_rtc.clock_at) / second;
    if (n <= 0) {
        return;
    }
    g_rtc.clock_at += n * second;
    uint32_t t = PV(p, RTC_TIME), d = PV(p, RTC_DATE);
    struct tm tm = {
        .tm_sec = from_bcd(t & 0x7F), .tm_min = from_bcd((t >> 8) & 0x7F), .tm_hour = from_bcd((t >> 16) & 0x3F),
        .tm_mday = MAX(1, from_bcd(d & 0x3F)), .tm_mon = MAX(1, from_bcd((d >> 8) & 0x1F)) - 1,
        .tm_year = 100 + from_bcd((d >> 16) & 0xFF),
    };
    time_t now = mktimegm(&tm) + n;
    gmtime_r(&now, &tm);
    PV(p, RTC_TIME) = to_bcd(tm.tm_sec) | to_bcd(tm.tm_min) << 8 | to_bcd(tm.tm_hour) << 16;
    PV(p, RTC_DATE) = to_bcd(tm.tm_mday) | to_bcd(tm.tm_mon + 1) << 8 | (tm.tm_wday ? tm.tm_wday : 7) << 13 |
                      to_bcd(tm.tm_year % 100) << 16;
}

static int64_t rtc_wakeup_period_ns(void)
{
    uint32_t select = PV(&g_rtc.p, RTC_CTL) & 7;
    uint64_t n = (PV(&g_rtc.p, RTC_WUT) & 0xFFFF) + 1;
    if (select >= 4) {
        return (n + (select >= 6 ? 0x10000 : 0)) * rtc_second_ns();
    }
    return muldiv64(n * (16u >> select), NANOSECONDS_PER_SECOND, rtc_clock_hz());
}

static void rtc_wakeup_cb(void *opaque)
{
    GdPage *p = &g_rtc.p;
    bool was = PV(p, RTC_STAT) & RTC_STAT_WTF;
    PV(p, RTC_STAT) |= RTC_STAT_WTF;
    if (!was && (PV(p, RTC_CTL) & RTC_CTL_WTIE)) {
        exti_edge(EXTI_RTC_WAKEUP, true);
    }
    g_rtc.wakeup_due += rtc_wakeup_period_ns();
    timer_mod_ns(g_rtc.wakeup, g_rtc.wakeup_due);
}

static uint32_t rtc_rd(GdPage *p, hwaddr a)
{
    if ((a == RTC_TIME || a == RTC_DATE) && !(PV(p, RTC_STAT) & RTC_STAT_INITF)) {
        rtc_advance();
    }
    return PV(p, a);
}

static void rtc_wr(GdPage *p, hwaddr a, uint32_t value)
{
    uint32_t old = PV(p, a);
    if (a == RTC_STAT) {
        bool init = value & RTC_STAT_INITM;
        if (init && !(old & RTC_STAT_INITF)) {
            rtc_advance();
        } else if (!init && (old & RTC_STAT_INITF)) {
            g_rtc.clock_at = gd_now_ns();           /* the calendar starts from what was written */
        }
        PV(p, a) = RTC_STAT_READY | (init ? RTC_STAT_INITM | RTC_STAT_INITF : 0) | (old & value & RTC_STAT_FLAGS);
        return;
    }
    if (a == RTC_PSC) {
        rtc_advance();
    }
    PV(p, a) = value;
    if (a == RTC_CTL && ((old ^ value) & RTC_CTL_WTEN)) {
        if (value & RTC_CTL_WTEN) {
            g_rtc.wakeup_due = gd_now_ns() + rtc_wakeup_period_ns();
            timer_mod_ns(g_rtc.wakeup, g_rtc.wakeup_due);
        } else {
            timer_del(g_rtc.wakeup);
        }
    }
}

static void rtc_power_on(void)
{
    PV(&g_rtc.p, RTC_DATE) = 0x2101;
    PV(&g_rtc.p, RTC_STAT) = RTC_STAT_READY;
    PV(&g_rtc.p, RTC_PSC) = 0x7F00FF;
    PV(&g_rtc.p, RTC_WUT) = 0xFFFF;
}

/* ------------------------------------------------------------------ */
/* 0x40003000 page: FWDGT (+0), SPI1 (+0x800), SPI2 (+0xC00, IMU)       */
/* ------------------------------------------------------------------ */
typedef struct GdWdgSpi {
    GdPage p;
    bool watchdog_started;
    QEMUTimer *wdt;
    uint64_t feeds;
} GdWdgSpi;

static GdWdgSpi g_wdgspi;

static void wdt_expire_cb(void *opaque)
{
    fprintf(stderr, "[dis] FWDGT expired at virt=%.3fs: watchdog reset\n", gd_now_ns() / 1e9);
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static uint32_t wdgspi_rd(GdPage *p, hwaddr a)
{
    uint32_t value = PV(p, a);
    if (a == 0xC0C) {
        PV(p, 0xC08) &= ~1u;
    }
    return value;
}

static void wdgspi_wr(GdPage *p, hwaddr a, uint32_t value)
{
    GdWdgSpi *w = &g_wdgspi;
    if (a == 0) {
        PV(p, 0) = value;
        if (value == 0xCCCC) {
            w->watchdog_started = true;
        }
        if (value == 0xCCCC || value == 0xAAAA) {
            uint32_t reload = PV(p, 8) & 0xFFF;
            uint32_t scale = 4u << MIN(PV(p, 4) & 7, 6u);
            w->feeds++;
            if (w->watchdog_started) {
                timer_mod_ns(w->wdt, gd_now_ns() +
                             muldiv64((uint64_t)(reload + 1) * scale, NANOSECONDS_PER_SECOND, 32000));
            }
        }
    } else if (a == 0x80C || a == 0xC0C) {
        if (a == 0xC0C) {
            PV(p, a) = imu_exchange(&g_imu, value & 0xFF);
            PV(p, 0xC08) |= 1;
        } else {
            gd_unknown("SPI1 endpoint (no slave modelled)", p->base + a, true, 4, value);
        }
    } else {
        PV(p, a) = value;
    }
}

static void wdgspi_reset(void)
{
    GdWdgSpi *w = &g_wdgspi;
    page_clear(&w->p);
    PV(&w->p, 8) = 0xFFF;
    for (hwaddr base = 0x800; base <= 0xC00; base += 0x400) {
        PV(&w->p, base + 8) = 2;
        PV(&w->p, base + 0x10) = 7;
        PV(&w->p, base + 0x20) = 2;
    }
    w->watchdog_started = false;
    timer_del(w->wdt);
}

/* ------------------------------------------------------------------ */
/* CAN0/CAN1 (canbus.py): bxCAN-style mailboxes, filters and RX FIFOs   */
/*                                                                    */
/* chardev record (13 bytes, both directions):                         */
/*   u32le id   bit31 = extended id, bit30 = remote frame, bits28..0 id */
/*   u8  dlc    bits3..0 = length (0..8), bit7 = controller (0=CAN0)    */
/*   u8  data[8] (zero padded)                                         */
/* ------------------------------------------------------------------ */
typedef struct GdCanMsg {
    uint32_t f[4];
} GdCanMsg;

typedef struct GdCan {
    GdPage p;
    GdCanMsg rx[2][2][3];
    unsigned rx_n[2][2];
    CharBackend chr;
    bool has_chr;
    uint8_t in[13];
    unsigned in_len;
    uint64_t tx_count, rx_accepted, rx_rejected;
} GdCan;

static GdCan g_can;

#define CV(i, reg) PV(&g_can.p, 0x400 + (i) * 0x400 + (reg))

static void can_interrupt(int index)
{
    static const uint8_t irqs[2][3] = { { 19, 20, 21 }, { 63, 64, 65 } };
    uint32_t mask = CV(index, 0x14);
    qemu_set_irq(gd_irq(irqs[index][0]), (mask & 1) && (CV(index, 8) & 0x10101));
    qemu_set_irq(gd_irq(irqs[index][1]), (mask & 2) && g_can.rx_n[index][0]);
    qemu_set_irq(gd_irq(irqs[index][2]), (mask & 0x10) && g_can.rx_n[index][1]);
}

static bool can_inject(int index, uint32_t identifier, const uint8_t *data, unsigned len,
                       bool extended, bool remote)
{
    GdCan *c = &g_can;
    uint32_t word = (extended ? (identifier << 3) | 4 : identifier << 21) | (remote ? 2 : 0);
    unsigned split = (CV(0, 0x200) >> 8) & 63;
    int accepted_bank = -1, fifo = 0;
    for (unsigned bank = 0; bank < 28; bank++) {
        if (((bank >= split) != (index == 1)) || !(CV(0, 0x21C) & (1u << bank))) {
            continue;
        }
        uint32_t a = CV(0, 0x240 + bank * 8), b = CV(0, 0x244 + bank * 8);
        bool match;
        if (CV(0, 0x20C) & (1u << bank)) {
            match = (CV(0, 0x204) & (1u << bank)) ? (word == a || word == b)
                                                   : ((word & b) == (a & b));
        } else {
            uint32_t s = (identifier << 5) | (remote ? 0x10 : 0) | (extended ? 8 : 0);
            uint32_t h[4] = { a & 0xFFFF, a >> 16, b & 0xFFFF, b >> 16 };
            if (CV(0, 0x204) & (1u << bank)) {
                match = s == h[0] || s == h[1] || s == h[2] || s == h[3];
            } else {
                match = ((s & h[1]) == (h[0] & h[1])) || ((s & h[3]) == (h[2] & h[3]));
            }
        }
        if (match) {
            accepted_bank = bank;
            fifo = (CV(0, 0x214) >> bank) & 1;
            break;
        }
    }
    if (accepted_bank < 0) {
        c->rx_rejected++;
        return false;
    }
    uint8_t body[8] = { 0 };
    memcpy(body, data, MIN(len, 8u));
    GdCanMsg m = { { word, len | (accepted_bank << 8), ldl_le_p(body), ldl_le_p(body + 4) } };
    if (c->rx_n[index][fifo] == 3) {            /* deque(maxlen=3): oldest drops */
        memmove(&c->rx[index][fifo][0], &c->rx[index][fifo][1], 2 * sizeof(GdCanMsg));
        c->rx_n[index][fifo] = 2;
    }
    c->rx[index][fifo][c->rx_n[index][fifo]++] = m;
    c->rx_accepted++;
    can_interrupt(index);
    return true;
}

static void can_transmit(int index, uint32_t tmi, uint32_t tmp, uint32_t d0, uint32_t d1)
{
    GdCan *c = &g_can;
    bool extended = tmi & 4;
    uint32_t identifier = extended ? tmi >> 3 : tmi >> 21;
    uint8_t rec[13] = { 0 };
    unsigned length = MIN(tmp & 15, 8u);
    stl_le_p(rec, identifier | (extended ? 1u << 31 : 0) | ((tmi & 2) ? 1u << 30 : 0));
    rec[4] = length | (index << 7);
    uint8_t payload[8];
    stl_le_p(payload, d0);
    stl_le_p(payload + 4, d1);
    memcpy(rec + 5, payload, length);
    c->tx_count++;
    if (c->has_chr) {
        qemu_chr_fe_write_all(&c->chr, rec, sizeof(rec));
    }
}

static uint32_t can_rd(GdPage *p, hwaddr a)
{
    GdCan *c = &g_can;
    int index = a >= 0x800 ? 1 : 0;
    unsigned reg = a - 0x400 - index * 0x400;
    if (reg == 0xC || reg == 0x10) {
        return c->rx_n[index][reg == 0xC ? 0 : 1];
    }
    if (reg >= 0x1B0 && reg < 0x1D0) {
        unsigned fifo = (reg - 0x1B0) / 16, field = ((reg - 0x1B0) % 16) / 4;
        return c->rx_n[index][fifo] ? c->rx[index][fifo][0].f[field] : 0;
    }
    return PV(p, a);
}

static void can_wr(GdPage *p, hwaddr a, uint32_t value)
{
    GdCan *c = &g_can;
    int index = a >= 0x800 ? 1 : 0;
    unsigned reg = a - 0x400 - index * 0x400;
    if (reg == 0) {
        CV(index, 0) = value & ~0x8000u;
        CV(index, 4) = (CV(index, 4) & ~3u) | (value & 3);
    } else if (reg == 4) {
        CV(index, 4) &= ~(value & 0x1C);
    } else if (reg == 8) {
        for (int n = 0; n < 3; n++) {
            if (value & (1u << (8 * n))) {
                CV(index, 8) &= ~(15u << (8 * n));
            }
        }
    } else if (reg == 0xC || reg == 0x10) {
        unsigned fifo = reg == 0xC ? 0 : 1;
        if ((value & 0x20) && c->rx_n[index][fifo]) {
            memmove(&c->rx[index][fifo][0], &c->rx[index][fifo][1], 2 * sizeof(GdCanMsg));
            c->rx_n[index][fifo]--;
        }
    } else {
        PV(p, a) = value;
        if (reg >= 0x180 && reg < 0x1B0 && (reg - 0x180) % 16 == 0 && (value & 1)) {
            unsigned mailbox = (reg - 0x180) / 16;
            can_transmit(index, value, CV(index, reg + 4), CV(index, reg + 8), CV(index, reg + 12));
            CV(index, reg) &= ~1u;
            CV(index, 8) |= 3u << (8 * mailbox);
        }
    }
    can_interrupt(index);
}

static int can_chr_can_receive(void *opaque)
{
    return sizeof(g_can.in);
}

static void can_chr_receive(void *opaque, const uint8_t *buf, int size)
{
    GdCan *c = &g_can;
    for (int i = 0; i < size; i++) {
        c->in[c->in_len++] = buf[i];
        if (c->in_len == sizeof(c->in)) {
            uint32_t id = ldl_le_p(c->in);
            c->in_len = 0;
            can_inject(c->in[4] >> 7, id & 0x1FFFFFFF, c->in + 5, MIN(c->in[4] & 15, 8),
                       id >> 31, (id >> 30) & 1);
        }
    }
}

static void can_reset(void)
{
    GdCan *c = &g_can;
    page_clear(&c->p);
    for (int i = 0; i < 2; i++) {
        CV(i, 0) = 2;
        CV(i, 4) = 2;
        CV(i, 8) = 0x1C000000;
        CV(i, 0x200) = 0x2A1;
    }
    memset(c->rx_n, 0, sizeof(c->rx_n));
    c->in_len = 0;
}

/* ------------------------------------------------------------------ */
/* Debug freeze controls (0xE0042000) and peripheral catch-all          */
/* ------------------------------------------------------------------ */
static GdPage g_dbg;

static uint64_t catchall_read(void *opaque, hwaddr off, unsigned size)
{
    gd_unknown("catchall", (uintptr_t)opaque + off, false, size, 0);
    return 0;
}

static void catchall_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    gd_unknown("catchall", (uintptr_t)opaque + off, true, size, v);
}

static const MemoryRegionOps catchall_ops = {
    .read = catchall_read, .write = catchall_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4, .unaligned = true },
};

/* ------------------------------------------------------------------ */
/* Machine                                                             */
/* ------------------------------------------------------------------ */
struct GD32DisState {
    MachineState parent;

    ARMv7MState armv7m;
    Clock *sysclk, *refclk;
    MemoryRegion flash, flash_alias, sram, catch_periph, catch_sysmem, catch_exmc;

    /* control / observation chardev */
    CharBackend ctl;
    bool has_ctl;
    char ctl_line[128];
    unsigned ctl_len;
    uint64_t key_events;
    uint16_t last_key;

    char *header_path;
    char *nvdata_path;
    bool fw0115;
    bool status;
    bool idle_fold;
    bool pacer;
    QemuThread pacer_thread;
    uint64_t folds;
    bool fold_queued;
    MemoryRegion idlewatch;
    uint8_t *idle_word;

    int64_t t0_realtime;
    QEMUTimer *status_timer;
};

static qemu_irq gd_irq(int n)
{
    return qdev_get_gpio_in(DEVICE(&gd->armv7m), n);
}

/* ---- control chardev -------------------------------------------------
 * Text lines, '\n' terminated.
 *   host -> machine
 *     gpio <port A..K> <pin 0..15> <0|1>   drive an input pin level
 *     pd2 <0|1>                            shortcut for "gpio D 2 x"
 *                                          (PD2 is the active-low button)
 *     can <index> <hex id> <hex data> [x]  inject a CAN frame (x = extended)
 *     adc <channel 0..18> <raw 0..4095>    set an analog input (channel 3 = bus voltage)
 *     stat                                 one status line
 *     ping                                 -> "pong"
 *   machine -> host
 *     key 0xNNNN        the firmware sent the 16-bit key word to the TFT
 *                       (frame 5A A5 02 01 23 03 61 lo hi on USART5)
 *     reset             machine reset (boot, watchdog or SYSRESETREQ)
 */
static void ctl_printf(const char *fmt, ...) G_GNUC_PRINTF(1, 2);
static void ctl_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    if (!gd || !gd->has_ctl) {
        return;
    }
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    qemu_chr_fe_write_all(&gd->ctl, (const uint8_t *)buf, MIN(n, (int)sizeof(buf) - 1));
}

static void ctl_key_event(uint16_t word)
{
    gd->key_events++;
    gd->last_key = word;
    ctl_printf("key 0x%04x\n", word);
}

static uint32_t gd_peek32(hwaddr addr)
{
    uint32_t v = 0;
    cpu_physical_memory_read(addr, &v, 4);
    return le32_to_cpu(v);
}

static void gd_status(char *buf, size_t len)
{
    CPUState *cs = CPU(gd->armv7m.cpu);
    int n = snprintf(buf, len, "virt=%.2fs pc=%08x%s", gd_now_ns() / 1e9,
                     cpu_env(cs)->regs[15], cs->halted ? "(h)" : "");
    if (gd->fw0115) {
        n += snprintf(buf + n, len - n, " tasks=%u", gd_peek32(FW0115_NUM_TASKS));
    }
    n += snprintf(buf + n, len - n, " can_tx=%" PRIu64 " can_rx=%" PRIu64 "/%" PRIu64,
                  g_can.tx_count, g_can.rx_accepted, g_can.rx_accepted + g_can.rx_rejected);
    n += snprintf(buf + n, len - n, " uart(tx/rx)");
    for (int i = 0; i < GD_NUART; i++) {
        if (g_uart[i].tx_bytes || g_uart[i].rx_bytes) {
            n += snprintf(buf + n, len - n, " %d:%" PRIu64 "/%" PRIu64, i,
                          g_uart[i].tx_bytes, g_uart[i].rx_bytes);
        }
    }
    n += snprintf(buf + n, len - n, " keys=%" PRIu64 " last=0x%04x nor_tx=%" PRIu64
                  " nor_wr=%" PRIu64 " wdt_feeds=%" PRIu64 " folds=%" PRIu64 " unknown=%d",
                  gd->key_events, gd->last_key, g_nor.transactions, g_nor.write_count,
                  g_wdgspi.feeds, gd->folds, gd_unknown_count);
}

static void ctl_command(char *line)
{
    char port;
    unsigned a, b, c;
    char hex[32];
    if (sscanf(line, "gpio %c %u %u", &port, &a, &b) == 3) {
        port = g_ascii_toupper(port);
        if (port >= 'A' && port < 'A' + GD_NPORT && a < 16) {
            gpio_set_pin(port - 'A', a, b);
            ctl_printf("ok gpio %c%u=%u\n", port, a, !!b);
        } else {
            ctl_printf("err gpio\n");
        }
    } else if (sscanf(line, "pd2 %u", &a) == 1) {
        gpio_set_pin(3, 2, a);
        ctl_printf("ok pd2=%u\n", !!a);
    } else if (sscanf(line, "can %u %x %31s", &a, &b, hex) >= 2) {
        uint8_t data[8];
        unsigned n = 0;
        bool ext = strstr(line, " x") != NULL;
        if (sscanf(line, "can %u %x %31s", &a, &b, hex) == 3 && hex[0] != 'x') {
            for (; n < 8 && isxdigit(hex[2 * n]) && isxdigit(hex[2 * n + 1]); n++) {
                sscanf(hex + 2 * n, "%2x", &c);
                data[n] = c;
            }
        }
        ctl_printf("ok can accepted=%d\n", a < 2 && can_inject(a, b, data, n, ext, false));
    } else if (sscanf(line, "adc %u %u", &a, &b) == 2) {
        /* Analog inputs (raw 12-bit counts): e.g. channel 3 is the main bus
         * voltage divider, 5 is ACC.  The vehicle mocks set these. */
        if (a < ARRAY_SIZE(g_adc.inputs) && b < 4096) {
            g_adc.inputs[a] = b;
            ctl_printf("ok adc %u=%u\n", a, b);
        } else {
            ctl_printf("err adc\n");
        }
    } else if (sscanf(line, "imu %d %d %d", (int *)&a, (int *)&b, (int *)&c) >= 3) {
        /* Override the IMU accel (and optionally gyro) raw counts to simulate the
         * rider sitting: "imu ax ay az" tilts, "imu ax ay az gx gy gz" also adds a
         * gyro spike (the motion of sitting); "imu 0 0 0" restores upright. */
        int gx = 0, gy = 0, gz = 0;
        sscanf(line, "imu %*d %*d %*d %d %d %d", &gx, &gy, &gz);
        if (a == 0 && b == 0 && c == 0 && gx == 0 && gy == 0 && gz == 0) {
            g_imu.tilt = false;
        } else {
            g_imu.tilt = true;
            g_imu.ax = (int16_t)a; g_imu.ay = (int16_t)b; g_imu.az = (int16_t)c;
            g_imu.gx = (int16_t)gx; g_imu.gy = (int16_t)gy; g_imu.gz = (int16_t)gz;
        }
        ctl_printf("ok imu %d %d %d %d %d %d\n", (int)a, (int)b, (int)c, gx, gy, gz);
    } else if (!strcmp(line, "stat")) {
        char buf[512];
        gd_status(buf, sizeof(buf));
        ctl_printf("stat %s\n", buf);
    } else if (!strcmp(line, "ping")) {
        ctl_printf("pong\n");
    } else if (line[0]) {
        ctl_printf("err unknown command\n");
    }
}

static int ctl_can_receive(void *opaque)
{
    return 64;
}

static void ctl_receive(void *opaque, const uint8_t *buf, int size)
{
    GD32DisState *s = opaque;
    for (int i = 0; i < size; i++) {
        if (buf[i] == '\n' || buf[i] == '\r') {
            s->ctl_line[s->ctl_len] = 0;
            s->ctl_len = 0;
            ctl_command(s->ctl_line);
        } else if (s->ctl_len < sizeof(s->ctl_line) - 1) {
            s->ctl_line[s->ctl_len++] = buf[i];
        }
    }
}

/* ---- idle folding ----------------------------------------------------
 * The 0115 FreeRTOS idle task has no WFI: it spins on
 *     while (uxDeletedTasksWaitingCleanUp == 0) {
 *         if (ready[0].uxNumberOfItems > 1) yield();
 *         idle_hook();            // empty
 *     }
 * Both words only change in interrupt handlers or other tasks, so while the
 * idle task reads zero in thread mode with interrupts enabled and nothing
 * pending, spinning until the next interrupt and halting until the next
 * interrupt are indistinguishable to the guest (the Python reference used
 * an "idle folder" for the same reason).  A 4-byte read/write window laid
 * over that RAM word runs the check in the vCPU thread on each iteration;
 * the firmware image and RAM contents are untouched.  "-M idle-fold=off"
 * removes the window.
 *
 * The read only asks for the halt; the vCPU thread sets it between two
 * cpu_exec() calls, after checking again.  Set from inside the read, an
 * interrupt arriving before cpu_exec() returned was taken with halted
 * still set: the handler never ran on, nothing of its priority could wake
 * the core, and the watchdog reset the machine.
 */
static bool idle_may_fold(GD32DisState *s, CPUState *cs)
{
    CPUARMState *env = cpu_env(cs);
    uint8_t name[4];
    if (env->v7m.exception != 0 || env->v7m.basepri[M_REG_NS] ||
        env->v7m.primask[M_REG_NS] || env->v7m.faultmask[M_REG_NS]) {
        return false;   /* handler mode or inside a critical section */
    }
    if (cpu_has_work(cs) || gd_peek32(FW0115_READY_PRIO0) > 1) {
        return false;
    }
    cpu_physical_memory_read(gd_peek32(FW0115_CURRENT_TCB) + 52, name, 4);
    return !memcmp(name, "IDLE", 4) && ldl_le_p(s->idle_word) == 0;
}

static void idle_fold_work(CPUState *cs, run_on_cpu_data data)
{
    GD32DisState *s = data.host_ptr;
    s->fold_queued = false;
    if (idle_may_fold(s, cs)) {
        cs->halted = 1;     /* resumes at the same instruction stream on any interrupt */
        s->folds++;
    }
}

static void idle_try_fold(GD32DisState *s, CPUState *cs)
{
    if (!s->fold_queued && idle_may_fold(s, cs)) {
        s->fold_queued = true;
        async_run_on_cpu(cs, idle_fold_work, RUN_ON_CPU_HOST_PTR(s));
    }
}


static uint64_t idlewatch_read(void *opaque, hwaddr off, unsigned size)
{
    GD32DisState *s = opaque;
    uint64_t v = ldn_le_p(s->idle_word + off, size);
    if (off == 0 && size == 4 && v == 0 && current_cpu) {
        idle_try_fold(s, current_cpu);
    }
    return v;
}

static void idlewatch_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    GD32DisState *s = opaque;
    stn_le_p(s->idle_word + off, size, v);
}

static const MemoryRegionOps idlewatch_ops = {
    .read = idlewatch_read, .write = idlewatch_write, .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

/* ---- host timer pacer ------------------------------------------------
 * Hosts without ppoll() (macOS) make QEMU's main loop round every timer
 * deadline up to a whole millisecond.  The firmware's 1 ms SysTick then
 * fires late, consecutive expirations merge into one pending exception and
 * the FreeRTOS tick count falls behind virtual time (measured: ~730 ticks
 * per second).  This helper thread sleeps until the next
 * QEMU_CLOCK_VIRTUAL deadline with sub-millisecond precision and wakes the
 * main loop, which then runs the expired timers.  Guest-visible behaviour
 * is unchanged; only the host latency of timer callbacks shrinks.
 */
#define PACER_POLL_NS   250000
#define PACER_SETTLE_US 40

static void *gd_pacer_thread(void *opaque)
{
#ifdef __APPLE__
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
    for (;;) {
        int64_t d = timerlist_deadline_ns(main_loop_tlg.tl[QEMU_CLOCK_VIRTUAL]);
        if (d == 0) {
            qemu_notify_event();
            g_usleep(PACER_SETTLE_US);      /* let the main loop run the timers */
            continue;
        }
        struct timespec ts = { 0, (d < 0 || d > PACER_POLL_NS) ? PACER_POLL_NS : d };
        nanosleep(&ts, NULL);
    }
    return NULL;
}

/* ---- status line ---- */
static void status_cb(void *opaque)
{
    GD32DisState *s = opaque;
    char buf[512];
    gd_status(buf, sizeof(buf));
    fprintf(stderr, "[dis] t=%.1fs real %s\n",
            (qemu_clock_get_ns(QEMU_CLOCK_REALTIME) - s->t0_realtime) / 1e9, buf);
    timer_mod(s->status_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 5000);
}

/* ---- reset ---- */
static void gd32_dis_reset(void *opaque)
{
    rcu_reset();
    page_clear(&g_pmu);
    syscfg_reset();
    wdgspi_reset();
    dma_reset();
    gpio_reset();
    can_reset();
    adc_reset(&g_adc);
    timers_reset();
    page_clear(&g_dbg);
    for (int i = 0; i < GD_NUART; i++) {
        uart_reset(&g_uart[i]);
    }
    imu_reset(&g_imu);
    g_nor.selected = false;
    g_nor.command = -1;
    memset(g_nor.status, 0, sizeof(g_nor.status));
    fprintf(stderr, "[dis] machine reset at virt=%.3fs\n", gd_now_ns() / 1e9);
    ctl_printf("reset\n");
}

static void gd32_load_firmware(GD32DisState *s, const char *path)
{
    uint8_t *flash = memory_region_get_ram_ptr(&s->flash);
    g_autofree gchar *data = NULL;
    gsize len;
    hwaddr base = GD_APP_BASE;
    bool have_header = false;

    if (!path) {
        error_report("gd32-dis: use -kernel <dis_app.bin> (application image, vector table "
                     "at 0x%08x) or the decrypted 'RAW ' package", GD_APP_BASE);
        exit(1);
    }
    if (!g_file_get_contents(path, &data, &len, NULL)) {
        error_report("gd32-dis: cannot read %s", path);
        exit(1);
    }
    if (len > 1024 && !memcmp(data, "RAW ", 4)) {
        base = GD_APP_HEADER;       /* 1 KiB header followed by the application */
        have_header = true;
    }
    if (len < 256 || base - GD_FLASH_BASE + len > GD_FLASH_SIZE) {
        error_report("gd32-dis: %s does not fit the internal flash", path);
        exit(1);
    }
    /* Like the Python MemoryBank, flash outside the image reads as zero. */
    memcpy(flash + (base - GD_FLASH_BASE), data, len);
    if (s->header_path) {
        /* probe_dis loads the first 1 KiB of the decrypted package at
         * 0x08010000 when it matches the application image. */
        g_autofree gchar *hdr = NULL;
        gsize hlen;
        if (!g_file_get_contents(s->header_path, &hdr, &hlen, NULL) || hlen < 1024 ||
            memcmp(hdr, "RAW ", 4)) {
            error_report("gd32-dis: header=%s is not a 'RAW ' package/header", s->header_path);
            exit(1);
        }
        if (hlen >= 1024 + 8 && memcmp(hdr + 1024, flash + (GD_APP_BASE - GD_FLASH_BASE), 8)) {
            error_report("gd32-dis: header=%s belongs to a different application image",
                         s->header_path);
            exit(1);
        }
        memcpy(flash + (GD_APP_HEADER - GD_FLASH_BASE), hdr, 1024);
        have_header = true;
    }
    uint32_t sp = ldl_le_p(flash + (GD_APP_BASE - GD_FLASH_BASE));
    uint32_t entry = ldl_le_p(flash + (GD_APP_BASE - GD_FLASH_BASE) + 4);
    if (sp < GD_SRAM_BASE || sp > GD_SRAM_BASE + GD_SRAM_SIZE || !(entry & 1) ||
        entry < GD_APP_BASE || entry >= GD_FLASH_BASE + GD_FLASH_SIZE) {
        error_report("gd32-dis: no application vector table at 0x%08x (sp=%08x entry=%08x)",
                     GD_APP_BASE, sp, entry);
        exit(1);
    }
    static const uint8_t idle_sig[] = { 0x23, 0x68, 0xcb, 0xb1, 0xf2, 0xf7, 0x46, 0xfd };
    s->fw0115 = entry == FW0115_ENTRY &&
                !memcmp(flash + (FW0115_IDLE_LOOP_LO - GD_FLASH_BASE), idle_sig, sizeof(idle_sig));
    fprintf(stderr, "[dis] loaded %s at 0x%08x (%zu bytes) sp=%08x entry=%08x%s%s\n", path,
            (unsigned)base, (size_t)len, sp, entry, s->fw0115 ? " [0115 application]" : "",
            have_header ? "" : " [WARNING: no 1 KiB package header at 0x08010000; the 0115 "
            "application then fails its own image check and faults - pass the decrypted "
            "package as -kernel or with -M header=<file>]");
}

static void gd32_dis_init(MachineState *machine)
{
    GD32DisState *s = GD32_DIS_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();

    gd = s;
    s->t0_realtime = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);

    /* ---------------- memories (same map as probe_dis) ---------------- */
    memory_region_init_ram(&s->flash, NULL, "gd32.flash", GD_FLASH_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, GD_FLASH_BASE, &s->flash);
    /* Boot from main flash (BOOT0 = 0): the chip aliases flash at 0x00000000.  The 0115 firmware
     * relies on it -- e.g. a CAN 0x210 that arrives before its VCU model is initialised reads
     * through a NULL block pointer (address 0x2F) and only gets junk, not a bus fault. */
    memory_region_init_alias(&s->flash_alias, NULL, "gd32.flash-alias", &s->flash, 0, GD_FLASH_SIZE);
    memory_region_add_subregion(sysmem, 0, &s->flash_alias);
    memory_region_init_ram(&s->sram, NULL, "gd32.sram", GD_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, GD_SRAM_BASE, &s->sram);
    gd32_load_firmware(s, machine->kernel_filename);

    memory_region_init_io(&s->catch_periph, NULL, &catchall_ops, (void *)(uintptr_t)0x40000000,
                          "gd32.catchall", 0x20000000);
    memory_region_add_subregion_overlap(sysmem, 0x40000000, &s->catch_periph, -1000);
    memory_region_init_io(&s->catch_sysmem, NULL, &catchall_ops, (void *)(uintptr_t)0x1FFF0000,
                          "gd32.catchall-sysmem", 0x10000);
    memory_region_add_subregion_overlap(sysmem, 0x1FFF0000, &s->catch_sysmem, -1000);
    memory_region_init_io(&s->catch_exmc, NULL, &catchall_ops, (void *)(uintptr_t)0xA0000000,
                          "gd32.catchall-exmc", 0x1000);
    memory_region_add_subregion_overlap(sysmem, 0xA0000000, &s->catch_exmc, -1000);

    /* ---------------- CPU: Cortex-M4F, VTOR preset to the application ---------------- */
    s->sysclk = clock_new(OBJECT(machine), "sysclk");
    clock_set_hz(s->sysclk, GD_CPU_HZ);
    s->refclk = clock_new(OBJECT(machine), "refclk");
    clock_set_hz(s->refclk, GD_CPU_HZ / 8);

    object_initialize_child(OBJECT(machine), "armv7m", &s->armv7m, TYPE_ARMV7M);
    DeviceState *armv7m = DEVICE(&s->armv7m);
    qdev_prop_set_uint32(armv7m, "num-irq", GD_NUM_IRQ);
    qdev_prop_set_uint8(armv7m, "num-prio-bits", 4);
    qdev_prop_set_string(armv7m, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m4"));
    /* No resident bootloader dump exists.  The Python reference starts the
     * application with VTOR = 0x08010400 and SP/PC from its vector table;
     * presetting VTOR makes the architectural reset do exactly that. */
    qdev_prop_set_uint32(armv7m, "init-nsvtor", GD_APP_BASE);
    qdev_connect_clock_in(armv7m, "cpuclk", s->sysclk);
    qdev_connect_clock_in(armv7m, "refclk", s->refclk);
    object_property_set_link(OBJECT(&s->armv7m), "memory", OBJECT(sysmem), &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->armv7m), &error_fatal);

    /* ---------------- peripherals ---------------- */
    static const uint16_t rcu_offs[] = {
        0, 4, 8, 0xC, 0x10, 0x14, 0x18, 0x20, 0x24, 0x30, 0x34, 0x38, 0x40, 0x44, 0x50, 0x54,
        0x58, 0x60, 0x64, 0x70, 0x74, 0x80, 0x84, 0x88, 0x8C, 0x90, 0x94, 0xA0, 0xA4, 0xA8,
    };
    page_init(&g_rcu, sysmem, "GD32 RCU", 0x40023800, 0x400, NULL, rcu_wr);
    for (unsigned i = 0; i < ARRAY_SIZE(rcu_offs); i++) {
        page_allow(&g_rcu, rcu_offs[i], rcu_offs[i] + 4);
    }

    page_init(&g_pmu, sysmem, "GD32 PMU/DAC", 0x40007000, 0x800, NULL, pmu_wr);
    page_allow(&g_pmu, 0, 8);
    page_allow(&g_pmu, 0x400, 0x438);

    static const uint16_t syscfg_offs[] = {
        0x800, 0x804, 0x808, 0x80C, 0x810, 0x814, 0x820, 0xC00, 0xC04, 0xC08, 0xC0C, 0xC10,
        0xC14, 0x400, 0x404, 0x408, 0x40C, 0x410, 0x414, 0x418, 0x41C, 0x420,
    };
    page_init(&g_syscfg, sysmem, "GD32 SPI3/SYSCFG/EXTI", 0x40013000, 0x1000, syscfg_rd, syscfg_wr);
    for (unsigned i = 0; i < ARRAY_SIZE(syscfg_offs); i++) {
        page_allow(&g_syscfg, syscfg_offs[i], syscfg_offs[i] + 4);
    }

    page_init(&g_rtc.p, sysmem, "GD32 RTC", 0x40002800, 0x400, rtc_rd, rtc_wr);
    page_allow(&g_rtc.p, 0, 0xA0);
    g_rtc.wakeup = timer_new_ns(QEMU_CLOCK_VIRTUAL, rtc_wakeup_cb, s);
    rtc_power_on();

    page_init(&g_wdgspi.p, sysmem, "GD32 FWDGT/SPI1/SPI2", 0x40003000, 0x1000, wdgspi_rd, wdgspi_wr);
    page_allow(&g_wdgspi.p, 0, 0x14);
    page_allow(&g_wdgspi.p, 0x800, 0x824);
    page_allow(&g_wdgspi.p, 0xC00, 0xC24);
    g_wdgspi.wdt = timer_new_ns(QEMU_CLOCK_VIRTUAL, wdt_expire_cb, s);

    page_init(&g_dma.p, sysmem, "GD32 DMA", 0x40026000, 0x800, NULL, dma_wr);
    for (hwaddr ctl = 0; ctl <= 0x400; ctl += 0x400) {
        page_allow(&g_dma.p, ctl, ctl + 0x10 + 8 * 0x18);
    }

    page_init(&g_gpio.p, sysmem, "GD32 GPIO", 0x40020000, GD_NPORT * 0x400, gpio_rd, gpio_wr);
    for (int port = 0; port < GD_NPORT; port++) {
        page_allow(&g_gpio.p, port * 0x400, port * 0x400 + 0x2C);
        g_gpio.input[port] = 0xFFFF;
    }

    page_init(&g_can.p, sysmem, "GD32 CAN", 0x40006000, 0x1000, can_rd, can_wr);
    for (hwaddr b = 0x400; b <= 0x800; b += 0x400) {
        page_allow(&g_can.p, b, b + 0x20);
        page_allow(&g_can.p, b + 0x180, b + 0x1D0);
        page_allow(&g_can.p, b + 0x200, b + 0x208);
        page_allow(&g_can.p, b + 0x20C, b + 0x210);
        page_allow(&g_can.p, b + 0x214, b + 0x218);
        page_allow(&g_can.p, b + 0x21C, b + 0x220);
        page_allow(&g_can.p, b + 0x240, b + 0x320);
    }

    page_init(&g_adc.p, sysmem, "GD32 ADC", 0x40012000, 0x400, adc_rd, adc_wr);
    for (int i = 0; i < 3; i++) {
        page_allow(&g_adc.p, i * 0x100, i * 0x100 + 0x50);
    }
    page_allow(&g_adc.p, 0x300, 0x30C);

    for (int i = 0; i < GD_NTIMER; i++) {
        GdTimer *t = &g_timers.t[i];
        t->index = i;
        page_init(&t->p, sysmem, "GD32 TIMER", timer_bases[i], 0x400, timer_rd, timer_wr);
        page_allow(&t->p, 0, 0x54);
        page_allow(&t->p, 0xFC, 0x100);
    }
    g_timers.tick = timer_new_ns(QEMU_CLOCK_VIRTUAL, timers_tick_cb, s);

    /* serial index -> UART channel of the Python model */
    static const int8_t uart_serial[GD_NUART] = { 6, -1, 4, 5, 0, 1, -1, -1 };
    for (int i = 0; i < GD_NUART; i++) {
        GdUart *u = &g_uart[i];
        u->index = i;
        u->txbuf = g_byte_array_new();
        u->wire_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, uart_wire_cb, u);
        u->idle_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, uart_idle_cb, u);
        page_init(&u->p, sysmem, "GD32 USART", uart_bases[i], 0x400, uart_rd, uart_wr);
        page_allow(&u->p, 0, 0x1C);
        Chardev *chr = uart_serial[i] >= 0 ? serial_hd(uart_serial[i]) : NULL;
        if (chr) {
            qemu_chr_fe_init(&u->chr, chr, &error_abort);
            qemu_chr_fe_set_handlers(&u->chr, uart_can_receive, uart_receive, NULL, NULL,
                                     u, NULL, true);
            u->has_chr = true;
        }
    }
    if (serial_hd(2)) {
        qemu_chr_fe_init(&g_can.chr, serial_hd(2), &error_abort);
        qemu_chr_fe_set_handlers(&g_can.chr, can_chr_can_receive, can_chr_receive, NULL, NULL,
                                 s, NULL, true);
        g_can.has_chr = true;
    }
    if (serial_hd(3)) {
        qemu_chr_fe_init(&s->ctl, serial_hd(3), &error_abort);
        qemu_chr_fe_set_handlers(&s->ctl, ctl_can_receive, ctl_receive, NULL, NULL,
                                 s, NULL, true);
        s->has_ctl = true;
    }

    /* Debug freeze controls live in the PPB; map above the container default. */
    page_init(&g_dbg, &s->armv7m.container,
              "GD32 debug freeze controls", 0xE0042000, 0x400, NULL, NULL);
    page_allow(&g_dbg, 0, 0x10);

    /* External devices: blank 16 MiB NOR on SPI3, stationary IMU on SPI2. */
    g_nor.image = g_malloc(GD_NOR_SIZE);
    memset(g_nor.image, 0xFF, GD_NOR_SIZE);
    if (s->nvdata_path) {
        /* Factory provisioning: a raw image of the external NOR (from offset 0, the rest stays
         * erased).  It carries the nvdata partitions the firmware reads at boot -- serial number
         * and stored registers at 0x205000 -- exactly like a flashed chip; nothing is patched at
         * run time. */
        g_autofree gchar *nv = NULL;
        gsize nvlen;
        if (!g_file_get_contents(s->nvdata_path, &nv, &nvlen, NULL) || nvlen > GD_NOR_SIZE) {
            error_report("gd32-dis: nvdata=%s is not a NOR image of at most 16 MiB", s->nvdata_path);
            exit(1);
        }
        memcpy(g_nor.image, nv, nvlen);
    }
    g_nor.data = g_byte_array_new();
    g_nor.command = -1;

    qemu_register_reset(gd32_dis_reset, s);

    if (s->idle_fold && s->fw0115) {
        s->idle_word = (uint8_t *)memory_region_get_ram_ptr(&s->sram) +
                       (FW0115_TERMINATION - GD_SRAM_BASE);
        memory_region_init_io(&s->idlewatch, NULL, &idlewatch_ops, s, "gd32.idle-watch", 4);
        memory_region_add_subregion_overlap(sysmem, FW0115_TERMINATION, &s->idlewatch, 1);
    }
    if (s->pacer) {
        qemu_thread_create(&s->pacer_thread, "gd32-pacer", gd_pacer_thread, s,
                           QEMU_THREAD_DETACHED);
    }
    if (s->status) {
        s->status_timer = timer_new_ms(QEMU_CLOCK_REALTIME, status_cb, s);
        timer_mod(s->status_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 5000);
    }

    armv7m_load_kernel(s->armv7m.cpu, NULL, 0, 0);
}

static char *get_header(Object *o, Error **e) { return g_strdup(GD32_DIS_MACHINE(o)->header_path); }
static void set_header(Object *o, const char *v, Error **e)
{
    g_free(GD32_DIS_MACHINE(o)->header_path);
    GD32_DIS_MACHINE(o)->header_path = g_strdup(v);
}
static char *get_nvdata(Object *o, Error **e) { return g_strdup(GD32_DIS_MACHINE(o)->nvdata_path); }
static void set_nvdata(Object *o, const char *v, Error **e)
{
    g_free(GD32_DIS_MACHINE(o)->nvdata_path);
    GD32_DIS_MACHINE(o)->nvdata_path = g_strdup(v);
}
static bool get_pd2(Object *o, Error **e) { return g_gpio.input[3] & 4; }
static void set_pd2(Object *o, bool v, Error **e) { gpio_set_pin(3, 2, v); }
static bool get_status(Object *o, Error **e) { return GD32_DIS_MACHINE(o)->status; }
static void set_status(Object *o, bool v, Error **e) { GD32_DIS_MACHINE(o)->status = v; }
static bool get_pacer(Object *o, Error **e) { return GD32_DIS_MACHINE(o)->pacer; }
static void set_pacer(Object *o, bool v, Error **e) { GD32_DIS_MACHINE(o)->pacer = v; }
static bool get_idle_fold(Object *o, Error **e) { return GD32_DIS_MACHINE(o)->idle_fold; }
static void set_idle_fold(Object *o, bool v, Error **e) { GD32_DIS_MACHINE(o)->idle_fold = v; }

static void gd32_dis_instance_init(Object *o)
{
    GD32DisState *s = GD32_DIS_MACHINE(o);
    s->status = true;
    s->idle_fold = true;
#ifndef CONFIG_PPOLL
    s->pacer = true;    /* main loop timeouts are millisecond-granular here */
#endif
    for (int port = 0; port < GD_NPORT; port++) {
        g_gpio.input[port] = 0xFFFF;
    }
}

static void gd32_dis_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);
    mc->desc = "Ninebot DIS/VCU board (GD32F460 Cortex-M4, original 0115 application)";
    mc->init = gd32_dis_init;
    mc->max_cpus = 1;
    mc->ignore_memory_transaction_failures = false;
    object_class_property_add_str(oc, "header", get_header, set_header);
    object_class_property_set_description(oc, "header",
        "decrypted 'RAW ' package (or its first 1 KiB) providing the header at 0x08010000");
    object_class_property_add_str(oc, "nvdata", get_nvdata, set_nvdata);
    object_class_property_set_description(oc, "nvdata",
        "raw image preloaded into the external SPI NOR (serial number / stored registers)");
    object_class_property_add_bool(oc, "pd2", get_pd2, set_pd2);
    object_class_property_set_description(oc, "pd2", "level of input pin PD2 (active-low button)");
    object_class_property_add_bool(oc, "status", get_status, set_status);
    object_class_property_set_description(oc, "status", "print a status line on stderr every 5 s");
    object_class_property_add_bool(oc, "pacer", get_pacer, set_pacer);
    object_class_property_set_description(oc, "pacer",
        "helper thread waking the main loop at sub-millisecond timer deadlines "
        "(default on for hosts without ppoll, i.e. macOS)");
    object_class_property_add_bool(oc, "idle-fold", get_idle_fold, set_idle_fold);
    object_class_property_set_description(oc, "idle-fold",
        "halt the CPU while the 0115 FreeRTOS idle loop spins (no firmware change)");
}

static const TypeInfo gd32_dis_info = {
    .name = TYPE_GD32_DIS_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(GD32DisState),
    .instance_init = gd32_dis_instance_init,
    .class_init = gd32_dis_class_init,
};

static void gd32_dis_register(void)
{
    type_register_static(&gd32_dis_info);
}
type_init(gd32_dis_register)
