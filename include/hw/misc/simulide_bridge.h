/*
 * SimulIDE bridge device: see hw/misc/simulide_bridge.c.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */
#ifndef HW_MISC_SIMULIDE_BRIDGE_H
#define HW_MISC_SIMULIDE_BRIDGE_H

#include "hw/sysbus.h"
#include "qemu/timer.h"
#include "hw/misc/simulide_bridge_proto.h"

#define TYPE_SIMULIDE_BRIDGE "simulide-bridge"
OBJECT_DECLARE_SIMPLE_TYPE(SimulideBridgeState, SIMULIDE_BRIDGE)

#define SIMULIDE_BRIDGE_IRQ "simulide-irq"

typedef struct SimulideBridgeWindow {
    struct SimulideBridgeState *bridge;
    MemoryRegion mr;
    uint32_t base;
    uint32_t size;
} SimulideBridgeWindow;

typedef struct SimulideBridgeLease {
    uint32_t addr;
    uint32_t size;
    uint32_t value;
    uint64_t until;     /* Relative virtual time the value stays valid to */
} SimulideBridgeLease;

struct SimulideBridgeState {
    SysBusDevice parent_obj;

    char *server;               /* "host:port" SimulIDE listens on */
    int fd;

    uint32_t quantum_ns;
    uint32_t n_windows;
    uint32_t n_irqs;
    SimulideBridgeWindow windows[SB_MAX_WINDOWS];
    uint32_t irq_source[SB_MAX_IRQS];   /* Interrupt-matrix source of each IRQ line */
    qemu_irq irqs[SB_MAX_IRQS];

    QEMUTimer *sync_timer;
    uint64_t time_origin;       /* Virtual time of the session start */
    uint64_t granted;           /* Relative time SimulIDE allowed us to run up to */

    SimulideBridgeLease leases[SB_LEASE_SLOTS];
    int next_lease;

    uint8_t *outbuf;
    size_t out_len;
    uint8_t *inbuf;
};

/* Map every window into sys_mem, over any native model there (higher priority). */
void simulide_bridge_map(SimulideBridgeState *s, MemoryRegion *sys_mem, int priority);

void simulide_bridge_log(SimulideBridgeState *s, const char *text);

#endif
