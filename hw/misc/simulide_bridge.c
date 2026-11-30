/*
 * SimulIDE bridge device.
 *
 * Forwards guest accesses in a set of MMIO windows to SimulIDE over a TCP socket, and
 * drives IRQ lines on SimulIDE's request. SimulIDE is the time master: a periodic timer on
 * the virtual clock stops the guest every quantum until SimulIDE grants more time.
 *
 * The device knows nothing about any particular chip. SimulIDE sends the windows and the
 * IRQ list in its CONFIG message; the machine maps the windows and wires the IRQs.
 * The protocol is described in simulide_bridge_proto.h.
 *
 * Copyright (c) 2026 SimulIDE contributors.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 or
 * (at your option) any later version.
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/error-report.h"
#include "qemu/sockets.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "hw/sysbus.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "sysemu/runstate.h"
#include "sysemu/reset.h"
#include "hw/misc/simulide_bridge.h"

#define SB_OUTBUF_SIZE 4096

/*
 * Leave at once. Called with the BQL held (often from the vCPU thread), where exit()'s atexit
 * handlers can wait forever for other threads; SimulIDE owns this process and cleans up.
 */
static void G_NORETURN sb_quit(int status)
{
    _exit(status);
}

static void sb_fatal(SimulideBridgeState *s, const char *what)
{
    error_report("simulide-bridge: %s, exiting", what);
    sb_quit(1);
}

static void sb_flush(SimulideBridgeState *s)
{
    if (s->out_len == 0) {
        return;
    }
    if (qemu_send_full(s->fd, s->outbuf, s->out_len) != (ssize_t)s->out_len) {
        sb_fatal(s, "connection to SimulIDE lost (send)");
    }
    s->out_len = 0;
}

static void sb_queue(SimulideBridgeState *s, uint16_t type, const uint8_t *payload, uint16_t len)
{
    if (s->out_len + SB_HEADER_SIZE + len > SB_OUTBUF_SIZE) {
        sb_flush(s);
    }
    uint8_t *p = s->outbuf + s->out_len;
    sb_put_u16(p, type);
    sb_put_u16(p + 2, len);
    if (len) {
        memcpy(p + SB_HEADER_SIZE, payload, len);
    }
    s->out_len += SB_HEADER_SIZE + len;
}

/*
 * SimulIDE answers within microseconds, so spin briefly before sleeping in the kernel: a
 * blocking recv() costs a thread wake-up per message, which dominates the round trip.
 */
#define SB_SPIN_US 200

static void sb_recv_all(SimulideBridgeState *s, uint8_t *buf, size_t len)
{
#ifndef _WIN32
    int64_t spin_end = g_get_monotonic_time() + SB_SPIN_US;
#endif
    while (len) {
        ssize_t n;
#ifndef _WIN32
        n = recv(s->fd, (char *)buf, len, MSG_DONTWAIT);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (g_get_monotonic_time() < spin_end) {
                continue;
            }
            n = recv(s->fd, (char *)buf, len, 0);
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
#else
        n = recv(s->fd, (char *)buf, len, 0);
        if (n < 0 && WSAGetLastError() == WSAEINTR) {
            continue;
        }
#endif
        if (n <= 0) {
            /* SimulIDE closed the connection: it stopped the simulation. */
            sb_quit(0);
        }
        buf += n;
        len -= n;
    }
}

static void sb_drop_leases(SimulideBridgeState *s)
{
    for (int i = 0; i < SB_LEASE_SLOTS; i++) {
        s->leases[i].until = 0;
    }
}

/* Current virtual time, relative to the start of the session. */
static uint64_t sb_now(SimulideBridgeState *s)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->time_origin;
}

/*
 * Receive messages until one of type `want` arrives, applying IRQ/RESET/SHUTDOWN on the way.
 * Returns the payload length; the payload is in s->inbuf.
 */
static uint16_t sb_wait_for(SimulideBridgeState *s, uint16_t want)
{
    sb_flush(s);
    for (;;) {
        uint8_t hdr[SB_HEADER_SIZE];
        sb_recv_all(s, hdr, SB_HEADER_SIZE);
        uint16_t type = sb_get_u16(hdr);
        uint16_t len = sb_get_u16(hdr + 2);
        if (len > SB_MAX_PAYLOAD) {
            sb_fatal(s, "message too long");
        }
        sb_recv_all(s, s->inbuf, len);

        switch (type) {
        case SB_IRQ: {
            uint32_t index = sb_get_u32(s->inbuf);
            uint32_t level = sb_get_u32(s->inbuf + 4);
            if (index < s->n_irqs) {
                qemu_set_irq(s->irqs[index], level != 0);
            }
            break;
        }
        case SB_RESET:
            sb_drop_leases(s);
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
            break;
        case SB_SHUTDOWN:
            sb_quit(0);
        default:
            if (type == want) {
                return len;
            }
            sb_fatal(s, "unexpected message");
        }
    }
}

static void sb_arm_timer(SimulideBridgeState *s)
{
    timer_mod(s->sync_timer, (int64_t)(s->granted + s->time_origin));
}

static void sb_sync(void *opaque)
{
    SimulideBridgeState *s = opaque;
    uint8_t p[SB_AT_SIZE];

    sb_put_u64(p, sb_now(s));
    sb_queue(s, SB_AT, p, sizeof(p));
    sb_wait_for(s, SB_RUN_UNTIL);
    s->granted = sb_get_u64(s->inbuf);
    sb_arm_timer(s);
}

static uint64_t sb_window_read(void *opaque, hwaddr addr, unsigned size)
{
    SimulideBridgeWindow *w = opaque;
    SimulideBridgeState *s = w->bridge;
    uint32_t a = (uint32_t)(w->base + addr);
    uint64_t now = sb_now(s);
    uint8_t p[SB_READ_SIZE];

    /* A value SimulIDE said can't change yet: no round trip (see "Read leases") */
    for (int i = 0; i < SB_LEASE_SLOTS; i++) {
        SimulideBridgeLease *l = &s->leases[i];
        if (l->until > now && l->addr == a && l->size == size) {
            return l->value;
        }
    }
    sb_put_u64(p, now);
    sb_put_u32(p + 8, a);
    sb_put_u32(p + 12, size);
    sb_queue(s, SB_READ, p, sizeof(p));
    sb_wait_for(s, SB_READ_RESP);
    uint32_t value = sb_get_u32(s->inbuf);
    uint32_t lease = sb_get_u32(s->inbuf + 4);
    if (lease & SB_LEASE_DROP_ALL) {      /* The read changed other registers */
        sb_drop_leases(s);
    } else if (lease) {
        SimulideBridgeLease *l = &s->leases[s->next_lease];
        s->next_lease = (s->next_lease + 1) % SB_LEASE_SLOTS;
        l->addr = a;
        l->size = size;
        l->value = value;
        l->until = now + lease;
    }
    return value;
}


static void sb_window_write(void *opaque, hwaddr addr, uint64_t value, unsigned size)
{
    SimulideBridgeWindow *w = opaque;
    SimulideBridgeState *s = w->bridge;
    uint8_t p[SB_WRITE_SIZE];

    sb_put_u64(p, sb_now(s));
    sb_put_u32(p + 8, (uint32_t)(w->base + addr));
    sb_put_u32(p + 12, size);
    sb_put_u32(p + 16, (uint32_t)value);
    sb_queue(s, SB_WRITE, p, sizeof(p)); /* Posted: sent with the next READ or AT */
    sb_drop_leases(s);                    /* The write may change any register */
}

static const MemoryRegionOps sb_window_ops = {
    .read = sb_window_read,
    .write = sb_window_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl  = { .min_access_size = 1, .max_access_size = 4 },
};

static void sb_connect(SimulideBridgeState *s, Error **errp)
{
    Error *err = NULL;
    InetSocketAddress addr;
    g_autofree char *host = NULL;
    const char *colon = s->server ? strrchr(s->server, ':') : NULL;

    if (!colon) {
        error_setg(errp, "simulide-bridge: 'server' must be host:port");
        return;
    }
    host = g_strndup(s->server, colon - s->server);
    memset(&addr, 0, sizeof(addr));
    addr.host = host;
    addr.port = (char *)(colon + 1);

    s->fd = inet_connect_saddr(&addr, &err);
    if (s->fd < 0) {
        error_propagate(errp, err);
        return;
    }
    qemu_socket_set_block(s->fd);
    socket_set_nodelay(s->fd);
}

static void sb_handshake(SimulideBridgeState *s, Error **errp)
{
    uint8_t p[SB_HELLO_SIZE];
    sb_put_u32(p, SIMULIDE_BRIDGE_PROTO_VERSION);
    sb_queue(s, SB_HELLO, p, sizeof(p));

    uint16_t len = sb_wait_for(s, SB_CONFIG);
    if (len < 12) {
        error_setg(errp, "simulide-bridge: CONFIG too short");
        return;
    }
    const uint8_t *in = s->inbuf;
    s->quantum_ns = sb_get_u32(in);
    s->n_windows = sb_get_u32(in + 4);
    s->n_irqs = sb_get_u32(in + 8);
    if (s->n_windows > SB_MAX_WINDOWS || s->n_irqs > SB_MAX_IRQS
        || len != 12 + 8 * s->n_windows + 4 * s->n_irqs) {
        error_setg(errp, "simulide-bridge: bad CONFIG");
        return;
    }
    in += 12;
    for (uint32_t i = 0; i < s->n_windows; i++, in += 8) {
        SimulideBridgeWindow *w = &s->windows[i];
        g_autofree char *name = g_strdup_printf("simulide-bridge.win%u", i);
        w->bridge = s;
        w->base = sb_get_u32(in);
        w->size = sb_get_u32(in + 4);
        memory_region_init_io(&w->mr, OBJECT(s), &sb_window_ops, w, name, w->size);
    }
    for (uint32_t i = 0; i < s->n_irqs; i++, in += 4) {
        s->irq_source[i] = sb_get_u32(in);
    }
}

/*
 * The SoC is resetting: a reset SimulIDE asked for, or one the guest caused (esp_restart,
 * panic, watchdog). Tell SimulIDE, so its peripherals and IRQ lines restart too.
 */
static void sb_system_reset(void *opaque)
{
    SimulideBridgeState *s = opaque;
    uint8_t p[SB_RESET_Q_SIZE];

    sb_drop_leases(s);
    sb_put_u64(p, sb_now(s));
    sb_queue(s, SB_RESET, p, sizeof(p));   /* Posted, like a WRITE */
}

static void sb_realize(DeviceState *dev, Error **errp)
{
    SimulideBridgeState *s = SIMULIDE_BRIDGE(dev);
    Error *err = NULL;

    s->outbuf = g_malloc(SB_OUTBUF_SIZE);
    s->inbuf = g_malloc(SB_MAX_PAYLOAD);

    sb_connect(s, &err);
    if (!err) {
        sb_handshake(s, &err);
    }
    if (err) {
        error_propagate(errp, err);
        return;
    }
    qdev_init_gpio_out_named(dev, s->irqs, SIMULIDE_BRIDGE_IRQ, s->n_irqs);

    /* The first sync happens at virtual time 0, before the guest runs at all. */
    s->time_origin = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    s->granted = 0;
    s->sync_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, sb_sync, s);
    sb_arm_timer(s);
    qemu_register_reset(sb_system_reset, s);
}

void simulide_bridge_map(SimulideBridgeState *s, MemoryRegion *sys_mem, int priority)
{
    for (uint32_t i = 0; i < s->n_windows; i++) {
        memory_region_add_subregion_overlap(sys_mem, s->windows[i].base, &s->windows[i].mr, priority);
    }
}

void simulide_bridge_log(SimulideBridgeState *s, const char *text)
{
    size_t len = strlen(text);
    if (len > SB_MAX_PAYLOAD) {
        len = SB_MAX_PAYLOAD;
    }
    sb_queue(s, SB_LOG, (const uint8_t *)text, (uint16_t)len);
}

static Property sb_properties[] = {
    DEFINE_PROP_STRING("server", SimulideBridgeState, server),
    DEFINE_PROP_END_OF_LIST(),
};

static void sb_class_init(ObjectClass *klass, void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    dc->realize = sb_realize;
    dc->user_creatable = false;  /* Created by the machine, see its "simulide" property */
    device_class_set_props(dc, sb_properties);
}

static const TypeInfo sb_info = {
    .name = TYPE_SIMULIDE_BRIDGE,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SimulideBridgeState),
    .class_init = sb_class_init,
};

static void sb_register_types(void)
{
    type_register_static(&sb_info);
}

type_init(sb_register_types)
