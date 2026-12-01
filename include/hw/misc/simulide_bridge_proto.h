/* SPDX-License-Identifier: GPL-2.0-or-later
 *
 * SimulIDE <-> QEMU bridge protocol.
 *
 * This one header is shared, unchanged, by SimulIDE and by the "simulide-bridge" device in
 * SimulIDE's QEMU patch set (tools/qemu/). It is plain C so both sides can include it.
 *
 * Transport: one TCP connection on 127.0.0.1. SimulIDE listens, QEMU connects.
 * Framing: every message is a header { u16 type; u16 len; } followed by `len` payload bytes.
 * All integers are little-endian. All times are u64 nanoseconds of QEMU virtual time
 * (QEMU runs with -icount, so virtual time is set by the instruction count).
 *
 * Read leases: READ_RESP's lease_ns says the value can't change for that long (0: don't
 * reuse it). QEMU then answers reads of the same address and size itself until then, which
 * keeps polling loops (FIFO status, input pins) from costing a round trip per read. Any WRITE
 * drops every lease, and so does a READ_RESP with SB_LEASE_DROP_ALL set (a read with side
 * effects, like popping a FIFO, which changes other registers). SimulIDE never grants more than one quantum, so a change caused by the
 * circuit reaches the guest at most one quantum late, like an interrupt.
 *
 * Rules (see docs/plans/esp32/phase2-qemu-integration.md, section 4):
 * - SimulIDE is the time master. QEMU never runs past the time SimulIDE last granted.
 * - Every QEMU message carries the virtual time it happened at, and those times never go down.
 * - READ and AT block QEMU until SimulIDE answers. WRITE is posted (no answer).
 *
 * Session:
 *   Q->S HELLO      { u32 version; }
 *   S->Q CONFIG     { u32 quantum_ns; u32 n_windows; u32 n_irqs;
 *                     n_windows x { u32 base; u32 size; }
 *                     n_irqs    x { u32 source; } }      // interrupt-matrix source numbers
 *   Q->S AT         { u64 t; u32 pc; }   at t=0 before the first instruction, then every
 *                                      quantum; pc: the first CPU's program counter (only
 *                                      shown to the user, as boot progress)
 *   S->Q RUN_UNTIL  { u64 t; }
 *   ...
 *   Q->S READ       { u64 t; u32 addr; u32 size; }   S->Q READ_RESP { u32 value; u32 lease_ns; }
 *   Q->S WRITE      { u64 t; u32 addr; u32 size; u32 value; }
 *   S->Q IRQ        { u32 index; u32 level; }   (index into CONFIG's irq list; sent just
 *                                                before a RUN_UNTIL or READ_RESP)
 *   S->Q RESET      {}   reset the SoC (CPU, ROM boot) and keep running
 *   Q->S RESET      { u64 t; }   the SoC reset itself (restart, panic, watchdog, or a reset
 *                                SimulIDE asked for): reset the peripherals and IRQ lines too
 *   S->Q SHUTDOWN   {}   QEMU exits at once
 *   Q->S LOG        { char text[len]; }
 */
#ifndef SIMULIDE_BRIDGE_PROTO_H
#define SIMULIDE_BRIDGE_PROTO_H

#include <stdint.h>

#define SIMULIDE_BRIDGE_PROTO_VERSION 4

#define SB_MAX_WINDOWS  32
#define SB_MAX_IRQS     32
#define SB_MAX_PAYLOAD  1024
#define SB_LEASE_SLOTS  16
#define SB_LEASE_DROP_ALL 0x80000000u   /* READ_RESP lease_ns flag */

enum sb_msg_type {
    SB_HELLO     = 1,
    SB_CONFIG    = 2,
    SB_AT        = 3,
    SB_RUN_UNTIL = 4,
    SB_READ      = 5,
    SB_READ_RESP = 6,
    SB_WRITE     = 7,
    SB_IRQ       = 8,
    SB_RESET     = 9,
    SB_SHUTDOWN  = 10,
    SB_LOG       = 11,
};

#define SB_HEADER_SIZE 4

/* Payload sizes of the fixed-size messages */
#define SB_HELLO_SIZE      4
#define SB_AT_SIZE        12
#define SB_RUN_UNTIL_SIZE  8
#define SB_READ_SIZE      16
#define SB_READ_RESP_SIZE  8
#define SB_WRITE_SIZE     20
#define SB_IRQ_SIZE        8
#define SB_RESET_Q_SIZE    8   /* Q->S RESET */

static inline void sb_put_u16( uint8_t* p, uint16_t v ) { p[0] = v; p[1] = v >> 8; }
static inline void sb_put_u32( uint8_t* p, uint32_t v ) { sb_put_u16( p, (uint16_t)v ); sb_put_u16( p+2, (uint16_t)(v >> 16) ); }
static inline void sb_put_u64( uint8_t* p, uint64_t v ) { sb_put_u32( p, (uint32_t)v ); sb_put_u32( p+4, (uint32_t)(v >> 32) ); }

static inline uint16_t sb_get_u16( const uint8_t* p ) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t sb_get_u32( const uint8_t* p ) { return sb_get_u16( p ) | ((uint32_t)sb_get_u16( p+2 ) << 16); }
static inline uint64_t sb_get_u64( const uint8_t* p ) { return sb_get_u32( p ) | ((uint64_t)sb_get_u32( p+4 ) << 32); }

#endif
