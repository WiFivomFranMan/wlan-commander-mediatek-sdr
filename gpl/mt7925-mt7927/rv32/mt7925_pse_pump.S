/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT7925E / MT7927 continuous PSE-DMA RV32I frame pump (wc25_rv32_pump[]).
 *
 * Uploaded at WC_NONCE_ENTRY + 0x500 (0x0090d500) after the main SDR stub
 * (mt7925_sdr_stub.S) is running, and hooked from wc_stub_cmd2_branch
 * (0x0090d2e0) via `bne t2, t1, wc25_rv32_pump` (0x22639063).
 *
 * Implements cmd == 3: allocates 4 KiB PSE frames from the hardware free-page
 * pool, optionally paces against the 64-slot (256 KiB) circular ICAP0 ring
 * head (when bit 31 of mbox[2] is 0), stamps the 4096-byte RXD0 descriptor
 * header (0x38001000) at PSE SRAM 0xb0000000 | (pid << 15), and enqueues each
 * frame directly to the WFDMA HIF RX queue (~0.3 us/frame at 480 MHz).
 *
 * Mailbox arguments on entry (t0 = WC_NONCE_MAILBOX, t2 = mbox[1]):
 *   mbox[1] (0x04): command ID (3 = PSE-DMA pump; anything else falls back
 *                   to wc_stub_legacy_cap)
 *   mbox[2] (0x08): bit 31 = no_wait (skip ICAP head pacing),
 *                   bits [30:0] = n_frames to pump
 *   mbox[4] (0x10): output = actual number of frames pumped
 *
 * Rebuilt deterministically by gpl/mt7925-mt7927/rv32/build_rv32.py.
 */

	.option norvc
	.option norelax

	.section .text.pump, "ax", @progbits
	.p2align 2
	.globl wc25_rv32_pump
	.type wc25_rv32_pump, @function

wc25_rv32_pump:
	/* Dispatch cmd == 3; otherwise fall back to legacy one-shot capture. */
	addi	t1, zero, 3
	bne	t2, t1, .Lfallback

	/* Unpack mbox[2]: s7 = no_wait (bit 31), s0 = n_frames (bits [30:0]). */
	lw	s0, 0x08(t0)
	srli	s7, s0, 31
	slli	s0, s0, 1
	srli	s0, s0, 1
	addi	s1, zero, 0		/* s1 = pumped frame counter */

	/* Load MMIO bases and loop constants into callee/temp registers. */
	lui	a0, 0x820c8		/* PSE base (QCR0=+0x320, FREEPG=+0x350) */
	lui	a1, 0x82023		/* ICAP0 base (HEAD=+0xb4) */
	lui	a2, 0xb0000		/* PSE frame SRAM window base */
	lui	a3, 0x38001		/* RXD0 word: 4096 B HIF frame header */
	lui	a4, 0x80000
	addi	a4, a4, 0x400		/* a4 = 0x80000400 (PSE page alloc req) */
	lui	a5, 0x82010		/* a5 = 0x82010000 (PSE enqueue to HIF) */
	lui	s4, 0x1fff0		/* s4 = 0x1fff0000 (QCR1 tail-PID mask) */
	addi	s5, zero, 56		/* s5 = max ring-lead slots (56/64 = 224 KiB tolerance) */
	addi	s9, zero, 4		/* s9 = min ring-lead slots (safety) */
	lui	s6, 0x1
	addi	s6, s6, -1		/* s6 = 0x0fff (12-bit PID mask / invalid) */

.Lframe_loop:
	bge	s1, s0, .Ldone

	/* Allocate one 4 KiB PSE frame (up to 65,536 retries). */
	lui	s8, 0x10		/* s8 = 0x10000 retry budget */
.Lalloc_retry:
	sw	a4, 0x350(a0)		/* Kick PSE free-page alloc */
.Lalloc_busy:
	lw	t1, 0x350(a0)
	blt	t1, zero, .Lalloc_busy	/* Wait for busy bit 31 to clear */
	lw	t1, 0x354(a0)		/* Read allocated PID */
	and	t1, t1, s6
	bne	t1, s6, .Lgot_pid	/* Valid PID != 0xfff */
	addi	s8, s8, -1
	bne	s8, zero, .Lalloc_retry
	jal	zero, .Ldone		/* Pool exhausted; return partial count */

.Lgot_pid:
	/* Derive 64-slot ring index of this frame: pid_slot = (pid >> 5) & 0x3f. */
	srli	t2, t1, 5
	andi	t2, t2, 0x3f

	/* Skip ICAP0 head pacing when no_wait (s7 != 0) is requested. */
	bne	s7, zero, .Lstamp_and_enq

	/*
	 * Wait until ICAP0 HEAD is stably 4..55 slots ahead of pid_slot so
	 * DMA never reads an in-flight or unwritten 4 KiB ring slot.
	 * Double-read ICAP0 HEAD (0x820230b4) to filter async clock-domain glitches.
	 */
.Lwait_head:
	lw	s2, 0xb4(a1)
	srli	s2, s2, 10
	andi	s2, s2, 0x3f
	lw	s3, 0xb4(a1)
	srli	s3, s3, 10
	andi	s3, s3, 0x3f
	bne	s2, s3, .Lwait_head
	sub	s2, s2, t2
	andi	s2, s2, 0x3f
	blt	s2, s9, .Lwait_head	/* lead < 4 slots: wait */
	bge	s2, s5, .Lwait_head	/* lead >= 56 slots (near wrap): wait */

.Lstamp_and_enq:
	/* Stamp RXD0 header word (0x38001000) at 0xb0000000 | (pid << 15). */
	slli	s2, t1, 15
	or	s2, s2, a2
	sw	a3, 0(s2)
	fence	rw, rw

	/* Enqueue PID to WFDMA HIF RX ring via PSE QCR1/QCR0. */
	or	s3, s4, t1		/* 0x1fff0000 | pid */
	sw	s3, 0x324(a0)		/* PSE QCR1 */
	sw	a5, 0x320(a0)		/* PSE QCR0 kick (0x82010000) */
.Lenq_busy:
	lw	s2, 0x320(a0)
	blt	s2, zero, .Lenq_busy	/* Wait for enqueue busy bit 31 to clear */

	addi	s1, s1, 1
	jal	zero, .Lframe_loop

.Ldone:
	sw	s1, 0x10(t0)		/* mbox[4] = frames pumped */
	fence	rw, rw
	jal	zero, wc_stub_ack

.Lfallback:
	jal	zero, wc_stub_legacy_cap

	.size wc25_rv32_pump, . - wc25_rv32_pump
