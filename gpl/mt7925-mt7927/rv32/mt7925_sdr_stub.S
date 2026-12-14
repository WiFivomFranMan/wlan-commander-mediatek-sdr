/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT7925E PCIe on-chip RV32I SDR capture stub (wc_nonce_text[]).
 *
 * Loaded at WC_NONCE_ENTRY (0x0090d000) in MT7925 ILM via PDA download and
 * started with FW_START_OVERRIDE. Communicates with the Linux host driver
 * through a shared DLM mailbox at WC_NONCE_MAILBOX (0x02212800):
 *
 *   mbox[0] (0x00): host request sequence number (nonzero / incremented)
 *   mbox[1] (0x04): command ID (1=MMIO read32, 2=MMIO write32, 3=PSE pump
 *                   when patched at wc_stub_cmd2_branch, else legacy d448
 *                   rate word for one-shot 16 KiB ICAP capture)
 *   mbox[2] (0x08): arg0 (MMIO address, PSE frame count, or CBW register word)
 *   mbox[3] (0x0c): firmware ack sequence number (echoes mbox[0] on completion)
 *   mbox[4] (0x10): arg1 / result0 (MMIO value, pumped frames, or ICAP HEAD)
 *   mbox[5] (0x14): result1 (ICAP COUNT for one-shot capture)
 *   mbox[9] (0x24): ready sentinel WC_NONCE_DONE (0xd04e25a5)
 *
 * Rebuilt deterministically by gpl/mt7925-mt7927/rv32/build_rv32.py.
 */

	.option norvc
	.option norelax

	.equ WC_NONCE_MAILBOX,	0x02212800
	.equ WC_NONCE_DONE,	0xd04e25a5
	.equ ICAP_SRAM_BASE,	0x00418000
	.equ ICAP_SRAM_END,	0x0041c000
	.equ DLM_IQ_BUF,	0x02220000
	.equ DCACHE_FLUSH_BEG,	0x02240000
	.equ DCACHE_FLUSH_END,	0x02250000

/*
 * Materialize any 32-bit constant into rd using canonical lui + optional addi.
 * Matches the exact 1- or 2-instruction encoding emitted for MMIO helpers.
 */
.macro li32 rd, val
	.set __li32_lo, ((\val) & 0xfff)
	.if __li32_lo >= 0x800
		.set __li32_lo, __li32_lo - 0x1000
	.endif
	.set __li32_hi, ((((\val) - __li32_lo) >> 12) & 0xfffff)
	lui	\rd, __li32_hi
	.if __li32_lo != 0
		addi	\rd, \rd, __li32_lo
	.endif
.endm

/* Write a 32-bit MMIO register and fence. Clobbers t1, t2. */
.macro mmio_wr addr, val
	li32	t1, \addr
	li32	t2, \val
	sw	t2, 0(t1)
	fence	rw, rw
.endm

/* Read-modify-write a 32-bit MMIO register and fence. Clobbers t1, t2, s1. */
.macro mmio_rmw addr, mask, val
	li32	t1, \addr
	lw	t2, 0(t1)
	li32	s1, (~(\mask) & 0xffffffff)
	and	t2, t2, s1
	li32	s1, \val
	or	t2, t2, s1
	sw	t2, 0(t1)
	fence	rw, rw
.endm

	.section .text.stub, "ax", @progbits
	.p2align 2
	.globl wc_stub_entry
	.globl wc_stub_cmd2_branch
	.globl wc_stub_legacy_cap
	.globl wc_stub_ack
	.type wc_stub_entry, @function

wc_stub_entry:
	/* Keep DLM mailbox base in t0 for the lifetime of the stub. */
	li32	t0, WC_NONCE_MAILBOX

	/* Bring up UMAC/PHY/DFE/ICAP clock and capture-mux registers. */
	mmio_wr	0x88009024, 0x02000000	/* UMAC ICAP route config 0 */
	mmio_wr	0x88009028, 0x00000400	/* UMAC ICAP route config 1 */
	mmio_wr	0x7c043020, 0x28034000	/* Top/infra bus clock enable */
	mmio_wr	0x81030000, 0x00080000	/* WF top PHY clock config 0 */
	mmio_wr	0x81030004, 0x002d1343	/* WF top PHY clock config 1 */
	mmio_wr	0x830a3000, 0x80212038	/* PHY ICAP mux control */
	mmio_wr	0x83080000, 0x02020000	/* PHY band/CBW control */
	mmio_wr	0x83081000, 0xa3000000	/* Default 160 MHz CBW word */
	mmio_wr	0x82024090, 0x00000400	/* Band 1 ICAP idle */
	mmio_wr	0x830ad468, 0x00000100	/* DFE ICAP tap enable */
	mmio_wr	0x830ad448, 0x00200014	/* Default 320 Msps DFE divider */
	mmio_wr	0x830a1000, 0x04090100	/* PHY capture mux 0 */
	mmio_wr	0x830a1008, 0x00000000	/* PHY capture mux 2 */

	/* Clear trace/mode bits and enable DFE/ICAP clock gates. */
	mmio_rmw 0x83081910, 0x00000040, 0x00000000	/* Clear trace bit 6 */
	mmio_rmw 0x830ad440, 0x000000ff, 0x00000011	/* DFE capture mode */
	mmio_rmw 0x820e3000, 0x00000200, 0x00000000	/* Clear gate bit 9 */
	mmio_rmw 0x830add58, 0x000c0000, 0x00000000	/* Clear bits [19:18] */
	mmio_rmw 0x830ad460, 0x00000002, 0x00000002	/* Set DFE ICAP bit 1 */
	mmio_rmw 0x830a3008, 0x00600000, 0x00000000	/* Clear bits [22:21] */
	mmio_rmw 0x830a1004, 0x000003ff, 0x00000010	/* Select mux tap 0x10 */
	mmio_rmw 0x83080004, 0x02000000, 0x02000000	/* Enable PHY clock 0 */
	mmio_rmw 0x83080008, 0x02000000, 0x02000000	/* Enable PHY clock 1 */

	/* Initialize DLM mailbox and publish ready sentinel. */
	lui	a6, 0			/* a6 = last processed sequence */
	sw	zero, 0x00(t0)		/* mbox[0] = 0 */
	sw	zero, 0x0c(t0)		/* mbox[3] = 0 (ack) */
	li32	t2, 0x00200014
	sw	t2, 0x04(t0)		/* mbox[1] = default d448 */
	li32	t2, 0xa3000000
	sw	t2, 0x08(t0)		/* mbox[2] = default CBW */
	li32	t2, WC_NONCE_DONE
	sw	t2, 0x24(t0)		/* mbox[9] = ready sentinel */
	fence	rw, rw

	/* Main host-mailbox polling loop. */
.Lpoll:
	lw	a7, 0x00(t0)		/* a7 = host seq */
	beq	a7, a6, .Lpoll

	lw	t2, 0x04(t0)		/* t2 = cmd (or legacy d448 word) */

	/* cmd == 1: 32-bit MMIO read (mbox[2]=addr -> mbox[4]=val). */
	addi	t1, zero, 1
	bne	t2, t1, .Lcheck_cmd2
	lw	t1, 0x08(t0)
	lw	t2, 0(t1)
	sw	t2, 0x10(t0)
	fence	rw, rw
	jal	zero, wc_stub_ack

	/* cmd == 2: 32-bit MMIO write (mbox[2]=addr, mbox[4]=val). */
.Lcheck_cmd2:
	addi	t1, zero, 2
	/*
	 * At runtime, once wc25_rv32_pump is uploaded to WC_NONCE_ENTRY+0x500,
	 * the driver overwrites this branch instruction (offset 0x2e0) with
	 * `bne t2, t1, wc25_rv32_pump` (0x22639063) so cmd==3 dispatches to
	 * the continuous PSE-DMA pump before falling back here.
	 */
wc_stub_cmd2_branch:
	bne	t2, t1, .Llegacy_cap
	lw	t1, 0x08(t0)
	lw	t2, 0x10(t0)
	sw	t2, 0(t1)
	fence	rw, rw
	jal	zero, .Lack

	/* Default path: one-shot 16 KiB ICAP0 capture into DLM_IQ_BUF. */
wc_stub_legacy_cap:
.Llegacy_cap:
	li32	t1, 0x830ad448
	sw	t2, 0(t1)		/* Apply DFE rate word from mbox[1] */
	fence	rw, rw

	lw	t2, 0x08(t0)
	li32	t1, 0x83081000
	sw	t2, 0(t1)		/* Apply CBW word from mbox[2] */
	fence	rw, rw

	/* Grant UMAC ICAP route and arm ICAP0 for a 16 KiB (0x3ffc) fill. */
	mmio_wr	0x88009004, 0xff000000
	mmio_wr	0x82023090, 0x00000000	/* Reset ICAP0 */
	mmio_wr	0x82023090, 0x00000400	/* Idle ICAP0 */
	mmio_wr	0x820230b0, 0x00000000	/* Clear status */
	mmio_wr	0x82023098, 0x00000000	/* Ring start = 0 */
	mmio_wr	0x8202309c, 0x00003ffc	/* Ring end = 16 KiB - 4 */
	mmio_wr	0x820230a4, 0x00001000	/* Burst limit = 4096 words */
	mmio_wr	0x820230b8, 0x00000000	/* Reset count */
	mmio_wr	0x82023090, 0x00000401	/* Arm ICAP0 */
	mmio_wr	0x82023090, 0x00000403	/* Trigger ICAP0 */

	/* Poll ICAP0 HEAD (0x820230b4) until 0x3ffc or 100,000 iterations. */
	li32	t1, 0x820230b4
	li32	s2, 0x00003ffc
	li32	s0, 100000
.Lwait_icap:
	lw	t2, 0(t1)
	beq	t2, s2, .Licap_done
	addi	s0, s0, -1
	bne	s0, zero, .Lwait_icap

.Licap_done:
	sw	t2, 0x10(t0)		/* mbox[4] = final ICAP HEAD */
	li32	t1, 0x820230b8
	lw	t2, 0(t1)
	sw	t2, 0x14(t0)		/* mbox[5] = ICAP COUNT */
	fence	rw, rw

	/* Release UMAC ICAP route so SRAM can be read cleanly. */
	mmio_wr	0x88009004, 0x00000000

	/* Touch 64 KiB of DLM at 32-byte stride to evict stale D-cache lines. */
	li32	a0, DCACHE_FLUSH_BEG
	li32	a1, DCACHE_FLUSH_END
.Lflush_dcache:
	lw	a2, 0(a0)
	addi	a0, a0, 32
	bne	a0, a1, .Lflush_dcache
	fence	rw, rw

	/* Copy 16 KiB captured IQ from ICAP SRAM (0x00418000) to DLM (0x02220000). */
	li32	a0, ICAP_SRAM_BASE
	li32	a1, ICAP_SRAM_END
	li32	a3, DLM_IQ_BUF
.Lcopy_iq:
	lw	a2, 0(a0)
	sw	a2, 0(a3)
	addi	a0, a0, 4
	addi	a3, a3, 4
	bne	a0, a1, .Lcopy_iq
	fence	rw, rw

wc_stub_ack:
.Lack:
	addi	a6, a7, 0		/* last_seq = host_seq */
	sw	a7, 0x0c(t0)		/* mbox[3] = ack_seq */
	fence	rw, rw
	jal	zero, .Lpoll

	.size wc_stub_entry, . - wc_stub_entry
