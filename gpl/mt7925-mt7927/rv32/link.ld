/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Linker script for the MT7925E / MT7927 PCIe RV32I SDR stub and PSE-DMA pump.
 *
 * Both sections are linked together at their exact MT7925 ILM load addresses
 * so cross-section jumps (wc25_rv32_pump -> wc_stub_ack / wc_stub_legacy_cap)
 * and the runtime cmd2 branch hook offset (0x0090d2e0 -> 0x0090d500) are
 * verified symbolically at link time.
 */

OUTPUT_ARCH(riscv)
ENTRY(wc_stub_entry)

SECTIONS
{
	.text.stub 0x0090d000 : {
		KEEP(*(.text.stub))
	}

	.text.pump 0x0090d500 : {
		KEEP(*(.text.pump))
	}

	ASSERT(wc_stub_entry == 0x0090d000, "unexpected stub entry address")
	ASSERT(wc_stub_cmd2_branch == 0x0090d2e0, "unexpected cmd2 hook address")
	ASSERT(wc_stub_legacy_cap == 0x0090d2f8, "unexpected legacy capture address")
	ASSERT(wc_stub_ack == 0x0090d480, "unexpected stub ack address")
	ASSERT(wc25_rv32_pump == 0x0090d500, "unexpected pump entry address")
}
