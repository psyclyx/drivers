//! Register maps: the local APIC (xAPIC offsets; the x2APIC MSR of a
//! register is `APIC_BASE_MSR + (offset >> 4)`), the model-specific
//! registers the APIC owns, and the I/O APIC's direct and indirect
//! registers. Names and bit positions are Linux's
//! (`arch/x86/include/asm/apicdef.h`, `io_apic.h`, `msi.h`,
//! `msr-index.h`) so a reader can cross-reference; the Intel SDM vol. 3A
//! chapter 11 ("Advanced Programmable Interrupt Controller") and the
//! 82093AA I/O APIC datasheet are the specifications.

use hw::bitfield;

/// `APIC_DEFAULT_PHYS_BASE`: where the local APIC page is after reset.
pub const APIC_DEFAULT_PHYS_BASE: u64 = 0xfee0_0000;
/// `IO_APIC_DEFAULT_PHYS_BASE`.
pub const IO_APIC_DEFAULT_PHYS_BASE: u64 = 0xfec0_0000;
/// Size of the xAPIC register page.
pub const APIC_PAGE_LEN: usize = 0x1000;
/// `IO_APIC_SLOT_SIZE`: the I/O APIC register window.
pub const IO_APIC_SLOT_SIZE: usize = 1024;

// --- Local APIC (xAPIC offsets) --------------------------------------------

hw::regs! {
    /// The local APIC page (xAPIC offsets; `arch/x86/include/asm/apicdef.h`).
    /// The x2APIC reaches the same registers as MSRs ([`x2apic_msr`]).
    pub map LAPIC {
        /// `APIC_ID`. xAPIC: the ID is bits 31:24; x2APIC: all 32 bits.
        APIC_ID: u32 = 0x20;
        /// `APIC_LVR`: version, maximum LVT entry, directed-EOI support.
        APIC_LVR: Lvr = 0x30;
        /// `APIC_TASKPRI` (TPR).
        APIC_TASKPRI: u32 = 0x80;
        /// `APIC_ARBPRI` (xAPIC only).
        APIC_ARBPRI: u32 = 0x90;
        /// `APIC_PROCPRI` (PPR).
        APIC_PROCPRI: u32 = 0xa0;
        /// `APIC_EOI`: ends an interrupt; never publishes memory.
        APIC_EOI: u32 = 0xb0, unordered;
        /// `APIC_RRR` (remote read; xAPIC only).
        APIC_RRR: u32 = 0xc0;
        /// `APIC_LDR`: logical destination (read-only in x2APIC mode).
        APIC_LDR: u32 = 0xd0;
        /// `APIC_DFR`: destination format (xAPIC only).
        APIC_DFR: u32 = 0xe0;
        /// `APIC_SPIV`: spurious-interrupt vector and the software enable.
        APIC_SPIV: Spiv = 0xf0;
        /// `APIC_ISR`: eight in-service registers, `0x10` apart.
        APIC_ISR: u32 = 0x100, array(APIC_ISR_NR, 0x10);
        /// `APIC_TMR`: trigger-mode registers (level = 1), eight of them.
        APIC_TMR: u32 = 0x180, array(APIC_ISR_NR, 0x10);
        /// `APIC_IRR`: interrupt-request registers, eight of them.
        APIC_IRR: u32 = 0x200, array(APIC_ISR_NR, 0x10);
        /// `APIC_ESR`: error status. Write (any value) to latch the errors
        /// since the last write, then read.
        APIC_ESR: Esr = 0x280;
        /// `APIC_LVTCMCI`: corrected machine-check LVT (maxlvt >= 6).
        APIC_LVTCMCI: Lvt = 0x2f0;
        /// `APIC_ICR`: interrupt command, low half (the write sends: an IPI
        /// usually tells another CPU to look at memory, so it is ordered).
        APIC_ICR: Icr = 0x300;
        /// `APIC_ICR2`: interrupt command, destination in bits 31:24 (xAPIC).
        APIC_ICR2: u32 = 0x310;
        /// `APIC_LVTT`: timer LVT.
        APIC_LVTT: Lvt = 0x320;
        /// `APIC_LVTTHMR`: thermal LVT (maxlvt >= 5).
        APIC_LVTTHMR: Lvt = 0x330;
        /// `APIC_LVTPC`: performance-counter LVT (maxlvt >= 4).
        APIC_LVTPC: Lvt = 0x340;
        /// `APIC_LVT0`: LINT0.
        APIC_LVT0: Lvt = 0x350;
        /// `APIC_LVT1`: LINT1.
        APIC_LVT1: Lvt = 0x360;
        /// `APIC_LVTERR`: error LVT (maxlvt >= 3).
        APIC_LVTERR: Lvt = 0x370;
        /// `APIC_TMICT`: timer initial count.
        APIC_TMICT: u32 = 0x380, unordered;
        /// `APIC_TMCCT`: timer current count.
        APIC_TMCCT: u32 = 0x390;
        /// `APIC_TDCR`: timer divide configuration.
        APIC_TDCR: Tdcr = 0x3e0;
        /// `APIC_SELF_IPI` (x2APIC only).
        APIC_SELF_IPI: u32 = 0x3f0;
    }
}

/// `APIC_TPRI_MASK`.
pub const APIC_TPRI_MASK: u32 = 0xff;
/// `APIC_EOI_ACK`: "Docs say 0 for future compat."
pub const APIC_EOI_ACK: u32 = 0;
/// `APIC_DFR_FLAT`.
pub const APIC_DFR_FLAT: u32 = 0xffff_ffff;
/// `APIC_DFR_CLUSTER`.
pub const APIC_DFR_CLUSTER: u32 = 0x0fff_ffff;
/// `APIC_ISR_NR`: registers in each of the ISR, TMR and IRR banks.
pub const APIC_ISR_NR: usize = 8;

/// The x2APIC MSR that reaches the xAPIC register at `offset`
/// (`APIC_BASE_MSR + (reg >> 4)`, `native_apic_msr_read`).
#[must_use]
#[inline(always)]
pub const fn x2apic_msr(offset: usize) -> u32 {
    APIC_BASE_MSR + (offset >> 4) as u32
}

bitfield! {
    /// `APIC_LVR`.
    pub struct Lvr(u32) {
        /// `GET_APIC_VERSION`: `0x0X` 82489DX, `0x1X` integrated, `>= 0x14` xAPIC.
        VERSION: [0..8],
        /// `GET_APIC_MAXLVT`: index of the last LVT entry.
        MAXLVT: [16..24],
        /// `APIC_LVR_DIRECTED_EOI`: EOI broadcast suppression is available.
        DIRECTED_EOI: [24],
        /// `APIC_EXT_SPACE` (AMD extended APIC space).
        EXT_SPACE: [31],
    }
}

bitfield! {
    /// `APIC_SPIV`.
    pub struct Spiv(u32) {
        /// `APIC_VECTOR_MASK`: the spurious-interrupt vector.
        VECTOR: [0..8],
        /// `APIC_SPIV_APIC_ENABLED`: software enable.
        APIC_ENABLED: [8],
        /// `APIC_SPIV_FOCUS_DISABLED`.
        FOCUS_DISABLED: [9],
        /// `APIC_SPIV_DIRECTED_EOI`: suppress EOI broadcast to I/O APICs.
        DIRECTED_EOI: [12],
    }
}

bitfield! {
    /// A local vector table entry (`APIC_LVT*`).
    pub struct Lvt(u32) {
        /// `APIC_VECTOR_MASK`.
        VECTOR: [0..8],
        /// `APIC_MODE_MASK` (`GET_APIC_DELIVERY_MODE`): fixed, SMI, NMI, INIT, ExtINT.
        DELIVERY_MODE: [8..11],
        /// `APIC_SEND_PENDING`: delivery status (read-only).
        SEND_PENDING: [12],
        /// `APIC_INPUT_POLARITY`: LINT active low.
        INPUT_POLARITY: [13],
        /// `APIC_LVT_REMOTE_IRR` (read-only).
        REMOTE_IRR: [14],
        /// `APIC_LVT_LEVEL_TRIGGER`.
        LEVEL_TRIGGER: [15],
        /// `APIC_LVT_MASKED`.
        MASKED: [16],
        /// Timer mode (`APIC_LVT_TIMER_ONESHOT`/`PERIODIC`/`TSCDEADLINE`), LVTT only.
        TIMER_MODE: [17..19],
    }
}

/// `APIC_LVT_TIMER_ONESHOT >> 17`.
pub const LVT_TIMER_ONESHOT: u32 = 0;
/// `APIC_LVT_TIMER_PERIODIC >> 17`.
pub const LVT_TIMER_PERIODIC: u32 = 1;
/// `APIC_LVT_TIMER_TSCDEADLINE >> 17`.
pub const LVT_TIMER_TSCDEADLINE: u32 = 2;
/// `I82489DX_BASE_DIVIDER`: bits 18-19 on the discrete 82489DX.
pub const I82489DX_BASE_DIVIDER: u32 = 0x2 << 18;

bitfield! {
    /// `APIC_ICR`, the low half of the interrupt command register. In
    /// x2APIC mode the full 64-bit MSR carries the destination in bits
    /// 63:32; in xAPIC mode it is `APIC_ICR2` bits 31:24.
    pub struct Icr(u32) {
        /// `APIC_VECTOR_MASK`.
        VECTOR: [0..8],
        /// `APIC_DM_FIXED_MASK`: `APIC_DM_*` >> 8.
        DELIVERY_MODE: [8..11],
        /// `APIC_DEST_LOGICAL`.
        DEST_LOGICAL: [11],
        /// `APIC_ICR_BUSY`: delivery status, send pending (xAPIC only).
        BUSY: [12],
        /// `APIC_INT_ASSERT`: level assert (INIT assert vs. de-assert).
        ASSERT: [14],
        /// `APIC_INT_LEVELTRIG`.
        LEVEL_TRIG: [15],
        /// `APIC_ICR_RR_MASK`: remote-read status (82489DX).
        RR: [16..18],
        /// Destination shorthand: `APIC_DEST_SELF`/`ALLINC`/`ALLBUT` >> 18.
        SHORTHAND: [18..20],
    }
}

/// `APIC_DEST_SELF >> 18`.
pub const DEST_SHORTHAND_SELF: u32 = 1;
/// `APIC_DEST_ALLINC >> 18`.
pub const DEST_SHORTHAND_ALLINC: u32 = 2;
/// `APIC_DEST_ALLBUT >> 18`.
pub const DEST_SHORTHAND_ALLBUT: u32 = 3;

bitfield! {
    /// `APIC_ESR`.
    pub struct Esr(u32) {
        /// `APIC_ESR_SEND_CS`.
        SEND_CS: [0],
        /// `APIC_ESR_RECV_CS`.
        RECV_CS: [1],
        /// `APIC_ESR_SEND_ACC`: the IPI was not accepted by any APIC.
        SEND_ACC: [2],
        /// `APIC_ESR_RECV_ACC`.
        RECV_ACC: [3],
        /// "Redirectable IPI" (lowest-priority IPI unsupported).
        REDIRECTABLE_IPI: [4],
        /// `APIC_ESR_SENDILL`: sent an illegal vector (0-15).
        SENDILL: [5],
        /// `APIC_ESR_RECVILL`: received an illegal vector.
        RECVILL: [6],
        /// `APIC_ESR_ILLREGA`: illegal register address.
        ILLREGA: [7],
    }
}

/// `error_interrupt_reason[]` of `sysvec_error_interrupt`, bit by bit.
pub const ESR_REASONS: [&str; 8] = [
    "Send CS error",
    "Receive CS error",
    "Send accept error",
    "Receive accept error",
    "Redirectable IPI",
    "Send illegal vector",
    "Received illegal vector",
    "Illegal register address",
];

/// The raw value followed by [`ESR_REASONS`] for each set bit, as
/// `sysvec_error_interrupt` prints it: `0x24: Send accept error: Send
/// illegal vector`.
impl core::fmt::Display for Esr {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "ESR {:#x}", self.0)?;
        for (i, why) in ESR_REASONS.iter().enumerate() {
            if self.0 & (1 << i) != 0 {
                write!(f, ": {why}")?;
            }
        }
        Ok(())
    }
}

bitfield! {
    /// `APIC_TDCR`: the divide value is bits 0, 1 and 3 (see
    /// [`wire::timer::Divide`](crate::wire::timer::Divide)).
    pub struct Tdcr(u32) {
        /// Divide bits 1:0.
        DIV_LO: [0..2],
        /// `APIC_TDR_DIV_TMBASE` (82489DX).
        DIV_TMBASE: [2],
        /// Divide bit 2 (register bit 3).
        DIV_HI: [3],
    }
}

// --- MSRs -------------------------------------------------------------------

/// `MSR_IA32_TSC`.
pub const MSR_IA32_TSC: u32 = 0x10;
/// `MSR_IA32_APICBASE`.
pub const MSR_IA32_APICBASE: u32 = 0x1b;
/// `MSR_IA32_XAPIC_DISABLE_STATUS`.
pub const MSR_IA32_XAPIC_DISABLE_STATUS: u32 = 0xbd;
/// `LEGACY_XAPIC_DISABLED` in the above: x2APIC is locked on.
pub const LEGACY_XAPIC_DISABLED: u64 = 1 << 0;
/// `MSR_IA32_ARCH_CAPABILITIES`.
pub const MSR_IA32_ARCH_CAPABILITIES: u32 = 0x10a;
/// `ARCH_CAP_XAPIC_DISABLE`: `IA32_XAPIC_DISABLE_STATUS` exists.
pub const ARCH_CAP_XAPIC_DISABLE: u64 = 1 << 21;
/// `MSR_IA32_TSC_DEADLINE`.
pub const MSR_IA32_TSC_DEADLINE: u32 = 0x6e0;
/// `APIC_BASE_MSR`: the first x2APIC register MSR.
pub const APIC_BASE_MSR: u32 = 0x800;
/// `APIC_X2APIC_ID_MSR`.
pub const APIC_X2APIC_ID_MSR: u32 = 0x802;

bitfield! {
    /// `MSR_IA32_APICBASE`.
    pub struct ApicBase(u64) {
        /// `MSR_IA32_APICBASE_BSP`.
        BSP: [8],
        /// `X2APIC_ENABLE` (EXTD).
        X2APIC_ENABLE: [10],
        /// `XAPIC_ENABLE` / `MSR_IA32_APICBASE_ENABLE` (EN).
        ENABLE: [11],
        /// `MSR_IA32_APICBASE_BASE`: the page frame of the xAPIC page.
        BASE: [12..52],
    }
}

// --- I/O APIC -----------------------------------------------------------------

hw::regs! {
    /// The I/O APIC's direct registers (`struct io_apic`); everything else
    /// is indirect, through `IO_APIC_INDEX`/`IO_APIC_DATA`.
    pub map IOAPIC {
        /// `index` (IOREGSEL).
        IO_APIC_INDEX: u32 = 0x00;
        /// `data` (IOWIN).
        IO_APIC_DATA: u32 = 0x10;
        /// `eoi` (version 0x20 and later); never publishes memory.
        IO_APIC_EOI: u32 = 0x40, unordered;
    }
}

/// Indirect register 0: `union IO_APIC_reg_00`.
pub const IO_APIC_REG_ID: u32 = 0x00;
/// Indirect register 1: `union IO_APIC_reg_01`.
pub const IO_APIC_REG_VERSION: u32 = 0x01;
/// Indirect register 2: `union IO_APIC_reg_02`.
pub const IO_APIC_REG_ARB: u32 = 0x02;
/// Indirect register 3: `union IO_APIC_reg_03`.
pub const IO_APIC_REG_BOOT: u32 = 0x03;
/// The low word of redirection entry `pin` (`0x10 + 2 * pin`); the high
/// word is the next register.
#[must_use]
#[inline(always)]
pub const fn io_apic_redtbl(pin: u8) -> u32 {
    0x10 + 2 * pin as u32
}
/// `MAX_IO_APICS` on 64-bit.
pub const MAX_IO_APICS: usize = 128;
/// The first version with an EOI register (`mpc_ioapic_ver(apic) >= 0x20`).
pub const IO_APIC_VERSION_EOI: u8 = 0x20;

bitfield! {
    /// `union IO_APIC_reg_00`.
    pub struct IoApicReg00(u32) {
        /// `LTS`: level-triggered interrupts supported.
        LTS: [14],
        /// `delivery_type`.
        DELIVERY_TYPE: [15],
        /// `ID`.
        ID: [24..32],
    }
}

bitfield! {
    /// `union IO_APIC_reg_01`.
    pub struct IoApicReg01(u32) {
        /// `version`: `0x1X` 82093AA-style, `0x2X` with the EOI register.
        VERSION: [0..8],
        /// `PRQ`: IRQ assertion register implemented.
        PRQ: [15],
        /// `entries`: the highest redirection entry index.
        ENTRIES: [16..24],
    }
}

bitfield! {
    /// `union IO_APIC_reg_02`.
    pub struct IoApicReg02(u32) {
        /// `arbitration`.
        ARBITRATION: [24..28],
    }
}

bitfield! {
    /// `union IO_APIC_reg_03`.
    pub struct IoApicReg03(u32) {
        /// `boot_DT`.
        BOOT_DT: [0],
    }
}

bitfield! {
    /// `struct IO_APIC_route_entry`, the 64-bit redirection table entry
    /// (the non-remapped format; with interrupt remapping bits 48..64 hold
    /// an IRTE index instead, which is the IOMMU driver's business).
    pub struct Rte(u64) {
        /// `vector`.
        VECTOR: [0..8],
        /// `delivery_mode` (`APIC_DELIVERY_MODE_*`).
        DELIVERY_MODE: [8..11],
        /// `dest_mode_logical`.
        DEST_MODE_LOGICAL: [11],
        /// `delivery_status` (read-only).
        DELIVERY_STATUS: [12],
        /// `active_low`.
        ACTIVE_LOW: [13],
        /// `irr`: remote IRR (read-only), level-triggered only.
        IRR: [14],
        /// `is_level`.
        IS_LEVEL: [15],
        /// `masked`.
        MASKED: [16],
        /// `virt_destid_8_14`: destination bits 8..15 under a hypervisor's
        /// extended destination ID.
        VIRT_DESTID_8_14: [49..56],
        /// `destid_0_7`.
        DESTID_0_7: [56..64],
    }
}

impl Rte {
    /// `w1`: the low word (register `0x10 + 2 * pin`).
    #[must_use]
    #[inline(always)]
    pub const fn w1(self) -> u32 {
        self.0 as u32
    }
    /// `w2`: the high word (register `0x11 + 2 * pin`).
    #[must_use]
    #[inline(always)]
    pub const fn w2(self) -> u32 {
        (self.0 >> 32) as u32
    }
    /// From the two words.
    #[must_use]
    #[inline(always)]
    pub const fn from_words(w1: u32, w2: u32) -> Self {
        Self(w1 as u64 | (w2 as u64) << 32)
    }
}

// --- MSI (the format an I/O APIC entry, an HPET FSB route and a PCI MSI
// message share) ----------------------------------------------------------------

/// `X86_MSI_BASE_ADDRESS_LOW << 20`.
pub const X86_MSI_BASE_ADDRESS: u32 = 0xfee0_0000;

bitfield! {
    /// `struct x86_msi_addr_lo`.
    pub struct MsiAddrLo(u32) {
        /// `dest_mode_logical`.
        DEST_MODE_LOGICAL: [2],
        /// `redirect_hint`.
        REDIRECT_HINT: [3],
        /// `virt_destid_8_14`.
        VIRT_DESTID_8_14: [5..12],
        /// `destid_0_7`.
        DESTID_0_7: [12..20],
        /// `base_address`: `X86_MSI_BASE_ADDRESS_LOW` (`0xfee`).
        BASE_ADDRESS: [20..32],
    }
}

bitfield! {
    /// `struct x86_msi_data`.
    pub struct MsiData(u32) {
        /// `vector`.
        VECTOR: [0..8],
        /// `delivery_mode`.
        DELIVERY_MODE: [8..11],
        /// `dest_mode_logical`.
        DEST_MODE_LOGICAL: [11],
        /// `active_low`.
        ACTIVE_LOW: [14],
        /// `is_level`.
        IS_LEVEL: [15],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layouts_match_linux_masks() {
        assert_eq!(Lvt::MASKED.mask(), 1 << 16);
        assert_eq!(Lvt(0).with(Lvt::TIMER_MODE, LVT_TIMER_PERIODIC).0, 1 << 17);
        assert_eq!(
            Lvt(0).with(Lvt::TIMER_MODE, LVT_TIMER_TSCDEADLINE).0,
            2 << 17
        );
        assert_eq!(
            Icr(0).with(Icr::SHORTHAND, DEST_SHORTHAND_ALLBUT).0,
            0xc0000
        );
        assert_eq!(Icr(0).with(Icr::SHORTHAND, DEST_SHORTHAND_SELF).0, 0x40000);
        assert_eq!(Icr::BUSY.mask(), 0x1000);
        assert_eq!(Icr(0).with(Icr::DELIVERY_MODE, 6).0, 0x600);
        assert_eq!(Spiv::APIC_ENABLED.mask(), 0x100);
        assert_eq!(x2apic_msr(APIC_EOI.offset), 0x80b);
        assert_eq!(x2apic_msr(APIC_ICR.offset), 0x830);
        assert_eq!(x2apic_msr(APIC_SELF_IPI.offset), 0x83f);
        assert_eq!(x2apic_msr(APIC_ID.offset), APIC_X2APIC_ID_MSR);
        assert_eq!(ApicBase::ENABLE.mask(), 1 << 11);
        assert_eq!(ApicBase::X2APIC_ENABLE.mask(), 1 << 10);
        assert_eq!(io_apic_redtbl(23), 0x3e);
        let r = Rte::from_words(0x1_a030, 0x0100_0000);
        assert_eq!((r.w1(), r.w2()), (0x1_a030, 0x0100_0000));
        assert_eq!(r.get(Rte::DESTID_0_7), 1);
        assert!(r.is_set(Rte::MASKED) && r.is_set(Rte::IS_LEVEL) && r.is_set(Rte::ACTIVE_LOW));
        assert_eq!(
            MsiAddrLo(X86_MSI_BASE_ADDRESS).get(MsiAddrLo::BASE_ADDRESS),
            0xfee
        );
    }
}
