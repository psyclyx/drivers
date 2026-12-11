//! The Intel PCH/PCU SPI flash controller registers, with the names and
//! bits of Linux `drivers/spi/spi-intel.c` (and the Intel PCH datasheets'
//! field names where Linux uses a raw mask).
//!
//! The common block (`BFPREG` .. `FREG`, `LVSCC`/`UVSCC`) sits at the same
//! offsets on every generation; the protected range registers (`PR`) and
//! the software sequencer (`SSFSTS_CTL`, `PREOP_OPTYPE`, `OPMENU`) move,
//! and Cannon Lake and later have no software sequencer. [`SPI`] maps the
//! common block; [`lpt::MAP`], [`bxt::MAP`] and [`cnl::MAP`] map a whole
//! generation. The controller has no DMA: data moves through the 64-byte
//! `FDATA` FIFO, so no register publishes memory (`unordered`).

use hw::bitfield;

/// `INTEL_SPI_FIFO_SZ`: bytes in the `FDATA` FIFO.
pub const INTEL_SPI_FIFO_SZ: usize = 64;
/// `FREG_*`, `PR_*`: base and limit are in 4 KiB units.
pub const REGION_SHIFT: u32 = 12;
/// The largest `FREG` count (Broxton's 12).
pub const FREG_MAX: usize = 12;
/// The largest `PR` count.
pub const PR_MAX: usize = 5;

hw::regs! {
    /// The registers every generation has at the same offset (BAR 0 on
    /// PCI; the LPC/eSPI bridge's SPIBAR on Baytrail and Lynx Point).
    pub map SPI {
        /// `BFPREG`: BIOS flash primary region (base/limit of region 1).
        BFPREG: Freg = 0x00, unordered;
        /// `HSFSTS_CTL`: hardware sequencer flash status and control.
        HSFSTS_CTL: HsfstsCtl = 0x04, unordered;
        /// `FADDR`: the flash linear address of the next cycle.
        FADDR: u32 = 0x08, unordered;
        /// `DLOCK`: discrete lock bits.
        DLOCK: u32 = 0x0c, unordered;
        /// `FDATA(n)`: the 64-byte data FIFO.
        FDATA: u32 = 0x10, array(16, 4), unordered;
        /// `FRACC`: flash region access permissions.
        FRACC: Fracc = 0x50, unordered;
        /// `FREG(n)`: flash region n (five on every generation; Broxton has
        /// twelve, see [`bxt::MAP`]).
        FREG: Freg = 0x54, array(5, 4), unordered;
        /// `LVSCC`: lower vendor-specific component capabilities.
        LVSCC: Vscc = 0xc4, unordered;
        /// `UVSCC`: upper vendor-specific component capabilities.
        UVSCC: Vscc = 0xc8, unordered;
    }
}

/// Baytrail and Lynx Point (`BYT_*`, `LPT_*`): five regions, five
/// protected ranges at 0x74, the software sequencer at 0x90.
pub mod lpt {
    use super::{Fracc, Freg, HsfstsCtl, Pr, SsfstsCtl, Vscc};

    /// `BYT_PR` / `LPT_PR`.
    pub const PR_BASE: usize = 0x74;
    /// `BYT_SSFSTS_CTL` / `LPT_SSFSTS_CTL`.
    pub const SREGS: usize = 0x90;

    hw::regs! {
        /// The Baytrail / Lynx Point register block.
        pub map MAP {
            /// `BFPREG`.
            BFPREG: Freg = 0x00, unordered;
            /// `HSFSTS_CTL`.
            HSFSTS_CTL: HsfstsCtl = 0x04, unordered;
            /// `FADDR`.
            FADDR: u32 = 0x08, unordered;
            /// `DLOCK`.
            DLOCK: u32 = 0x0c, unordered;
            /// `FDATA(n)`.
            FDATA: u32 = 0x10, array(16, 4), unordered;
            /// `FRACC`.
            FRACC: Fracc = 0x50, unordered;
            /// `FREG(n)`.
            FREG: Freg = 0x54, array(5, 4), unordered;
            /// `PR(n)`.
            PR: Pr = 0x74, array(5, 4), unordered;
            /// `SSFSTS_CTL`.
            SSFSTS_CTL: SsfstsCtl = 0x90, unordered;
            /// `PREOP_OPTYPE`.
            PREOP_OPTYPE: u32 = 0x94, unordered;
            /// `OPMENU0`.
            OPMENU0: u32 = 0x98, unordered;
            /// `OPMENU1`.
            OPMENU1: u32 = 0x9c, unordered;
            /// `LVSCC`.
            LVSCC: Vscc = 0xc4, unordered;
            /// `UVSCC`.
            UVSCC: Vscc = 0xc8, unordered;
        }
    }
}

/// Broxton (`BXT_*`): twelve regions, five protected ranges at 0x84, the
/// software sequencer at 0xa0, a 64 KiB erase cycle.
pub mod bxt {
    use super::{Fracc, Freg, HsfstsCtl, Pr, SsfstsCtl, Vscc};

    /// `BXT_PR`.
    pub const PR_BASE: usize = 0x84;
    /// `BXT_SSFSTS_CTL`.
    pub const SREGS: usize = 0xa0;

    hw::regs! {
        /// The Broxton register block.
        pub map MAP {
            /// `BFPREG`.
            BFPREG: Freg = 0x00, unordered;
            /// `HSFSTS_CTL`.
            HSFSTS_CTL: HsfstsCtl = 0x04, unordered;
            /// `FADDR`.
            FADDR: u32 = 0x08, unordered;
            /// `DLOCK`.
            DLOCK: u32 = 0x0c, unordered;
            /// `FDATA(n)`.
            FDATA: u32 = 0x10, array(16, 4), unordered;
            /// `FRACC`.
            FRACC: Fracc = 0x50, unordered;
            /// `FREG(n)`.
            FREG: Freg = 0x54, array(12, 4), unordered;
            /// `PR(n)`.
            PR: Pr = 0x84, array(5, 4), unordered;
            /// `SSFSTS_CTL`.
            SSFSTS_CTL: SsfstsCtl = 0xa0, unordered;
            /// `PREOP_OPTYPE`.
            PREOP_OPTYPE: u32 = 0xa4, unordered;
            /// `OPMENU0`.
            OPMENU0: u32 = 0xa8, unordered;
            /// `OPMENU1`.
            OPMENU1: u32 = 0xac, unordered;
            /// `LVSCC`.
            LVSCC: Vscc = 0xc4, unordered;
            /// `UVSCC`.
            UVSCC: Vscc = 0xc8, unordered;
        }
    }
}

/// Cannon Lake and later (`CNL_*`): six regions, five protected ranges at
/// 0x84, no software sequencer.
pub mod cnl {
    use super::{Fracc, Freg, HsfstsCtl, Pr, Vscc};

    /// `CNL_PR`.
    pub const PR_BASE: usize = 0x84;

    hw::regs! {
        /// The Cannon Lake register block.
        pub map MAP {
            /// `BFPREG`.
            BFPREG: Freg = 0x00, unordered;
            /// `HSFSTS_CTL`.
            HSFSTS_CTL: HsfstsCtl = 0x04, unordered;
            /// `FADDR`.
            FADDR: u32 = 0x08, unordered;
            /// `DLOCK`.
            DLOCK: u32 = 0x0c, unordered;
            /// `FDATA(n)`.
            FDATA: u32 = 0x10, array(16, 4), unordered;
            /// `FRACC`.
            FRACC: Fracc = 0x50, unordered;
            /// `FREG(n)`.
            FREG: Freg = 0x54, array(6, 4), unordered;
            /// `PR(n)`.
            PR: Pr = 0x84, array(5, 4), unordered;
            /// `LVSCC`.
            LVSCC: Vscc = 0xc4, unordered;
            /// `UVSCC`.
            UVSCC: Vscc = 0xc8, unordered;
        }
    }
}

bitfield! {
    /// `HSFSTS_CTL`: the hardware sequencer's status (low half, the status
    /// bits write-1-to-clear) and control (high half).
    pub struct HsfstsCtl(u32) {
        /// `HSFSTS_CTL_FDONE`: the cycle finished (W1C).
        FDONE: [0],
        /// `HSFSTS_CTL_FCERR`: the cycle was blocked or failed (W1C).
        FCERR: [1],
        /// `HSFSTS_CTL_AEL`: access error log, a region permission
        /// violation (W1C).
        AEL: [2],
        /// `HSFSTS_CTL_SCIP`: SPI cycle in progress.
        SCIP: [5],
        /// `HSFSTS_CTL_FDV`: the flash descriptor is valid.
        FDV: [14],
        /// `HSFSTS_CTL_FLOCKDN`: the configuration is locked down until reset.
        FLOCKDN: [15],
        /// `HSFSTS_CTL_FGO`: start the cycle.
        FGO: [16],
        /// `HSFSTS_CTL_FCYCLE_MASK`: the cycle ([`crate::wire::FCycle`]).
        FCYCLE: [17..21],
        /// `HSFSTS_CTL_FDBC_MASK`: data bytes minus one.
        FDBC: [24..30],
        /// `HSFSTS_CTL_FSMIE`: SMI# on completion.
        FSMIE: [31],
    }
}

bitfield! {
    /// `SSFSTS_CTL`: the software sequencer's status and control.
    pub struct SsfstsCtl(u32) {
        /// `SSFSTS_CTL_SCIP`: SPI cycle in progress.
        SCIP: [0],
        /// `SSFSTS_CTL_FDONE` (W1C).
        FDONE: [2],
        /// `SSFSTS_CTL_FCERR` (W1C).
        FCERR: [3],
        /// `SSFSTS_CTL_AEL` (W1C).
        AEL: [4],
        /// `SSFSTS_CTL_DOFRS`.
        DOFRS: [6],
        /// `SSFSTS_CTL_FRS`.
        FRS: [7],
        /// `SSFSTS_CTL_SCGO`: start the cycle.
        SCGO: [9],
        /// `SSFSTS_CTL_ACS`: atomic cycle sequence (prefix opcode first).
        ACS: [10],
        /// `SSFSTS_CTL_SPOP`: which prefix opcode (0 or 1).
        SPOP: [11],
        /// `SSFSTS_CTL_COP_SHIFT`: the `OPMENU` index.
        COP: [12..15],
        /// `SSFSTS_CTL_DBC_SHIFT`: data bytes minus one.
        DBC: [16..22],
        /// `SSFSTS_CTL_DS`: the cycle has a data phase.
        DS: [22],
        /// `SSFSTS_CTL_FSMIE`.
        FSMIE: [23],
    }
}

bitfield! {
    /// `FREG(n)` (and `BFPREG`): a flash region's base and limit, in 4 KiB
    /// units.
    pub struct Freg(u32) {
        /// `FREG_BASE_MASK`.
        BASE: [0..15],
        /// `FREG_LIMIT_MASK`.
        LIMIT: [16..31],
    }
}

bitfield! {
    /// `PR(n)`: a protected range.
    pub struct Pr(u32) {
        /// `PR_BASE_MASK` (4 KiB units).
        BASE: [0..15],
        /// `PR_RPE`: read protection enabled.
        RPE: [15],
        /// `PR_LIMIT_MASK` (4 KiB units).
        LIMIT: [16..31],
        /// `PR_WPE`: write protection enabled.
        WPE: [31],
    }
}

bitfield! {
    /// `FRACC`: the host CPU's region access permissions, as the flash
    /// descriptor grants them (PCH datasheets' `BRRA`/`BRWA`; bit n is
    /// region n). Linux only dumps it.
    pub struct Fracc(u32) {
        /// BIOS region read access (one bit per region 0..8).
        BRRA: [0..8],
        /// BIOS region write access.
        BRWA: [8..16],
        /// BIOS master read access grant.
        BMRAG: [16..24],
        /// BIOS master write access grant.
        BMWAG: [24..32],
    }
}

bitfield! {
    /// `LVSCC`/`UVSCC`: the vendor-specific component capabilities the
    /// firmware programs from the flash descriptor.
    pub struct Vscc(u32) {
        /// Block/sector erase size of the hardware sequencer's erase.
        BES: [0..2],
        /// Write granularity.
        WG: [2],
        /// Write status required.
        WSR: [3],
        /// Write enable on write status.
        WEWS: [4],
        /// `ERASE_OPCODE_MASK`: the 4 KiB erase opcode.
        ERASE_OPCODE: [8..16],
        /// `ERASE_64K_OPCODE_MASK`: the 64 KiB erase opcode (Broxton).
        ERASE_64K_OPCODE: [16..24],
    }
}

/// `OPTYPE_READ_NO_ADDR`.
pub const OPTYPE_READ_NO_ADDR: u32 = 0;
/// `OPTYPE_WRITE_NO_ADDR`.
pub const OPTYPE_WRITE_NO_ADDR: u32 = 1;
/// `OPTYPE_READ_WITH_ADDR`.
pub const OPTYPE_READ_WITH_ADDR: u32 = 2;
/// `OPTYPE_WRITE_WITH_ADDR`.
pub const OPTYPE_WRITE_WITH_ADDR: u32 = 3;

/// `PREOP_OPTYPE` relative to the software sequencer block.
pub const PREOP_OPTYPE: usize = 0x04;
/// `OPMENU0` relative to the software sequencer block.
pub const OPMENU0: usize = 0x08;
/// `OPMENU1` relative to the software sequencer block.
pub const OPMENU1: usize = 0x0c;

/// `FLVALSIG_MAGIC`: the flash descriptor signature at flash offset 0x10.
pub const FLVALSIG_MAGIC: u32 = 0x0ff0_a55a;
/// Where the descriptor signature sits in flash.
pub const FLVALSIG_ADDR: u32 = 0x10;

/// `BCR` in the SPI function's configuration space (`spi-intel-pci.c`).
pub const BCR: u16 = 0xdc;
/// `BCR_WPD`: write protect disable (BIOS writes allowed).
pub const BCR_WPD: u32 = 1 << 0;
