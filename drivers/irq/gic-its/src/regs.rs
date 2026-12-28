//! Registers, with the names of `include/linux/irqchip/arm-gic-v3.h`.
//!
//! Registers that hand memory to the hardware are ordered; all others are
//! `unordered`.

hw::bitfield! {
    /// `GITS_CTLR`.
    pub struct GitsCtlr(u32) {
        /// `GITS_CTLR_ENABLE`.
        ENABLE: [0],
        /// `GITS_CTLR_ImDe`: direct injection into guests.
        IMDE: [1],
        /// `GITS_CTLR_QUIESCENT`: no table access is under way.
        QUIESCENT: [31],
    }
}
hw::bitfield! {
    /// `GITS_TYPER`.
    pub struct GitsTyper(u64) {
        /// `GITS_TYPER_PLPIS`.
        PLPIS: [0],
        /// `GITS_TYPER_VLPIS`.
        VLPIS: [1],
        /// `GITS_TYPER_ITT_ENTRY_SIZE`: bytes minus one.
        ITT_ENTRY_SIZE: [4..8],
        /// `GITS_TYPER_IDBITS`: bits of an event number minus one.
        IDBITS: [8..13],
        /// `GITS_TYPER_DEVBITS`: bits of a device number minus one.
        DEVBITS: [13..18],
        /// `GITS_TYPER_PTA`: a target is an address, not a number.
        PTA: [19],
        /// `GITS_TYPER_HCC`: collections kept in the ITS itself.
        HCC: [24..32],
    }
}
hw::bitfield! {
    /// `GITS_BASER<n>`.
    pub struct GitsBaser(u64) {
        /// Pages minus one.
        PAGES: [0..8],
        /// `GITS_BASER_PAGE_SIZE_MASK`: 4, 16 or 64 KiB.
        PAGE_SIZE: [8..10],
        /// `GITS_BASER_SHAREABILITY_MASK`.
        SHAREABILITY: [10..12],
        /// Address bits 12 to 47, in place.
        ADDRESS: [12..48],
        /// `GITS_BASER_ENTRY_SIZE_MASK`: bytes minus one.
        ENTRY_SIZE: [48..53],
        /// `GITS_BASER_TYPE`.
        TYPE: [56..59],
        /// `GITS_BASER_INNER_CACHEABILITY_MASK`.
        INNER_CACHE: [59..62],
        /// `GITS_BASER_INDIRECT`: two levels.
        INDIRECT: [62],
        /// `GITS_BASER_VALID`.
        VALID: [63],
    }
}
hw::bitfield! {
    /// `GITS_CBASER`.
    pub struct GitsCbaser(u64) {
        /// Pages of 4 KiB minus one.
        PAGES: [0..8],
        /// `GITS_CBASER_SHAREABILITY_MASK`.
        SHAREABILITY: [10..12],
        /// Address bits 12 to 51, in place (`GITS_CBASER_ADDRESS`).
        ADDRESS: [12..52],
        /// `GITS_CBASER_INNER_CACHEABILITY_MASK`.
        INNER_CACHE: [59..62],
        /// `GITS_CBASER_VALID`.
        VALID: [63],
    }
}
hw::bitfield! {
    /// `GICR_CTLR`.
    pub struct GicrCtlr(u32) {
        /// `GICR_CTLR_ENABLE_LPIS`.
        ENABLE_LPIS: [0],
        /// `GICR_CTLR_IR`: `GICR_INVLPIR` works.
        IR: [2],
        /// `GICR_CTLR_RWP`.
        RWP: [3],
    }
}
hw::bitfield! {
    /// `GICR_TYPER`.
    pub struct GicrTyper(u64) {
        /// `GICR_TYPER_PLPIS`.
        PLPIS: [0],
        /// `GICR_TYPER_DirectLPIS`.
        DIRECT_LPIS: [3],
        /// `GICR_TYPER_CPU_NUMBER`.
        CPU_NUMBER: [8..24],
    }
}
hw::bitfield! {
    /// `GICR_PROPBASER` and `GICR_PENDBASER`, which share these fields.
    pub struct GicrBaser(u64) {
        /// `GICR_PROPBASER_IDBITS_MASK`: LPI bits minus one.
        IDBITS: [0..5],
        /// Inner cacheability.
        INNER_CACHE: [7..10],
        /// Shareability.
        SHAREABILITY: [10..12],
        /// Address bits 12 to 51, in place.
        ADDRESS: [12..52],
    }
}

/// `GIC_BASER_CACHE_nC`: not cacheable.
pub const CACHE_NC: u64 = 1;
/// `GIC_BASER_CACHE_RaWaWb`: read and write allocate, write back.
pub const CACHE_RAWAWB: u64 = 7;
/// `GIC_BASER_InnerShareable`.
pub const INNER_SHAREABLE: u64 = 1;
/// `GITS_BASER_TYPE_DEVICE`.
pub const TYPE_DEVICE: u64 = 1;
/// `GITS_BASER_TYPE_VCPU`.
pub const TYPE_VCPU: u64 = 2;
/// `GITS_BASER_NR_REGS`.
pub const TABLES: usize = 8;

/// The frame of an ITS.
pub mod gits {
    use super::{GitsBaser, GitsCbaser, GitsCtlr, GitsTyper};
    hw::regs! {
        /// `GITS_*`.
        pub map GITS {
            /// `GITS_CTLR`.
            CTLR: GitsCtlr = 0x0000;
            /// `GITS_IIDR`.
            IIDR: u32 = 0x0004, unordered;
            /// `GITS_TYPER`.
            TYPER: GitsTyper = 0x0008, unordered;
            /// `GITS_CBASER`.
            CBASER: GitsCbaser = 0x0080;
            /// `GITS_CWRITER`.
            CWRITER: u32 = 0x0088;
            /// `GITS_CREADR`.
            CREADR: u32 = 0x0090, unordered;
            /// `GITS_BASER<n>`.
            BASER: GitsBaser = 0x0100, array(8, 8);
        }
    }
    /// `GITS_TRANSLATER`: where devices write their event.
    pub const TRANSLATER: u64 = 0x1_0040;
}

/// The LPI registers of a redistributor's `RD_base` frame.
pub mod gicr {
    use super::{GicrBaser, GicrCtlr, GicrTyper};
    hw::regs! {
        /// `GICR_*`.
        pub map GICR {
            /// `GICR_CTLR`.
            CTLR: GicrCtlr = 0x0000;
            /// `GICR_TYPER`.
            TYPER: GicrTyper = 0x0008, unordered;
            /// `GICR_PROPBASER`.
            PROPBASER: GicrBaser = 0x0070;
            /// `GICR_PENDBASER`.
            PENDBASER: GicrBaser = 0x0078;
            /// `GICR_INVLPIR`.
            INVLPIR: u64 = 0x00a0;
            /// `GICR_SYNCR`: bit 0 is busy.
            SYNCR: u32 = 0x00c0, unordered;
        }
    }
}
