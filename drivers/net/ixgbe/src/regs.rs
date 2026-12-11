//! Register map of the ixgbe MAC family (Linux `ixgbe_type.h`; Intel
//! 82599, X540 and X550 datasheets §8).
//!
//! Offsets are bytes from the start of BAR0. Names match the Linux
//! `IXGBE_*` defines with the prefix dropped, so `IXGBE_CTRL_RST` is
//! [`Ctrl::RST`] and `IXGBE_TDT(n)` is [`tdt`]`(n)`. Registers Linux
//! reaches through `IXGBE_BY_MAC()` (the `mvals` table: `EEC`, `SWSM`,
//! `SWFW_SYNC`, `FWSM`, `FACTPS`, `I2CCTL`) have one row per offset here;
//! which one a MAC uses is a column of its [`MacInfo`](crate::quirks::MacInfo)
//! row.
//!
//! Per-queue registers follow Linux's split layouts: receive queues 0..63
//! at `0x01000 + 0x40 n`, 64..127 at `0x0D000 + 0x40 (n - 64)`; `SRRCTL`
//! 0..15 at `0x02100 + 4 n`; transmit queues at `0x06000 + 0x40 n`;
//! `RAL`/`RAH` 0..15 at `0x05400 + 8 n` and 16.. at `0x0A200 + 8 n`;
//! `EITR` 0..23 at `0x00820 + 4 n` and 24.. at `0x12300 + 4 (n - 24)`.

use hw::{Reg, bitfield};

pub use intel_eth::regs::{Eerd, Mrqc, Rah, Swsm};

hw::regs! {
    /// BAR0 of an ixgbe MAC (82599, X540, X550, X550EM).
    pub map IXGBE {
        /// Device Control (`IXGBE_CTRL`).
        CTRL: Ctrl = 0x00000;
        /// Device Status (`IXGBE_STATUS`).
        STATUS: Status = 0x00008;
        /// Extended Device Control (`IXGBE_CTRL_EXT`).
        CTRL_EXT: CtrlExt = 0x00018;
        /// Extended SDP Control (`IXGBE_ESDP`): the SFP cage pins.
        ESDP: u32 = 0x00020;
        /// I2C Control, 82599/X540 layout (`IXGBE_I2CCTL_8259X`).
        I2CCTL: u32 = 0x00028;
        /// Extended Interrupt Cause Read (`IXGBE_EICR`), read-to-clear.
        EICR: u32 = 0x00800, unordered;
        /// Extended Interrupt Cause Set (`IXGBE_EICS`); reading returns
        /// the causes without clearing them (the 82599 errata read).
        EICS: u32 = 0x00808, unordered;
        /// Extended Interrupt Auto Clear (`IXGBE_EIAC`).
        EIAC: u32 = 0x00810, unordered;
        /// Extended Interrupt Throttle, vectors 0..23 (`IXGBE_EITR`).
        EITR: u32 = 0x00820, array(24, 4), unordered;
        /// Extended Interrupt Mask Set/Read (`IXGBE_EIMS`).
        EIMS: u32 = 0x00880, unordered;
        /// Extended Interrupt Mask Clear (`IXGBE_EIMC`).
        EIMC: u32 = 0x00888, unordered;
        /// Extended Interrupt Auto Mask Enable (`IXGBE_EIAM`).
        EIAM: u32 = 0x00890, unordered;
        /// General Purpose Interrupt Enable (`IXGBE_GPIE`).
        GPIE: Gpie = 0x00898, unordered;
        /// Interrupt Vector Allocation (`IXGBE_IVAR`), 64 registers on 82599+.
        IVAR: u32 = 0x00900, array(64, 4), unordered;
        /// Miscellaneous causes' vector allocation (`IXGBE_IVAR_MISC`).
        IVAR_MISC: u32 = 0x00A00, unordered;
        /// Extended Interrupt Cause Set, queues 0..63 (`IXGBE_EICS_EX`).
        EICS_EX: u32 = 0x00A90, array(2, 4), unordered;
        /// Extended Interrupt Mask Set, queues 0..63 (`IXGBE_EIMS_EX`).
        EIMS_EX: u32 = 0x00AA0, array(2, 4), unordered;
        /// Extended Interrupt Mask Clear, queues 0..63 (`IXGBE_EIMC_EX`).
        EIMC_EX: u32 = 0x00AB0, array(2, 4), unordered;
        /// Extended Interrupt Auto Mask, queues 0..63 (`IXGBE_EIAM_EX`).
        EIAM_EX: u32 = 0x00AD0, array(2, 4), unordered;
        /// Rx Descriptor Base Low, queues 0..63 (`IXGBE_RDBAL`).
        RDBAL: u32 = 0x01000, array(64, 0x40);
        /// Rx Descriptor Base High.
        RDBAH: u32 = 0x01004, array(64, 0x40);
        /// Rx Descriptor Ring Length.
        RDLEN: u32 = 0x01008, array(64, 0x40);
        /// Rx Descriptor Head.
        RDH: u32 = 0x01010, array(64, 0x40);
        /// Split and Replication Rx Control, queues 16..63 (`IXGBE_SRRCTL`).
        SRRCTL_LO: Srrctl = 0x01014, array(64, 0x40);
        /// Rx Descriptor Tail: the receive doorbell.
        RDT: u32 = 0x01018, array(64, 0x40);
        /// Rx Descriptor Control.
        RXDCTL: Rxdctl = 0x01028, array(64, 0x40);
        /// Queue Packets Received Count (`IXGBE_QPRC`), 16.
        QPRC: u32 = 0x01030, array(16, 0x40);
        /// Queue Bytes Received Count, low (`IXGBE_QBRC_L`).
        QBRC_L: u32 = 0x01034, array(16, 0x40);
        /// Queue Bytes Received Count, high (`IXGBE_QBRC_H`).
        QBRC_H: u32 = 0x01038, array(16, 0x40);
        /// Queue Packets Received Drop Count (`IXGBE_QPRDC`).
        QPRDC: u32 = 0x01430, array(16, 0x40);
        /// Split and Replication Rx Control, queues 0..15.
        SRRCTL: Srrctl = 0x02100, array(16, 4);
        /// Receive DMA Control (`IXGBE_RDRXCTL`).
        RDRXCTL: Rdrxctl = 0x02F00;
        /// Receive Control (`IXGBE_RXCTRL`).
        RXCTRL: Rxctrl = 0x03000;
        /// RSC Data Buffer Control (`IXGBE_RSCDBU`).
        RSCDBU: u32 = 0x03028;
        /// Flow Control Transmit Timer Value (`IXGBE_FCTTV`), 4.
        FCTTV: u32 = 0x03200, array(4, 4);
        /// Flow Control Receive Threshold Low, 82599+ (`IXGBE_FCRTL_82599`), 8.
        FCRTL: u32 = 0x03220, array(8, 4);
        /// Flow Control Receive Threshold High, 82599+ (`IXGBE_FCRTH_82599`), 8.
        FCRTH: u32 = 0x03260, array(8, 4);
        /// Flow Control Refresh Threshold (`IXGBE_FCRTV`).
        FCRTV: u32 = 0x032A0;
        /// Receive Packet Buffer Size (`IXGBE_RXPBSIZE`), 8.
        RXPBSIZE: u32 = 0x03C00, array(8, 4);
        /// Flow Control Configuration (`IXGBE_FCCFG`).
        FCCFG: u32 = 0x03D00;
        /// Link-level XON transmitted (`IXGBE_LXONTXC`).
        LXONTXC: u32 = 0x03F60;
        /// Link-level XOFF transmitted (`IXGBE_LXOFFTXC`).
        LXOFFTXC: u32 = 0x03F68;
        /// Missed Packets Count (`IXGBE_MPC`), one per packet buffer.
        MPC: u32 = 0x03FA0, array(8, 4);
        /// The clear-on-read statistics block (`IXGBE_CRCERRS`..`IXGBE_XEC`).
        STATS: u32 = 0x04000, array(73, 4);
        /// Link-level XON received, 82599+ (`IXGBE_LXONRXCNT`).
        LXONRXCNT: u32 = 0x041A4;
        /// Link-level XOFF received, 82599+ (`IXGBE_LXOFFRXCNT`).
        LXOFFRXCNT: u32 = 0x041A8;
        /// MAC Core Control 0 (`IXGBE_HLREG0`).
        HLREG0: Hlreg0 = 0x04240;
        /// MDI Single Command and Address (`IXGBE_MSCA`).
        MSCA: Msca = 0x0425C;
        /// MDI Single Read and Write Data (`IXGBE_MSRWD`).
        MSRWD: u32 = 0x04260;
        /// Max Frame Size (`IXGBE_MHADD`, `MAXFRS` on 82599+).
        MHADD: u32 = 0x04268;
        /// MAC Flow Control (`IXGBE_MFLCN`).
        MFLCN: u32 = 0x04294;
        /// Auto-Negotiation Control (`IXGBE_AUTOC`).
        AUTOC: Autoc = 0x042A0;
        /// Link Status (`IXGBE_LINKS`).
        LINKS: Links = 0x042A4;
        /// Auto-Negotiation Control 2 (`IXGBE_AUTOC2`).
        AUTOC2: u32 = 0x042A8;
        /// Auto-Negotiation Link Partner 1 (`IXGBE_ANLP1`).
        ANLP1: u32 = 0x042B0;
        /// MAC Manageability Control (`IXGBE_MMNGC`).
        MMNGC: u32 = 0x042D0;
        /// DCB Transmit Descriptor Plane Control (`IXGBE_RTTDCS`).
        RTTDCS: u32 = 0x04900;
        /// DCB Transmit Descriptor Plane Queue Select (`IXGBE_RTTDQSEL`).
        RTTDQSEL: u32 = 0x04904;
        /// DCB Transmit Rate-Scheduler Config (`IXGBE_RTTBCNRC`).
        RTTBCNRC: u32 = 0x04984;
        /// Transmit Packet Buffer Threshold (`IXGBE_TXPBTHRESH`), 8.
        TXPBTHRESH: u32 = 0x04950, array(8, 4);
        /// DMA Tx Control (`IXGBE_DMATXCTL`).
        DMATXCTL: u32 = 0x04A80;
        /// Receive Checksum Control (`IXGBE_RXCSUM`).
        RXCSUM: u32 = 0x05000;
        /// Receive Filter Control (`IXGBE_RFCTL`).
        RFCTL: u32 = 0x05008;
        /// Filter Control (`IXGBE_FCTRL`).
        FCTRL: Fctrl = 0x05080;
        /// VLAN Control (`IXGBE_VLNCTRL`).
        VLNCTRL: Vlnctrl = 0x05088;
        /// Multicast Control (`IXGBE_MCSTCTRL`).
        MCSTCTRL: u32 = 0x05090;
        /// Multicast Table Array (`IXGBE_MTA`), 128.
        MTA: u32 = 0x05200, array(128, 4);
        /// Receive Address Low, 0..15 (`IXGBE_RAL`).
        RAL: u32 = 0x05400, array(16, 8);
        /// Receive Address High, 0..15 (`IXGBE_RAH`).
        RAH: Rah = 0x05404, array(16, 8);
        /// Packet Split Receive Type (`IXGBE_PSRTYPE`), 0..15.
        PSRTYPE: u32 = 0x05480, array(16, 4);
        /// Multiple Receive Queues Command (`IXGBE_MRQC`).
        MRQC: u32 = 0x05818;
        /// Redirection Table (`IXGBE_RETA`), 32.
        RETA: u32 = 0x05C00, array(32, 4);
        /// RSS Random Key (`IXGBE_RSSRK`), 10.
        RSSRK: u32 = 0x05C80, array(10, 4);
        /// Tx Descriptor Base Low (`IXGBE_TDBAL`), 128.
        TDBAL: u32 = 0x06000, array(128, 0x40);
        /// Tx Descriptor Base High.
        TDBAH: u32 = 0x06004, array(128, 0x40);
        /// Tx Descriptor Ring Length.
        TDLEN: u32 = 0x06008, array(128, 0x40);
        /// Tx Descriptor Head.
        TDH: u32 = 0x06010, array(128, 0x40);
        /// Tx Descriptor Tail: the transmit doorbell.
        TDT: u32 = 0x06018, array(128, 0x40);
        /// Tx Descriptor Control.
        TXDCTL: Txdctl = 0x06028, array(128, 0x40);
        /// Queue Packets Transmitted Count (`IXGBE_QPTC`), 16.
        QPTC: u32 = 0x06030, array(16, 0x40);
        /// Multiple Transmit Queues Command (`IXGBE_MTQC`).
        MTQC: u32 = 0x08120;
        /// Queue Bytes Transmitted Count, low (`IXGBE_QBTC_L`).
        QBTC_L: u32 = 0x08700, array(16, 8);
        /// Queue Bytes Transmitted Count, high (`IXGBE_QBTC_H`).
        QBTC_H: u32 = 0x08704, array(16, 8);
        /// Security Rx Control (`IXGBE_SECRXCTRL`).
        SECRXCTRL: u32 = 0x08D00;
        /// Security Rx Status (`IXGBE_SECRXSTAT`).
        SECRXSTAT: u32 = 0x08D04;
        /// VLAN Filter Table Array (`IXGBE_VFTA`), 128.
        VFTA: u32 = 0x0A000, array(128, 4);
        /// Receive Address Low, 16..127 (`IXGBE_RAL(16..)` at `0x0A200 + 8 n`).
        RAL16: u32 = 0x0A280, array(112, 8);
        /// Receive Address High, 16..127.
        RAH16: Rah = 0x0A284, array(112, 8);
        /// MAC Pool Select Array, low (`IXGBE_MPSAR_LO`).
        MPSAR_LO: u32 = 0x0A600, array(128, 8);
        /// MAC Pool Select Array, high (`IXGBE_MPSAR_HI`).
        MPSAR_HI: u32 = 0x0A604, array(128, 8);
        /// Transmit Packet Buffer Size (`IXGBE_TXPBSIZE`), 8.
        TXPBSIZE: u32 = 0x0CC00, array(8, 4);
        /// Management packets transmitted (`IXGBE_MNGPTC`).
        MNGPTC: u32 = 0x0CF90;
        /// Rx Descriptor Base Low, queues 64..127.
        RDBAL64: u32 = 0x0D000, array(64, 0x40);
        /// Rx Descriptor Base High, queues 64..127.
        RDBAH64: u32 = 0x0D004, array(64, 0x40);
        /// Rx Descriptor Ring Length, queues 64..127.
        RDLEN64: u32 = 0x0D008, array(64, 0x40);
        /// Rx Descriptor Head, queues 64..127.
        RDH64: u32 = 0x0D010, array(64, 0x40);
        /// Split and Replication Rx Control, queues 64..127.
        SRRCTL64: Srrctl = 0x0D014, array(64, 0x40);
        /// Rx Descriptor Tail, queues 64..127.
        RDT64: u32 = 0x0D018, array(64, 0x40);
        /// Rx Descriptor Control, queues 64..127.
        RXDCTL64: Rxdctl = 0x0D028, array(64, 0x40);
        /// VM Offload Register (`IXGBE_VMOLR`), one per pool.
        VMOLR: u32 = 0x0F000, array(64, 4);
        /// Extended Redirection Table, X550 (`IXGBE_ERETA`), 96.
        ERETA: u32 = 0x0EE80, array(96, 4);
        /// EEPROM/Flash Control, 82599..X550EM_x (`IXGBE_EEC_8259X`).
        EEC: Eec = 0x10010;
        /// EEPROM Read (`IXGBE_EERD`): the `e1000` word protocol.
        EERD: Eerd = 0x10014;
        /// EEPROM Write (`IXGBE_EEWR`).
        EEWR: Eerd = 0x10018;
        /// Software Semaphore, 82599..X550EM_x (`IXGBE_SWSM_8259X`).
        SWSM: Swsm = 0x10140;
        /// Firmware Semaphore, 82599..X550EM_x (`IXGBE_FWSM_8259X`).
        FWSM: u32 = 0x10148;
        /// Function Active and Power State, 82599..X550EM_x (`IXGBE_FACTPS_8259X`).
        FACTPS: u32 = 0x10150;
        /// Software-Firmware Synchronization (`IXGBE_GSSR`,
        /// `IXGBE_SWFW_SYNC_8259X`).
        GSSR: u32 = 0x10160;
        /// PCIe GCR extended (`IXGBE_GCR_EXT`).
        GCR_EXT: u32 = 0x11050;
        /// Extended Interrupt Throttle, vectors 24..63.
        EITR24: u32 = 0x12300, array(40, 4), unordered;
        /// Core analog configuration (`IXGBE_CORECTL`): the SFP init sequence.
        CORECTL: u32 = 0x14F00;
        /// Firmware host interface RAM (`IXGBE_FLEX_MNG`), 0x15800..0x15EFC.
        FLEX_MNG: u32 = 0x15800, array(448, 4);
        /// Host Interface Control (`IXGBE_HICR`).
        HICR: Hicr = 0x15F00;
        /// Firmware Status (`IXGBE_FWSTS`).
        FWSTS: u32 = 0x15F0C;
        /// I2C Control, X550 layout (`IXGBE_I2CCTL_X550`).
        I2CCTL_X550: u32 = 0x15F5C;
        /// Software Semaphore, X550EM_a (`IXGBE_SWSM_X550EM_a`).
        SWSM_X550EM_A: Swsm = 0x15F70;
        /// Firmware Semaphore, X550EM_a.
        FWSM_X550EM_A: u32 = 0x15F74;
        /// Software-Firmware Synchronization, X550EM_a.
        SWFW_SYNC_X550EM_A: u32 = 0x15F78;
        /// Function Active and Power State, X550EM_a.
        FACTPS_X550EM_A: u32 = 0x15FEC;
        /// EEPROM/Flash Control, X550EM_a.
        EEC_X550EM_A: Eec = 0x15FF8;
    }
}

/// Size of BAR0 the map covers (the last register is `EEC_X550EM_A`).
pub const BAR0_SIZE: usize = 0x20000;

/// Transmit queues the register map holds (`IXGBE_MAX_TX_QUEUES`).
pub const MAX_TX_QUEUES: usize = 128;
/// Receive queues the register map holds.
pub const MAX_RX_QUEUES: usize = 128;
/// MSI-X vectors with an `EITR` (`IXGBE_MAX_MSIX_VECTORS_82599`).
pub const MAX_MSIX_VECTORS: usize = 64;

/// The receive-queue register at `lo + 0x40 n` (queues 0..63) or
/// `hi + 0x40 (n - 64)` (64..127).
#[inline]
#[must_use]
const fn rxq(lo: usize, hi: usize, n: usize) -> usize {
    if n < 64 {
        lo + n * 0x40
    } else {
        hi + (n - 64) * 0x40
    }
}

/// `IXGBE_RDBAL(n)`.
#[inline]
#[must_use]
pub const fn rdbal(n: usize) -> Reg<u32> {
    Reg::new(rxq(0x01000, 0x0D000, n))
}
/// `IXGBE_RDBAH(n)`.
#[inline]
#[must_use]
pub const fn rdbah(n: usize) -> Reg<u32> {
    Reg::new(rxq(0x01004, 0x0D004, n))
}
/// `IXGBE_RDLEN(n)`.
#[inline]
#[must_use]
pub const fn rdlen(n: usize) -> Reg<u32> {
    Reg::new(rxq(0x01008, 0x0D008, n))
}
/// `IXGBE_RDH(n)`.
#[inline]
#[must_use]
pub const fn rdh(n: usize) -> Reg<u32> {
    Reg::new(rxq(0x01010, 0x0D010, n))
}
/// `IXGBE_RDT(n)`: the receive doorbell.
#[inline]
#[must_use]
pub const fn rdt(n: usize) -> Reg<u32> {
    Reg::new(rxq(0x01018, 0x0D018, n))
}
/// `IXGBE_RXDCTL(n)`.
#[inline]
#[must_use]
pub const fn rxdctl(n: usize) -> Reg<Rxdctl> {
    Reg::new(rxq(0x01028, 0x0D028, n))
}
/// `IXGBE_SRRCTL(n)`: 0..15 at `0x02100 + 4 n`, then the queue blocks.
#[inline]
#[must_use]
pub const fn srrctl(n: usize) -> Reg<Srrctl> {
    if n <= 15 {
        Reg::new(0x02100 + n * 4)
    } else {
        Reg::new(rxq(0x01014, 0x0D014, n))
    }
}
/// `IXGBE_TDBAL(n)`.
#[inline]
#[must_use]
pub const fn tdbal(n: usize) -> Reg<u32> {
    Reg::new(0x06000 + n * 0x40)
}
/// `IXGBE_TDBAH(n)`.
#[inline]
#[must_use]
pub const fn tdbah(n: usize) -> Reg<u32> {
    Reg::new(0x06004 + n * 0x40)
}
/// `IXGBE_TDLEN(n)`.
#[inline]
#[must_use]
pub const fn tdlen(n: usize) -> Reg<u32> {
    Reg::new(0x06008 + n * 0x40)
}
/// `IXGBE_TDH(n)`.
#[inline]
#[must_use]
pub const fn tdh(n: usize) -> Reg<u32> {
    Reg::new(0x06010 + n * 0x40)
}
/// `IXGBE_TDT(n)`: the transmit doorbell.
#[inline]
#[must_use]
pub const fn tdt(n: usize) -> Reg<u32> {
    Reg::new(0x06018 + n * 0x40)
}
/// `IXGBE_TXDCTL(n)`.
#[inline]
#[must_use]
pub const fn txdctl(n: usize) -> Reg<Txdctl> {
    Reg::new(0x06028 + n * 0x40)
}
/// `IXGBE_EITR(n)`: 0..23 at `0x00820 + 4 n`, 24.. at `0x12300 + 4 (n - 24)`.
#[inline]
#[must_use]
pub const fn eitr(n: usize) -> Reg<u32> {
    if n <= 23 {
        Reg::new(0x00820 + n * 4)
    } else {
        Reg::new(0x12300 + (n - 24) * 4)
    }
}
/// `IXGBE_IVAR(n)`.
#[inline]
#[must_use]
pub const fn ivar(n: usize) -> Reg<u32> {
    Reg::new(0x00900 + n * 4)
}
/// `IXGBE_EIMS_EX(n)`, `n` in 0..2.
#[inline]
#[must_use]
pub const fn eims_ex(n: usize) -> Reg<u32> {
    Reg::new(0x00AA0 + n * 4)
}
/// `IXGBE_EIMC_EX(n)`.
#[inline]
#[must_use]
pub const fn eimc_ex(n: usize) -> Reg<u32> {
    Reg::new(0x00AB0 + n * 4)
}
/// `IXGBE_EICS_EX(n)`.
#[inline]
#[must_use]
pub const fn eics_ex(n: usize) -> Reg<u32> {
    Reg::new(0x00A90 + n * 4)
}
/// `IXGBE_EIAM_EX(n)`.
#[inline]
#[must_use]
pub const fn eiam_ex(n: usize) -> Reg<u32> {
    Reg::new(0x00AD0 + n * 4)
}
/// `IXGBE_RAL(n)`: 0..15 at `0x05400 + 8 n`, 16..127 at `0x0A200 + 8 n`.
#[inline]
#[must_use]
pub const fn ral(n: usize) -> Reg<u32> {
    if n <= 15 {
        Reg::new(0x05400 + n * 8)
    } else {
        Reg::new(0x0A200 + n * 8)
    }
}
/// `IXGBE_RAH(n)`.
#[inline]
#[must_use]
pub const fn rah(n: usize) -> Reg<Rah> {
    if n <= 15 {
        Reg::new(0x05404 + n * 8)
    } else {
        Reg::new(0x0A204 + n * 8)
    }
}
/// `IXGBE_MPSAR_LO(n)`.
#[inline]
#[must_use]
pub const fn mpsar_lo(n: usize) -> Reg<u32> {
    Reg::new(0x0A600 + n * 8)
}
/// `IXGBE_MPSAR_HI(n)`.
#[inline]
#[must_use]
pub const fn mpsar_hi(n: usize) -> Reg<u32> {
    Reg::new(0x0A604 + n * 8)
}
/// `IXGBE_MTA(n)`, `n` in 0..128.
#[inline]
#[must_use]
pub const fn mta(n: usize) -> Reg<u32> {
    Reg::new(0x05200 + n * 4)
}
/// `IXGBE_VFTA(n)`, `n` in 0..128.
#[inline]
#[must_use]
pub const fn vfta(n: usize) -> Reg<u32> {
    Reg::new(0x0A000 + n * 4)
}
/// `IXGBE_RETA(n)`, `n` in 0..32.
#[inline]
#[must_use]
pub const fn reta(n: usize) -> Reg<u32> {
    Reg::new(0x05C00 + n * 4)
}
/// `IXGBE_ERETA(n)`, `n` in 0..96 (X550: table entries 128..511).
#[inline]
#[must_use]
pub const fn ereta(n: usize) -> Reg<u32> {
    Reg::new(0x0EE80 + n * 4)
}
/// `IXGBE_RSSRK(n)`, `n` in 0..10.
#[inline]
#[must_use]
pub const fn rssrk(n: usize) -> Reg<u32> {
    Reg::new(0x05C80 + n * 4)
}
/// `IXGBE_PSRTYPE(n)`, `n` in 0..16.
#[inline]
#[must_use]
pub const fn psrtype(n: usize) -> Reg<u32> {
    Reg::new(0x05480 + n * 4)
}
/// `IXGBE_RXPBSIZE(n)`.
#[inline]
#[must_use]
pub const fn rxpbsize(n: usize) -> Reg<u32> {
    Reg::new(0x03C00 + n * 4)
}
/// `IXGBE_FLEX_MNG` dword `n` (`IXGBE_WRITE_REG_ARRAY(hw, IXGBE_FLEX_MNG, n, ..)`).
#[inline]
#[must_use]
pub const fn flex_mng(n: usize) -> Reg<u32> {
    Reg::new(0x15800 + n * 4)
}

bitfield! {
    /// Device Control (`IXGBE_CTRL_*`).
    pub struct Ctrl(u32) {
        /// Global I/O primary disable (`IXGBE_CTRL_GIO_DIS`).
        GIO_DIS: [2],
        /// Link reset: resets everything (`IXGBE_CTRL_LNK_RST`).
        LNK_RST: [3],
        /// Software reset (`IXGBE_CTRL_RST`).
        RST: [26],
    }
}

impl Ctrl {
    /// `IXGBE_CTRL_RST_MASK`: either reset bit still set.
    pub const RST_MASK: u32 = (1 << 3) | (1 << 26);
}

bitfield! {
    /// Device Status (`IXGBE_STATUS_*`).
    pub struct Status(u32) {
        /// LAN function (`IXGBE_STATUS_LAN_ID`).
        LAN_ID: [2..4],
        /// GIO primary enable status (`IXGBE_STATUS_GIO`).
        GIO: [19],
    }
}

bitfield! {
    /// Extended Device Control (`IXGBE_CTRL_EXT_*`).
    pub struct CtrlExt(u32) {
        /// PF reset done (`IXGBE_CTRL_EXT_PFRSTD`).
        PFRSTD: [14],
        /// No snoop disable (`IXGBE_CTRL_EXT_NS_DIS`).
        NS_DIS: [16],
        /// Relaxed ordering disable (`IXGBE_CTRL_EXT_RO_DIS`).
        RO_DIS: [17],
        /// Driver loaded (`IXGBE_CTRL_EXT_DRV_LOAD`).
        DRV_LOAD: [28],
    }
}

bitfield! {
    /// EEPROM/Flash Control (`IXGBE_EEC_*`).
    pub struct Eec(u32) {
        /// Clock (`IXGBE_EEC_SK`).
        SK: [0],
        /// Chip select (`IXGBE_EEC_CS`).
        CS: [1],
        /// Data in (`IXGBE_EEC_DI`).
        DI: [2],
        /// Data out (`IXGBE_EEC_DO`).
        DO: [3],
        /// Flash write enable (`IXGBE_EEC_FWE_MASK`).
        FWE: [4..6],
        /// Request (`IXGBE_EEC_REQ`).
        REQ: [6],
        /// Grant (`IXGBE_EEC_GNT`).
        GNT: [7],
        /// Present (`IXGBE_EEC_PRES`).
        PRES: [8],
        /// Auto read done (`IXGBE_EEC_ARD`).
        ARD: [9],
        /// Address size (`IXGBE_EEC_ADDR_SIZE`).
        ADDR_SIZE: [10],
        /// Size exponent (`IXGBE_EEC_SIZE`): `1 << (SIZE + 6)` words.
        SIZE: [11..15],
        /// Flash update (`IXGBE_EEC_FLUP`).
        FLUP: [23],
        /// Sector 1 valid (`IXGBE_EEC_SEC1VAL`).
        SEC1VAL: [25],
        /// Flash update done (`IXGBE_EEC_FLUDONE`).
        FLUDONE: [26],
    }
}

impl Eec {
    /// `IXGBE_EEPROM_WORD_SIZE_SHIFT`.
    pub const WORD_SIZE_SHIFT: u32 = 6;
    /// Words in the NVM `SIZE` describes (`BIT(eeprom_size +
    /// IXGBE_EEPROM_WORD_SIZE_SHIFT)`), saturating at 32 Ki words.
    #[inline]
    #[must_use]
    pub const fn word_size(self) -> u32 {
        let e = self.get(Self::SIZE) + Self::WORD_SIZE_SHIFT;
        if e > 15 { 1 << 15 } else { 1 << e }
    }
}

bitfield! {
    /// General Purpose Interrupt Enable (`IXGBE_GPIE_*`).
    pub struct Gpie(u32) {
        /// SDP0 interrupt enable, 82599 (`IXGBE_SDP0_GPIEN_8259X`).
        SDP0_GPIEN: [0],
        /// SDP1 interrupt enable, 82599; SDP0 on X540+.
        SDP1_GPIEN: [1],
        /// SDP2 interrupt enable, 82599.
        SDP2_GPIEN: [2],
        /// MSI-X mode (`IXGBE_GPIE_MSIX_MODE`).
        MSIX_MODE: [4],
        /// Other clear disable (`IXGBE_GPIE_OCD`).
        OCD: [5],
        /// Immediate interrupt enable (`IXGBE_GPIE_EIMEN`).
        EIMEN: [6],
        /// VT mode (`IXGBE_GPIE_VTMODE_MASK`).
        VTMODE: [14..16],
        /// Extended interrupt auto mask enable (`IXGBE_GPIE_EIAME`).
        EIAME: [30],
        /// PBA support (`IXGBE_GPIE_PBA_SUPPORT`).
        PBA_SUPPORT: [31],
    }
}

/// Extended interrupt cause bits (`IXGBE_EICR_*`), shared by `EICR`,
/// `EICS`, `EIMS`, `EIMC`, `EIAC` and `EIAM`.
pub mod eicr {
    /// Queue causes 0..15 (`IXGBE_EICR_RTX_QUEUE`).
    pub const RTX_QUEUE: u32 = 0x0000_FFFF;
    /// Flow director exception (`IXGBE_EICR_FLOW_DIR`).
    pub const FLOW_DIR: u32 = 0x0001_0000;
    /// Packet buffer overrun (`IXGBE_EICR_RX_MISS`).
    pub const RX_MISS: u32 = 0x0002_0000;
    /// PCI exception (`IXGBE_EICR_PCI`).
    pub const PCI: u32 = 0x0004_0000;
    /// VF to PF mailbox (`IXGBE_EICR_MAILBOX`).
    pub const MAILBOX: u32 = 0x0008_0000;
    /// Link status change (`IXGBE_EICR_LSC`).
    pub const LSC: u32 = 0x0010_0000;
    /// Asynchronous firmware event (`IXGBE_EICR_FW_EVENT`).
    pub const FW_EVENT: u32 = 0x0020_0000;
    /// Manageability event (`IXGBE_EICR_MNG`).
    pub const MNG: u32 = 0x0040_0000;
    /// Thermal sensor event, X540+ (`IXGBE_EICR_TS`).
    pub const TS: u32 = 0x0080_0000;
    /// SDP0, 82599 (`IXGBE_EICR_GPI_SDP0_8259X`); timesync elsewhere.
    pub const GPI_SDP0_8259X: u32 = 0x0100_0000;
    /// SDP1, 82599 (`IXGBE_EICR_GPI_SDP1_8259X`): module present.
    pub const GPI_SDP1_8259X: u32 = 0x0200_0000;
    /// SDP2, 82599 (`IXGBE_EICR_GPI_SDP2_8259X`): multispeed fibre.
    pub const GPI_SDP2_8259X: u32 = 0x0400_0000;
    /// SDP0, X540 and later (`IXGBE_EICR_GPI_SDP0_X540`).
    pub const GPI_SDP0_X540: u32 = 0x0200_0000;
    /// ECC error (`IXGBE_EICR_ECC`).
    pub const ECC: u32 = 0x1000_0000;
    /// Descriptor handler error (`IXGBE_EICR_DHER`).
    pub const DHER: u32 = 0x2000_0000;
    /// TCP timer (`IXGBE_EICR_TCP_TIMER`).
    pub const TCP_TIMER: u32 = 0x4000_0000;
    /// Interrupt cause active (`IXGBE_EICR_OTHER`).
    pub const OTHER: u32 = 0x8000_0000;
    /// `IXGBE_EIMS_ENABLE_MASK`.
    pub const ENABLE_MASK: u32 = RTX_QUEUE | LSC | TCP_TIMER | OTHER;
    /// `IXGBE_IRQ_CLEAR_MASK`.
    pub const CLEAR_MASK: u32 = 0xFFFF_FFFF;
}

/// `IXGBE_IVAR_ALLOC_VAL`: bit 7 of each `IVAR` byte.
pub const IVAR_ALLOC_VAL: u8 = 0x80;
/// `IXGBE_EITR_CNT_WDIS`: write without clearing the counter.
pub const EITR_CNT_WDIS: u32 = 0x8000_0000;
/// `IXGBE_MAX_EITR`: the interval bits (11:3, 2 µs units).
pub const MAX_EITR: u32 = 0x0000_0FF8;

bitfield! {
    /// Transmit Descriptor Control (`IXGBE_TXDCTL_*`).
    pub struct Txdctl(u32) {
        /// Prefetch threshold.
        PTHRESH: [0..7],
        /// Host threshold.
        HTHRESH: [8..15],
        /// Write-back threshold (`IXGBE_TXDCTL_WTHRESH_SHIFT`).
        WTHRESH: [16..23],
        /// Queue enable (`IXGBE_TXDCTL_ENABLE`).
        ENABLE: [25],
        /// Software flush (`IXGBE_TXDCTL_SWFLSH`).
        SWFLSH: [26],
    }
}

bitfield! {
    /// Receive Descriptor Control (`IXGBE_RXDCTL_*`).
    pub struct Rxdctl(u32) {
        /// Max packet length, X540+ (`IXGBE_RXDCTL_RLPMLMASK`).
        RLPML: [0..14],
        /// `RLPML` enable (`IXGBE_RXDCTL_RLPML_EN`).
        RLPML_EN: [15],
        /// Queue enable (`IXGBE_RXDCTL_ENABLE`).
        ENABLE: [25],
        /// Software flush (`IXGBE_RXDCTL_SWFLSH`).
        SWFLSH: [26],
        /// VLAN strip on this queue (`IXGBE_RXDCTL_VME`).
        VME: [30],
    }
}

bitfield! {
    /// Split and Replication Receive Control (`IXGBE_SRRCTL_*`).
    pub struct Srrctl(u32) {
        /// Packet buffer size in KiB (`IXGBE_SRRCTL_BSIZEPKT_MASK`).
        BSIZEPKT: [0..7],
        /// Header buffer size in 64-byte units (`IXGBE_SRRCTL_BSIZEHDR_MASK`).
        BSIZEHDR: [8..14],
        /// Descriptor minimum threshold (`IXGBE_SRRCTL_RDMTS_MASK`).
        RDMTS: [22..25],
        /// Descriptor type (`IXGBE_SRRCTL_DESCTYPE_MASK`).
        DESCTYPE: [25..28],
        /// Drop when no descriptor (`IXGBE_SRRCTL_DROP_EN`).
        DROP_EN: [28],
    }
}

impl Srrctl {
    /// `IXGBE_SRRCTL_DESCTYPE_ADV_ONEBUF >> 25`.
    pub const DESCTYPE_ADV_ONEBUF: u32 = 1;
}

bitfield! {
    /// Receive DMA Control (`IXGBE_RDRXCTL_*`).
    pub struct Rdrxctl(u32) {
        /// Strip the CRC in DMA (`IXGBE_RDRXCTL_CRCSTRIP`).
        CRCSTRIP: [1],
        /// Pad small packets (`IXGBE_RDRXCTL_PSP`).
        PSP: [2],
        /// DMA init done (`IXGBE_RDRXCTL_DMAIDONE`).
        DMAIDONE: [3],
        /// RSC first-packet size (`IXGBE_RDRXCTL_RSCFRSTSIZE`).
        RSCFRSTSIZE: [17..22],
        /// Must be 1 when RSC is enabled (`IXGBE_RDRXCTL_RSCACKC`).
        RSCACKC: [25],
        /// Must be 1 when RSC is enabled (`IXGBE_RDRXCTL_FCOE_WRFIX`).
        FCOE_WRFIX: [26],
    }
}

bitfield! {
    /// Receive Control (`IXGBE_RXCTRL_*`).
    pub struct Rxctrl(u32) {
        /// Receive enable (`IXGBE_RXCTRL_RXEN`).
        RXEN: [0],
        /// Descriptor monitor bypass (`IXGBE_RXCTRL_DMBYPS`).
        DMBYPS: [1],
    }
}

bitfield! {
    /// MAC Core Control 0 (`IXGBE_HLREG0_*`).
    pub struct Hlreg0(u32) {
        /// Tx CRC enable (`IXGBE_HLREG0_TXCRCEN`).
        TXCRCEN: [0],
        /// Rx CRC strip (`IXGBE_HLREG0_RXCRCSTRP`).
        RXCRCSTRP: [1],
        /// Jumbo frames (`IXGBE_HLREG0_JUMBOEN`).
        JUMBOEN: [2],
        /// Tx pad short frames (`IXGBE_HLREG0_TXPADEN`).
        TXPADEN: [10],
        /// MAC loopback (`IXGBE_HLREG0_LPBK`).
        LPBK: [15],
        /// Rx length error reporting (`IXGBE_HLREG0_RXLNGTHERREN`).
        RXLNGTHERREN: [27],
    }
}

bitfield! {
    /// MDI Single Command and Address (`IXGBE_MSCA_*`).
    pub struct Msca(u32) {
        /// Register address, clause 45 (`IXGBE_MSCA_NP_ADDR_MASK`).
        NP_ADDR: [0..16],
        /// Device type / MMD (`IXGBE_MSCA_DEV_TYPE_MASK`).
        DEV_TYPE: [16..21],
        /// PHY address (`IXGBE_MSCA_PHY_ADDR_MASK`).
        PHY_ADDR: [21..26],
        /// Opcode (`IXGBE_MSCA_OP_CODE_MASK`).
        OP_CODE: [26..28],
        /// Start code (`IXGBE_MSCA_ST_CODE_MASK`): 0 is clause 45.
        ST_CODE: [28..30],
        /// Start the command; clears when done (`IXGBE_MSCA_MDI_COMMAND`).
        MDI_COMMAND: [30],
        /// MDI in progress enable (`IXGBE_MSCA_MDI_IN_PROG_EN`).
        MDI_IN_PROG_EN: [31],
    }
}

impl Msca {
    /// `IXGBE_MSCA_ADDR_CYCLE >> 26`.
    pub const OP_ADDR_CYCLE: u32 = 0;
    /// `IXGBE_MSCA_WRITE >> 26`.
    pub const OP_WRITE: u32 = 1;
    /// `IXGBE_MSCA_READ >> 26`.
    pub const OP_READ: u32 = 3;
}

/// `IXGBE_MSRWD_READ_DATA_SHIFT`.
pub const MSRWD_READ_DATA_SHIFT: u32 = 16;

bitfield! {
    /// Auto-Negotiation Control (`IXGBE_AUTOC_*`).
    pub struct Autoc(u32) {
        /// Force link up (`IXGBE_AUTOC_FLU`).
        FLU: [0],
        /// 10G PMA/PMD (`IXGBE_AUTOC_10G_PMA_PMD_MASK`).
        PMA_PMD_10G: [7..9],
        /// 1G PMA/PMD (`IXGBE_AUTOC_1G_PMA_PMD_MASK`): 0 is SFI.
        PMA_PMD_1G: [9],
        /// Restart autonegotiation (`IXGBE_AUTOC_AN_RESTART`).
        AN_RESTART: [12],
        /// Link mode select (`IXGBE_AUTOC_LMS_MASK`).
        LMS: [13..16],
        /// KR support (`IXGBE_AUTOC_KR_SUPP`).
        KR_SUPP: [16],
        /// Symmetric pause (`IXGBE_AUTOC_SYM_PAUSE`).
        SYM_PAUSE: [28],
        /// Asymmetric pause (`IXGBE_AUTOC_ASM_PAUSE`).
        ASM_PAUSE: [29],
        /// KX support (`IXGBE_AUTOC_KX_SUPP`).
        KX_SUPP: [30],
        /// KX4 support (`IXGBE_AUTOC_KX4_SUPP`).
        KX4_SUPP: [31],
    }
}

impl Autoc {
    /// `IXGBE_AUTOC_LMS_1G_LINK_NO_AN >> 13`.
    pub const LMS_1G_LINK_NO_AN: u32 = 0;
    /// `IXGBE_AUTOC_LMS_10G_LINK_NO_AN >> 13`.
    pub const LMS_10G_LINK_NO_AN: u32 = 1;
    /// `IXGBE_AUTOC_LMS_1G_AN >> 13`.
    pub const LMS_1G_AN: u32 = 2;
    /// `IXGBE_AUTOC_LMS_10G_SERIAL >> 13`.
    pub const LMS_10G_SERIAL: u32 = 3;
    /// `IXGBE_AUTOC_LMS_KX4_KX_KR >> 13`.
    pub const LMS_KX4_KX_KR: u32 = 4;
    /// `IXGBE_AUTOC_LMS_SGMII_1G_100M >> 13`.
    pub const LMS_SGMII_1G_100M: u32 = 5;
    /// `IXGBE_AUTOC_LMS_KX4_KX_KR_1G_AN >> 13`.
    pub const LMS_KX4_KX_KR_1G_AN: u32 = 6;
    /// `IXGBE_AUTOC_LMS_KX4_KX_KR_SGMII >> 13`.
    pub const LMS_KX4_KX_KR_SGMII: u32 = 7;
}

/// `AUTOC2` fields (`IXGBE_AUTOC2_*`).
pub mod autoc2 {
    /// `IXGBE_AUTOC2_10G_SERIAL_PMA_PMD_MASK`.
    pub const PMA_PMD_10G_SERIAL_MASK: u32 = 0x0003_0000;
    /// `IXGBE_AUTOC2_10G_SFI`.
    pub const PMA_PMD_10G_SFI: u32 = 2 << 16;
    /// `IXGBE_AUTOC2_LINK_DISABLE_MASK`.
    pub const LINK_DISABLE_MASK: u32 = 0x7000_0000;
    /// `IXGBE_AUTOC2_UPPER_MASK`.
    pub const UPPER_MASK: u32 = 0xFFFF_0000;
}

/// `IXGBE_ANLP1_AN_STATE_MASK`: the autonegotiation state machine left
/// state 0.
pub const ANLP1_AN_STATE_MASK: u32 = 0x000F_0000;
/// `IXGBE_MMNGC_MNG_VETO`: firmware vetoes link resets.
pub const MMNGC_MNG_VETO: u32 = 0x1;
/// `IXGBE_FACTPS_LFS`: the LAN functions are swapped.
pub const FACTPS_LFS: u32 = 0x4000_0000;

bitfield! {
    /// Link Status (`IXGBE_LINKS_*`).
    pub struct Links(u32) {
        /// 10G lane sync (`IXGBE_LINKS_10G_LANE_SYNC`).
        LANE_SYNC_10G: [12..17],
        /// 10G alignment (`IXGBE_LINKS_10G_ALIGN`).
        ALIGN_10G: [17],
        /// 1G sync (`IXGBE_LINKS_1G_SYNC`).
        SYNC_1G: [18],
        /// KX autonegotiation idle (`IXGBE_LINKS_KX_AN_IDLE`).
        KX_AN_IDLE: [19],
        /// Speed is 2.5G/5G rather than 10G/100M, X550 (`IXGBE_LINKS_SPEED_NON_STD`).
        SPEED_NON_STD: [27],
        /// Speed (`IXGBE_LINKS_SPEED_82599`): 3 = 10G, 2 = 1G, 1 = 100M.
        SPEED_82599: [28..30],
        /// Link up (`IXGBE_LINKS_UP`).
        UP: [30],
        /// KX/KX4/KR autonegotiation complete (`IXGBE_LINKS_KX_AN_COMP`).
        KX_AN_COMP: [31],
    }
}

bitfield! {
    /// Filter Control (`IXGBE_FCTRL_*`).
    pub struct Fctrl(u32) {
        /// Store bad packets (`IXGBE_FCTRL_SBP`).
        SBP: [1],
        /// Tag promiscuous (`IXGBE_FCTRL_TPE`).
        TPE: [7],
        /// Multicast promiscuous (`IXGBE_FCTRL_MPE`).
        MPE: [8],
        /// Unicast promiscuous (`IXGBE_FCTRL_UPE`).
        UPE: [9],
        /// Broadcast accept (`IXGBE_FCTRL_BAM`).
        BAM: [10],
        /// Pass MAC control frames (`IXGBE_FCTRL_PMCF`).
        PMCF: [12],
        /// Discard pause frames (`IXGBE_FCTRL_DPF`).
        DPF: [13],
        /// Receive priority flow control (`IXGBE_FCTRL_RPFCE`).
        RPFCE: [14],
        /// Receive flow control (`IXGBE_FCTRL_RFCE`).
        RFCE: [15],
    }
}

bitfield! {
    /// VLAN Control (`IXGBE_VLNCTRL_*`).
    pub struct Vlnctrl(u32) {
        /// VLAN ether type (`IXGBE_VLNCTRL_VET`).
        VET: [0..16],
        /// Canonical form (`IXGBE_VLNCTRL_CFI`).
        CFI: [28],
        /// CFI check enable (`IXGBE_VLNCTRL_CFIEN`).
        CFIEN: [29],
        /// VLAN filter enable (`IXGBE_VLNCTRL_VFE`).
        VFE: [30],
        /// VLAN mode enable, 82598 only (`IXGBE_VLNCTRL_VME`).
        VME: [31],
    }
}

bitfield! {
    /// Host Interface Control (`IXGBE_HICR_*`).
    pub struct Hicr(u32) {
        /// Host interface enabled by firmware (`IXGBE_HICR_EN`).
        EN: [0],
        /// Command pending; firmware clears it (`IXGBE_HICR_C`).
        C: [1],
        /// Status valid (`IXGBE_HICR_SV`).
        SV: [2],
        /// Firmware reset enable (`IXGBE_HICR_FW_RESET_ENABLE`).
        FW_RESET_ENABLE: [6],
        /// Firmware reset (`IXGBE_HICR_FW_RESET`).
        FW_RESET: [7],
    }
}

/// `IXGBE_FWSTS_FWRI`: firmware reset indication, write 1 to clear.
pub const FWSTS_FWRI: u32 = 0x200;

/// Fixed register values (`ixgbe_type.h`).
pub mod val {
    /// `IXGBE_VMOLR_AUPE`: accept untagged packets.
    pub const VMOLR_AUPE: u32 = 0x0100_0000;
    /// `IXGBE_VMOLR_ROMPE`: accept packets matched by the MTA.
    pub const VMOLR_ROMPE: u32 = 0x0200_0000;
    /// `IXGBE_VMOLR_ROPE`: accept packets matched by the UTA.
    pub const VMOLR_ROPE: u32 = 0x0400_0000;
    /// `IXGBE_VMOLR_BAM`: accept broadcast.
    pub const VMOLR_BAM: u32 = 0x0800_0000;
    /// `IXGBE_VMOLR_MPE`: multicast promiscuous.
    pub const VMOLR_MPE: u32 = 0x1000_0000;
    /// `IXGBE_TXPBSIZE_MAX`: 160 KiB.
    pub const TXPBSIZE_MAX: u32 = 0x0002_8000;
    /// `IXGBE_TXPKT_SIZE_MAX`: 10 KiB.
    pub const TXPKT_SIZE_MAX: u32 = 0xA;
    /// `IXGBE_GCR_EXT_BUFFERS_CLEAR`.
    pub const GCR_EXT_BUFFERS_CLEAR: u32 = 0x4000_0000;
    /// `IXGBE_ESDP_SDP3`: the Tx laser disable on multispeed fibre.
    pub const ESDP_SDP3: u32 = 0x8;
    /// `IXGBE_DMATXCTL_TE`.
    pub const DMATXCTL_TE: u32 = 0x1;
    /// `IXGBE_RXCSUM_IPPCSE`.
    pub const RXCSUM_IPPCSE: u32 = 0x1000;
    /// `IXGBE_RXCSUM_PCSD`.
    pub const RXCSUM_PCSD: u32 = 0x2000;
    /// `IXGBE_MHADD_MFS_SHIFT`.
    pub const MHADD_MFS_SHIFT: u32 = 16;
    /// `IXGBE_RTTDCS_ARBDIS`.
    pub const RTTDCS_ARBDIS: u32 = 0x40;
    /// `IXGBE_MTQC_64Q_1PB`.
    pub const MTQC_64Q_1PB: u32 = 0x0;
    /// `IXGBE_RSCDBU_RSCACKDIS`.
    pub const RSCDBU_RSCACKDIS: u32 = 0x80;
    /// `IXGBE_RFCTL_RSC_DIS`.
    pub const RFCTL_RSC_DIS: u32 = 0x20;
    /// `IXGBE_RFCTL_NFSW_DIS`.
    pub const RFCTL_NFSW_DIS: u32 = 0x40;
    /// `IXGBE_RFCTL_NFSR_DIS`.
    pub const RFCTL_NFSR_DIS: u32 = 0x80;
    /// `IXGBE_MCSTCTRL_MFE`: multicast filter enable.
    pub const MCSTCTRL_MFE: u32 = 0x4;
    /// `IXGBE_RXPBSIZE_SHIFT`.
    pub const RXPBSIZE_SHIFT: u32 = 10;
    /// `IXGBE_SECRXCTRL_RX_DIS`.
    pub const SECRXCTRL_RX_DIS: u32 = 0x2;
    /// `IXGBE_SECRXSTAT_SECRX_RDY`.
    pub const SECRXSTAT_SECRX_RDY: u32 = 0x1;
    /// `ETH_P_8021Q`: the VLAN ether type `VLNCTRL.VET` holds.
    pub const ETH_P_8021Q: u32 = 0x8100;
    /// `IXGBE_PSRTYPE_TCPHDR | UDPHDR | IPV4HDR | IPV6HDR | L2HDR`: the
    /// header types `ixgbe_setup_psrtype()` enables.
    pub const PSRTYPE_DEFAULT: u32 = 0x10 | 0x20 | 0x100 | 0x200 | 0x1000;
}

/// Statistics registers (`IXGBE_*` counters, clear on read).
pub mod stats {
    /// CRC errors (`IXGBE_CRCERRS`).
    pub const CRCERRS: usize = 0x04000;
    /// Illegal byte errors (`IXGBE_ILLERRC`).
    pub const ILLERRC: usize = 0x04004;
    /// Error bytes (`IXGBE_ERRBC`).
    pub const ERRBC: usize = 0x04008;
    /// MAC short packet discards (`IXGBE_MSPDC`).
    pub const MSPDC: usize = 0x04010;
    /// MAC local faults (`IXGBE_MLFC`).
    pub const MLFC: usize = 0x04034;
    /// MAC remote faults (`IXGBE_MRFC`).
    pub const MRFC: usize = 0x04038;
    /// Receive length errors (`IXGBE_RLEC`).
    pub const RLEC: usize = 0x04040;
    /// Packets received, 64 bytes (`IXGBE_PRC64`).
    pub const PRC64: usize = 0x0405C;
    /// 65..127.
    pub const PRC127: usize = 0x04060;
    /// 128..255.
    pub const PRC255: usize = 0x04064;
    /// 256..511.
    pub const PRC511: usize = 0x04068;
    /// 512..1023.
    pub const PRC1023: usize = 0x0406C;
    /// 1024..max.
    pub const PRC1522: usize = 0x04070;
    /// Good packets received (`IXGBE_GPRC`).
    pub const GPRC: usize = 0x04074;
    /// Broadcast packets received (`IXGBE_BPRC`).
    pub const BPRC: usize = 0x04078;
    /// Multicast packets received (`IXGBE_MPRC`).
    pub const MPRC: usize = 0x0407C;
    /// Good packets transmitted (`IXGBE_GPTC`).
    pub const GPTC: usize = 0x04080;
    /// Good octets received, low 32 of 36 bits (`IXGBE_GORCL`).
    pub const GORCL: usize = 0x04088;
    /// High 4 bits; reading clears the pair (`IXGBE_GORCH`).
    pub const GORCH: usize = 0x0408C;
    /// Good octets transmitted, low (`IXGBE_GOTCL`).
    pub const GOTCL: usize = 0x04090;
    /// High (`IXGBE_GOTCH`).
    pub const GOTCH: usize = 0x04094;
    /// Receive undersize (`IXGBE_RUC`).
    pub const RUC: usize = 0x040A4;
    /// Receive fragments (`IXGBE_RFC`).
    pub const RFC: usize = 0x040A8;
    /// Receive oversize (`IXGBE_ROC`).
    pub const ROC: usize = 0x040AC;
    /// Receive jabber (`IXGBE_RJC`).
    pub const RJC: usize = 0x040B0;
    /// Management packets received (`IXGBE_MNGPRC`).
    pub const MNGPRC: usize = 0x040B4;
    /// Management packets dropped (`IXGBE_MNGPDC`).
    pub const MNGPDC: usize = 0x040B8;
    /// Total octets received, low (`IXGBE_TORL`).
    pub const TORL: usize = 0x040C0;
    /// High (`IXGBE_TORH`).
    pub const TORH: usize = 0x040C4;
    /// Total packets received (`IXGBE_TPR`).
    pub const TPR: usize = 0x040D0;
    /// Total packets transmitted (`IXGBE_TPT`).
    pub const TPT: usize = 0x040D4;
    /// Packets transmitted, 64 bytes (`IXGBE_PTC64`).
    pub const PTC64: usize = 0x040D8;
    /// 65..127.
    pub const PTC127: usize = 0x040DC;
    /// 128..255.
    pub const PTC255: usize = 0x040E0;
    /// 256..511.
    pub const PTC511: usize = 0x040E4;
    /// 512..1023.
    pub const PTC1023: usize = 0x040E8;
    /// 1024..max.
    pub const PTC1522: usize = 0x040EC;
    /// Multicast packets transmitted (`IXGBE_MPTC`).
    pub const MPTC: usize = 0x040F0;
    /// Broadcast packets transmitted (`IXGBE_BPTC`).
    pub const BPTC: usize = 0x040F4;
    /// XSUM error count (`IXGBE_XEC`).
    pub const XEC: usize = 0x04120;
    /// Link XON transmitted (`IXGBE_LXONTXC`).
    pub const LXONTXC: usize = 0x03F60;
    /// Link XOFF transmitted (`IXGBE_LXOFFTXC`).
    pub const LXOFFTXC: usize = 0x03F68;
    /// Link XON received, 82599+ (`IXGBE_LXONRXCNT`).
    pub const LXONRXCNT: usize = 0x041A4;
    /// Link XOFF received, 82599+ (`IXGBE_LXOFFRXCNT`).
    pub const LXOFFRXCNT: usize = 0x041A8;
    /// Management packets transmitted (`IXGBE_MNGPTC`).
    pub const MNGPTC: usize = 0x0CF90;
    /// `IXGBE_MPC(i)`, `i` in 0..8.
    #[must_use]
    pub const fn mpc(i: usize) -> usize {
        0x03FA0 + i * 4
    }
    /// `IXGBE_QPRC(i)`, `i` in 0..16.
    #[must_use]
    pub const fn qprc(i: usize) -> usize {
        0x01030 + i * 0x40
    }
    /// `IXGBE_QPTC(i)`.
    #[must_use]
    pub const fn qptc(i: usize) -> usize {
        0x06030 + i * 0x40
    }
    /// `IXGBE_QBRC_L(i)`.
    #[must_use]
    pub const fn qbrc_l(i: usize) -> usize {
        0x01034 + i * 0x40
    }
    /// `IXGBE_QBRC_H(i)`.
    #[must_use]
    pub const fn qbrc_h(i: usize) -> usize {
        0x01038 + i * 0x40
    }
    /// `IXGBE_QBTC_L(i)`.
    #[must_use]
    pub const fn qbtc_l(i: usize) -> usize {
        0x08700 + i * 8
    }
    /// `IXGBE_QBTC_H(i)`.
    #[must_use]
    pub const fn qbtc_h(i: usize) -> usize {
        0x08704 + i * 8
    }
    /// `IXGBE_QPRDC(i)`.
    #[must_use]
    pub const fn qprdc(i: usize) -> usize {
        0x01430 + i * 0x40
    }
    /// Is `off` a clear-on-read counter this driver reads (for models)?
    #[must_use]
    pub fn is_counter(off: usize) -> bool {
        (CRCERRS..=XEC).contains(&off)
            || matches!(off, LXONTXC | LXOFFTXC | LXONRXCNT | LXOFFRXCNT | MNGPTC)
            || (mpc(0)..=mpc(7)).contains(&off)
            || (0..16).any(|i| {
                [
                    qprc(i),
                    qptc(i),
                    qbrc_l(i),
                    qbrc_h(i),
                    qbtc_l(i),
                    qbtc_h(i),
                    qprdc(i),
                ]
                .contains(&off)
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_follow_ixgbe_type_h() {
        assert_eq!(rdt(0).offset, 0x01018);
        assert_eq!(rdt(64).offset, 0x0D018);
        assert_eq!(rdt(127).offset, 0x0D018 + 63 * 0x40);
        assert_eq!(srrctl(15).offset, 0x0213C);
        assert_eq!(srrctl(16).offset, 0x01014 + 16 * 0x40);
        assert_eq!(srrctl(64).offset, 0x0D014);
        assert_eq!(tdt(127).offset, 0x06018 + 127 * 0x40);
        assert_eq!(eitr(23).offset, 0x0087C);
        assert_eq!(eitr(24).offset, 0x12300);
        assert_eq!(ral(15).offset, 0x05478);
        assert_eq!(ral(16).offset, 0x0A280);
        assert_eq!(rah(127).offset, 0x0A204 + 127 * 8);
        assert_eq!(ereta(95).offset, 0x0EFFC);
        assert_eq!(flex_mng(447).offset, 0x15EFC);
        for (name, off) in [
            ("RDT", 0x01018 + 5 * 0x40),
            ("RDT64", 0x0D018 + 0x40),
            ("TDT", 0x06018 + 100 * 0x40),
            ("RAH16", 0x0A204 + 40 * 8),
            ("SRRCTL", 0x02104),
            ("LINKS", 0x042A4),
            ("GSSR", 0x10160),
            ("FLEX_MNG", 0x15808),
        ] {
            assert_eq!(
                hw::regmap::lookup(IXGBE, off).unwrap().reg.name,
                name,
                "{off:#x}"
            );
        }
    }

    #[test]
    fn linux_bit_values() {
        assert_eq!(Ctrl(0).with(Ctrl::RST, 1).0, 0x0400_0000);
        assert_eq!(Ctrl(0).with(Ctrl::LNK_RST, 1).0, 0x8);
        assert_eq!(Ctrl(0).with(Ctrl::GIO_DIS, 1).0, 0x4);
        assert_eq!(Status(0).with(Status::GIO, 1).0, 0x0008_0000);
        assert_eq!(Status(0).with(Status::LAN_ID, 1).0, 0x4);
        assert_eq!(CtrlExt(0).with(CtrlExt::DRV_LOAD, 1).0, 0x1000_0000);
        assert_eq!(Eec(0).with(Eec::ARD, 1).0, 0x200);
        assert_eq!(Eec(0).with(Eec::SIZE, 0xF).0, 0x7800);
        assert_eq!(Eec(0).with(Eec::SIZE, 2).word_size(), 256);
        assert_eq!(
            Gpie(0).with(Gpie::PBA_SUPPORT, 1).with(Gpie::EIAME, 1).0,
            0xC000_0000
        );
        assert_eq!(Txdctl(0).with(Txdctl::ENABLE, 1).0, 0x0200_0000);
        assert_eq!(Rxdctl(0).with(Rxdctl::RLPML_EN, 1).0, 0x8000);
        assert_eq!(
            Srrctl(0)
                .with(Srrctl::DESCTYPE, Srrctl::DESCTYPE_ADV_ONEBUF)
                .0,
            0x0200_0000
        );
        assert_eq!(Srrctl(0).with(Srrctl::DROP_EN, 1).0, 0x1000_0000);
        assert_eq!(Msca(0).with(Msca::OP_CODE, Msca::OP_READ).0, 0x0C00_0000);
        assert_eq!(Msca(0).with(Msca::MDI_COMMAND, 1).0, 0x4000_0000);
        assert_eq!(Autoc(0).with(Autoc::LMS, Autoc::LMS_10G_SERIAL).0, 0x6000);
        assert_eq!(Autoc(0).with(Autoc::KR_SUPP, 1).0, 0x0001_0000);
        assert_eq!(Links(0).with(Links::SPEED_82599, 3).0, 0x3000_0000);
        assert_eq!(Links(0).with(Links::UP, 1).0, 0x4000_0000);
        assert_eq!(Fctrl(0).with(Fctrl::BAM, 1).0, 0x400);
        assert_eq!(Vlnctrl(0).with(Vlnctrl::VFE, 1).0, 0x4000_0000);
        assert_eq!(Hlreg0(0).with(Hlreg0::JUMBOEN, 1).0, 0x4);
        assert_eq!(Rdrxctl(0).with(Rdrxctl::RSCFRSTSIZE, 0x1F).0, 0x003E_0000);
        assert_eq!(Hicr(0).with(Hicr::SV, 1).0, 0x4);
    }

    #[test]
    fn counters_are_recognised() {
        assert!(stats::is_counter(stats::GORCH));
        assert!(stats::is_counter(stats::qbtc_h(15)));
        assert!(stats::is_counter(stats::mpc(7)));
        assert!(!stats::is_counter(0x04240));
        assert!(!stats::is_counter(rdt(0).offset));
    }
}
