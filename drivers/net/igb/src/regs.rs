//! Register map of the igb MAC family (Linux `e1000_regs.h`,
//! `e1000_defines.h`, `e1000_82575.h`, `e1000_i210.h`; Intel 82576EB and
//! I350/I210 datasheets §8).
//!
//! Offsets are bytes from the start of BAR0. Names match the Linux
//! `E1000_*` defines with the prefix dropped, so `E1000_CTRL_RST` is
//! [`Ctrl::RST`] and `E1000_TDT(n)` is [`tdt`]`(n)`. Per-queue registers
//! follow Linux's two-range layout: queues 0..3 at `0x02800/0x03800 +
//! n*0x100`, queues 4..15 at `0x0C000/0x0E000 + n*0x40`.

use hw::{Reg, bitfield};

pub use intel_eth::regs::{Eerd, Mdic, Mrqc, Rah, Swsm, swfw};

hw::regs! {
    /// BAR0 of an igb MAC (82575..I211), every fixed-offset register.
    pub map IGB {
        /// Device Control (`E1000_CTRL`).
        CTRL: Ctrl = 0x00000;
        /// Device Status (`E1000_STATUS`). `DEV_RST_SET` is cleared by writing it.
        STATUS: Status = 0x00008;
        /// EEPROM/Flash Control (`E1000_EECD`).
        EECD: Eecd = 0x00010;
        /// EEPROM Read (`E1000_EERD`).
        EERD: Eerd = 0x00014;
        /// Extended Device Control (`E1000_CTRL_EXT`).
        CTRL_EXT: CtrlExt = 0x00018;
        /// Flash Access (`E1000_FLA`).
        FLA: u32 = 0x0001C;
        /// MDI Control (`E1000_MDIC`).
        MDIC: Mdic = 0x00020;
        /// SerDes Control (`E1000_SCTL`).
        SCTL: u32 = 0x00024;
        /// Flow Control Address Low (`E1000_FCAL`).
        FCAL: u32 = 0x00028;
        /// Flow Control Address High (`E1000_FCAH`).
        FCAH: u32 = 0x0002C;
        /// Flow Control Type (`E1000_FCT`).
        FCT: u32 = 0x00030;
        /// Copper/Fiber switch control (`E1000_CONNSW`).
        CONNSW: u32 = 0x00034;
        /// VLAN Ether Type (`E1000_VET`).
        VET: u32 = 0x00038;
        /// Interrupt Cause Read (`E1000_ICR`), read-to-clear.
        ICR: Icr = 0x000C0;
        /// Interrupt Throttling Rate, legacy (`E1000_ITR`).
        ITR: u32 = 0x000C4;
        /// Interrupt Cause Set (`E1000_ICS`), write-only.
        ICS: Icr = 0x000C8;
        /// Interrupt Mask Set/Read (`E1000_IMS`).
        IMS: Icr = 0x000D0;
        /// Interrupt Mask Clear (`E1000_IMC`), write-only.
        IMC: Icr = 0x000D8;
        /// Interrupt Acknowledge Auto Mask (`E1000_IAM`).
        IAM: Icr = 0x000E0;
        /// Receive Control (`E1000_RCTL`).
        RCTL: Rctl = 0x00100;
        /// Flow Control Transmit Timer Value (`E1000_FCTTV`).
        FCTTV: u32 = 0x00170;
        /// Tx Configuration Word (`E1000_TXCW`), serdes.
        TXCW: u32 = 0x00178;
        /// Transmit Control (`E1000_TCTL`).
        TCTL: Tctl = 0x00400;
        /// Extended Transmit Control (`E1000_TCTL_EXT`).
        TCTL_EXT: u32 = 0x00404;
        /// Transmit Inter-Packet Gap (`E1000_TIPG`).
        TIPG: u32 = 0x00410;
        /// Adaptive Interframe Spacing Throttle (`E1000_AIT`).
        AIT: u32 = 0x00458;
        /// LED Control (`E1000_LEDCTL`).
        LEDCTL: u32 = 0x00E00;
        /// MDI Configuration, 82580+ (`E1000_MDICNFG`).
        MDICNFG: Mdicnfg = 0x00E04;
        /// PHY Power Management, 82580+ (`E1000_82580_PHY_POWER_MGMT`).
        PHPM: Phpm = 0x00E14;
        /// Packet Buffer Allocation (`E1000_PBA`).
        PBA: u32 = 0x01000;
        /// Packet Buffer Size (`E1000_PBS`).
        PBS: u32 = 0x01008;
        /// Manageability EEPROM control: PHY configuration done bits
        /// (`E1000_EEMNGCTL`).
        EEMNGCTL: Eemngctl = 0x01010;
        /// `EEMNGCTL` on I210/I211 (`E1000_EEMNGCTL_I210`).
        EEMNGCTL_I210: Eemngctl = 0x12030;
        /// EEPROM arbitration, I210 (`E1000_EEARBC_I210`).
        EEARBC_I210: u32 = 0x12024;
        /// I2C command (`E1000_I2CCMD`).
        I2CCMD: I2ccmd = 0x01028;
        /// EEPROM Write (`E1000_EEWR`).
        EEWR: Eerd = 0x0102C;
        /// Extended Interrupt Cause Set (`E1000_EICS`).
        EICS: u32 = 0x01520;
        /// Extended Interrupt Mask Set (`E1000_EIMS`).
        EIMS: u32 = 0x01524;
        /// Extended Interrupt Mask Clear (`E1000_EIMC`).
        EIMC: u32 = 0x01528;
        /// Extended Interrupt Auto Clear (`E1000_EIAC`).
        EIAC: u32 = 0x0152C;
        /// Extended Interrupt Auto Mask (`E1000_EIAM`).
        EIAM: u32 = 0x01530;
        /// Extended Interrupt Cause Read (`E1000_EICR`), read-to-clear.
        EICR: u32 = 0x01580;
        /// General Purpose Interrupt Enable (`E1000_GPIE`).
        GPIE: Gpie = 0x01514;
        /// Interrupt Vector Allocation, misc causes (`E1000_IVAR_MISC`).
        IVAR_MISC: u32 = 0x01740;
        /// Flow Control Receive Threshold Low (`E1000_FCRTL`).
        FCRTL: Fcrtl = 0x02160;
        /// Flow Control Receive Threshold High (`E1000_FCRTH`).
        FCRTH: u32 = 0x02168;
        /// Flow Control Refresh Timer Value (`E1000_FCRTV`).
        FCRTV: u32 = 0x02460;
        /// Flow Control Receive Threshold Count (`E1000_FCRTC`).
        FCRTC: u32 = 0x02170;
        /// Rx Packet Buffer Size (`E1000_RXPBS`).
        RXPBS: Rxpbs = 0x02404;
        /// Queue Drop Enable (`E1000_QDE`).
        QDE: u32 = 0x02408;
        /// DMA Coalescing control (`E1000_DMACR`).
        DMACR: u32 = 0x02508;
        /// DMA Coalescing Time to Lx (`E1000_DMCTLX`).
        DMCTLX: u32 = 0x02514;
        /// Tx Packet Buffer Size (`E1000_TXPBS`).
        TXPBS: u32 = 0x03404;
        /// Tx Data FIFO Head (`E1000_TDFH`).
        TDFH: u32 = 0x03410;
        /// Tx Data FIFO Tail (`E1000_TDFT`).
        TDFT: u32 = 0x03418;
        /// DMA Tx Switch Control (`E1000_DTXSWC`).
        DTXSWC: u32 = 0x03500;
        /// DMA Coalescing Tx threshold (`E1000_DMCTXTH`).
        DMCTXTH: u32 = 0x03550;
        /// I210 DMA Tx max packet size (`E1000_I210_DTXMXPKTSZ`).
        I210_DTXMXPKTSZ: u32 = 0x0355C;
        /// I210 Tx Qav control (`E1000_I210_TQAVCTRL`).
        I210_TQAVCTRL: u32 = 0x03570;
        /// DMA Tx Control (`E1000_DTXCTL`).
        DTXCTL: u32 = 0x03590;
        /// PCS configuration (`E1000_PCS_CFG0`).
        PCS_CFG0: u32 = 0x04200;
        /// PCS link control (`E1000_PCS_LCTL`).
        PCS_LCTL: u32 = 0x04208;
        /// PCS link status (`E1000_PCS_LSTAT`).
        PCS_LSTAT: u32 = 0x0420C;
        /// PCS autoneg advertisement (`E1000_PCS_ANADV`).
        PCS_ANADV: u32 = 0x04218;
        /// PCS link partner ability (`E1000_PCS_LPAB`).
        PCS_LPAB: u32 = 0x0421C;
        /// Rx Checksum Control (`E1000_RXCSUM`).
        RXCSUM: Rxcsum = 0x05000;
        /// Rx Long Packet Max Length (`E1000_RLPML`).
        RLPML: u32 = 0x05004;
        /// Receive Filter Control (`E1000_RFCTL`).
        RFCTL: Rfctl = 0x05008;
        /// VLAN Priority Queue Filter (`E1000_VLAPQF`).
        VLAPQF: u32 = 0x055B0;
        /// Wakeup Control (`E1000_WUC`).
        WUC: u32 = 0x05800;
        /// Wakeup Filter Control (`E1000_WUFC`).
        WUFC: u32 = 0x05808;
        /// Wakeup Status (`E1000_WUS`).
        WUS: u32 = 0x05810;
        /// Multiple Receive Queues Command (`E1000_MRQC`).
        MRQC: Mrqc = 0x05818;
        /// VT Control (`E1000_VT_CTL`).
        VT_CTL: VtCtl = 0x0581C;
        /// Management Control (`E1000_MANC`).
        MANC: Manc = 0x05820;
        /// IP Address Valid (`E1000_IPAV`).
        IPAV: u32 = 0x05838;
        /// Wakeup Packet Length (`E1000_WUPL`).
        WUPL: u32 = 0x05900;
        /// Replication Offload (`E1000_RPLOLR`).
        RPLOLR: u32 = 0x05AF0;
        /// PCIe Control (`E1000_GCR`).
        GCR: Gcr = 0x05B00;
        /// Software Semaphore (`E1000_SWSM`).
        SWSM: Swsm = 0x05B50;
        /// Firmware Semaphore (`E1000_FWSM`).
        FWSM: Fwsm = 0x05B54;
        /// Software/Firmware Synchronisation (`E1000_SW_FW_SYNC`): software
        /// ownership bits in the low half, firmware's in the high half.
        SW_FW_SYNC: u32 = 0x05B5C;
        /// DCA control (`E1000_DCA_CTRL`).
        DCA_CTRL: u32 = 0x05B74;
        /// LTR minimum value (`E1000_LTRMINV`).
        LTRMINV: u32 = 0x05BB0;
        /// LTR maximum value (`E1000_LTRMAXV`).
        LTRMAXV: u32 = 0x05BB4;
        /// PCIe miscellaneous (`E1000_PCIEMISC`).
        PCIEMISC: u32 = 0x05BB8;
        /// Time Sync Interrupt Cause (`E1000_TSICR`), read-to-clear.
        TSICR: u32 = 0x0B66C;
        /// Time Sync Rx configuration (`E1000_TSYNCRXCFG`).
        TSYNCRXCFG: u32 = 0x05F50;
        /// Thermal sensor status (`E1000_THSTAT`).
        THSTAT: u32 = 0x08110;
        /// System time low (`E1000_SYSTIML`).
        SYSTIML: u32 = 0x0B600;
        /// System time high (`E1000_SYSTIMH`).
        SYSTIMH: u32 = 0x0B604;
        /// Time increment (`E1000_TIMINCA`).
        TIMINCA: u32 = 0x0B608;
        /// Time Sync Tx control (`E1000_TSYNCTXCTL`).
        TSYNCTXCTL: u32 = 0x0B614;
        /// Time Sync Rx control (`E1000_TSYNCRXCTL`).
        TSYNCRXCTL: u32 = 0x0B620;
        /// I210 flash access (`E1000_I210_FLA`).
        I210_FLA: u32 = 0x1201C;
        /// I210 flash software control (`E1000_I210_FLSWCTL`).
        I210_FLSWCTL: u32 = 0x12048;
        /// I210 flash software data (`E1000_I210_FLSWDATA`).
        I210_FLSWDATA: u32 = 0x1204C;
        /// I210 flash software count (`E1000_I210_FLSWCNT`).
        I210_FLSWCNT: u32 = 0x12050;
        /// Mailbox VF Interrupt Cause (`E1000_MBVFICR`).
        MBVFICR: Mbvficr = 0x00C80;
        /// Mailbox VF Interrupt Mask (`E1000_MBVFIMR`).
        MBVFIMR: u32 = 0x00C84;
        /// VF Function Level Reset events (`E1000_VFLRE`).
        VFLRE: u32 = 0x00C88;
        /// VF Receive Enable (`E1000_VFRE`).
        VFRE: u32 = 0x00C8C;
        /// VF Transmit Enable (`E1000_VFTE`).
        VFTE: u32 = 0x00C90;
        // Register arrays: the `fn` accessors below index them.
        /// `E1000_MSIXBM(0..10)` (82575).
        MSIXBM: u32 = 0x01600, array(10, 4);
        /// `E1000_EITR(0..25)`.
        EITR: u32 = 0x01680, array(25, 4);
        /// `E1000_IVAR0 + 4n`, `n` in 0..8.
        IVAR: u32 = 0x01700, array(8, 4);
        /// `E1000_VMVIR(0..8)`.
        VMVIR: u32 = 0x03700, array(8, 4);
        /// `E1000_MTA`.
        MTA: u32 = 0x05200, array(128, 4);
        /// `E1000_RAL(0..16)`.
        RAL: u32 = 0x05400, array(16, 8);
        /// `E1000_RAH(0..16)`.
        RAH: Rah = 0x05404, array(16, 8);
        /// `E1000_RAL(16..32)`.
        RAL16: u32 = 0x054E0, array(16, 8);
        /// `E1000_RAH(16..32)`.
        RAH16: Rah = 0x054E4, array(16, 8);
        /// `E1000_VFTA`.
        VFTA: u32 = 0x05600, array(128, 4);
        /// `E1000_VMOLR(0..8)`.
        VMOLR: Vmolr = 0x05AD0, array(8, 4);
        /// `E1000_RETA(0..32)`.
        RETA: u32 = 0x05C00, array(32, 4);
        /// `E1000_RSSRK(0..10)`.
        RSSRK: u32 = 0x05C80, array(10, 4);
        /// `E1000_ETQF(0..8)`.
        ETQF: u32 = 0x05CB0, array(8, 4);
        /// `E1000_VLVF(0..32)`.
        VLVF: Vlvf = 0x05D00, array(32, 4);
        /// `E1000_UTA`.
        UTA: u32 = 0x0A000, array(128, 4);
        /// `E1000_INVM_DATA_REG(0..64)`.
        INVM_DATA: u32 = 0x12120, array(64, 4);
        /// `E1000_P2VMAILBOX(0..8)`.
        P2VMAILBOX: P2vMailbox = 0x00C00, array(8, 4);
        /// `E1000_VMBMEM(n)`: 16 words per VF.
        VMBMEM: u32 = 0x00800, array(128, 4);
        /// `E1000_RDBAL(0..4)`.
        RDBAL: u32 = 0x02800, array(4, 0x100);
        /// `E1000_RDBAL(4..16)`.
        RDBAL_HI: u32 = 0x0C100, array(12, 0x40);
        /// `E1000_RDBAH(0..4)`.
        RDBAH: u32 = 0x02804, array(4, 0x100);
        /// `E1000_RDBAH(4..16)`.
        RDBAH_HI: u32 = 0x0C104, array(12, 0x40);
        /// `E1000_RDLEN(0..4)`.
        RDLEN: u32 = 0x02808, array(4, 0x100);
        /// `E1000_RDLEN(4..16)`.
        RDLEN_HI: u32 = 0x0C108, array(12, 0x40);
        /// `E1000_SRRCTL(0..4)`.
        SRRCTL: Srrctl = 0x0280C, array(4, 0x100);
        /// `E1000_SRRCTL(4..16)`.
        SRRCTL_HI: Srrctl = 0x0C10C, array(12, 0x40);
        /// `E1000_RDH(0..4)`.
        RDH: u32 = 0x02810, array(4, 0x100);
        /// `E1000_RDH(4..16)`.
        RDH_HI: u32 = 0x0C110, array(12, 0x40);
        /// `E1000_RXCTL(0..4)`.
        RXCTL: u32 = 0x02814, array(4, 0x100);
        /// `E1000_RXCTL(4..16)`.
        RXCTL_HI: u32 = 0x0C114, array(12, 0x40);
        /// `E1000_RDT(0..4)`.
        RDT: u32 = 0x02818, array(4, 0x100);
        /// `E1000_RDT(4..16)`.
        RDT_HI: u32 = 0x0C118, array(12, 0x40);
        /// `E1000_RXDCTL(0..4)`.
        RXDCTL: Rxdctl = 0x02828, array(4, 0x100);
        /// `E1000_RXDCTL(4..16)`.
        RXDCTL_HI: Rxdctl = 0x0C128, array(12, 0x40);
        /// `E1000_TDBAL(0..4)`.
        TDBAL: u32 = 0x03800, array(4, 0x100);
        /// `E1000_TDBAL(4..16)`.
        TDBAL_HI: u32 = 0x0E100, array(12, 0x40);
        /// `E1000_TDBAH(0..4)`.
        TDBAH: u32 = 0x03804, array(4, 0x100);
        /// `E1000_TDBAH(4..16)`.
        TDBAH_HI: u32 = 0x0E104, array(12, 0x40);
        /// `E1000_TDLEN(0..4)`.
        TDLEN: u32 = 0x03808, array(4, 0x100);
        /// `E1000_TDLEN(4..16)`.
        TDLEN_HI: u32 = 0x0E108, array(12, 0x40);
        /// `E1000_TDH(0..4)`.
        TDH: u32 = 0x03810, array(4, 0x100);
        /// `E1000_TDH(4..16)`.
        TDH_HI: u32 = 0x0E110, array(12, 0x40);
        /// `E1000_TXCTL(0..4)`.
        TXCTL: u32 = 0x03814, array(4, 0x100);
        /// `E1000_TXCTL(4..16)`.
        TXCTL_HI: u32 = 0x0E114, array(12, 0x40);
        /// `E1000_TDT(0..4)`.
        TDT: u32 = 0x03818, array(4, 0x100);
        /// `E1000_TDT(4..16)`.
        TDT_HI: u32 = 0x0E118, array(12, 0x40);
        /// `E1000_TXDCTL(0..4)`.
        TXDCTL: Txdctl = 0x03828, array(4, 0x100);
        /// `E1000_TXDCTL(4..16)`.
        TXDCTL_HI: Txdctl = 0x0E128, array(12, 0x40);
        /// `E1000_TDWBAL(0..4)`.
        TDWBAL: u32 = 0x03838, array(4, 0x100);
        /// `E1000_TDWBAL(4..16)`.
        TDWBAL_HI: u32 = 0x0E138, array(12, 0x40);
        /// `E1000_TDWBAH(0..4)`.
        TDWBAH: u32 = 0x0383C, array(4, 0x100);
        /// `E1000_TDWBAH(4..16)`.
        TDWBAH_HI: u32 = 0x0E13C, array(12, 0x40);
        /// `E1000_RQDPC(0..16)`, clear on read.
        RQDPC: u32 = 0x0C030, array(16, 0x40);
    }
}

// ---------------------------------------------------------------------------
// General
// ---------------------------------------------------------------------------

/// MSI-X bit map, 82575 (`E1000_MSIXBM(n)`), `n` in 0..10.
#[inline]
#[must_use]
pub const fn msixbm(n: usize) -> Reg<u32> {
    Reg::new(0x01600 + n * 4)
}
/// Extended Interrupt Throttling Rate (`E1000_EITR(n)`), `n` in 0..25.
#[inline]
#[must_use]
pub const fn eitr(n: usize) -> Reg<u32> {
    Reg::new(0x01680 + n * 4)
}
/// Interrupt Vector Allocation (`E1000_IVAR0 + 4n`), `n` in 0..8.
#[inline]
#[must_use]
pub const fn ivar(n: usize) -> Reg<u32> {
    Reg::new(0x01700 + n * 4)
}
/// `E1000_IVAR_VALID`: bit 7 of each `IVAR` byte.
pub const IVAR_VALID: u8 = 0x80;
/// VM VLAN insert (`E1000_VMVIR(n)`), `n` in 0..8.
#[inline]
#[must_use]
pub const fn vmvir(n: usize) -> Reg<u32> {
    Reg::new(0x03700 + n * 4)
}
/// Multicast Table Array (`E1000_MTA + 4i`), `i` in 0..128.
#[inline]
#[must_use]
pub const fn mta(i: usize) -> Reg<u32> {
    Reg::new(0x05200 + i * 4)
}
/// `mac->mta_reg_count`.
pub const MTA_REG_COUNT: usize = 128;
/// Receive Address Low (`E1000_RAL(i)`): entries 0..16 at `0x05400 + 8i`,
/// 16..32 at `0x054E0 + 8(i-16)`.
#[inline]
#[must_use]
pub const fn ral(i: usize) -> Reg<u32> {
    if i <= 15 {
        Reg::new(0x05400 + i * 8)
    } else {
        Reg::new(0x054E0 + (i - 16) * 8)
    }
}
/// Receive Address High (`E1000_RAH(i)`).
#[inline]
#[must_use]
pub const fn rah(i: usize) -> Reg<Rah> {
    if i <= 15 {
        Reg::new(0x05404 + i * 8)
    } else {
        Reg::new(0x054E4 + (i - 16) * 8)
    }
}
/// VLAN Filter Table Array (`E1000_VFTA + 4i`), `i` in 0..128.
#[inline]
#[must_use]
pub const fn vfta(i: usize) -> Reg<u32> {
    Reg::new(0x05600 + i * 4)
}
/// `E1000_VLAN_FILTER_TBL_SIZE`.
pub const VFTA_SIZE: usize = 128;
/// VM Offload (`E1000_VMOLR(n)`), `n` in 0..8.
#[inline]
#[must_use]
pub const fn vmolr(n: usize) -> Reg<Vmolr> {
    Reg::new(0x05AD0 + n * 4)
}
/// Redirection Table (`E1000_RETA(i)`), `i` in 0..32.
#[inline]
#[must_use]
pub const fn reta(i: usize) -> Reg<u32> {
    Reg::new(0x05C00 + i * 4)
}
/// RSS Random Key (`E1000_RSSRK(i)`), `i` in 0..10.
#[inline]
#[must_use]
pub const fn rssrk(i: usize) -> Reg<u32> {
    Reg::new(0x05C80 + i * 4)
}
/// EType Queue Filter (`E1000_ETQF(n)`), `n` in 0..8.
#[inline]
#[must_use]
pub const fn etqf(n: usize) -> Reg<u32> {
    Reg::new(0x05CB0 + n * 4)
}
/// VLAN Virtual Machine Filter (`E1000_VLVF(n)`), `n` in 0..32.
#[inline]
#[must_use]
pub const fn vlvf(n: usize) -> Reg<Vlvf> {
    Reg::new(0x05D00 + n * 4)
}
/// `E1000_VLVF_ARRAY_SIZE`.
pub const VLVF_SIZE: usize = 32;
/// I350 DMA VM offload `DVMOLR(n)` (`0x0C038 + 64 * n`); only its
/// `STRVLAN`/`STRCRC`/`HIDEVLAN` bits are used.
#[inline]
#[must_use]
pub const fn dvmolr(n: usize) -> Reg<Vmolr> {
    Reg::new(0x0C038 + 64 * n)
}
/// Unicast Table Array (`E1000_UTA + 4i`), `i` in 0..128.
#[inline]
#[must_use]
pub const fn uta(i: usize) -> Reg<u32> {
    Reg::new(0x0A000 + i * 4)
}
/// `mac->uta_reg_count` on 82576+ (0 on 82575).
pub const UTA_REG_COUNT: usize = 128;
/// I210 iNVM data words (`E1000_INVM_DATA_REG(n)`), `n` in 0..64.
#[inline]
#[must_use]
pub const fn invm_data(n: usize) -> Reg<u32> {
    Reg::new(0x12120 + n * 4)
}
/// `E1000_INVM_SIZE`.
pub const INVM_SIZE: usize = 64;

// ---------------------------------------------------------------------------
// SR-IOV mailbox and VF control (host side)
// ---------------------------------------------------------------------------

/// PF-to-VF mailbox (`E1000_P2VMAILBOX(n)`), `n` in 0..8.
#[inline]
#[must_use]
pub const fn p2vmailbox(n: usize) -> Reg<P2vMailbox> {
    Reg::new(0x00C00 + n * 4)
}
/// VF mailbox memory (`E1000_VMBMEM(n)`), 16 dwords per VF.
#[inline]
#[must_use]
pub const fn vmbmem(n: usize) -> Reg<u32> {
    Reg::new(0x00800 + n * 64)
}
/// `E1000_VFMAILBOX_SIZE`: mailbox words per VF.
pub const VFMAILBOX_SIZE: usize = 16;

// ---------------------------------------------------------------------------
// Per-queue registers
// ---------------------------------------------------------------------------

/// Hardware receive/transmit queues (`IGB_MAX_RX_QUEUES` and the register
/// map's reach).
pub const MAX_QUEUES: usize = 16;

/// Linux's two-range queue layout: `(n) < 4 ? lo + n*0x100 : hi + n*0x40`.
#[inline]
#[must_use]
pub const fn queue_reg(lo: usize, hi: usize, n: usize) -> usize {
    if n < 4 { lo + n * 0x100 } else { hi + n * 0x40 }
}

/// Rx Descriptor Base Low (`E1000_RDBAL(n)`).
#[inline]
#[must_use]
pub const fn rdbal(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02800, 0x0C000, n))
}
/// Rx Descriptor Base High (`E1000_RDBAH(n)`).
#[inline]
#[must_use]
pub const fn rdbah(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02804, 0x0C004, n))
}
/// Rx Descriptor Length (`E1000_RDLEN(n)`).
#[inline]
#[must_use]
pub const fn rdlen(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02808, 0x0C008, n))
}
/// Split and Replication Receive Control (`E1000_SRRCTL(n)`).
#[inline]
#[must_use]
pub const fn srrctl(n: usize) -> Reg<Srrctl> {
    Reg::new(queue_reg(0x0280C, 0x0C00C, n))
}
/// Rx Descriptor Head (`E1000_RDH(n)`).
#[inline]
#[must_use]
pub const fn rdh(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02810, 0x0C010, n))
}
/// Rx DCA control (`E1000_DCA_RXCTRL(n)` / `E1000_RXCTL(n)`).
#[inline]
#[must_use]
pub const fn rxctl(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02814, 0x0C014, n))
}
/// Rx Descriptor Tail (`E1000_RDT(n)`).
#[inline]
#[must_use]
pub const fn rdt(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x02818, 0x0C018, n))
}
/// Rx Descriptor Control (`E1000_RXDCTL(n)`).
#[inline]
#[must_use]
pub const fn rxdctl(n: usize) -> Reg<Rxdctl> {
    Reg::new(queue_reg(0x02828, 0x0C028, n))
}
/// Rx Queue Drop Packet Count (`E1000_RQDPC(n)`), clear on read.
#[inline]
#[must_use]
pub const fn rqdpc(n: usize) -> Reg<u32> {
    Reg::new(0x0C030 + n * 0x40)
}
/// Tx Descriptor Base Low (`E1000_TDBAL(n)`).
#[inline]
#[must_use]
pub const fn tdbal(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03800, 0x0E000, n))
}
/// Tx Descriptor Base High (`E1000_TDBAH(n)`).
#[inline]
#[must_use]
pub const fn tdbah(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03804, 0x0E004, n))
}
/// Tx Descriptor Length (`E1000_TDLEN(n)`).
#[inline]
#[must_use]
pub const fn tdlen(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03808, 0x0E008, n))
}
/// Tx Descriptor Head (`E1000_TDH(n)`).
#[inline]
#[must_use]
pub const fn tdh(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03810, 0x0E010, n))
}
/// Tx DCA control (`E1000_DCA_TXCTRL(n)` / `E1000_TXCTL(n)`).
#[inline]
#[must_use]
pub const fn txctl(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03814, 0x0E014, n))
}
/// Tx Descriptor Tail (`E1000_TDT(n)`).
#[inline]
#[must_use]
pub const fn tdt(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03818, 0x0E018, n))
}
/// Tx Descriptor Control (`E1000_TXDCTL(n)`).
#[inline]
#[must_use]
pub const fn txdctl(n: usize) -> Reg<Txdctl> {
    Reg::new(queue_reg(0x03828, 0x0E028, n))
}
/// Tx Descriptor Write-Back Address Low (`E1000_TDWBAL(n)`).
#[inline]
#[must_use]
pub const fn tdwbal(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x03838, 0x0E038, n))
}
/// Tx Descriptor Write-Back Address High (`E1000_TDWBAH(n)`).
#[inline]
#[must_use]
pub const fn tdwbah(n: usize) -> Reg<u32> {
    Reg::new(queue_reg(0x0383C, 0x0E03C, n))
}

/// Statistics registers, clear on read (`igb_clear_hw_cntrs_82575()`,
/// `igb_update_stats()`). The counters every Intel MAC shares are
/// `intel-eth`'s; igb names a few of them differently and adds the
/// OS2BMC block.
pub mod stats {
    pub use intel_eth::stats::*;

    /// Interrupt Cause Rx Packet Timer Expire Count (`E1000_ICRXPTC`, the
    /// offset I225 calls `RPTHC`).
    pub const ICRXPTC: usize = 0x04104;
    /// Interrupt Cause Tx Queue Empty Count (`E1000_ICTXQEC`, the offset
    /// I225 calls `HGPTC`).
    pub const ICTXQEC: usize = 0x04118;
    /// BMC2OS packets received by host (`E1000_B2OGPRC`).
    pub const B2OGPRC: usize = 0x04158;
    /// OS2BMC packets transmitted by host (`E1000_O2BSPC`).
    pub const O2BSPC: usize = 0x0415C;
    /// BMC2OS packets sent by BMC (`E1000_B2OSPC`).
    pub const B2OSPC: usize = 0x08FE0;
    /// OS2BMC packets received by BMC (`E1000_O2BGPTC`).
    pub const O2BGPTC: usize = 0x08FE4;
}

// ---------------------------------------------------------------------------
// Bit layouts
// ---------------------------------------------------------------------------

bitfield! {
    /// Device Control (`E1000_CTRL_*`).
    pub struct Ctrl(u32) {
        /// Full duplex.
        FD: [0],
        /// Master disable: block new PCIe master requests.
        GIO_MASTER_DISABLE: [2],
        /// Link reset.
        LRST: [3],
        /// Auto speed detection enable.
        ASDE: [5],
        /// Set link up.
        SLU: [6],
        /// Invert loss-of-signal.
        ILOS: [7],
        /// Speed select (0 = 10, 1 = 100, 2 = 1000).
        SPD_SEL: [8..10],
        /// Force speed.
        FRCSPD: [11],
        /// Force duplex.
        FRCDPX: [12],
        /// SW defined pin 0 data.
        SWDPIN0: [18],
        /// SW defined pin 1 data.
        SWDPIN1: [19],
        /// Advertise D3 wake-up capability.
        ADVD3WUC: [20],
        /// PHY power management enable.
        EN_PHY_PWR_MGMT: [21],
        /// SDP0 direction.
        SDP0_DIR: [22],
        /// SDP1 direction.
        SDP1_DIR: [23],
        /// I2C interface enable.
        I2C_ENA: [25],
        /// Global reset (self-clearing).
        RST: [26],
        /// Receive flow control enable.
        RFCE: [27],
        /// Transmit flow control enable.
        TFCE: [28],
        /// Device reset, 82580+ (`E1000_CTRL_DEV_RST`).
        DEV_RST: [29],
        /// VLAN mode enable (strip tags on receive).
        VME: [30],
        /// PHY reset.
        PHY_RST: [31],
    }
}

impl Ctrl {
    /// `E1000_CTRL_SPD_10`.
    pub const SPD_10: u32 = 0;
    /// `E1000_CTRL_SPD_100`.
    pub const SPD_100: u32 = 1;
    /// `E1000_CTRL_SPD_1000`.
    pub const SPD_1000: u32 = 2;
}

bitfield! {
    /// Device Status (`E1000_STATUS_*`).
    pub struct Status(u32) {
        /// Full duplex.
        FD: [0],
        /// Link up.
        LU: [1],
        /// PCI function number (`FUNC_MASK`/`FUNC_SHIFT`).
        FUNC: [2..4],
        /// Transmission paused.
        TXOFF: [4],
        /// Speed: 0 = 10, 1 = 100, 2/3 = 1000 (`SPEED_100` bit 6,
        /// `SPEED_1000` bit 7).
        SPEED: [6..8],
        /// 2.5 Gb SKU (I354).
        SKU_2P5: [12],
        /// 2.5 Gb SKU overridden (I354).
        SKU_2P5_OVER: [13],
        /// Number of VFs enabled.
        NUM_VFS: [14..18],
        /// IOV mode active.
        IOV_MODE: [18],
        /// PCIe master enabled (clears after `GIO_MASTER_DISABLE`).
        GIO_MASTER_ENABLE: [19],
        /// Device reset in progress / set (`E1000_STAT_DEV_RST_SET`).
        DEV_RST_SET: [20],
    }
}

impl Status {
    /// `E1000_STATUS_SPEED_100` as a `SPEED` value.
    pub const SPEED_100: u32 = 1;
    /// `E1000_STATUS_SPEED_1000` as a `SPEED` value.
    pub const SPEED_1000: u32 = 2;
}

bitfield! {
    /// EEPROM/Flash Control (`E1000_EECD_*`).
    pub struct Eecd(u32) {
        /// Clock.
        SK: [0],
        /// Chip select.
        CS: [1],
        /// Data in.
        DI: [2],
        /// Data out.
        DO: [3],
        /// Request access.
        REQ: [6],
        /// Access granted.
        GNT: [7],
        /// EEPROM present.
        PRES: [8],
        /// Auto-read completed.
        AUTO_RD: [9],
        /// Address bits (0 = 8-bit, 1 = 16-bit).
        ADDR_BITS: [10],
        /// EEPROM size exponent (`SIZE_EX_MASK`/`SIZE_EX_SHIFT`).
        SIZE_EX: [11..15],
        /// Flash detected, I210 (`E1000_EECD_FLASH_DETECTED_I210`).
        FLASH_DETECTED_I210: [19],
        /// Flash update, I210 (`E1000_EECD_FLUPD_I210`).
        FLUPD_I210: [23],
        /// Flash update done, I210 (`E1000_EECD_FLUDONE_I210`).
        FLUDONE_I210: [26],
    }
}

bitfield! {
    /// Extended Device Control (`E1000_CTRL_EXT_*`).
    pub struct CtrlExt(u32) {
        /// Interrupt reporting cleared on ICR read (82575 MSI-X).
        IRCA: [0],
        /// SDP2 data.
        SDP2_DATA: [6],
        /// SDP3 data.
        SDP3_DATA: [7],
        /// SDP2 direction.
        SDP2_DIR: [10],
        /// SDP3 direction.
        SDP3_DIR: [11],
        /// EEPROM reset.
        EE_RST: [13],
        /// PF reset done (`PFRSTD`).
        PFRSTD: [14],
        /// Speed select bypass.
        SPD_BYPS: [15],
        /// SerDes low power enable.
        SDLPE: [18],
        /// PHY power down enable.
        PHYPDEN: [20],
        /// Link mode (0 = GMII/copper, 1 = 1000BASE-KX, 2 = SGMII, 3 = SerDes).
        LINK_MODE: [22..24],
        /// Extended interrupt auto-mask enable (82575).
        EIAME: [24],
        /// Extended (double) VLAN.
        EXT_VLAN: [26],
        /// Driver loaded (`DRV_LOAD`).
        DRV_LOAD: [28],
        /// MSI-X PBA clear.
        PBA_CLR: [31],
    }
}

impl CtrlExt {
    /// `E1000_CTRL_EXT_LINK_MODE_GMII`.
    pub const LINK_MODE_GMII: u32 = 0;
    /// `E1000_CTRL_EXT_LINK_MODE_1000BASE_KX`.
    pub const LINK_MODE_1000BASE_KX: u32 = 1;
    /// `E1000_CTRL_EXT_LINK_MODE_SGMII`.
    pub const LINK_MODE_SGMII: u32 = 2;
    /// `E1000_CTRL_EXT_LINK_MODE_PCIE_SERDES`.
    pub const LINK_MODE_PCIE_SERDES: u32 = 3;
}

bitfield! {
    /// I2C Command (`E1000_I2CCMD_*`): one byte or word over the SFP cage's
    /// I2C bus (`igb_read_sfp_data_byte()`, `igb_read_phy_reg_i2c()`).
    pub struct I2ccmd(u32) {
        /// Data: one byte of an SFP read, or a byte-swapped PHY word.
        DATA: [0..16],
        /// Register (byte) address (`E1000_I2CCMD_REG_ADDR_SHIFT`).
        REG_ADDR: [16..24],
        /// PHY address (`E1000_I2CCMD_PHY_ADDR_SHIFT`); for an SFP read its
        /// low bit selects the diagnostics page (`E1000_I2CCMD_SFP_DIAG_ADDR`).
        PHY_ADDR: [24..27],
        /// Read, not write (`E1000_I2CCMD_OPCODE_READ`).
        OPCODE_READ: [27],
        /// Done (`E1000_I2CCMD_READY`).
        READY: [29],
        /// The transaction failed (`E1000_I2CCMD_ERROR`).
        ERROR: [31],
    }
}

bitfield! {
    /// MDI Configuration, 82580+ (`E1000_MDICNFG_*`).
    pub struct Mdicnfg(u32) {
        /// PHY address.
        PHY: [21..26],
        /// Common MDIO interface.
        COM_MDIO: [30],
        /// External MDIO interface.
        EXT_MDIO: [31],
    }
}

bitfield! {
    /// PHY Power Management, 82580+ (`E1000_82580_PM_*`).
    pub struct Phpm(u32) {
        /// SmartSpeed enable.
        SPD: [0],
        /// D0 low power link up.
        D0_LPLU: [1],
        /// D3 low power link up.
        D3_LPLU: [2],
        /// Go link disconnect.
        GO_LINKD: [5],
    }
}

bitfield! {
    /// Firmware Semaphore (`E1000_FWSM_*`).
    pub struct Fwsm(u32) {
        /// Firmware mode (`FWSM_MODE_MASK`): non-zero means manageability
        /// firmware is active.
        MODE: [1..4],
    }
}

bitfield! {
    /// Receive Control (`E1000_RCTL_*`).
    pub struct Rctl(u32) {
        /// Software reset (I210).
        RST: [0],
        /// Receiver enable.
        EN: [1],
        /// Store bad packets.
        SBP: [2],
        /// Unicast promiscuous.
        UPE: [3],
        /// Multicast promiscuous.
        MPE: [4],
        /// Long packet enable.
        LPE: [5],
        /// Loopback mode (`LBM_MAC` = 1, `LBM_TCVR` = 3).
        LBM: [6..8],
        /// Rx descriptor minimum threshold size.
        RDMTS: [8..10],
        /// Multicast offset (`MO_SHIFT`).
        MO: [12..14],
        /// Broadcast accept.
        BAM: [15],
        /// Buffer size (`SZ_*`; igb uses `SRRCTL.BSIZEPKT` instead).
        BSIZE: [16..18],
        /// VLAN filter enable.
        VFE: [18],
        /// Canonical form indicator enable.
        CFIEN: [19],
        /// Canonical form indicator.
        CFI: [20],
        /// Discard pause frames.
        DPF: [22],
        /// Pass MAC control frames.
        PMCF: [23],
        /// Buffer size extension.
        BSEX: [25],
        /// Strip Ethernet CRC.
        SECRC: [26],
    }
}

bitfield! {
    /// Transmit Control (`E1000_TCTL_*`).
    pub struct Tctl(u32) {
        /// Transmitter enable.
        EN: [1],
        /// Pad short packets.
        PSP: [3],
        /// Collision threshold (`CT_SHIFT`).
        CT: [4..12],
        /// Collision distance (`COLD_SHIFT`).
        COLD: [12..22],
        /// Software XOFF.
        SWXOFF: [22],
        /// Retransmit on late collision.
        RTLC: [24],
    }
}

bitfield! {
    /// Transmit Descriptor Control (`E1000_TXDCTL_*`).
    pub struct Txdctl(u32) {
        /// Prefetch threshold.
        PTHRESH: [0..5],
        /// Host threshold.
        HTHRESH: [8..13],
        /// Write-back threshold.
        WTHRESH: [16..21],
        /// Queue enable (`QUEUE_ENABLE`).
        QUEUE_ENABLE: [25],
        /// Software flush.
        SWFLSH: [26],
        /// Priority (`E1000_TXDCTL_PRIORITY`).
        PRIORITY: [27],
    }
}

bitfield! {
    /// Receive Descriptor Control (`E1000_RXDCTL_*`).
    pub struct Rxdctl(u32) {
        /// Prefetch threshold.
        PTHRESH: [0..5],
        /// Host threshold.
        HTHRESH: [8..13],
        /// Write-back threshold.
        WTHRESH: [16..21],
        /// Queue enable (`QUEUE_ENABLE`).
        QUEUE_ENABLE: [25],
        /// Software flush.
        SWFLUSH: [26],
    }
}

bitfield! {
    /// Split and Replication Receive Control (`E1000_SRRCTL_*`).
    pub struct Srrctl(u32) {
        /// Packet buffer size in KiB (`BSIZEPKT_SHIFT` 10).
        BSIZEPKT: [0..7],
        /// Header buffer size in 64-byte units (`BSIZEHDRSIZE_SHIFT` 2 is
        /// the shift *into* this field from a byte count / 64... Linux
        /// writes `IGB_RX_HDR_LEN << 2`, i.e. bytes/64 at bit 8).
        BSIZEHDR: [8..14],
        /// Rx descriptor minimum threshold (82576: in 16-descriptor units).
        RDMTS: [20..25],
        /// Descriptor type (`DESCTYPE_ADV_ONEBUF` = 1,
        /// `DESCTYPE_HDR_SPLIT_ALWAYS` = 5).
        DESCTYPE: [25..28],
        /// Timestamp (82580+).
        TIMESTAMP: [30],
        /// Drop when no descriptors (`DROP_EN`).
        DROP_EN: [31],
    }
}

impl Srrctl {
    /// `E1000_SRRCTL_DESCTYPE_ADV_ONEBUF >> 25`.
    pub const DESCTYPE_ADV_ONEBUF: u32 = 1;
    /// `E1000_SRRCTL_DESCTYPE_HDR_SPLIT_ALWAYS >> 25`.
    pub const DESCTYPE_HDR_SPLIT_ALWAYS: u32 = 5;
}

bitfield! {
    /// General Purpose Interrupt Enable (`E1000_GPIE_*`).
    pub struct Gpie(u32) {
        /// Non-selective interrupt clear on read.
        NSICR: [0],
        /// MSI-X mode.
        MSIX_MODE: [4],
        /// Extended interrupt auto-mask enable.
        EIAME: [30],
        /// PBA support.
        PBA: [31],
    }
}

bitfield! {
    /// Interrupt causes (`E1000_ICR_*`/`E1000_IMS_*`/`E1000_ICS_*`).
    pub struct Icr(u32) {
        /// Transmit descriptor written back.
        TXDW: [0],
        /// Transmit queue empty.
        TXQE: [1],
        /// Link status change.
        LSC: [2],
        /// Rx sequence error.
        RXSEQ: [3],
        /// Rx descriptor minimum threshold.
        RXDMT0: [4],
        /// Receiver overrun.
        RXO: [6],
        /// Receiver timer.
        RXT0: [7],
        /// VM mailbox (`E1000_ICR_VMMB`).
        VMMB: [8],
        /// MDIO access complete.
        MDAC: [9],
        /// Time sync (`E1000_ICR_TS`).
        TS: [19],
        /// DMA out of sync (`E1000_ICR_DOUTSYNC`).
        DOUTSYNC: [28],
        /// Device reset asserted (`E1000_ICR_DRSTA`).
        DRSTA: [30],
        /// Interrupt asserted (`E1000_ICR_INT_ASSERTED`).
        INT_ASSERTED: [31],
    }
}

impl Icr {
    /// `IMS_ENABLE_MASK`: `RXT0 | TXDW | RXDMT0 | RXSEQ | LSC | DOUTSYNC`.
    pub const ENABLE_MASK: Self = Self(0)
        .with(Self::RXT0, 1)
        .with(Self::TXDW, 1)
        .with(Self::RXDMT0, 1)
        .with(Self::RXSEQ, 1)
        .with(Self::LSC, 1)
        .with(Self::DOUTSYNC, 1);
}

/// `E1000_EICR_*`: extended interrupt cause bits.
pub mod eicr {
    /// `E1000_EICR_RX_QUEUE0`.
    pub const RX_QUEUE0: u32 = 0x0000_0001;
    /// `E1000_EICR_TX_QUEUE0`.
    pub const TX_QUEUE0: u32 = 0x0000_0100;
    /// `E1000_EICR_OTHER` (82575: link and other causes).
    pub const OTHER: u32 = 0x8000_0000;
}

bitfield! {
    /// VT Control (`E1000_VT_CTL_*`).
    pub struct VtCtl(u32) {
        /// Default pool.
        DEFAULT_POOL: [7..10],
        /// Ignore MAC on default pool.
        IGNORE_MAC: [28],
        /// Disable default pool.
        DISABLE_DEF_POOL: [29],
        /// VM replication enable.
        VM_REPL_EN: [30],
    }
}

bitfield! {
    /// Management Control (`E1000_MANC_*`).
    pub struct Manc(u32) {
        /// SMBus enable.
        SMBUS_EN: [0],
        /// ASF enable.
        ASF_EN: [1],
        /// Receive TCO packets.
        RCV_TCO_EN: [17],
        /// Block PHY reset while firmware uses the PHY
        /// (`BLK_PHY_RST_ON_IDE`).
        BLK_PHY_RST_ON_IDE: [18],
        /// OS2BMC traffic enabled (`E1000_MANC_EN_BMC2OS`).
        EN_BMC2OS: [28],
    }
}

bitfield! {
    /// Rx Checksum Control (`E1000_RXCSUM_*`).
    pub struct Rxcsum(u32) {
        /// Packet checksum start.
        PCSS: [0..8],
        /// IPv4 checksum offload.
        IPOFL: [8],
        /// TCP/UDP checksum offload.
        TUOFL: [9],
        /// CRC32 (SCTP) offload.
        CRCOFL: [11],
        /// Packet checksum disable (RSS hash in its place).
        PCSD: [13],
    }
}

bitfield! {
    /// Receive Filter Control (`E1000_RFCTL_*`).
    pub struct Rfctl(u32) {
        /// Disable IPv6 extension header RSS.
        IPV6_EX_DIS: [16],
        /// Length error filter (`LEF`).
        LEF: [18],
    }
}

bitfield! {
    /// VLAN Virtual Machine Filter (`E1000_VLVF_*`).
    pub struct Vlvf(u32) {
        /// VLAN id.
        VLANID: [0..12],
        /// Pool select bitmap.
        POOLSEL: [12..20],
        /// Local VLAN.
        LVLAN: [20],
        /// Entry enable.
        VLANID_ENABLE: [31],
    }
}

bitfield! {
    /// VM Offload (`E1000_VMOLR_*`).
    pub struct Vmolr(u32) {
        /// Long packet max length.
        RLPML: [0..14],
        /// Long packet enable.
        LPE: [16],
        /// RSS enable.
        RSSE: [17],
        /// Accept untagged packets.
        AUPE: [24],
        /// Receive overflow multicast.
        ROMPE: [25],
        /// Receive overflow unicast.
        ROPE: [26],
        /// Broadcast accept.
        BAM: [27],
        /// Multicast promiscuous.
        MPME: [28],
        /// Strip VLAN.
        STRVLAN: [30],
        /// Strip CRC.
        STRCRC: [31],
    }
}

bitfield! {
    /// PCIe Control (`E1000_GCR_*`).
    pub struct Gcr(u32) {
        /// Completion timeout (`CMPL_TMOUT_MASK`; `10ms` = 1).
        CMPL_TMOUT: [12..16],
        /// Resend on completion timeout.
        CMPL_TMOUT_RESEND: [16],
        /// Capability version 2.
        CAP_VER2: [18],
    }
}

bitfield! {
    /// Rx Packet Buffer Size (`E1000_RXPBS_*`).
    pub struct Rxpbs(u32) {
        /// Size, 82576 (`SIZE_MASK_82576`, KiB) / 82580 (table index, low 4 bits).
        SIZE: [0..7],
        /// Timestamp enable.
        CFG_TS_EN: [31],
    }
}

bitfield! {
    /// Flow Control Receive Threshold Low (`E1000_FCRTL_*`).
    pub struct Fcrtl(u32) {
        /// Threshold, 16-byte granularity.
        RTL: [3..16],
        /// XON enable.
        XONE: [31],
    }
}

bitfield! {
    /// `EEMNGCTL` PHY configuration done bits (`E1000_NVM_CFG_DONE_PORT_n`).
    pub struct Eemngctl(u32) {
        /// Port 0 done.
        CFG_DONE_PORT_0: [18],
        /// Port 1 done.
        CFG_DONE_PORT_1: [19],
        /// Port 2 done.
        CFG_DONE_PORT_2: [20],
        /// Port 3 done.
        CFG_DONE_PORT_3: [21],
    }
}

bitfield! {
    /// PF-to-VF mailbox (`E1000_P2VMAILBOX_*`).
    pub struct P2vMailbox(u32) {
        /// Status: message ready for the VF.
        STS: [0],
        /// Acknowledge the VF's message.
        ACK: [1],
        /// VF owns the buffer.
        VFU: [2],
        /// PF owns the buffer.
        PFU: [3],
        /// Reset VFU.
        RVFU: [4],
    }
}

bitfield! {
    /// Mailbox VF Interrupt Cause (`E1000_MBVFICR_*`).
    pub struct Mbvficr(u32) {
        /// VF request bits (`VFREQ_MASK`).
        VFREQ: [0..8],
        /// VF acknowledge bits (`VFACK_MASK`).
        VFACK: [16..24],
    }
}

/// Values written to whole registers (`e1000_defines.h`).
pub mod val {
    /// `ETHERNET_IEEE_VLAN_TYPE`.
    pub const ETHERNET_IEEE_VLAN_TYPE: u32 = 0x8100;
    /// `FLOW_CONTROL_ADDRESS_LOW`.
    pub const FLOW_CONTROL_ADDRESS_LOW: u32 = 0x00C2_8001;
    /// `FLOW_CONTROL_ADDRESS_HIGH`.
    pub const FLOW_CONTROL_ADDRESS_HIGH: u32 = 0x0000_0100;
    /// `FLOW_CONTROL_TYPE`.
    pub const FLOW_CONTROL_TYPE: u32 = 0x8808;
    /// `E1000_COLLISION_THRESHOLD`.
    pub const COLLISION_THRESHOLD: u32 = 15;
    /// `E1000_COLLISION_DISTANCE`.
    pub const COLLISION_DISTANCE: u32 = 63;
    /// `E1000_PBA_34K`.
    pub const PBA_34K: u32 = 0x0022;
    /// `E1000_PBA_64K`.
    pub const PBA_64K: u32 = 0x0040;
    /// `MAX_JUMBO_FRAME_SIZE`.
    pub const MAX_JUMBO_FRAME_SIZE: u32 = 0x2600;
    /// `E1000_LEDCTL_MODE_LED_ON`.
    pub const LEDCTL_MODE_LED_ON: u32 = 0xE;
    /// `E1000_LEDCTL_MODE_LED_OFF`.
    pub const LEDCTL_MODE_LED_OFF: u32 = 0xF;
    /// `E1000_LEDCTL_LED0_BLINK`.
    pub const LEDCTL_LED0_BLINK: u32 = 0x80;
    /// `E1000_LEDCTL_LED0_MODE_MASK`.
    pub const LEDCTL_LED0_MODE_MASK: u32 = 0xF;
    /// `I210_RXPBSIZE_DEFAULT`.
    pub const I210_RXPBSIZE_DEFAULT: u32 = 0x0000_00A2;
    /// `I210_TXPBSIZE_DEFAULT`.
    pub const I210_TXPBSIZE_DEFAULT: u32 = 0x0400_0014;
    /// `I210_DTXMXPKTSZ_DEFAULT`.
    pub const I210_DTXMXPKTSZ_DEFAULT: u32 = 0x0000_0098;
    /// `E1000_EITR_CNT_IGNR`.
    pub const EITR_CNT_IGNR: u32 = 0x8000_0000;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn queue_registers_follow_the_linux_two_range_layout() {
        assert_eq!(rdbal(0).offset, 0x02800);
        assert_eq!(rdbal(3).offset, 0x02B00);
        assert_eq!(rdbal(4).offset, 0x0C100);
        assert_eq!(rdt(0).offset, 0x02818);
        assert_eq!(rdt(5).offset, 0x0C158);
        assert_eq!(srrctl(1).offset, 0x0290C);
        assert_eq!(rxdctl(2).offset, 0x02A28);
        assert_eq!(tdbal(0).offset, 0x03800);
        assert_eq!(tdbal(4).offset, 0x0E100);
        assert_eq!(tdt(7).offset, 0x0E1D8);
        assert_eq!(txdctl(0).offset, 0x03828);
        assert_eq!(tdwbal(15).offset, 0x0E3F8);
        assert_eq!(rqdpc(0).offset, 0x0C030);
    }

    #[test]
    fn address_tables() {
        assert_eq!(ral(0).offset, 0x05400);
        assert_eq!(rah(15).offset, 0x0547C);
        assert_eq!(ral(16).offset, 0x054E0);
        assert_eq!(rah(23).offset, 0x0551C);
        assert_eq!(mta(127).offset, 0x053FC);
        assert_eq!(vfta(127).offset, 0x057FC);
        assert_eq!(reta(31).offset, 0x05C7C);
        assert_eq!(rssrk(9).offset, 0x05CA4);
        assert_eq!(eitr(24).offset, 0x016E0);
        assert_eq!(ivar(7).offset, 0x0171C);
        assert_eq!(msixbm(9).offset, 0x01624);
        assert_eq!(p2vmailbox(7).offset, 0x00C1C);
        assert_eq!(vmbmem(1).offset, 0x00840);
        assert_eq!(invm_data(63).offset, 0x1221C);
    }

    #[test]
    fn linux_bit_values() {
        assert_eq!(Ctrl(0).with(Ctrl::RST, 1).0, 0x0400_0000);
        assert_eq!(Ctrl(0).with(Ctrl::PHY_RST, 1).0, 0x8000_0000);
        assert_eq!(Ctrl(0).with(Ctrl::GIO_MASTER_DISABLE, 1).0, 0x4);
        assert_eq!(Ctrl(0).with(Ctrl::DEV_RST, 1).0, 0x2000_0000);
        assert_eq!(Status(0).with(Status::GIO_MASTER_ENABLE, 1).0, 0x0008_0000);
        assert_eq!(Status(0).with(Status::DEV_RST_SET, 1).0, 0x0010_0000);
        assert_eq!(Status(0).with(Status::SKU_2P5, 1).0, 0x1000);
        assert_eq!(Eecd(0).with(Eecd::AUTO_RD, 1).0, 0x200);
        assert_eq!(Eecd(0).with(Eecd::FLASH_DETECTED_I210, 1).0, 0x0008_0000);
        assert_eq!(Eecd(0).with(Eecd::FLUDONE_I210, 1).0, 0x0400_0000);
        assert_eq!(Eerd(0).with(Eerd::ADDR, 0x3F).with(Eerd::START, 1).0, 0xFD);
        assert_eq!(Mdic(0).with(Mdic::OP, Mdic::OP_READ).0, 0x0800_0000);
        assert_eq!(Mdic(0).with(Mdic::OP, Mdic::OP_WRITE).0, 0x0400_0000);
        assert_eq!(Mdic(0).with(Mdic::READY, 1).0, 0x1000_0000);
        assert_eq!(Mdic(0).with(Mdic::ERROR, 1).0, 0x4000_0000);
        assert_eq!(Mdic(0).with(Mdic::PHY, 1).0, 0x0020_0000);
        assert_eq!(Rctl(0).with(Rctl::SECRC, 1).0, 0x0400_0000);
        assert_eq!(Rctl(0).with(Rctl::LBM, 1).0, 0x40);
        assert_eq!(Tctl(0).with(Tctl::COLD, 63).0, 0x0003_F000);
        assert_eq!(Txdctl(0).with(Txdctl::QUEUE_ENABLE, 1).0, 0x0200_0000);
        assert_eq!(Rxdctl(0).with(Rxdctl::QUEUE_ENABLE, 1).0, 0x0200_0000);
        assert_eq!(
            Srrctl(0)
                .with(Srrctl::DESCTYPE, Srrctl::DESCTYPE_ADV_ONEBUF)
                .0,
            0x0200_0000
        );
        assert_eq!(
            Srrctl(0)
                .with(Srrctl::DESCTYPE, Srrctl::DESCTYPE_HDR_SPLIT_ALWAYS)
                .0,
            0x0A00_0000
        );
        assert_eq!(Srrctl(0).with(Srrctl::DROP_EN, 1).0, 0x8000_0000);
        assert_eq!(Srrctl(0).with(Srrctl::TIMESTAMP, 1).0, 0x4000_0000);
        assert_eq!(Gpie(0).with(Gpie::MSIX_MODE, 1).0, 0x10);
        assert_eq!(Gpie(0).with(Gpie::EIAME, 1).0, 0x4000_0000);
        assert_eq!(Icr(0).with(Icr::LSC, 1).0, 4);
        assert_eq!(Icr(0).with(Icr::DRSTA, 1).0, 0x4000_0000);
        assert_eq!(Icr(0).with(Icr::DOUTSYNC, 1).0, 0x1000_0000);
        assert_eq!(Icr(0).with(Icr::VMMB, 1).0, 0x100);
        assert_eq!(Icr::ENABLE_MASK.0, 0x1000_009D);
        assert_eq!(Mrqc(0).with(Mrqc::RSS_FIELD_IPV6_TCP_EX, 1).0, 0x0004_0000);
        assert_eq!(Mrqc(0).with(Mrqc::RSS_FIELD_IPV6_UDP, 1).0, 0x0080_0000);
        assert_eq!(Rxcsum(0).with(Rxcsum::PCSD, 1).0, 0x2000);
        assert_eq!(Rxcsum(0).with(Rxcsum::CRCOFL, 1).0, 0x800);
        assert_eq!(Rah(0).with(Rah::POOL, 1).0, 0x0004_0000);
        assert_eq!(Rah(0).with(Rah::AV, 1).0, 0x8000_0000);
        assert_eq!(Vlvf(0).with(Vlvf::POOLSEL, 0xFF).0, 0x000F_F000);
        assert_eq!(Vmolr(0).with(Vmolr::STRVLAN, 1).0, 0x4000_0000);
        assert_eq!(Vmolr(0).with(Vmolr::AUPE, 1).0, 0x0100_0000);
        assert_eq!(Gcr(0).with(Gcr::CMPL_TMOUT, 1).0, 0x1000);
        assert_eq!(Gcr(0).with(Gcr::CAP_VER2, 1).0, 0x0004_0000);
        assert_eq!(Manc(0).with(Manc::BLK_PHY_RST_ON_IDE, 1).0, 0x0004_0000);
        assert_eq!(
            Eemngctl(0).with(Eemngctl::CFG_DONE_PORT_0, 1).0,
            0x0004_0000
        );
        assert_eq!(Phpm(0).with(Phpm::GO_LINKD, 1).0, 0x20);
        assert_eq!(Fcrtl(0).with(Fcrtl::XONE, 1).0, 0x8000_0000);
        assert_eq!(CtrlExt(0).with(CtrlExt::PBA_CLR, 1).0, 0x8000_0000);
        assert_eq!(CtrlExt(0).with(CtrlExt::EIAME, 1).0, 0x0100_0000);
        assert_eq!(CtrlExt(0).with(CtrlExt::DRV_LOAD, 1).0, 0x1000_0000);
        assert_eq!(
            CtrlExt(0)
                .with(CtrlExt::LINK_MODE, CtrlExt::LINK_MODE_PCIE_SERDES)
                .0,
            0x00C0_0000
        );
        assert_eq!(P2vMailbox(0).with(P2vMailbox::RVFU, 1).0, 0x10);
        assert_eq!(Mbvficr(0).with(Mbvficr::VFACK, 1).0, 0x0001_0000);
    }
}
