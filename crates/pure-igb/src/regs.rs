//! Register map of the igb MAC family (Linux `e1000_regs.h`,
//! `e1000_defines.h`, `e1000_82575.h`, `e1000_i210.h`; Intel 82576EB and
//! I350/I210 datasheets §8).
//!
//! Offsets are bytes from the start of BAR0. Names match the Linux
//! `E1000_*` defines with the prefix dropped, so `E1000_CTRL_RST` is
//! [`Ctrl::RST`] and `E1000_TDT(n)` is [`tdt`]`(n)`. Per-queue registers
//! follow Linux's two-range layout: queues 0..3 at `0x02800/0x03800 +
//! n*0x100`, queues 4..15 at `0x0C000/0x0E000 + n*0x40`.

use pure_hw::{Reg, bitfield};

// ---------------------------------------------------------------------------
// General
// ---------------------------------------------------------------------------

/// Device Control (`E1000_CTRL`).
pub const CTRL: Reg<Ctrl> = Reg::new(0x00000);
/// Device Status (`E1000_STATUS`). `DEV_RST_SET` is cleared by writing it.
pub const STATUS: Reg<Status> = Reg::new(0x00008);
/// EEPROM/Flash Control (`E1000_EECD`).
pub const EECD: Reg<Eecd> = Reg::new(0x00010);
/// EEPROM Read (`E1000_EERD`).
pub const EERD: Reg<Eerd> = Reg::new(0x00014);
/// Extended Device Control (`E1000_CTRL_EXT`).
pub const CTRL_EXT: Reg<CtrlExt> = Reg::new(0x00018);
/// Flash Access (`E1000_FLA`).
pub const FLA: Reg<u32> = Reg::new(0x0001C);
/// MDI Control (`E1000_MDIC`).
pub const MDIC: Reg<Mdic> = Reg::new(0x00020);
/// SerDes Control (`E1000_SCTL`).
pub const SCTL: Reg<u32> = Reg::new(0x00024);
/// Flow Control Address Low (`E1000_FCAL`).
pub const FCAL: Reg<u32> = Reg::new(0x00028);
/// Flow Control Address High (`E1000_FCAH`).
pub const FCAH: Reg<u32> = Reg::new(0x0002C);
/// Flow Control Type (`E1000_FCT`).
pub const FCT: Reg<u32> = Reg::new(0x00030);
/// Copper/Fiber switch control (`E1000_CONNSW`).
pub const CONNSW: Reg<u32> = Reg::new(0x00034);
/// VLAN Ether Type (`E1000_VET`).
pub const VET: Reg<u32> = Reg::new(0x00038);
/// Interrupt Cause Read (`E1000_ICR`), read-to-clear.
pub const ICR: Reg<Icr> = Reg::new(0x000C0);
/// Interrupt Throttling Rate, legacy (`E1000_ITR`).
pub const ITR: Reg<u32> = Reg::new(0x000C4);
/// Interrupt Cause Set (`E1000_ICS`), write-only.
pub const ICS: Reg<Icr> = Reg::new(0x000C8);
/// Interrupt Mask Set/Read (`E1000_IMS`).
pub const IMS: Reg<Icr> = Reg::new(0x000D0);
/// Interrupt Mask Clear (`E1000_IMC`), write-only.
pub const IMC: Reg<Icr> = Reg::new(0x000D8);
/// Interrupt Acknowledge Auto Mask (`E1000_IAM`).
pub const IAM: Reg<Icr> = Reg::new(0x000E0);
/// Receive Control (`E1000_RCTL`).
pub const RCTL: Reg<Rctl> = Reg::new(0x00100);
/// Flow Control Transmit Timer Value (`E1000_FCTTV`).
pub const FCTTV: Reg<u32> = Reg::new(0x00170);
/// Tx Configuration Word (`E1000_TXCW`), serdes.
pub const TXCW: Reg<u32> = Reg::new(0x00178);
/// Transmit Control (`E1000_TCTL`).
pub const TCTL: Reg<Tctl> = Reg::new(0x00400);
/// Extended Transmit Control (`E1000_TCTL_EXT`).
pub const TCTL_EXT: Reg<u32> = Reg::new(0x00404);
/// Transmit Inter-Packet Gap (`E1000_TIPG`).
pub const TIPG: Reg<u32> = Reg::new(0x00410);
/// Adaptive Interframe Spacing Throttle (`E1000_AIT`).
pub const AIT: Reg<u32> = Reg::new(0x00458);
/// LED Control (`E1000_LEDCTL`).
pub const LEDCTL: Reg<u32> = Reg::new(0x00E00);
/// MDI Configuration, 82580+ (`E1000_MDICNFG`).
pub const MDICNFG: Reg<Mdicnfg> = Reg::new(0x00E04);
/// PHY Power Management, 82580+ (`E1000_82580_PHY_POWER_MGMT`).
pub const PHPM: Reg<Phpm> = Reg::new(0x00E14);
/// Packet Buffer Allocation (`E1000_PBA`).
pub const PBA: Reg<u32> = Reg::new(0x01000);
/// Packet Buffer Size (`E1000_PBS`).
pub const PBS: Reg<u32> = Reg::new(0x01008);
/// Manageability EEPROM control: PHY configuration done bits
/// (`E1000_EEMNGCTL`).
pub const EEMNGCTL: Reg<Eemngctl> = Reg::new(0x01010);
/// `EEMNGCTL` on I210/I211 (`E1000_EEMNGCTL_I210`).
pub const EEMNGCTL_I210: Reg<Eemngctl> = Reg::new(0x12030);
/// EEPROM arbitration, I210 (`E1000_EEARBC_I210`).
pub const EEARBC_I210: Reg<u32> = Reg::new(0x12024);
/// I2C command (`E1000_I2CCMD`).
pub const I2CCMD: Reg<u32> = Reg::new(0x01028);
/// EEPROM Write (`E1000_EEWR`).
pub const EEWR: Reg<Eerd> = Reg::new(0x0102C);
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
/// Extended Interrupt Cause Set (`E1000_EICS`).
pub const EICS: Reg<u32> = Reg::new(0x01520);
/// Extended Interrupt Mask Set (`E1000_EIMS`).
pub const EIMS: Reg<u32> = Reg::new(0x01524);
/// Extended Interrupt Mask Clear (`E1000_EIMC`).
pub const EIMC: Reg<u32> = Reg::new(0x01528);
/// Extended Interrupt Auto Clear (`E1000_EIAC`).
pub const EIAC: Reg<u32> = Reg::new(0x0152C);
/// Extended Interrupt Auto Mask (`E1000_EIAM`).
pub const EIAM: Reg<u32> = Reg::new(0x01530);
/// Extended Interrupt Cause Read (`E1000_EICR`), read-to-clear.
pub const EICR: Reg<u32> = Reg::new(0x01580);
/// General Purpose Interrupt Enable (`E1000_GPIE`).
pub const GPIE: Reg<Gpie> = Reg::new(0x01514);
/// Interrupt Vector Allocation (`E1000_IVAR0 + 4n`), `n` in 0..8.
#[inline]
#[must_use]
pub const fn ivar(n: usize) -> Reg<u32> {
    Reg::new(0x01700 + n * 4)
}
/// Interrupt Vector Allocation, misc causes (`E1000_IVAR_MISC`).
pub const IVAR_MISC: Reg<u32> = Reg::new(0x01740);
/// `E1000_IVAR_VALID`: bit 7 of each `IVAR` byte.
pub const IVAR_VALID: u8 = 0x80;
/// Flow Control Receive Threshold Low (`E1000_FCRTL`).
pub const FCRTL: Reg<Fcrtl> = Reg::new(0x02160);
/// Flow Control Receive Threshold High (`E1000_FCRTH`).
pub const FCRTH: Reg<u32> = Reg::new(0x02168);
/// Flow Control Refresh Timer Value (`E1000_FCRTV`).
pub const FCRTV: Reg<u32> = Reg::new(0x02460);
/// Flow Control Receive Threshold Count (`E1000_FCRTC`).
pub const FCRTC: Reg<u32> = Reg::new(0x02170);
/// Rx Packet Buffer Size (`E1000_RXPBS`).
pub const RXPBS: Reg<Rxpbs> = Reg::new(0x02404);
/// Queue Drop Enable (`E1000_QDE`).
pub const QDE: Reg<u32> = Reg::new(0x02408);
/// DMA Coalescing control (`E1000_DMACR`).
pub const DMACR: Reg<u32> = Reg::new(0x02508);
/// DMA Coalescing Time to Lx (`E1000_DMCTLX`).
pub const DMCTLX: Reg<u32> = Reg::new(0x02514);
/// Tx Packet Buffer Size (`E1000_TXPBS`).
pub const TXPBS: Reg<u32> = Reg::new(0x03404);
/// Tx Data FIFO Head (`E1000_TDFH`).
pub const TDFH: Reg<u32> = Reg::new(0x03410);
/// Tx Data FIFO Tail (`E1000_TDFT`).
pub const TDFT: Reg<u32> = Reg::new(0x03418);
/// DMA Tx Switch Control (`E1000_DTXSWC`).
pub const DTXSWC: Reg<u32> = Reg::new(0x03500);
/// DMA Coalescing Tx threshold (`E1000_DMCTXTH`).
pub const DMCTXTH: Reg<u32> = Reg::new(0x03550);
/// I210 DMA Tx max packet size (`E1000_I210_DTXMXPKTSZ`).
pub const I210_DTXMXPKTSZ: Reg<u32> = Reg::new(0x0355C);
/// I210 Tx Qav control (`E1000_I210_TQAVCTRL`).
pub const I210_TQAVCTRL: Reg<u32> = Reg::new(0x03570);
/// DMA Tx Control (`E1000_DTXCTL`).
pub const DTXCTL: Reg<u32> = Reg::new(0x03590);
/// VM VLAN insert (`E1000_VMVIR(n)`), `n` in 0..8.
#[inline]
#[must_use]
pub const fn vmvir(n: usize) -> Reg<u32> {
    Reg::new(0x03700 + n * 4)
}
/// PCS configuration (`E1000_PCS_CFG0`).
pub const PCS_CFG0: Reg<u32> = Reg::new(0x04200);
/// PCS link control (`E1000_PCS_LCTL`).
pub const PCS_LCTL: Reg<u32> = Reg::new(0x04208);
/// PCS link status (`E1000_PCS_LSTAT`).
pub const PCS_LSTAT: Reg<u32> = Reg::new(0x0420C);
/// PCS autoneg advertisement (`E1000_PCS_ANADV`).
pub const PCS_ANADV: Reg<u32> = Reg::new(0x04218);
/// PCS link partner ability (`E1000_PCS_LPAB`).
pub const PCS_LPAB: Reg<u32> = Reg::new(0x0421C);
/// Rx Checksum Control (`E1000_RXCSUM`).
pub const RXCSUM: Reg<Rxcsum> = Reg::new(0x05000);
/// Rx Long Packet Max Length (`E1000_RLPML`).
pub const RLPML: Reg<u32> = Reg::new(0x05004);
/// Receive Filter Control (`E1000_RFCTL`).
pub const RFCTL: Reg<Rfctl> = Reg::new(0x05008);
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
/// VLAN Priority Queue Filter (`E1000_VLAPQF`).
pub const VLAPQF: Reg<u32> = Reg::new(0x055B0);
/// VLAN Filter Table Array (`E1000_VFTA + 4i`), `i` in 0..128.
#[inline]
#[must_use]
pub const fn vfta(i: usize) -> Reg<u32> {
    Reg::new(0x05600 + i * 4)
}
/// `E1000_VLAN_FILTER_TBL_SIZE`.
pub const VFTA_SIZE: usize = 128;
/// Wakeup Control (`E1000_WUC`).
pub const WUC: Reg<u32> = Reg::new(0x05800);
/// Wakeup Filter Control (`E1000_WUFC`).
pub const WUFC: Reg<u32> = Reg::new(0x05808);
/// Wakeup Status (`E1000_WUS`).
pub const WUS: Reg<u32> = Reg::new(0x05810);
/// Multiple Receive Queues Command (`E1000_MRQC`).
pub const MRQC: Reg<Mrqc> = Reg::new(0x05818);
/// VT Control (`E1000_VT_CTL`).
pub const VT_CTL: Reg<VtCtl> = Reg::new(0x0581C);
/// Management Control (`E1000_MANC`).
pub const MANC: Reg<Manc> = Reg::new(0x05820);
/// IP Address Valid (`E1000_IPAV`).
pub const IPAV: Reg<u32> = Reg::new(0x05838);
/// Wakeup Packet Length (`E1000_WUPL`).
pub const WUPL: Reg<u32> = Reg::new(0x05900);
/// VM Offload (`E1000_VMOLR(n)`), `n` in 0..8.
#[inline]
#[must_use]
pub const fn vmolr(n: usize) -> Reg<Vmolr> {
    Reg::new(0x05AD0 + n * 4)
}
/// Replication Offload (`E1000_RPLOLR`).
pub const RPLOLR: Reg<u32> = Reg::new(0x05AF0);
/// PCIe Control (`E1000_GCR`).
pub const GCR: Reg<Gcr> = Reg::new(0x05B00);
/// Software Semaphore (`E1000_SWSM`).
pub const SWSM: Reg<Swsm> = Reg::new(0x05B50);
/// Firmware Semaphore (`E1000_FWSM`).
pub const FWSM: Reg<Fwsm> = Reg::new(0x05B54);
/// Software/Firmware Synchronisation (`E1000_SW_FW_SYNC`): software
/// ownership bits in the low half, firmware's in the high half.
pub const SW_FW_SYNC: Reg<u32> = Reg::new(0x05B5C);
/// DCA control (`E1000_DCA_CTRL`).
pub const DCA_CTRL: Reg<u32> = Reg::new(0x05B74);
/// LTR minimum value (`E1000_LTRMINV`).
pub const LTRMINV: Reg<u32> = Reg::new(0x05BB0);
/// LTR maximum value (`E1000_LTRMAXV`).
pub const LTRMAXV: Reg<u32> = Reg::new(0x05BB4);
/// PCIe miscellaneous (`E1000_PCIEMISC`).
pub const PCIEMISC: Reg<u32> = Reg::new(0x05BB8);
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
/// Time Sync Interrupt Cause (`E1000_TSICR`), read-to-clear.
pub const TSICR: Reg<u32> = Reg::new(0x0B66C);
/// I350 DMA VM offload `DVMOLR(n)` (`0x0C038 + 64 * n`); only its
/// `STRVLAN`/`STRCRC`/`HIDEVLAN` bits are used.
#[inline]
#[must_use]
pub const fn dvmolr(n: usize) -> Reg<Vmolr> {
    Reg::new(0x0C038 + 64 * n)
}
/// Time Sync Rx configuration (`E1000_TSYNCRXCFG`).
pub const TSYNCRXCFG: Reg<u32> = Reg::new(0x05F50);
/// Unicast Table Array (`E1000_UTA + 4i`), `i` in 0..128.
#[inline]
#[must_use]
pub const fn uta(i: usize) -> Reg<u32> {
    Reg::new(0x0A000 + i * 4)
}
/// `mac->uta_reg_count` on 82576+ (0 on 82575).
pub const UTA_REG_COUNT: usize = 128;
/// Thermal sensor status (`E1000_THSTAT`).
pub const THSTAT: Reg<u32> = Reg::new(0x08110);
/// System time low (`E1000_SYSTIML`).
pub const SYSTIML: Reg<u32> = Reg::new(0x0B600);
/// System time high (`E1000_SYSTIMH`).
pub const SYSTIMH: Reg<u32> = Reg::new(0x0B604);
/// Time increment (`E1000_TIMINCA`).
pub const TIMINCA: Reg<u32> = Reg::new(0x0B608);
/// Time Sync Tx control (`E1000_TSYNCTXCTL`).
pub const TSYNCTXCTL: Reg<u32> = Reg::new(0x0B614);
/// Time Sync Rx control (`E1000_TSYNCRXCTL`).
pub const TSYNCRXCTL: Reg<u32> = Reg::new(0x0B620);
/// I210 flash access (`E1000_I210_FLA`).
pub const I210_FLA: Reg<u32> = Reg::new(0x1201C);
/// I210 flash software control (`E1000_I210_FLSWCTL`).
pub const I210_FLSWCTL: Reg<u32> = Reg::new(0x12048);
/// I210 flash software data (`E1000_I210_FLSWDATA`).
pub const I210_FLSWDATA: Reg<u32> = Reg::new(0x1204C);
/// I210 flash software count (`E1000_I210_FLSWCNT`).
pub const I210_FLSWCNT: Reg<u32> = Reg::new(0x12050);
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

/// Mailbox VF Interrupt Cause (`E1000_MBVFICR`).
pub const MBVFICR: Reg<Mbvficr> = Reg::new(0x00C80);
/// Mailbox VF Interrupt Mask (`E1000_MBVFIMR`).
pub const MBVFIMR: Reg<u32> = Reg::new(0x00C84);
/// VF Function Level Reset events (`E1000_VFLRE`).
pub const VFLRE: Reg<u32> = Reg::new(0x00C88);
/// VF Receive Enable (`E1000_VFRE`).
pub const VFRE: Reg<u32> = Reg::new(0x00C8C);
/// VF Transmit Enable (`E1000_VFTE`).
pub const VFTE: Reg<u32> = Reg::new(0x00C90);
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

/// Statistics registers, clear on read (`igb_clear_hw_cntrs_82575()`).
pub mod stats {
    /// CRC Error Count.
    pub const CRCERRS: usize = 0x04000;
    /// Alignment Error Count.
    pub const ALGNERRC: usize = 0x04004;
    /// Symbol Error Count.
    pub const SYMERRS: usize = 0x04008;
    /// Rx Error Count.
    pub const RXERRC: usize = 0x0400C;
    /// Missed Packet Count.
    pub const MPC: usize = 0x04010;
    /// Single Collision Count.
    pub const SCC: usize = 0x04014;
    /// Excessive Collision Count.
    pub const ECOL: usize = 0x04018;
    /// Multiple Collision Count.
    pub const MCC: usize = 0x0401C;
    /// Late Collision Count.
    pub const LATECOL: usize = 0x04020;
    /// Collision Count.
    pub const COLC: usize = 0x04028;
    /// Defer Count.
    pub const DC: usize = 0x04030;
    /// Tx with No CRS.
    pub const TNCRS: usize = 0x04034;
    /// Sequence Error Count.
    pub const SEC: usize = 0x04038;
    /// Carrier Extension Error Count.
    pub const CEXTERR: usize = 0x0403C;
    /// Receive Length Error Count.
    pub const RLEC: usize = 0x04040;
    /// XON Rx Count.
    pub const XONRXC: usize = 0x04048;
    /// XON Tx Count.
    pub const XONTXC: usize = 0x0404C;
    /// XOFF Rx Count.
    pub const XOFFRXC: usize = 0x04050;
    /// XOFF Tx Count.
    pub const XOFFTXC: usize = 0x04054;
    /// Flow Control Rx Unsupported Count.
    pub const FCRUC: usize = 0x04058;
    /// Packets Rx (64 bytes).
    pub const PRC64: usize = 0x0405C;
    /// Packets Rx (65-127 bytes).
    pub const PRC127: usize = 0x04060;
    /// Packets Rx (128-255 bytes).
    pub const PRC255: usize = 0x04064;
    /// Packets Rx (256-511 bytes).
    pub const PRC511: usize = 0x04068;
    /// Packets Rx (512-1023 bytes).
    pub const PRC1023: usize = 0x0406C;
    /// Packets Rx (1024-1522 bytes).
    pub const PRC1522: usize = 0x04070;
    /// Good Packets Rx Count.
    pub const GPRC: usize = 0x04074;
    /// Broadcast Packets Rx Count.
    pub const BPRC: usize = 0x04078;
    /// Multicast Packets Rx Count.
    pub const MPRC: usize = 0x0407C;
    /// Good Packets Tx Count.
    pub const GPTC: usize = 0x04080;
    /// Good Octets Rx Count Low.
    pub const GORCL: usize = 0x04088;
    /// Good Octets Rx Count High.
    pub const GORCH: usize = 0x0408C;
    /// Good Octets Tx Count Low.
    pub const GOTCL: usize = 0x04090;
    /// Good Octets Tx Count High.
    pub const GOTCH: usize = 0x04094;
    /// Rx No Buffers Count.
    pub const RNBC: usize = 0x040A0;
    /// Rx Undersize Count.
    pub const RUC: usize = 0x040A4;
    /// Rx Fragment Count.
    pub const RFC: usize = 0x040A8;
    /// Rx Oversize Count.
    pub const ROC: usize = 0x040AC;
    /// Rx Jabber Count.
    pub const RJC: usize = 0x040B0;
    /// Management Packets Rx Count.
    pub const MGTPRC: usize = 0x040B4;
    /// Management Packets Dropped Count.
    pub const MGTPDC: usize = 0x040B8;
    /// Management Packets Tx Count.
    pub const MGTPTC: usize = 0x040BC;
    /// Total Octets Rx Low.
    pub const TORL: usize = 0x040C0;
    /// Total Octets Rx High.
    pub const TORH: usize = 0x040C4;
    /// Total Octets Tx Low.
    pub const TOTL: usize = 0x040C8;
    /// Total Octets Tx High.
    pub const TOTH: usize = 0x040CC;
    /// Total Packets Rx.
    pub const TPR: usize = 0x040D0;
    /// Total Packets Tx.
    pub const TPT: usize = 0x040D4;
    /// Packets Tx (64 bytes).
    pub const PTC64: usize = 0x040D8;
    /// Packets Tx (65-127 bytes).
    pub const PTC127: usize = 0x040DC;
    /// Packets Tx (128-255 bytes).
    pub const PTC255: usize = 0x040E0;
    /// Packets Tx (256-511 bytes).
    pub const PTC511: usize = 0x040E4;
    /// Packets Tx (512-1023 bytes).
    pub const PTC1023: usize = 0x040E8;
    /// Packets Tx (1024-1522 bytes).
    pub const PTC1522: usize = 0x040EC;
    /// Multicast Packets Tx Count.
    pub const MPTC: usize = 0x040F0;
    /// Broadcast Packets Tx Count.
    pub const BPTC: usize = 0x040F4;
    /// TCP Segmentation Context Tx.
    pub const TSCTC: usize = 0x040F8;
    /// TCP Segmentation Context Tx Fail.
    pub const TSCTFC: usize = 0x040FC;
    /// Interrupt Assertion Count.
    pub const IAC: usize = 0x04100;
    /// Rx Packets to Host (`E1000_RPTHC`).
    pub const RPTHC: usize = 0x04104;
    /// Interrupt Cause Rx Absolute Timer Expire Count.
    pub const ICRXATC: usize = 0x04108;
    /// Interrupt Cause Tx Packet Timer Expire Count.
    pub const ICTXPTC: usize = 0x0410C;
    /// Interrupt Cause Tx Absolute Timer Expire Count.
    pub const ICTXATC: usize = 0x04110;
    /// Host Good Packets Tx (`E1000_HGPTC`).
    pub const HGPTC: usize = 0x04118;
    /// Interrupt Cause Tx Queue Min Threshold Count.
    pub const ICTXQMTC: usize = 0x0411C;
    /// Interrupt Cause Rx Desc Min Threshold Count.
    pub const ICRXDMTC: usize = 0x04120;
    /// Interrupt Cause Receiver Overrun Count.
    pub const ICRXOC: usize = 0x04124;
    /// Host Good Octets Rx Low.
    pub const HGORCL: usize = 0x04128;
    /// Host Good Octets Rx High.
    pub const HGORCH: usize = 0x0412C;
    /// Host Good Octets Tx Low.
    pub const HGOTCL: usize = 0x04130;
    /// Host Good Octets Tx High.
    pub const HGOTCH: usize = 0x04134;
    /// Length Errors.
    pub const LENERRS: usize = 0x04138;
    /// Switch Circuit breaker... SerDes/SGMII Code Violation Packet Count
    /// (`E1000_SCVPC`), not to be read on copper.
    pub const SCVPC: usize = 0x04228;
    /// The whole clear-on-read range the model treats as counters.
    pub const RANGE: core::ops::RangeInclusive<usize> = CRCERRS..=LENERRS;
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
    /// EEPROM Read / Write (`E1000_NVM_RW_REG_*`).
    pub struct Eerd(u32) {
        /// Start the access.
        START: [0],
        /// Access done.
        DONE: [1],
        /// Word address (`E1000_NVM_RW_ADDR_SHIFT`).
        ADDR: [2..16],
        /// Data (`E1000_NVM_RW_REG_DATA`).
        DATA: [16..32],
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
    /// MDI Control (`E1000_MDIC_*`).
    pub struct Mdic(u32) {
        /// Data.
        DATA: [0..16],
        /// PHY register.
        REG: [16..21],
        /// PHY address.
        PHY: [21..26],
        /// Opcode: 1 write, 2 read.
        OP: [26..28],
        /// Ready.
        READY: [28],
        /// Interrupt on completion.
        INT_EN: [29],
        /// Error.
        ERROR: [30],
        /// Destination (I210: 1 = internal PHY).
        DEST: [31],
    }
}

impl Mdic {
    /// `E1000_MDIC_OP_WRITE >> 26`.
    pub const OP_WRITE: u32 = 1;
    /// `E1000_MDIC_OP_READ >> 26`.
    pub const OP_READ: u32 = 2;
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
    /// Software Semaphore (`E1000_SWSM_*`).
    pub struct Swsm(u32) {
        /// Software/software (inter-port) semaphore.
        SMBI: [0],
        /// Software/firmware semaphore.
        SWESMBI: [1],
        /// Wake MNG clock.
        WMNG: [2],
        /// Driver loaded.
        DRV_LOAD: [3],
    }
}

/// Software ownership bits of `SW_FW_SYNC` (`E1000_SWFW_*_SM`); firmware's
/// are the same bits shifted left 16.
pub mod swfw {
    /// EEPROM (`E1000_SWFW_EEP_SM`).
    pub const EEP_SM: u16 = 0x01;
    /// PHY 0 (`E1000_SWFW_PHY0_SM`).
    pub const PHY0_SM: u16 = 0x02;
    /// PHY 1 (`E1000_SWFW_PHY1_SM`).
    pub const PHY1_SM: u16 = 0x04;
    /// PHY 2 (`E1000_SWFW_PHY2_SM`).
    pub const PHY2_SM: u16 = 0x20;
    /// PHY 3 (`E1000_SWFW_PHY3_SM`).
    pub const PHY3_SM: u16 = 0x40;
    /// BH software mailbox bit (`E1000_SW_SYNCH_MB`), 82580 device reset.
    pub const SYNCH_MB: u16 = 0x0100;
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
    /// Multiple Receive Queues Command (`E1000_MRQC_*`).
    pub struct Mrqc(u32) {
        /// Mode: 0 off, 2 RSS (`ENABLE_RSS_MQ`), 3 VMDq, 5 VMDq+RSS.
        ENABLE: [0..3],
        /// Default queue (`DEF_QUEUE`).
        DEF_QUEUE: [3..6],
        /// Hash IPv4 TCP.
        RSS_FIELD_IPV4_TCP: [16],
        /// Hash IPv4.
        RSS_FIELD_IPV4: [17],
        /// Hash IPv6 TCP with extensions.
        RSS_FIELD_IPV6_TCP_EX: [18],
        /// Hash IPv6.
        RSS_FIELD_IPV6: [20],
        /// Hash IPv6 TCP.
        RSS_FIELD_IPV6_TCP: [21],
        /// Hash IPv4 UDP.
        RSS_FIELD_IPV4_UDP: [22],
        /// Hash IPv6 UDP.
        RSS_FIELD_IPV6_UDP: [23],
        /// Hash IPv6 UDP with extensions.
        RSS_FIELD_IPV6_UDP_EX: [24],
    }
}

impl Mrqc {
    /// `E1000_MRQC_ENABLE_RSS_MQ`.
    pub const ENABLE_RSS_MQ: u32 = 2;
    /// `E1000_MRQC_ENABLE_VMDQ`.
    pub const ENABLE_VMDQ: u32 = 3;
    /// `E1000_MRQC_ENABLE_VMDQ_RSS_MQ`.
    pub const ENABLE_VMDQ_RSS_MQ: u32 = 5;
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
    /// Receive Address High (`E1000_RAH_*`).
    pub struct Rah(u32) {
        /// Address bytes 4..6.
        RAH: [0..16],
        /// Address select (1 = source address, `ASEL_SRC_ADDR`).
        ASEL: [16..18],
        /// Pool select bitmap (`POOL_MASK`, `POOL_1` = bit 18).
        POOL: [18..26],
        /// Queue select enable.
        QSEL_ENABLE: [28],
        /// Address valid.
        AV: [31],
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
