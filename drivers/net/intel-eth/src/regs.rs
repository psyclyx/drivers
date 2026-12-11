//! The registers the shared protocols touch, at the offsets e1000e, igb and
//! igc share (Linux `e1000_regs.h`/`e1000_defines.h` in each of
//! `drivers/net/ethernet/intel/{e1000e,igb}`, `igc_regs.h`/`igc_defines.h`).
//!
//! The one family difference: the I225 moved `EERD`/`EEWR` to
//! `0x12014`/`0x12018` ([`EERD_I225`], [`EEWR_I225`]); a driver hands its
//! own to [`nvm::Eerd`](crate::nvm::Eerd). Each driver's own `regs!` map
//! keeps its rows for these offsets (with its richer `Eecd`, say); this
//! map is what a tracer of the shared protocols alone needs.

use hw::{Reg, bitfield};

hw::regs! {
    /// Registers the shared protocols read and write.
    pub map INTEL_ETH {
        /// Device Status (`E1000_STATUS`): read to flush posted writes
        /// (`wrfl()`); all ones means the device left the bus.
        STATUS: u32 = 0x00008;
        /// EEPROM/Flash Control (`E1000_EECD`), the bits every family shares.
        EECD: Eecd = 0x00010;
        /// EEPROM Read (`E1000_EERD`).
        EERD: Eerd = 0x00014;
        /// MDI Control (`E1000_MDIC`).
        MDIC: Mdic = 0x00020;
        /// EEPROM Write (`E1000_EEWR`).
        EEWR: Eerd = 0x0102C;
        /// Multicast Table Array (`E1000_MTA`), 128 words.
        MTA: u32 = 0x05200, array(128, 4);
        /// Receive Address Low (`E1000_RAL(0..16)`).
        RAL: u32 = 0x05400, array(16, 8);
        /// Receive Address High (`E1000_RAH(0..16)`).
        RAH: Rah = 0x05404, array(16, 8);
        /// Receive Address Low, entries 16..32 (`E1000_RAL(16..)`, igb).
        RAL16: u32 = 0x054E0, array(16, 8);
        /// Receive Address High, entries 16..32.
        RAH16: Rah = 0x054E4, array(16, 8);
        /// VLAN Filter Table Array (`E1000_VFTA`), 128 words.
        VFTA: u32 = 0x05600, array(128, 4);
        /// Multiple Receive Queues Command (`E1000_MRQC`).
        MRQC: Mrqc = 0x05818;
        /// Software Semaphore (`E1000_SWSM`).
        SWSM: Swsm = 0x05B50;
        /// Software/Firmware Synchronisation (`E1000_SW_FW_SYNC`): software
        /// ownership in the low half, firmware's in the high half.
        SW_FW_SYNC: u32 = 0x05B5C;
        /// Redirection Table (`E1000_RETA`), 32 words.
        RETA: u32 = 0x05C00, array(32, 4);
        /// RSS Random Key (`E1000_RSSRK`), 10 words.
        RSSRK: u32 = 0x05C80, array(10, 4);
        /// I225 EEPROM Read (`IGC_EERD`).
        EERD_I225: Eerd = 0x12014;
        /// I225 EEPROM Write (`IGC_EEWR`).
        EEWR_I225: Eerd = 0x12018;
    }
}

/// `E1000_MTA + 4i`, `i` in 0..128.
#[inline]
#[must_use]
pub const fn mta(i: usize) -> Reg<u32> {
    MTA.at(i, 4)
}
/// Words in the multicast table (`mac->mta_reg_count` on every MAC here).
pub const MTA_REG_COUNT: usize = 128;

/// `E1000_RAL(i)`: entries 0..16 at `0x05400 + 8i`, 16..32 at
/// `0x054E0 + 8(i - 16)`.
#[inline]
#[must_use]
pub const fn ral(i: usize) -> Reg<u32> {
    if i <= 15 {
        RAL.at(i, 8)
    } else {
        RAL16.at(i - 16, 8)
    }
}
/// `E1000_RAH(i)`.
#[inline]
#[must_use]
pub const fn rah(i: usize) -> Reg<Rah> {
    if i <= 15 {
        RAH.at(i, 8)
    } else {
        RAH16.at(i - 16, 8)
    }
}

/// `E1000_VFTA + 4i`, `i` in 0..128.
#[inline]
#[must_use]
pub const fn vfta(i: usize) -> Reg<u32> {
    VFTA.at(i, 4)
}
/// `E1000_VLAN_FILTER_TBL_SIZE`.
pub const VFTA_SIZE: usize = 128;

/// `E1000_RETA(i)`, `i` in 0..32.
#[inline]
#[must_use]
pub const fn reta(i: usize) -> Reg<u32> {
    RETA.at(i, 4)
}
/// `E1000_RSSRK(i)`, `i` in 0..10.
#[inline]
#[must_use]
pub const fn rssrk(i: usize) -> Reg<u32> {
    RSSRK.at(i, 4)
}

bitfield! {
    /// `EECD` bits every family shares (each driver's own `Eecd` adds its
    /// flash bits).
    pub struct Eecd(u32) {
        /// SPI clock (`E1000_EECD_SK`).
        SK: [0],
        /// SPI chip select (`E1000_EECD_CS`).
        CS: [1],
        /// SPI data in (`E1000_EECD_DI`).
        DI: [2],
        /// SPI data out (`E1000_EECD_DO`).
        DO: [3],
        /// Request EEPROM access (`E1000_EECD_REQ`).
        REQ: [6],
        /// EEPROM access granted (`E1000_EECD_GNT`).
        GNT: [7],
        /// NVM present (`E1000_EECD_PRES`).
        PRES: [8],
        /// Auto read done (`E1000_EECD_AUTO_RD`).
        AUTO_RD: [9],
        /// 16-bit addressing (`E1000_EECD_ADDR_BITS`).
        ADDR_BITS: [10],
        /// Size exponent (`E1000_EECD_SIZE_EX_MASK`).
        SIZE_EX: [11..15],
    }
}

bitfield! {
    /// `EERD`/`EEWR` (`E1000_NVM_RW_*`): one word transaction.
    pub struct Eerd(u32) {
        /// Start (`E1000_NVM_RW_REG_START`).
        START: [0],
        /// Done (`E1000_NVM_RW_REG_DONE`).
        DONE: [1],
        /// Word address (`E1000_NVM_RW_ADDR_SHIFT` = 2).
        ADDR: [2..16],
        /// Data (`E1000_NVM_RW_REG_DATA` = 16).
        DATA: [16..32],
    }
}

bitfield! {
    /// `MDIC` (`E1000_MDIC_*`).
    pub struct Mdic(u32) {
        /// Data.
        DATA: [0..16],
        /// PHY register (`E1000_MDIC_REG_SHIFT`).
        REG: [16..21],
        /// PHY address (`E1000_MDIC_PHY_SHIFT`).
        PHY: [21..26],
        /// Opcode (`E1000_MDIC_OP_*`).
        OP: [26..28],
        /// Ready (`E1000_MDIC_READY`).
        READY: [28],
        /// Interrupt enable (`E1000_MDIC_INT_EN`).
        INT_EN: [29],
        /// Error (`E1000_MDIC_ERROR`).
        ERROR: [30],
        /// Destination (`E1000_MDIC_DEST`, 82580+ external MDIO).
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
    /// `SWSM`.
    pub struct Swsm(u32) {
        /// Software mailbox semaphore, inter-port (`E1000_SWSM_SMBI`).
        SMBI: [0],
        /// Software EEPROM semaphore, against firmware (`E1000_SWSM_SWESMBI`).
        SWESMBI: [1],
        /// Wake MNG clock (`E1000_SWSM_WMNG`).
        WMNG: [2],
        /// Driver loaded (`E1000_SWSM_DRV_LOAD`, 82573/82574).
        DRV_LOAD: [3],
    }
}

/// `SW_FW_SYNC` resource masks (`E1000_SWFW_*`); firmware's copy is the
/// same bit shifted left by 16.
pub mod swfw {
    /// `E1000_SWFW_EEP_SM`: the NVM.
    pub const EEP_SM: u16 = 0x01;
    /// `E1000_SWFW_PHY0_SM`.
    pub const PHY0_SM: u16 = 0x02;
    /// `E1000_SWFW_PHY1_SM`.
    pub const PHY1_SM: u16 = 0x04;
    /// `E1000_SWFW_CSR_SM` (80003es2lan).
    pub const CSR_SM: u16 = 0x08;
    /// `E1000_SWFW_PHY2_SM`.
    pub const PHY2_SM: u16 = 0x20;
    /// `E1000_SWFW_PHY3_SM`.
    pub const PHY3_SM: u16 = 0x40;
    /// `E1000_SWFW_SYNCH_MB`: the PF/VF mailbox.
    pub const SYNCH_MB: u16 = 0x0100;
}

bitfield! {
    /// `RAH` (`E1000_RAH_*`). igc's `QSEL` is the low two bits of `POOL`.
    pub struct Rah(u32) {
        /// Address bytes 4 and 5.
        RAH: [0..16],
        /// Address select (`E1000_RAH_ASEL_*`): 0 is the destination.
        ASEL: [16..18],
        /// Pool select (`E1000_RAH_POOL_*`; igc `IGC_RAH_QSEL`).
        POOL: [18..26],
        /// Queue select enable (`E1000_RAH_QSEL_ENABLE`).
        QSEL_ENABLE: [28],
        /// Address valid (`E1000_RAH_AV`).
        AV: [31],
    }
}

bitfield! {
    /// `MRQC` (`E1000_MRQC_*`).
    pub struct Mrqc(u32) {
        /// Multiple receive queue mode.
        ENABLE: [0..3],
        /// Default queue.
        DEF_QUEUE: [3..6],
        /// Hash TCP over IPv4.
        RSS_FIELD_IPV4_TCP: [16],
        /// Hash IPv4.
        RSS_FIELD_IPV4: [17],
        /// Hash TCP over IPv6 with extensions.
        RSS_FIELD_IPV6_TCP_EX: [18],
        /// Hash IPv6.
        RSS_FIELD_IPV6: [20],
        /// Hash TCP over IPv6.
        RSS_FIELD_IPV6_TCP: [21],
        /// Hash UDP over IPv4.
        RSS_FIELD_IPV4_UDP: [22],
        /// Hash UDP over IPv6.
        RSS_FIELD_IPV6_UDP: [23],
        /// Hash UDP over IPv6 with extensions.
        RSS_FIELD_IPV6_UDP_EX: [24],
    }
}

impl Mrqc {
    /// `E1000_MRQC_ENABLE_RSS_MQ` (`_RSS_4Q` on e1000e's 82574).
    pub const ENABLE_RSS_MQ: u32 = 2;
    /// `E1000_MRQC_ENABLE_VMDQ`.
    pub const ENABLE_VMDQ: u32 = 3;
    /// `E1000_MRQC_ENABLE_VMDQ_RSS_MQ`.
    pub const ENABLE_VMDQ_RSS_MQ: u32 = 5;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_follow_linux() {
        assert_eq!(ral(0).offset, 0x05400);
        assert_eq!(rah(15).offset, 0x0547C);
        assert_eq!(ral(16).offset, 0x054E0);
        assert_eq!(rah(23).offset, 0x0551C);
        assert_eq!(mta(127).offset, 0x053FC);
        assert_eq!(vfta(127).offset, 0x057FC);
        assert_eq!(reta(31).offset, 0x05C7C);
        assert_eq!(rssrk(9).offset, 0x05CA4);
        assert_eq!(
            hw::regmap::lookup(INTEL_ETH, 0x5408).unwrap().reg.name,
            "RAL"
        );
        assert_eq!(
            hw::regmap::lookup(INTEL_ETH, 0x5B5C).unwrap().reg.name,
            "SW_FW_SYNC"
        );
    }

    #[test]
    fn linux_bit_values() {
        assert_eq!(Eerd(0).with(Eerd::ADDR, 0x3F).with(Eerd::START, 1).0, 0xFD);
        assert_eq!(Mdic(0).with(Mdic::OP, Mdic::OP_READ).0, 0x0800_0000);
        assert_eq!(Mdic(0).with(Mdic::OP, Mdic::OP_WRITE).0, 0x0400_0000);
        assert_eq!(Mdic(0).with(Mdic::READY, 1).0, 0x1000_0000);
        assert_eq!(Mdic(0).with(Mdic::ERROR, 1).0, 0x4000_0000);
        assert_eq!(Mdic(0).with(Mdic::PHY, 1).0, 0x0020_0000);
        assert_eq!(Eecd(0).with(Eecd::AUTO_RD, 1).0, 0x200);
        assert_eq!(Eecd(0).with(Eecd::SIZE_EX, 0xF).0, 0x7800);
        assert_eq!(Rah(0).with(Rah::POOL, 1).0, 0x0004_0000);
        assert_eq!(Rah(0).with(Rah::AV, 1).0, 0x8000_0000);
        assert_eq!(Mrqc(0).with(Mrqc::RSS_FIELD_IPV6_TCP_EX, 1).0, 0x0004_0000);
        assert_eq!(Mrqc(0).with(Mrqc::RSS_FIELD_IPV6_UDP, 1).0, 0x0080_0000);
    }
}
