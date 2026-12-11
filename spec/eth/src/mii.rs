//! Clause-22 MII management registers (IEEE 802.3 clause 22.2.4; Linux
//! `include/uapi/linux/mii.h`), with Linux's names so a reader can
//! cross-reference. Register numbers are `u8` (0..=31); every register is
//! 16 bits wide, so the bit constants are `u16`.

/// Compose the 32-bit PHY identifier from `MII_PHYSID1` (OUI bits 3:18)
/// and `MII_PHYSID2` (OUI bits 19:24, model, revision), as Linux's
/// `get_phy_c22_id()` does.
#[inline]
#[must_use]
pub const fn phy_id(id1: u16, id2: u16) -> u32 {
    (id1 as u32) << 16 | id2 as u32
}

/// The revision nibble of a PHY identifier.
#[inline]
#[must_use]
pub const fn phy_id_revision(id: u32) -> u8 {
    (id & 0xf) as u8
}

/// A PHY identifier with the revision masked off (Linux's
/// `PHY_ID_MATCH_MODEL` mask `0xfffffff0`).
#[inline]
#[must_use]
pub const fn phy_id_model(id: u32) -> u32 {
    id & 0xffff_fff0
}

/// Basic mode control register.
pub const MII_BMCR: u8 = 0x00;
/// Basic mode status register.
pub const MII_BMSR: u8 = 0x01;
/// PHYS ID 1.
pub const MII_PHYSID1: u8 = 0x02;
/// PHYS ID 2.
pub const MII_PHYSID2: u8 = 0x03;
/// Advertisement control reg.
pub const MII_ADVERTISE: u8 = 0x04;
/// Link partner ability reg.
pub const MII_LPA: u8 = 0x05;
/// Expansion register.
pub const MII_EXPANSION: u8 = 0x06;
/// 1000BASE-T control.
pub const MII_CTRL1000: u8 = 0x09;
/// 1000BASE-T status.
pub const MII_STAT1000: u8 = 0x0a;
/// Extended Status.
pub const MII_ESTATUS: u8 = 0x0f;
/// Disconnect counter.
pub const MII_DCOUNTER: u8 = 0x12;
/// False carrier counter.
pub const MII_FCSCOUNTER: u8 = 0x13;
/// N-way auto-neg test reg.
pub const MII_NWAYTEST: u8 = 0x14;
/// Receive error counter.
pub const MII_RERRCOUNTER: u8 = 0x15;
/// Silicon revision.
pub const MII_SREVISION: u8 = 0x16;
/// Reserved...
pub const MII_RESV1: u8 = 0x17;
/// Lpback, rx, bypass error.
pub const MII_LBRERROR: u8 = 0x18;
/// PHY address.
pub const MII_PHYADDR: u8 = 0x19;
/// Reserved...
pub const MII_RESV2: u8 = 0x1a;
/// TPI status for 10mbps.
pub const MII_TPISTATUS: u8 = 0x1b;
/// Network interface config.
pub const MII_NCONFIG: u8 = 0x1c;
/// Unused...
pub const BMCR_RESV: u16 = 0x003f;
/// MSB of Speed (1000).
pub const BMCR_SPEED1000: u16 = 0x0040;
/// Collision test.
pub const BMCR_CTST: u16 = 0x0080;
/// Full duplex.
pub const BMCR_FULLDPLX: u16 = 0x0100;
/// Auto negotiation restart.
pub const BMCR_ANRESTART: u16 = 0x0200;
/// Isolate data paths from MII.
pub const BMCR_ISOLATE: u16 = 0x0400;
/// Enable low power state.
pub const BMCR_PDOWN: u16 = 0x0800;
/// Enable auto negotiation.
pub const BMCR_ANENABLE: u16 = 0x1000;
/// Select 100Mbps.
pub const BMCR_SPEED100: u16 = 0x2000;
/// TXD loopback bits.
pub const BMCR_LOOPBACK: u16 = 0x4000;
/// Reset to default state.
pub const BMCR_RESET: u16 = 0x8000;
/// Select 10Mbps.
pub const BMCR_SPEED10: u16 = 0x0000;
/// Ext-reg capability.
pub const BMSR_ERCAP: u16 = 0x0001;
/// Jabber detected.
pub const BMSR_JCD: u16 = 0x0002;
/// Link status.
pub const BMSR_LSTATUS: u16 = 0x0004;
/// Able to do auto-negotiation.
pub const BMSR_ANEGCAPABLE: u16 = 0x0008;
/// Remote fault detected.
pub const BMSR_RFAULT: u16 = 0x0010;
/// Auto-negotiation complete.
pub const BMSR_ANEGCOMPLETE: u16 = 0x0020;
/// Unused...
pub const BMSR_RESV: u16 = 0x00c0;
/// Extended Status in R15.
pub const BMSR_ESTATEN: u16 = 0x0100;
/// Can do 100BASE-T2 HDX.
pub const BMSR_100HALF2: u16 = 0x0200;
/// Can do 100BASE-T2 FDX.
pub const BMSR_100FULL2: u16 = 0x0400;
/// Can do 10mbps, half-duplex.
pub const BMSR_10HALF: u16 = 0x0800;
/// Can do 10mbps, full-duplex.
pub const BMSR_10FULL: u16 = 0x1000;
/// Can do 100mbps, half-duplex.
pub const BMSR_100HALF: u16 = 0x2000;
/// Can do 100mbps, full-duplex.
pub const BMSR_100FULL: u16 = 0x4000;
/// Can do 100mbps, 4k packets.
pub const BMSR_100BASE4: u16 = 0x8000;
/// Selector bits.
pub const ADVERTISE_SLCT: u16 = 0x001f;
/// Only selector supported.
pub const ADVERTISE_CSMA: u16 = 0x0001;
/// Try for 10mbps half-duplex.
pub const ADVERTISE_10HALF: u16 = 0x0020;
/// Try for 1000BASE-X full-duplex.
pub const ADVERTISE_1000XFULL: u16 = 0x0020;
/// Try for 10mbps full-duplex.
pub const ADVERTISE_10FULL: u16 = 0x0040;
/// Try for 1000BASE-X half-duplex.
pub const ADVERTISE_1000XHALF: u16 = 0x0040;
/// Try for 100mbps half-duplex.
pub const ADVERTISE_100HALF: u16 = 0x0080;
/// Try for 1000BASE-X pause.
pub const ADVERTISE_1000XPAUSE: u16 = 0x0080;
/// Try for 100mbps full-duplex.
pub const ADVERTISE_100FULL: u16 = 0x0100;
/// Try for 1000BASE-X asym pause.
pub const ADVERTISE_1000XPSE_ASYM: u16 = 0x0100;
/// Try for 100mbps 4k packets.
pub const ADVERTISE_100BASE4: u16 = 0x0200;
/// Try for pause.
pub const ADVERTISE_PAUSE_CAP: u16 = 0x0400;
/// Try for asymmetric pause.
pub const ADVERTISE_PAUSE_ASYM: u16 = 0x0800;
/// Extended Next Page.
pub const ADVERTISE_XNP: u16 = 0x1000;
/// Used to be reserved.
pub const ADVERTISE_RESV: u16 = ADVERTISE_XNP;
/// Say we can detect faults.
pub const ADVERTISE_RFAULT: u16 = 0x2000;
/// Ack link partners response.
pub const ADVERTISE_LPACK: u16 = 0x4000;
/// Next page bit.
pub const ADVERTISE_NPAGE: u16 = 0x8000;
/// Same as advertise selector.
pub const LPA_SLCT: u16 = 0x001f;
/// Can do 10mbps half-duplex.
pub const LPA_10HALF: u16 = 0x0020;
/// Can do 1000BASE-X full-duplex.
pub const LPA_1000XFULL: u16 = 0x0020;
/// Can do 10mbps full-duplex.
pub const LPA_10FULL: u16 = 0x0040;
/// Can do 1000BASE-X half-duplex.
pub const LPA_1000XHALF: u16 = 0x0040;
/// Can do 100mbps half-duplex.
pub const LPA_100HALF: u16 = 0x0080;
/// Can do 1000BASE-X pause.
pub const LPA_1000XPAUSE: u16 = 0x0080;
/// Can do 100mbps full-duplex.
pub const LPA_100FULL: u16 = 0x0100;
/// Can do 1000BASE-X pause asym.
pub const LPA_1000XPAUSE_ASYM: u16 = 0x0100;
/// Can do 100mbps 4k packets.
pub const LPA_100BASE4: u16 = 0x0200;
/// Can pause.
pub const LPA_PAUSE_CAP: u16 = 0x0400;
/// Can pause asymetrically.
pub const LPA_PAUSE_ASYM: u16 = 0x0800;
/// Unused...
pub const LPA_RESV: u16 = 0x1000;
/// Link partner faulted.
pub const LPA_RFAULT: u16 = 0x2000;
/// Link partner acked us.
pub const LPA_LPACK: u16 = 0x4000;
/// Next page bit.
pub const LPA_NPAGE: u16 = 0x8000;
/// Can do N-way auto-nego.
pub const EXPANSION_NWAY: u16 = 0x0001;
/// Got new RX page code word.
pub const EXPANSION_LCWP: u16 = 0x0002;
/// This enables npage words.
pub const EXPANSION_ENABLENPAGE: u16 = 0x0004;
/// Link partner supports npage.
pub const EXPANSION_NPCAPABLE: u16 = 0x0008;
/// Multiple faults detected.
pub const EXPANSION_MFAULTS: u16 = 0x0010;
/// Unused...
pub const EXPANSION_RESV: u16 = 0xffe0;
/// Can do 1000BaseX Full.
pub const ESTATUS_1000_XFULL: u16 = 0x8000;
/// Can do 1000BaseX Half.
pub const ESTATUS_1000_XHALF: u16 = 0x4000;
/// Can do 1000BT Full.
pub const ESTATUS_1000_TFULL: u16 = 0x2000;
/// Can do 1000BT Half.
pub const ESTATUS_1000_THALF: u16 = 0x1000;
/// Advertise 1000BASE-T full duplex.
pub const ADVERTISE_1000FULL: u16 = 0x0200;
/// Advertise 1000BASE-T half duplex.
pub const ADVERTISE_1000HALF: u16 = 0x0100;
/// prefer to operate as master.
pub const CTL1000_PREFER_MASTER: u16 = 0x0400;
/// `CTL1000_AS_MASTER`.
pub const CTL1000_AS_MASTER: u16 = 0x0800;
/// `CTL1000_ENABLE_MASTER`.
pub const CTL1000_ENABLE_MASTER: u16 = 0x1000;
/// Master/Slave resolution failure.
pub const LPA_1000MSFAIL: u16 = 0x8000;
/// Master/Slave resolution status.
pub const LPA_1000MSRES: u16 = 0x4000;
/// Link partner local receiver status.
pub const LPA_1000LOCALRXOK: u16 = 0x2000;
/// Link partner remote receiver status.
pub const LPA_1000REMRXOK: u16 = 0x1000;
/// Link partner 1000BASE-T full duplex.
pub const LPA_1000FULL: u16 = 0x0800;
/// Link partner 1000BASE-T half duplex.
pub const LPA_1000HALF: u16 = 0x0400;
/// Mask MMD DEVAD.
pub const MII_MMD_CTRL_DEVAD_MASK: u16 = 0x1f;
/// Address.
pub const MII_MMD_CTRL_ADDR: u16 = 0x0000;
/// no post increment.
pub const MII_MMD_CTRL_NOINCR: u16 = 0x4000;
/// post increment on reads & writes.
pub const MII_MMD_CTRL_INCR_RDWT: u16 = 0x8000;
/// post increment on writes only.
pub const MII_MMD_CTRL_INCR_ON_WT: u16 = 0xC000;
/// `ADVERTISE_FULL`: 100FULL | 10FULL | CSMA.
pub const ADVERTISE_FULL: u16 = ADVERTISE_100FULL | ADVERTISE_10FULL | ADVERTISE_CSMA;
/// `ADVERTISE_ALL`: every 10/100 ability.
pub const ADVERTISE_ALL: u16 =
    ADVERTISE_10HALF | ADVERTISE_10FULL | ADVERTISE_100HALF | ADVERTISE_100FULL;
/// `LPA_DUPLEX`: the partner abilities that imply full duplex.
pub const LPA_DUPLEX: u16 = LPA_10FULL | LPA_100FULL;
/// `LPA_100`: the partner abilities that imply 100 Mb/s.
pub const LPA_100: u16 = LPA_100FULL | LPA_100HALF | LPA_100BASE4;
/// `MII_MMD_CTRL` (13): the clause-45-over-clause-22 control register
/// (IEEE 802.3 22.2.4.3.11).
pub const MII_MMD_CTRL: u8 = 0x0d;
/// `MII_MMD_DATA` (14): the clause-45-over-clause-22 address/data register.
pub const MII_MMD_DATA: u8 = 0x0e;

/// The four clause-22 writes that read or write MMD register `reg` of
/// device `devad` indirectly (IEEE 802.3 Annex 22D; Linux
/// `mmd_phy_indirect()` then the data access): `(register, value)`
/// pairs to write in order; the caller then reads or writes
/// [`MII_MMD_DATA`].
#[inline]
#[must_use]
pub const fn mmd_indirect(devad: u8, reg: u16) -> [(u8, u16); 3] {
    let dev = devad as u16 & MII_MMD_CTRL_DEVAD_MASK;
    [
        (MII_MMD_CTRL, dev),
        (MII_MMD_DATA, reg),
        (MII_MMD_CTRL, dev | MII_MMD_CTRL_NOINCR),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_match_mii_h() {
        assert_eq!(
            (MII_BMCR, MII_BMSR, MII_CTRL1000, MII_STAT1000, MII_ESTATUS),
            (0, 1, 9, 10, 15)
        );
        assert_eq!(BMCR_RESET | BMCR_ANENABLE | BMCR_ANRESTART, 0x9200);
        assert_eq!(ADVERTISE_ALL, 0x01e0);
        assert_eq!(ADVERTISE_1000FULL, 0x0200);
        assert_eq!(phy_id(0x0141, 0x0cc2), 0x0141_0cc2);
        assert_eq!(phy_id_model(0x0141_0cc2), 0x0141_0cc0);
        assert_eq!(phy_id_revision(0x0141_0cc2), 2);
        assert_eq!(mmd_indirect(7, 60), [(13, 7), (14, 60), (13, 0x4007)]);
    }
}
