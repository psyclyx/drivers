//! Advanced transmit descriptors (82576EB datasheet §7.2.3; Linux
//! `union e1000_adv_tx_desc`, `struct e1000_adv_tx_context_desc`,
//! `igb_tx_ctxtdesc()`, `igb_tso()`, `igb_tx_csum()`, `igb_tx_cmd_type()`,
//! `igb_tx_olinfo_status()`, `igb_tx_map()`; igc`s `igc_tx_*` twins).
//!
//! Two 16-byte layouts share one ring, told apart by `DTYP` in bits 23:20
//! of the third dword (`DEXT` bit 29 set in both):
//!
//! * [`TxContext`] (`DTYP` = 2, `E1000_ADVTXD_DTYP_CTXT`): offload context
//!   (MAC/IP header lengths, VLAN tag, L4 type, MSS, L4 header length,
//!   context index). Written before the data descriptors of a frame that
//!   needs checksum insertion or TSO; the hardware keeps two per queue
//!   (`IDX`).
//! * [`TxData`] (`DTYP` = 3, `E1000_ADVTXD_DTYP_DATA`): buffer address,
//!   length, command byte, payload length and the `POPTS` checksum
//!   requests. The hardware writes `DD` into bit 0 of the fourth dword
//!   (`wb.status`) of a descriptor with `RS`.

use hw::bitfield;

use super::{DESC_SIZE, le16, le32, le64, put32, put64};

bitfield! {
    /// Descriptor command byte (`E1000_ADVTXD_DCMD_*` >> 24).
    pub struct TxCmd(u8) {
        /// End of packet (`DCMD_EOP`).
        EOP: [0],
        /// Insert FCS (`DCMD_IFCS`).
        IFCS: [1],
        /// Report status (`DCMD_RS`).
        RS: [3],
        /// Descriptor extension (`DCMD_DEXT`), always set.
        DEXT: [5],
        /// VLAN packet enable (`DCMD_VLE`).
        VLE: [6],
        /// TCP segmentation enable (`DCMD_TSE`).
        TSE: [7],
    }
}

/// `E1000_TXD_POPTS_IXSM`: insert IPv4 checksum (`olinfo_status` bit 8).
pub const POPTS_IXSM: u8 = 0x01;
/// `E1000_TXD_POPTS_TXSM`: insert L4 checksum (`olinfo_status` bit 9).
pub const POPTS_TXSM: u8 = 0x02;
/// `E1000_TXD_STAT_DD` in `wb.status`.
pub const STAT_DD: u32 = 0x1;
/// Byte offset of `wb.status` (the low byte carries `DD`).
pub const STATUS_OFFSET: usize = 12;
/// `E1000_ADVTXD_DTYP_CTXT >> 20`.
pub const DTYP_CTXT: u32 = 2;
/// `E1000_ADVTXD_DTYP_DATA >> 20`.
pub const DTYP_DATA: u32 = 3;
/// `E1000_ADVTXD_MAC_TSTAMP`: bit 19 of `cmd_type_len`.
pub const MAC_TSTAMP: u32 = 0x0008_0000;
/// `IGC_ADVTXD_TSTAMP_REG_*`: bits 17:16 of `cmd_type_len` select which
/// of the four `TXSTMP` register pairs latches the timestamp (I225).
pub const TSTAMP_REG_SHIFT: u32 = 16;
/// `IGC_TXD_PTP2_TIMER_1`: `olinfo_status` bit 5 (I225).
pub const PTP2_TIMER_1: u32 = 0x20;
/// `IGC_ADVTXD_TSN_CNTX_FIRST`: `mss_l4len_idx` bit 7 (I225).
pub const TSN_CNTX_FIRST: u32 = 0x80;
/// Largest `DTALEN` (16 bits); Linux further limits a chunk to
/// `IGB_MAX_DATA_PER_TXD` (32 KiB).
pub const MAX_DESC_LEN: u32 = 0xFFFF;
/// Largest `PAYLEN` (18 bits above `E1000_ADVTXD_PAYLEN_SHIFT`).
pub const MAX_PAYLEN: u32 = (1 << 18) - 1;
/// Largest `IPLEN` (9 bits).
pub const MAX_IPLEN: u16 = 0x1FF;
/// Largest `MACLEN` (7 bits above `E1000_ADVTXD_MACLEN_SHIFT`).
pub const MAX_MACLEN: u8 = 0x7F;

/// L4 protocol in a context descriptor (`E1000_ADVTXD_TUCMD_L4T_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum L4Type {
    /// UDP (`L4T_UDP`, 0).
    #[default]
    Udp = 0,
    /// TCP (`L4T_TCP`).
    Tcp = 1,
    /// SCTP (`L4T_SCTP`).
    Sctp = 2,
    /// Reserved encoding 3.
    Reserved = 3,
}

impl L4Type {
    /// From the two `L4T` bits.
    #[inline]
    #[must_use]
    pub const fn from_bits(b: u32) -> Self {
        match b & 3 {
            0 => Self::Udp,
            1 => Self::Tcp,
            2 => Self::Sctp,
            _ => Self::Reserved,
        }
    }
}

/// An advanced transmit context descriptor (`struct e1000_adv_tx_context_desc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxContext {
    /// IP header length (`vlan_macip_lens` bits 8:0): L4 offset minus L3
    /// offset.
    pub iplen: u16,
    /// MAC header length (`E1000_ADVTXD_MACLEN_SHIFT`, bits 15:9): the
    /// network header offset.
    pub maclen: u8,
    /// VLAN tag to insert (`IGB_TX_FLAGS_VLAN_SHIFT`, bits 31:16).
    pub vlan: u16,
    /// Launch time (igb `seqnum_seed`; I210 and I225 launch time in ns
    /// into the cycle, 0 for "now").
    pub launch_time: u32,
    /// IPv4 (`TUCMD_IPV4`) rather than IPv6.
    pub ipv4: bool,
    /// L4 protocol (`TUCMD_L4T_*`).
    pub l4: L4Type,
    /// Context index (`mss_l4len_idx` bits 6:4; 82575 only).
    pub idx: u8,
    /// First frame of a Qbv cycle (I225 `IGC_ADVTXD_TSN_CNTX_FIRST`,
    /// `mss_l4len_idx` bit 7, reserved on igb).
    pub first: bool,
    /// L4 header length (`E1000_ADVTXD_L4LEN_SHIFT`, bits 15:8), TSO only.
    pub l4len: u8,
    /// Segment size (`E1000_ADVTXD_MSS_SHIFT`, bits 31:16), TSO only.
    pub mss: u16,
}

impl TxContext {
    /// `igb_tx_csum()`: the context for inserting one L4 checksum.
    /// `l3_offset` is the network header offset (`skb_network_offset`),
    /// `l4_offset` the transport header offset (`skb_checksum_start_offset`).
    #[inline]
    #[must_use]
    pub const fn checksum(l3_offset: u8, l4_offset: u8, l4: L4Type, vlan: u16) -> Self {
        Self {
            iplen: (l4_offset as u16).saturating_sub(l3_offset as u16),
            maclen: l3_offset,
            vlan,
            launch_time: 0,
            first: false,
            ipv4: false,
            l4,
            idx: 0,
            l4len: 0,
            mss: 0,
        }
    }

    /// `igc_tx_csum()`'s `no_csum` path: a context that only carries the
    /// VLAN tag.
    #[inline]
    #[must_use]
    pub const fn vlan_only(vlan: u16) -> Self {
        Self::checksum(0, 0, L4Type::Udp, vlan)
    }

    /// `igb_tso()`: the context for TCP segmentation. `hdr_len` is the
    /// total header length (`l4_offset + tcp header length`).
    #[inline]
    #[must_use]
    pub const fn tso(
        ipv4: bool,
        l3_offset: u8,
        l4_offset: u8,
        hdr_len: u8,
        mss: u16,
        vlan: u16,
    ) -> Self {
        Self {
            iplen: (l4_offset as u16).saturating_sub(l3_offset as u16),
            maclen: l3_offset,
            vlan,
            launch_time: 0,
            first: false,
            ipv4,
            l4: L4Type::Tcp,
            idx: 0,
            l4len: hdr_len.saturating_sub(l4_offset),
            mss,
        }
    }

    /// `vlan_macip_lens`.
    #[inline]
    #[must_use]
    pub const fn vlan_macip_lens(&self) -> u32 {
        (self.iplen as u32 & 0x1FF)
            | ((self.maclen as u32 & 0x7F) << 9)
            | ((self.vlan as u32) << 16)
    }
    /// `type_tucmd_mlhl`: `DTYP_CTXT | DEXT | IPV4? | L4T`.
    #[inline]
    #[must_use]
    pub const fn type_tucmd(&self) -> u32 {
        (DTYP_CTXT << 20) | (1 << 29) | if self.ipv4 { 0x400 } else { 0 } | ((self.l4 as u32) << 11)
    }
    /// `mss_l4len_idx`.
    #[inline]
    #[must_use]
    pub const fn mss_l4len_idx(&self) -> u32 {
        ((self.idx as u32 & 7) << 4)
            | if self.first { TSN_CNTX_FIRST } else { 0 }
            | ((self.l4len as u32) << 8)
            | ((self.mss as u32) << 16)
    }

    /// The 16 bytes.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put32(&mut b, 0, self.vlan_macip_lens());
        put32(&mut b, 4, self.launch_time);
        put32(&mut b, 8, self.type_tucmd());
        put32(&mut b, 12, self.mss_l4len_idx());
        b
    }

    /// From 16 bytes (`DTYP`/`DEXT` are not checked; see [`tx_desc_kind`]).
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        let vml = le32(b, 0);
        let tucmd = le32(b, 8);
        let mli = le32(b, 12);
        Self {
            iplen: (vml & 0x1FF) as u16,
            maclen: ((vml >> 9) & 0x7F) as u8,
            vlan: (vml >> 16) as u16,
            launch_time: le32(b, 4),
            ipv4: tucmd & 0x400 != 0,
            l4: L4Type::from_bits(tucmd >> 11),
            idx: ((mli >> 4) & 7) as u8,
            first: mli & TSN_CNTX_FIRST != 0,
            l4len: (mli >> 8) as u8,
            mss: (mli >> 16) as u16,
        }
    }
}

/// An advanced transmit data descriptor (`union e1000_adv_tx_desc`, read
/// format).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxData {
    /// Buffer address.
    pub addr: u64,
    /// Bytes in this buffer (`DTALEN`, 16 bits).
    pub len: u16,
    /// Take a hardware timestamp (`E1000_ADVTXD_MAC_TSTAMP`).
    pub tstamp: bool,
    /// Which `TXSTMP` register pair latches it (I225
    /// `IGC_ADVTXD_TSTAMP_REG_*`, bits 17:16; 0 on igb).
    pub tstamp_reg: u8,
    /// Timestamp with the second timer (I225 `IGC_TXD_PTP2_TIMER_1`,
    /// `olinfo_status` bit 5, which on the 82575 is bit 1 of `idx`: a
    /// driver sets one or the other).
    pub timer1: bool,
    /// Command byte (`DCMD`).
    pub cmd: TxCmd,
    /// Context index (`olinfo_status` bits 6:4; 82575 only).
    pub idx: u8,
    /// `POPTS` (`IXSM`/`TXSM`).
    pub popts: u8,
    /// Payload length (`PAYLEN`, 18 bits): the frame length, less the
    /// headers for TSO. Only meaningful on the first descriptor of a frame.
    pub paylen: u32,
}

impl TxData {
    /// `cmd_type_len`: `DTALEN | TSTAMP | DTYP_DATA | DCMD << 24`.
    #[inline]
    #[must_use]
    pub const fn cmd_type_len(&self) -> u32 {
        (self.len as u32)
            | ((self.tstamp_reg as u32 & 3) << TSTAMP_REG_SHIFT)
            | if self.tstamp { MAC_TSTAMP } else { 0 }
            | (DTYP_DATA << 20)
            | ((self.cmd.0 as u32) << 24)
    }
    /// `olinfo_status`: `IDX << 4 | POPTS << 8 | PAYLEN << 14`.
    #[inline]
    #[must_use]
    pub const fn olinfo_status(&self) -> u32 {
        ((self.idx as u32 & 7) << 4)
            | (if self.timer1 { PTP2_TIMER_1 } else { 0 })
            | ((self.popts as u32 & 0x3F) << 8)
            | ((self.paylen & MAX_PAYLEN) << 14)
    }

    /// The 16 bytes.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put64(&mut b, 0, self.addr);
        put32(&mut b, 8, self.cmd_type_len());
        put32(&mut b, 12, self.olinfo_status());
        b
    }

    /// From 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        let ctl = le32(b, 8);
        let oli = le32(b, 12);
        Self {
            addr: le64(b, 0),
            len: ctl as u16,
            tstamp: ctl & MAC_TSTAMP != 0,
            tstamp_reg: ((ctl >> TSTAMP_REG_SHIFT) & 3) as u8,
            timer1: oli & PTP2_TIMER_1 != 0,
            cmd: TxCmd((ctl >> 24) as u8),
            idx: ((oli >> 4) & 7) as u8,
            popts: ((oli >> 8) & 0x3F) as u8,
            paylen: oli >> 14,
        }
    }
}

/// What kind of descriptor 16 bytes hold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxDescKind {
    /// Legacy (`DEXT` clear); not used by igb, the model rejects it.
    Legacy,
    /// Advanced context (`DEXT`, `DTYP` 2).
    Context,
    /// Advanced data (`DEXT`, `DTYP` 3).
    Data,
    /// `DEXT` with another `DTYP`.
    Unknown,
}

/// Classify a descriptor by `DEXT` and `DTYP` of the third dword
/// (`igb_process_tx_desc` in QEMU does the same).
#[inline]
#[must_use]
pub fn tx_desc_kind(b: &[u8; DESC_SIZE]) -> TxDescKind {
    let d = le32(b, 8);
    if d & (1 << 29) == 0 {
        return TxDescKind::Legacy;
    }
    match (d >> 20) & 0xF {
        DTYP_CTXT => TxDescKind::Context,
        DTYP_DATA => TxDescKind::Data,
        _ => TxDescKind::Unknown,
    }
}

/// Write-back status of a data descriptor: `DD` set?
#[inline]
#[must_use]
pub fn tx_desc_done(b: &[u8; DESC_SIZE]) -> bool {
    le32(b, 12) & STAT_DD != 0
}

/// The write-back a device performs on a data descriptor with `RS`: set
/// `DD` in `wb.status`, leaving the rest (Linux reads only that bit).
#[inline]
pub fn tx_desc_set_done(b: &mut [u8; DESC_SIZE]) {
    let s = le32(b, 12) | STAT_DD;
    put32(b, 12, s);
}

/// A 16-bit view helper for tests and the model.
#[inline]
#[must_use]
pub fn tx_desc_len(b: &[u8; DESC_SIZE]) -> u16 {
    le16(b, 8)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        assert_eq!(u32::from(TxCmd(0).with(TxCmd::EOP, 1).0) << 24, 0x0100_0000);
        assert_eq!(
            u32::from(TxCmd(0).with(TxCmd::IFCS, 1).0) << 24,
            0x0200_0000
        );
        assert_eq!(u32::from(TxCmd(0).with(TxCmd::RS, 1).0) << 24, 0x0800_0000);
        assert_eq!(
            u32::from(TxCmd(0).with(TxCmd::DEXT, 1).0) << 24,
            0x2000_0000
        );
        assert_eq!(u32::from(TxCmd(0).with(TxCmd::VLE, 1).0) << 24, 0x4000_0000);
        assert_eq!(u32::from(TxCmd(0).with(TxCmd::TSE, 1).0) << 24, 0x8000_0000);
        assert_eq!(DTYP_CTXT << 20, 0x0020_0000);
        assert_eq!(DTYP_DATA << 20, 0x0030_0000);
        // igb_tx_csum: TCP on an IPv4 frame at offset 14, L4 at 34.
        let c = TxContext::checksum(14, 34, L4Type::Tcp, 0);
        assert_eq!(c.vlan_macip_lens(), 0x14 | (0x0E << 9));
        assert_eq!(c.type_tucmd(), 0x0020_0000 | 0x2000_0000 | 0x800);
        assert_eq!(c.mss_l4len_idx(), 0);
        // igb_tso: IPv4, headers 54 bytes, mss 1448.
        let tso = TxContext::tso(true, 14, 34, 54, 1448, 0x123);
        assert_eq!(tso.type_tucmd(), 0x0020_0000 | 0x2000_0000 | 0x800 | 0x400);
        assert_eq!(tso.mss_l4len_idx(), (20 << 8) | (1448 << 16));
        assert_eq!(tso.vlan_macip_lens() >> 16, 0x123);
        let d = TxData {
            addr: 0x1234_5678_9abc,
            len: 1514,
            tstamp: true,
            tstamp_reg: 0,
            timer1: false,
            cmd: TxCmd(0)
                .with(TxCmd::EOP, 1)
                .with(TxCmd::IFCS, 1)
                .with(TxCmd::RS, 1)
                .with(TxCmd::DEXT, 1),
            idx: 0,
            popts: POPTS_TXSM | POPTS_IXSM,
            paylen: 1514,
        };
        assert_eq!(
            d.cmd_type_len(),
            0x05EA | MAC_TSTAMP | 0x0030_0000 | 0x2B00_0000
        );
        assert_eq!(d.olinfo_status(), (3 << 8) | (1514 << 14));
        let b = d.encode();
        assert_eq!(tx_desc_kind(&b), TxDescKind::Data);
        assert_eq!(tx_desc_kind(&c.encode()), TxDescKind::Context);
        assert_eq!(tx_desc_kind(&[0; 16]), TxDescKind::Legacy);
        let mut u = [0u8; 16];
        put32(&mut u, 8, (1 << 29) | (1 << 20));
        assert_eq!(tx_desc_kind(&u), TxDescKind::Unknown);
        assert!(!tx_desc_done(&b));
        let mut b2 = b;
        tx_desc_set_done(&mut b2);
        assert!(tx_desc_done(&b2));
        assert_eq!(tx_desc_len(&b2), 1514);
        assert_eq!(TxData::decode(&b2).paylen, 1514);
    }

    proptest! {
        #[test]
        fn data_roundtrip(addr: u64, len: u16, tstamp: bool, reg in 0u8..4, timer1: bool, cmd: u8, idx in 0u8..8, popts in 0u8..64, paylen in 0u32..(1 << 18)) {
            // `timer1` is bit 1 of the 82575 `idx` field: a driver sets one or the other.
            let idx = if timer1 { idx | 2 } else { idx & !2 };
            let d = TxData { addr, len, tstamp, tstamp_reg: reg, timer1, cmd: TxCmd(cmd), idx, popts, paylen };
            prop_assert_eq!(TxData::decode(&d.encode()), d);
        }

        #[test]
        fn context_roundtrip(iplen in 0u16..512, maclen in 0u8..128, vlan: u16, seed: u32, ipv4: bool, l4 in 0u32..4, idx in 0u8..8, l4len: u8, mss: u16) {
            let c = TxContext { iplen, maclen, vlan, launch_time: seed, ipv4, l4: L4Type::from_bits(l4), idx, first: seed & 1 != 0, l4len, mss };
            let b = c.encode();
            prop_assert_eq!(TxContext::decode(&b), c);
            prop_assert_eq!(tx_desc_kind(&b), TxDescKind::Context);
        }
    }
}
