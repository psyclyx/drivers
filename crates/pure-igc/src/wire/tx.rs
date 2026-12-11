//! Advanced transmit descriptors (Linux `igc_base.h`
//! `union igc_adv_tx_desc`, `struct igc_adv_tx_context_desc`;
//! `igc_main.c` `igc_tx_ctxtdesc()`, `igc_tso()`, `igc_tx_csum()`,
//! `igc_tx_cmd_type()`, `igc_tx_olinfo_status()`, `igc_tx_map()`).
//!
//! Two 16-byte layouts share one ring, told apart by `DTYP` in bits 23:20
//! of the third dword (`DEXT`, bit 29, set in both):
//!
//! * [`TxContext`] (`DTYP` = 2): MAC/IP header lengths, VLAN tag, launch
//!   time, L4 type, MSS, L4 header length, the Qbv "first" flag.
//! * [`TxData`] (`DTYP` = 3): buffer address, length, command byte,
//!   timestamp request and register, payload length and the `POPTS`
//!   checksum requests. The hardware writes `DD` into bit 0 of the fourth
//!   dword of a descriptor with `RS`.
//!
//! Same layout as `pure_igb::wire::tx` except where noted on the fields.

use pure_hw::bitfield;

use super::{DESC_SIZE, le32, le64, put32, put64};

bitfield! {
    /// Descriptor command byte (`IGC_ADVTXD_DCMD_*` >> 24).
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

/// `IGC_TXD_POPTS_IXSM`: insert IPv4 checksum (`olinfo_status` bit 8).
pub const POPTS_IXSM: u8 = 0x01;
/// `IGC_TXD_POPTS_TXSM`: insert L4 checksum (`olinfo_status` bit 9).
pub const POPTS_TXSM: u8 = 0x02;
/// `IGC_TXD_STAT_DD` in `wb.status`.
pub const STAT_DD: u32 = 0x1;
/// Byte offset of `wb.status`.
pub const STATUS_OFFSET: usize = 12;
/// `IGC_ADVTXD_DTYP_CTXT >> 20`.
pub const DTYP_CTXT: u32 = 2;
/// `IGC_ADVTXD_DTYP_DATA >> 20`.
pub const DTYP_DATA: u32 = 3;
/// `IGC_ADVTXD_MAC_TSTAMP`: bit 19 of `cmd_type_len`.
pub const MAC_TSTAMP: u32 = 0x0008_0000;
/// `IGC_ADVTXD_TSTAMP_REG_*`: bits 17:16 of `cmd_type_len` select which
/// of the four `TXSTMP` register pairs latches the timestamp.
pub const TSTAMP_REG_SHIFT: u32 = 16;
/// `IGC_TXD_PTP2_TIMER_1`: `olinfo_status` bit 5, timestamp with the
/// second (free-running) timer.
pub const PTP2_TIMER_1: u32 = 0x20;
/// `IGC_ADVTXD_TSN_CNTX_FIRST`: `mss_l4len_idx` bit 7, this frame is the
/// first of a new Qbv cycle.
pub const TSN_CNTX_FIRST: u32 = 0x80;
/// Largest `PAYLEN` (18 bits above `IGC_ADVTXD_PAYLEN_SHIFT`).
pub const MAX_PAYLEN: u32 = (1 << 18) - 1;
/// Largest `IPLEN` (9 bits; `IGC_MAX_NETWORK_HDR_LEN`).
pub const MAX_IPLEN: u16 = 0x1FF;
/// Largest `MACLEN` (7 bits; `IGC_MAX_MAC_HDR_LEN`).
pub const MAX_MACLEN: u8 = 0x7F;

/// L4 protocol in a context descriptor (`IGC_ADVTXD_TUCMD_L4T_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum L4Type {
    /// UDP (0).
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

/// An advanced transmit context descriptor (`struct igc_adv_tx_context_desc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxContext {
    /// IP header length (`vlan_macip_lens` bits 8:0): L4 offset minus L3
    /// offset.
    pub iplen: u16,
    /// MAC header length (bits 15:9): the network header offset.
    pub maclen: u8,
    /// VLAN tag to insert (bits 31:16).
    pub vlan: u16,
    /// Launch time (`launch_time`, the I225's use of igb's
    /// `seqnum_seed`): nanoseconds into the Qbv cycle, 0 for "now".
    pub launch_time: u32,
    /// IPv4 (`TUCMD_IPV4`) rather than IPv6.
    pub ipv4: bool,
    /// L4 protocol (`TUCMD_L4T_*`).
    pub l4: L4Type,
    /// Context index (`mss_l4len_idx` bits 6:4; `IGC_RING_FLAG_TX_CTX_IDX`,
    /// which Linux never sets on igc).
    pub idx: u8,
    /// First frame of a Qbv cycle (`IGC_ADVTXD_TSN_CNTX_FIRST`).
    pub first: bool,
    /// L4 header length (bits 15:8 of `mss_l4len_idx`), TSO only.
    pub l4len: u8,
    /// Segment size (bits 31:16), TSO only.
    pub mss: u16,
}

impl TxContext {
    /// `igc_tx_csum()`: the context for inserting one L4 checksum.
    /// `l3_offset` is the network header offset, `l4_offset` the transport
    /// header offset.
    #[inline]
    #[must_use]
    pub const fn checksum(l3_offset: u8, l4_offset: u8, l4: L4Type, vlan: u16) -> Self {
        Self {
            iplen: (l4_offset as u16).saturating_sub(l3_offset as u16),
            maclen: l3_offset,
            vlan,
            launch_time: 0,
            ipv4: false,
            l4,
            idx: 0,
            first: false,
            l4len: 0,
            mss: 0,
        }
    }

    /// `igc_tx_csum()`'s `no_csum` path: a context that only carries the
    /// VLAN tag (and the network offset, 0 here).
    #[inline]
    #[must_use]
    pub const fn vlan_only(vlan: u16) -> Self {
        Self::checksum(0, 0, L4Type::Udp, vlan)
    }

    /// `igc_tso()`: the context for TCP segmentation. `hdr_len` is the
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
            ipv4,
            l4: L4Type::Tcp,
            idx: 0,
            first: false,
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

/// An advanced transmit data descriptor (`union igc_adv_tx_desc`, read
/// format).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxData {
    /// Buffer address.
    pub addr: u64,
    /// Bytes in this buffer (`DTALEN`, 16 bits).
    pub len: u16,
    /// Take a hardware timestamp (`IGC_ADVTXD_MAC_TSTAMP`).
    pub tstamp: bool,
    /// Which `TXSTMP` register pair latches it (0..4,
    /// `IGC_ADVTXD_TSTAMP_REG_*`).
    pub tstamp_reg: u8,
    /// Use the second timer (`IGC_TXD_PTP2_TIMER_1`).
    pub timer1: bool,
    /// Command byte (`DCMD`).
    pub cmd: TxCmd,
    /// `POPTS` (`IXSM`/`TXSM`; bits 13:12 of `olinfo_status` are the
    /// frame-preemption `SMD` type).
    pub popts: u8,
    /// Payload length (`PAYLEN`, 18 bits): the frame length, less the
    /// headers for TSO. Only meaningful on the first descriptor of a frame.
    pub paylen: u32,
}

impl TxData {
    /// `cmd_type_len`: `DTALEN | TSTAMP_REG | TSTAMP | DTYP_DATA | DCMD << 24`.
    #[inline]
    #[must_use]
    pub const fn cmd_type_len(&self) -> u32 {
        (self.len as u32)
            | ((self.tstamp_reg as u32 & 3) << TSTAMP_REG_SHIFT)
            | if self.tstamp { MAC_TSTAMP } else { 0 }
            | (DTYP_DATA << 20)
            | ((self.cmd.0 as u32) << 24)
    }
    /// `olinfo_status`: `TIMER_1 | POPTS << 8 | PAYLEN << 14`.
    #[inline]
    #[must_use]
    pub const fn olinfo_status(&self) -> u32 {
        (if self.timer1 { PTP2_TIMER_1 } else { 0 })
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
            popts: ((oli >> 8) & 0x3F) as u8,
            paylen: oli >> 14,
        }
    }
}

/// What kind of descriptor 16 bytes hold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxDescKind {
    /// Legacy (`DEXT` clear); igc never writes one, the model rejects it.
    Legacy,
    /// Advanced context (`DEXT`, `DTYP` 2).
    Context,
    /// Advanced data (`DEXT`, `DTYP` 3).
    Data,
    /// `DEXT` with another `DTYP`.
    Unknown,
}

/// Classify a descriptor by `DEXT` and `DTYP` of the third dword.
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
    le32(b, STATUS_OFFSET) & STAT_DD != 0
}

/// The write-back a device performs on a data descriptor with `RS`: set
/// `DD` in `wb.status` (Linux reads only that bit).
#[inline]
pub fn tx_desc_set_done(b: &mut [u8; DESC_SIZE]) {
    let s = le32(b, STATUS_OFFSET) | STAT_DD;
    put32(b, STATUS_OFFSET, s);
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        let bit = |f| u32::from(TxCmd(0).with(f, 1).0) << 24;
        assert_eq!(bit(TxCmd::EOP), 0x0100_0000);
        assert_eq!(bit(TxCmd::IFCS), 0x0200_0000);
        assert_eq!(bit(TxCmd::RS), 0x0800_0000);
        assert_eq!(bit(TxCmd::DEXT), 0x2000_0000);
        assert_eq!(bit(TxCmd::VLE), 0x4000_0000);
        assert_eq!(bit(TxCmd::TSE), 0x8000_0000);
        assert_eq!(DTYP_CTXT << 20, 0x0020_0000);
        assert_eq!(DTYP_DATA << 20, 0x0030_0000);
        // igc_tx_csum: TCP on IPv4 at 14, L4 at 34.
        let k = TxContext::checksum(14, 34, L4Type::Tcp, 0);
        assert_eq!(k.vlan_macip_lens(), 0x14 | (14 << 9));
        assert_eq!(k.type_tucmd(), 0x2020_0800);
        assert_eq!(k.mss_l4len_idx(), 0);
        // igc_tso: IPv4, 54 header bytes, MSS 1448.
        let t = TxContext::tso(true, 14, 34, 54, 1448, 0x123);
        assert_eq!(t.type_tucmd(), 0x2020_0C00);
        assert_eq!(t.mss_l4len_idx(), (20 << 8) | (1448 << 16));
        let fst = TxContext {
            first: true,
            launch_time: 0x1234,
            ..TxContext::vlan_only(7)
        };
        assert_eq!(fst.mss_l4len_idx(), 0x80);
        assert_eq!(TxContext::decode(&fst.encode()), fst);
        let d = TxData {
            addr: 0x1234_5678_9abc,
            len: 1514,
            tstamp: true,
            tstamp_reg: 3,
            timer1: true,
            cmd: TxCmd(0)
                .with(TxCmd::EOP, 1)
                .with(TxCmd::IFCS, 1)
                .with(TxCmd::RS, 1)
                .with(TxCmd::DEXT, 1),
            popts: POPTS_TXSM | POPTS_IXSM,
            paylen: 1514,
        };
        assert_eq!(d.cmd_type_len(), 0x2B3B_05EA);
        assert_eq!(d.olinfo_status(), 0x20 | (3 << 8) | (1514 << 14));
        let b = d.encode();
        assert_eq!(tx_desc_kind(&b), TxDescKind::Data);
        assert_eq!(tx_desc_kind(&k.encode()), TxDescKind::Context);
        assert_eq!(tx_desc_kind(&[0; 16]), TxDescKind::Legacy);
        let mut unknown = [0u8; 16];
        put32(&mut unknown, 8, (1 << 29) | (1 << 20));
        assert_eq!(tx_desc_kind(&unknown), TxDescKind::Unknown);
        assert!(!tx_desc_done(&b));
        let mut b2 = b;
        tx_desc_set_done(&mut b2);
        assert!(tx_desc_done(&b2));
        assert_eq!(L4Type::from_bits(7), L4Type::Reserved);
    }

    proptest! {
        #[test]
        fn data_roundtrip(addr: u64, len: u16, tstamp: bool, reg in 0u8..4, timer1: bool, cmd: u8, popts in 0u8..64, paylen in 0u32..(1 << 18)) {
            let d = TxData { addr, len, tstamp, tstamp_reg: reg, timer1, cmd: TxCmd(cmd), popts, paylen };
            prop_assert_eq!(TxData::decode(&d.encode()), d);
        }

        #[test]
        fn context_roundtrip(iplen in 0u16..512, maclen in 0u8..128, vlan: u16, lt: u32, ipv4: bool, l4 in 0u32..4, idx in 0u8..8, first: bool, l4len: u8, mss: u16) {
            let c = TxContext { iplen, maclen, vlan, launch_time: lt, ipv4, l4: L4Type::from_bits(l4), idx, first, l4len, mss };
            let b = c.encode();
            prop_assert_eq!(TxContext::decode(&b), c);
            prop_assert_eq!(tx_desc_kind(&b), TxDescKind::Context);
        }
    }
}
