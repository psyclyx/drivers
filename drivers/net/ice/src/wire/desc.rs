//! LAN data descriptors (Linux `ice_lan_tx_rx.h`: `struct ice_tx_desc`,
//! `struct ice_tx_ctx_desc`, `union ice_32b_rx_flex_desc`,
//! `struct ice_32b_rx_flex_desc_nic`; `ice_txrx_lib.h` `ice_build_ctob()`;
//! `ice_txrx.c` `ice_tx_csum()`, `ice_tso()`, `ice_tx_map()`,
//! `ice_clean_tx_irq()`, `ice_clean_rx_irq()`; `ice_txrx_lib.c`
//! `ice_rx_csum()`).
//!
//! Tx descriptors are 16 bytes: an address and one quadword of type,
//! command, header offsets, size and VLAN tag. The hardware marks a
//! descriptor done by writing `DTYPE = 0xF` into it. Rx descriptors are
//! the 32-byte flexible format (`RXDID` 2, the "NIC" profile the driver
//! selects in `QRXFLXP_CNTXT`): read format is the buffer address, write
//! back carries the length, packet type, status/error bits, VLAN tag and
//! RSS hash. `DD` is bit 0 of the second quadword, which in read format
//! is the header address the driver writes as zero.

use hw::bitfield;

/// Bytes per Tx descriptor.
pub const TX_DESC_SIZE: usize = 16;
/// `log2(TX_DESC_SIZE)`.
pub const TX_DESC_SHIFT: u8 = 4;
/// Bytes per (32-byte flex) Rx descriptor.
pub const RX_DESC_SIZE: usize = 32;
/// `log2(RX_DESC_SIZE)`.
pub const RX_DESC_SHIFT: u8 = 5;

/// `ICE_TX_DESC_DTYPE_DATA`.
pub const DTYPE_DATA: u64 = 0x0;
/// `ICE_TX_DESC_DTYPE_CTX`.
pub const DTYPE_CTX: u64 = 0x1;
/// `ICE_TX_DESC_DTYPE_DESC_DONE`: written back by hardware.
pub const DTYPE_DESC_DONE: u64 = 0xF;
/// `ICE_TXD_QW1_CMD_S`.
pub const QW1_CMD_S: u32 = 4;
/// `ICE_TXD_QW1_OFFSET_S`.
pub const QW1_OFFSET_S: u32 = 16;
/// `ICE_TXD_QW1_TX_BUF_SZ_S`.
pub const QW1_TX_BUF_SZ_S: u32 = 34;
/// `ICE_TXD_QW1_L2TAG1_S`.
pub const QW1_L2TAG1_S: u32 = 48;
/// `ICE_MAX_DATA_PER_TXD`: the 14-bit size field's limit.
pub const MAX_DATA_PER_TXD: u32 = 16 * 1024 - 1;
/// `ICE_MAX_READ_REQ_SIZE`.
pub const MAX_READ_REQ_SIZE: u32 = 4096;
/// `ICE_MAX_DATA_PER_TXD_ALIGNED`: chunks are cut on 4 KiB boundaries.
pub const MAX_DATA_PER_TXD_ALIGNED: u32 = !(MAX_READ_REQ_SIZE - 1) & MAX_DATA_PER_TXD;

bitfield! {
    /// Tx data descriptor command (`enum ice_tx_desc_cmd_bits`, the 12
    /// bits at `ICE_TXD_QW1_CMD_S`).
    pub struct TxCmd(u16) {
        /// End of packet (`ICE_TX_DESC_CMD_EOP`).
        EOP: [0],
        /// Report status (`RS`).
        RS: [1],
        /// Insert `L2TAG1` (`IL2TAG1`).
        IL2TAG1: [3],
        /// Dummy descriptor (`DUMMY`).
        DUMMY: [4],
        /// Inner IP type (`IIPT`): 1 IPv6, 2 IPv4, 3 IPv4 with checksum.
        IIPT: [5..7],
        /// L4 type (`L4T_EOFT`): 1 TCP, 2 SCTP, 3 UDP.
        L4T: [8..10],
        /// Report event (`RE`).
        RE: [10],
    }
}

/// `ICE_TXD_LAST_DESC_CMD`: `EOP | RS`.
pub const LAST_DESC_CMD: u16 = 0x3;
/// `IIPT` for IPv6.
pub const IIPT_IPV6: u16 = 1;
/// `IIPT` for IPv4 without checksum insertion.
pub const IIPT_IPV4: u16 = 2;
/// `IIPT` for IPv4 with checksum insertion.
pub const IIPT_IPV4_CSUM: u16 = 3;
/// `L4T` TCP.
pub const L4T_TCP: u16 = 1;
/// `L4T` SCTP.
pub const L4T_SCTP: u16 = 2;
/// `L4T` UDP.
pub const L4T_UDP: u16 = 3;

/// The header offsets of a data descriptor (`enum ice_tx_desc_len_fields`):
/// MAC header in 2-byte words, IP and L4 headers in 4-byte words.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxOffsets {
    /// `MACLEN` (7 bits, words).
    pub maclen: u8,
    /// `IPLEN` (7 bits, dwords).
    pub iplen: u8,
    /// `L4LEN` (4 bits, dwords).
    pub l4len: u8,
}

impl TxOffsets {
    /// From byte lengths (`ice_tx_csum()`): `None` if a length is not a
    /// multiple of its unit or exceeds `ICE_TXD_{MAC,IP,L4}LEN_MAX`.
    #[must_use]
    pub const fn from_bytes(l2: u16, l3: u16, l4: u16) -> Option<Self> {
        if !l2.is_multiple_of(2) || !l3.is_multiple_of(4) || !l4.is_multiple_of(4) {
            return None;
        }
        if l2 / 2 > 0x7F || l3 / 4 > 0x7F || l4 / 4 > 0xF {
            return None;
        }
        Some(Self {
            maclen: (l2 / 2) as u8,
            iplen: (l3 / 4) as u8,
            l4len: (l4 / 4) as u8,
        })
    }
    /// The 18-bit `OFFSET` field.
    #[must_use]
    pub const fn bits(self) -> u64 {
        (self.maclen as u64 & 0x7F)
            | ((self.iplen as u64 & 0x7F) << 7)
            | ((self.l4len as u64 & 0xF) << 14)
    }
    /// From the field.
    #[must_use]
    pub const fn from_bits(b: u64) -> Self {
        Self {
            maclen: (b & 0x7F) as u8,
            iplen: ((b >> 7) & 0x7F) as u8,
            l4len: ((b >> 14) & 0xF) as u8,
        }
    }
}

/// A Tx data descriptor (`struct ice_tx_desc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxData {
    /// Buffer address.
    pub addr: u64,
    /// Command.
    pub cmd: TxCmd,
    /// Header offsets.
    pub offsets: TxOffsets,
    /// Buffer size (14 bits).
    pub size: u16,
    /// VLAN tag for `IL2TAG1`.
    pub l2tag1: u16,
}

impl TxData {
    /// `ice_build_ctob()`.
    #[must_use]
    pub const fn qw1(&self) -> u64 {
        DTYPE_DATA
            | ((self.cmd.0 as u64 & 0xFFF) << QW1_CMD_S)
            | (self.offsets.bits() << QW1_OFFSET_S)
            | ((self.size as u64 & 0x3FFF) << QW1_TX_BUF_SZ_S)
            | ((self.l2tag1 as u64) << QW1_L2TAG1_S)
    }
    /// The 16 wire bytes.
    #[must_use]
    pub fn encode(&self) -> [u8; TX_DESC_SIZE] {
        let mut b = [0u8; TX_DESC_SIZE];
        b[0..8].copy_from_slice(&self.addr.to_le_bytes());
        b[8..16].copy_from_slice(&self.qw1().to_le_bytes());
        b
    }
    /// Decode (models).
    #[must_use]
    pub fn decode(b: &[u8; TX_DESC_SIZE]) -> Self {
        let addr = u64::from_le_bytes(b[0..8].try_into().unwrap_or([0; 8]));
        let q = u64::from_le_bytes(b[8..16].try_into().unwrap_or([0; 8]));
        Self {
            addr,
            cmd: TxCmd(((q >> QW1_CMD_S) & 0xFFF) as u16),
            offsets: TxOffsets::from_bits((q >> QW1_OFFSET_S) & 0x3_FFFF),
            size: ((q >> QW1_TX_BUF_SZ_S) & 0x3FFF) as u16,
            l2tag1: (q >> QW1_L2TAG1_S) as u16,
        }
    }
}

/// The descriptor type in the low four bits of the second quadword.
#[must_use]
pub fn tx_dtype(b: &[u8; TX_DESC_SIZE]) -> u64 {
    u64::from(b[8] & 0xF)
}

/// `ICE_TX_CTX_DESC_TSO`.
pub const CTX_CMD_TSO: u64 = 0x01;
/// `ICE_TX_CTX_DESC_IL2TAG2`: insert `L2TAG2` (the outer tag in double
/// VLAN mode).
pub const CTX_CMD_IL2TAG2: u64 = 0x04;
/// `ICE_TXD_CTX_QW1_CMD_S`.
pub const CTX_QW1_CMD_S: u32 = 4;
/// `ICE_TXD_CTX_QW1_TSO_LEN_S`.
pub const CTX_QW1_TSO_LEN_S: u32 = 30;
/// `ICE_TXD_CTX_QW1_MSS_S`.
pub const CTX_QW1_MSS_S: u32 = 50;
/// `ICE_TXD_CTX_MIN_MSS`.
pub const CTX_MIN_MSS: u16 = 64;
/// The largest `TSO_LEN` (18 bits).
pub const MAX_TSO_LEN: u32 = (1 << 18) - 1;

/// TCP segmentation in a context descriptor (`ice_tso()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Tso {
    /// Payload bytes to segment (`TSO_LEN`, 18 bits).
    pub len: u32,
    /// Segment size (`MSS`, 14 bits).
    pub mss: u16,
}

/// A Tx context descriptor (`struct ice_tx_ctx_desc`): TSO
/// (`ice_tso()`) and the outer VLAN tag of double VLAN mode
/// (`ICE_TX_FLAGS_HW_OUTER_SINGLE_VLAN` in `ice_xmit_frame_ring()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxCtx {
    /// Segmentation (`CMD_TSO`).
    pub tso: Option<Tso>,
    /// Tag to insert from `L2TAG2` (`CMD_IL2TAG2`).
    pub l2tag2: Option<u16>,
}

impl TxCtx {
    /// The 16 wire bytes: zero tunnelling, `L2TAG2`, `DTYPE_CTX`, the commands.
    #[must_use]
    pub fn encode(&self) -> [u8; TX_DESC_SIZE] {
        let mut cmd = 0;
        let mut q = DTYPE_CTX;
        if let Some(t) = self.tso {
            cmd |= CTX_CMD_TSO;
            q |= ((u64::from(t.len) & 0x3_FFFF) << CTX_QW1_TSO_LEN_S)
                | ((u64::from(t.mss) & 0x3FFF) << CTX_QW1_MSS_S);
        }
        if self.l2tag2.is_some() {
            cmd |= CTX_CMD_IL2TAG2;
        }
        q |= cmd << CTX_QW1_CMD_S;
        let mut b = [0u8; TX_DESC_SIZE];
        b[4..6].copy_from_slice(&self.l2tag2.unwrap_or(0).to_le_bytes());
        b[8..16].copy_from_slice(&q.to_le_bytes());
        b
    }
    /// Decode (models).
    #[must_use]
    pub fn decode(b: &[u8; TX_DESC_SIZE]) -> Self {
        let q = u64::from_le_bytes(b[8..16].try_into().unwrap_or([0; 8]));
        let cmd = (q >> CTX_QW1_CMD_S) & 0x3FF;
        Self {
            tso: (cmd & CTX_CMD_TSO != 0).then_some(Tso {
                len: ((q >> CTX_QW1_TSO_LEN_S) & 0x3_FFFF) as u32,
                mss: ((q >> CTX_QW1_MSS_S) & 0x3FFF) as u16,
            }),
            l2tag2: (cmd & CTX_CMD_IL2TAG2 != 0).then(|| u16::from_le_bytes([b[4], b[5]])),
        }
    }
}

/// `ICE_RXDID_FLEX_NIC`: the profile the driver programs.
pub const RXDID_FLEX_NIC: u8 = 2;
/// Offset of `status_error0` in a write-back descriptor.
pub const RX_STATUS0_OFFSET: usize = 8;
/// `ICE_RX_FLX_DESC_PKT_LEN_M`.
pub const RX_PKT_LEN_M: u16 = 0x3FFF;
/// `ICE_RX_FLEX_DESC_PTYPE_M`.
pub const RX_PTYPE_M: u16 = 0x3FF;

bitfield! {
    /// `status_error0` (`enum ice_rx_flex_desc_status_error_0_bits`).
    pub struct RxStatus0(u16) {
        /// Descriptor done.
        DD: [0],
        /// End of frame.
        EOF: [1],
        /// Header buffer overflow.
        HBO: [2],
        /// L3 and L4 integrity checked.
        L3L4P: [3],
        /// IP checksum error.
        XSUM_IPE: [4],
        /// L4 checksum error.
        XSUM_L4E: [5],
        /// Outer IP checksum error.
        XSUM_EIPE: [6],
        /// Outer UDP checksum error.
        XSUM_EUDPE: [7],
        /// Loopback.
        LPBK: [8],
        /// IPv6 extension headers.
        IPV6EXADD: [9],
        /// MAC receive error.
        RXE: [10],
        /// CRC present.
        CRCP: [11],
        /// RSS hash valid.
        RSS_VALID: [12],
        /// `L2TAG1` holds a stripped tag.
        L2TAG1P: [13],
    }
}

/// The read format (`union ice_32b_rx_flex_desc.read`): the buffer
/// address, the header address zero (it overlays `DD`).
#[must_use]
pub fn rx_read_desc(pkt_addr: u64) -> [u8; RX_DESC_SIZE] {
    let mut b = [0u8; RX_DESC_SIZE];
    b[0..8].copy_from_slice(&pkt_addr.to_le_bytes());
    b
}

/// A write-back descriptor (`struct ice_32b_rx_flex_desc_nic`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxWriteback {
    /// Profile.
    pub rxdid: u8,
    /// Packet type (10 bits).
    pub ptype: u16,
    /// Bytes written to the buffer (14 bits).
    pub pkt_len: u16,
    /// Status and errors.
    pub status0: RxStatus0,
    /// Stripped VLAN tag.
    pub l2tag1: u16,
    /// RSS hash.
    pub rss_hash: u32,
}

impl RxWriteback {
    /// Decode.
    #[must_use]
    pub fn decode(b: &[u8; RX_DESC_SIZE]) -> Self {
        let u16_at = |o: usize| u16::from_le_bytes([b[o], b[o + 1]]);
        Self {
            rxdid: b[0],
            ptype: u16_at(2) & RX_PTYPE_M,
            pkt_len: u16_at(4) & RX_PKT_LEN_M,
            status0: RxStatus0(u16_at(8)),
            l2tag1: u16_at(10),
            rss_hash: u32::from_le_bytes([b[12], b[13], b[14], b[15]]),
        }
    }
    /// Encode (models).
    #[must_use]
    pub fn encode(&self) -> [u8; RX_DESC_SIZE] {
        let mut b = [0u8; RX_DESC_SIZE];
        b[0] = self.rxdid;
        b[2..4].copy_from_slice(&(self.ptype & RX_PTYPE_M).to_le_bytes());
        b[4..6].copy_from_slice(&(self.pkt_len & RX_PKT_LEN_M).to_le_bytes());
        b[8..10].copy_from_slice(&self.status0.0.to_le_bytes());
        b[10..12].copy_from_slice(&self.l2tag1.to_le_bytes());
        b[12..16].copy_from_slice(&self.rss_hash.to_le_bytes());
        b
    }
}

/// The checksum verdict `ice_rx_csum()` hands the stack.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxChecksum {
    /// Hardware did not check (`L3L4P` clear).
    None,
    /// Checked and good (`CHECKSUM_UNNECESSARY`).
    Good,
    /// Checked and bad (`rx_csum_bad`).
    Bad,
}

/// `ice_rx_csum()` without the packet-type table: `L3L4P` says the
/// hardware looked; any IP, L4, outer IP or outer UDP error is bad.
#[must_use]
pub const fn rx_checksum(s: RxStatus0) -> RxChecksum {
    if !s.is_set(RxStatus0::L3L4P) {
        RxChecksum::None
    } else if s.is_set(RxStatus0::XSUM_IPE)
        || s.is_set(RxStatus0::XSUM_L4E)
        || s.is_set(RxStatus0::XSUM_EIPE)
        || s.is_set(RxStatus0::XSUM_EUDPE)
    {
        RxChecksum::Bad
    } else {
        RxChecksum::Good
    }
}

/// How many data descriptors `len` bytes at `addr` take in `ice_tx_map()`:
/// the first chunk runs to the next 4 KiB boundary past
/// `ICE_MAX_DATA_PER_TXD_ALIGNED`, later chunks are
/// `ICE_MAX_DATA_PER_TXD_ALIGNED`, until what is left fits in
/// `ICE_MAX_DATA_PER_TXD`.
#[must_use]
pub const fn chunks(addr: u64, len: u32) -> u32 {
    let mut size = len;
    let mut n = 1u32;
    let mut max = first_chunk(addr, u32::MAX, true);
    while size > MAX_DATA_PER_TXD {
        size -= max;
        max = MAX_DATA_PER_TXD_ALIGNED;
        n += 1;
    }
    n
}

/// The size of the first chunk `ice_tx_map()` cuts from a segment at
/// `addr` with `left` bytes (the whole segment if it fits).
#[must_use]
pub const fn first_chunk(addr: u64, left: u32, first: bool) -> u32 {
    if left <= MAX_DATA_PER_TXD {
        return left;
    }
    if first {
        MAX_DATA_PER_TXD_ALIGNED + ((addr.wrapping_neg() & (MAX_READ_REQ_SIZE as u64 - 1)) as u32)
    } else {
        MAX_DATA_PER_TXD_ALIGNED
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn ctob_matches_linux() {
        let d = TxData {
            addr: 0x1000,
            cmd: TxCmd(LAST_DESC_CMD).with(TxCmd::IL2TAG1, 1),
            offsets: TxOffsets::from_bytes(14, 20, 20).unwrap(),
            size: 60,
            l2tag1: 5,
        };
        let q = d.qw1();
        assert_eq!(q & 0xF, 0);
        assert_eq!((q >> 4) & 0xFFF, 0xB);
        assert_eq!((q >> 16) & 0x7F, 7);
        assert_eq!((q >> 23) & 0x7F, 5);
        assert_eq!((q >> 30) & 0xF, 5);
        assert_eq!((q >> 34) & 0x3FFF, 60);
        assert_eq!(q >> 48, 5);
        assert_eq!(TxData::decode(&d.encode()), d);
        assert_eq!(MAX_DATA_PER_TXD_ALIGNED, 12 * 1024);
        assert_eq!(TxOffsets::from_bytes(15, 20, 20), None);
    }

    #[test]
    fn rx_writeback_and_checksum() {
        let w = RxWriteback {
            rxdid: 2,
            ptype: 24,
            pkt_len: 1514,
            status0: RxStatus0(0)
                .with(RxStatus0::DD, 1)
                .with(RxStatus0::EOF, 1)
                .with(RxStatus0::L3L4P, 1),
            l2tag1: 0,
            rss_hash: 0xdead_beef,
        };
        assert_eq!(RxWriteback::decode(&w.encode()), w);
        assert_eq!(rx_checksum(w.status0), RxChecksum::Good);
        assert_eq!(
            rx_checksum(w.status0.with(RxStatus0::XSUM_L4E, 1)),
            RxChecksum::Bad
        );
        assert_eq!(rx_read_desc(0x5000)[8], 0);
    }

    proptest! {
        /// `chunks` counts what `ice_tx_map()`'s loop cuts: every piece
        /// at most 16 KiB - 1, summing to the length.
        #[test]
        fn chunking_covers_the_segment(addr in 0u64..(1 << 40), len in 1u32..200_000) {
            let mut left = len;
            let mut n = 0;
            let mut first = true;
            let mut a = addr;
            while left > 0 {
                let c = first_chunk(a, left, first);
                prop_assert!((1..=MAX_DATA_PER_TXD).contains(&c));
                a += u64::from(c);
                left -= c;
                first = false;
                n += 1;
            }
            prop_assert_eq!(n, chunks(addr, len));
        }

        #[test]
        fn ctx_roundtrips(len in 0u32..(1 << 18), mss in 0u16..(1 << 14), tso: bool, tag: Option<u16>) {
            let c = TxCtx { tso: tso.then_some(Tso { len, mss }), l2tag2: tag };
            let b = c.encode();
            prop_assert_eq!(tx_dtype(&b), DTYPE_CTX);
            prop_assert_eq!(TxCtx::decode(&b), c);
        }
    }
}
