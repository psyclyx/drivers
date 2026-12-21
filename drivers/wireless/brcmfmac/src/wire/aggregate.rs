//! IPC revision 9 aggregated data descriptors.
//!
//! linux: `include/{bcmpcie,bcmmsgbuf}.h` pcie_aggr_sh_t,
//! host_rxbuf_post_aggr, host_txbuf_cmpl_aggr and host_rxbuf_cmpl_aggr.
//! Aggregate completion records fill one or two ordinary ring slots.
//! A second slot has no common header, phase or sequence fields.
use super::message::{Response, Submission, kind};
use crate::{Depths, Fault, Features, Invalid, Result, Unsupported};
use hw::Segment;

const TX_FIRST: u8 = 4;
const RX_FIRST: u8 = 2;
/// Packet IDs in a TX head plus one extension.
pub const MAX_TX: u8 = TX_FIRST + 6;
/// Packet records in an RX head plus one extension.
pub const MAX_RX: u8 = RX_FIRST + 5;

hw::flags! {
    /// Optional hostcap fields. Each direction can negotiate independently.
    pub struct Aggregation(u8){
        /// Post two receive buffers in one submission.
        POST=1,"PCIE_AGGR_WI_RXPOST";
        /// Return up to ten TX packet IDs for one flow.
        TX=2,"PCIE_AGGR_WI_TXCPL";
        /// Deliver up to seven frames for one interface.
        RX=3,"PCIE_AGGR_WI_RXCPL";
    }
}

/// Aggregation capabilities and negotiated packet limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    modes: Aggregation,
    tx: u8,
    rx: u8,
}
impl Limits {
    /// Ordinary one-packet work items only.
    pub const NONE: Self = Self {
        modes: Aggregation::NONE,
        tx: 0,
        rx: 0,
    };
    /// Decode the device's flags, txcpl_max and rxcpl_max. Unknown
    /// formats or out-of-range maxima keep the affected ring in
    /// single-packet mode. Completion extensions occupy every byte so
    /// require DMA indices without trailing sequence or XOR markers.
    #[must_use]
    pub fn advertised(features: Features, flags: u8, tx: u8, rx: u8) -> Self {
        let flags = Aggregation(flags);
        let mut result = Self::NONE;
        if flags.contains(Aggregation::POST) {
            result.modes |= Aggregation::POST;
        }
        if features.contains(Features::DMA_INDEX)
            && !features.intersects(Features::SEQUENCE | Features::XOR)
        {
            if flags.contains(Aggregation::TX) && (1..=MAX_TX).contains(&tx) {
                result.modes |= Aggregation::TX;
                result.tx = tx;
            }
            if flags.contains(Aggregation::RX) && (1..=MAX_RX).contains(&rx) {
                result.modes |= Aggregation::RX;
                result.rx = rx;
            }
        }
        result
    }
    /// Enabled directions.
    #[must_use]
    pub const fn modes(self) -> Aggregation {
        self.modes
    }
    /// TX packet IDs per aggregate, zero if disabled.
    #[must_use]
    pub const fn max_tx(self) -> u8 {
        self.tx
    }
    /// Receive records per aggregate, zero if disabled.
    #[must_use]
    pub const fn max_rx(self) -> u8 {
        self.rx
    }
    /// Select an advertised subset. A ring with extensions needs
    /// two usable slots and one sentinel.
    pub fn select(self, modes: Aggregation, depths: Depths) -> Result<Self> {
        if !self.modes.contains(modes) {
            return Err(Unsupported::Ipc.into());
        }
        let tx = if modes.contains(Aggregation::TX) {
            self.tx
        } else {
            0
        };
        let rx = if modes.contains(Aggregation::RX) {
            self.rx
        } else {
            0
        };
        if (tx > TX_FIRST && depths.tx < 3) || (rx > RX_FIRST && depths.rx < 3) {
            return Err(Invalid::Config.into());
        }
        Ok(Self { modes, tx, rx })
    }
}

/// Encode two non-overlapping, writable buffers. The ring cursor
/// supplies phase and epoch using [Submission::position].
pub fn pair(ids: [u32; 2], segments: [Segment; 2]) -> Result<Submission> {
    if ids[0] == ids[1] || ids.contains(&0) {
        return Err(Invalid::Token.into());
    }
    let mut item = Submission::new(kind::RX_PAIR, 2, 0);
    for (i, segment) in segments.iter().enumerate() {
        let len = u16::try_from(segment.len).map_err(|_| Invalid::Dma)?;
        if len == 0 || segment.addr.0.checked_add(u64::from(len) - 1).is_none() {
            return Err(Invalid::Dma.into());
        }
        let off = 4 + i * 2;
        item.0[off..off + 2].copy_from_slice(&len.to_le_bytes());
        let off = 8 + i * 4;
        item.0[off..off + 4].copy_from_slice(&ids[i].to_le_bytes());
        let off = 16 + i * 8;
        item.0[off..off + 8].copy_from_slice(&segment.addr.0.to_le_bytes());
    }
    let [a, b] = segments;
    if a.addr.0 <= b.addr.0 + (u64::from(b.len) - 1)
        && b.addr.0 <= a.addr.0 + (u64::from(a.len) - 1)
    {
        return Err(Invalid::Dma.into());
    }
    Ok(item)
}

/// Decoded aggregate header. A second descriptor is required exactly
/// when [Self::extended] reports true.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    first: [u8; 24],
    count: u8,
    extended: bool,
}
impl Header {
    /// Validate the type and packet count against negotiated limits.
    pub fn parse(limits: Limits, head: &Response) -> Result<Self> {
        let kind = head.kind();
        let count = head.0[1];
        let (maximum, prefix) = match kind {
            kind::TX_BATCH => (limits.tx, TX_FIRST),
            kind::RX_BATCH => (limits.rx, RX_FIRST),
            _ => (0, 0),
        };
        if count == 0 || count > maximum {
            return Err(Fault::Completion { kind, id: 0 }.into());
        }
        let mut first = [0; 24];
        first.copy_from_slice(&head.0[..24]);
        Ok(Self {
            first,
            count,
            extended: count > prefix,
        })
    }
    /// Number of packet completions to return.
    #[must_use]
    pub const fn count(self) -> u8 {
        self.count
    }
    /// The device must also publish the next slot, possibly after wrap.
    #[must_use]
    pub const fn extended(self) -> bool {
        self.extended
    }
}

/// Private copy of all completion records. A host cannot assume that
/// an extended slot survives another DMA cycle after it is returned.
#[derive(Clone, Copy)]
pub(crate) struct Batch {
    bytes: [u8; 64],
    count: u8,
    next: u8,
}
impl Batch {
    pub(crate) fn new(header: Header, tail: &Response) -> Self {
        let mut bytes = [0; 64];
        // Both layouts have 8 header bytes and 16 payload bytes
        // in the first slot. Extended records start at offset zero.
        bytes[..24].copy_from_slice(&header.first);
        if header.extended() {
            bytes[24..].copy_from_slice(&tail.0);
        }
        Self {
            bytes,
            count: header.count,
            next: 0,
        }
    }
    pub(crate) const fn count(&self) -> u8 {
        self.count
    }
    pub(crate) fn take(&mut self) -> Option<Response> {
        if self.next >= self.count {
            return None;
        }
        let mut out = Response([0; 40]);
        let is_tx = self.bytes[0] == kind::TX_BATCH;
        let status = i16::from(self.bytes[5].cast_signed());
        out.0[0] = if is_tx {
            kind::TX_STATUS
        } else {
            kind::RX_DONE
        };
        out.0[1] = self.bytes[4];
        out.0[8..10].copy_from_slice(&status.to_le_bytes());
        out.0[10..12].copy_from_slice(&self.bytes[6..8]);
        let i = usize::from(self.next);
        if is_tx {
            let at = 8 + i * 4;
            out.0[4..8].copy_from_slice(&self.bytes[at..at + 4]);
            // linux: dhd_prot_txstatus_process_each_aggr_item consumes
            // the low packet-fate bits of the common status.
            out.0[14] = self.bytes[5];
        } else {
            let at = 8 + i * 8;
            let record = &self.bytes[at..at + 8];
            out.0[4..8].copy_from_slice(&record[4..]);
            out.0[14..16].copy_from_slice(&record[2..4]);
            out.0[16] = record[0];
            // Normalize RCSUM_VALID_AGGR to ordinary RCSUM_VALID.
            if record[1] & 1 != 0 {
                out.0[19] = 8;
            }
        }
        self.next += 1;
        Some(out)
    }
    pub(crate) const fn empty(&self) -> bool {
        self.next == self.count
    }
}
