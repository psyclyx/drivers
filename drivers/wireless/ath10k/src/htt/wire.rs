//! SNOC 64-bit HTT commands and TLV-firmware events.
//!
//! linux: ath10k/htt.h, ath10k/htt_tx.c, ath10k/htt_rx.c,
//! ath10k/hw.c `ath10k_htt_tx_rssi_enable_wcn3990`.
use crate::{
    Fault, Profile, Result,
    ce::valid_range,
    error::{FRAME, MEMORY},
};
use hw::{BusAddr, ByteSource};

/// VERSION_REQ, padded to one dword.
pub const VERSION_REQ: [u8; 4] = [0; 4];
/// HTT_H2T_MSG_TYPE_TX_FRM. May carry an inclusive HTC length.
pub(crate) const TX_FRAME: u8 = 1;
/// HTT_RX_BUF_SIZE.
pub const RX_BYTES: usize = 2048;
/// Number of eight-byte fragments in an extended TX descriptor.
pub const FRAGMENTS: usize = 6;
/// Size of `htt_msdu_ext_desc_64` including the TSO and checksum words.
pub const EXT_BYTES: usize = 24 + FRAGMENTS * 8;
/// Maximum prefetch preceding four-byte rounding.
pub const PREFETCH: u16 = 50;

/// Section offsets of the WCN3990 v2 RX descriptor, in bytes. They are
/// sent to firmware as word offsets.
pub mod offset {
    /// Attention word including ownership.
    pub const ATTENTION: usize = 4;
    /// Per-ring chaining counts.
    pub const FRAG_INFO: usize = 8;
    /// Address search, sequence number, PN and TID.
    pub const MPDU_START: usize = 16;
    /// MSDU length, CRC, decapsulation and protocol.
    pub const MSDU_START: usize = 28;
    /// Checksums and aggregate boundaries.
    pub const MSDU_END: usize = 48;
    /// MPDU completion.
    pub const MPDU_END: usize = 104;
    /// PHY signal and rate.
    pub const PPDU_START: usize = 108;
    /// EVM, timestamps and PHY error status.
    pub const PPDU_END: usize = 148;
    /// Sixty-four bytes of captured MAC headers.
    pub const MAC: usize = 296;
    /// Start of the first MSDU.
    pub const PAYLOAD: usize = 360;
}

// linux: qcacld-3.0/core/dp/htt/htt_internal.h, RX_STD_DESC_SIZE
// and HTT_RX_BUF_SIZE. HeliumPlus reserves 256 bytes of MAC status,
// then rounds the total with 1560 bytes of payload to a cache line.
impl Profile {
    /// Start of a normal MSDU in its first receive buffer, in bytes.
    #[must_use]
    pub const fn payload_offset(self) -> usize {
        match self {
            Self::Ath10k => offset::PAYLOAD,
            Self::Adrastea { .. } => offset::MAC + 256,
        }
    }
    /// DMA allocation and advertised stride of one receive buffer.
    #[must_use]
    pub const fn slot_bytes(self) -> usize {
        match self {
            Self::Ath10k => RX_BYTES,
            Self::Adrastea { .. } => (self.payload_offset() + 1560).next_multiple_of(64),
        }
    }
    /// Whether the target populates the PHY status sections.
    #[must_use]
    pub const fn phy(self) -> bool {
        matches!(self, Self::Ath10k | Self::Adrastea { extended: true, .. })
    }
    /// Size of the fragment bank message. The ICNSS2 layout ends
    /// after four 64-bit bank pointers and four descriptor ID ranges.
    #[must_use]
    pub const fn bank_bytes(self) -> usize {
        match self {
            Self::Ath10k => 64,
            Self::Adrastea { .. } => 4 + 4 * 8 + 4 * 4,
        }
    }
    /// Flow steering command, sent even when disabled on ICNSS2.
    /// linux: htt_h2t.c htt_h2t_rx_ring_rfs_cfg_msg_ll, fw/htt.h.
    pub fn rfs(self) -> Result<Option<[u8; 4]>> {
        if !self.valid() {
            return Err(crate::Invalid::Ring.into());
        }
        Ok(match self {
            Self::Ath10k => None,
            Self::Adrastea {
                steering,
                max_msdus,
                ..
            } => Some([0x0f, u8::from(steering), max_msdus, 0]),
        })
    }
}

/// Maximum aggregate size, in subframes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Aggregation {
    /// Maximum MPDUs in one A-MPDU.
    pub ampdu: u8,
    /// Maximum MSDUs in one A-MSDU.
    pub amsdu: u8,
}
impl Aggregation {
    /// linux: ATH10K_HTT_MAX_NUM_AMPDU_DEFAULT, ATH10K_HTT_MAX_NUM_AMSDU_DEFAULT.
    pub const LINUX: Self = Self {
        ampdu: 64,
        amsdu: 3,
    };
    /// AGGR_CFG v2.
    pub fn command(self) -> Result<[u8; 4]> {
        if !(1..=64).contains(&self.ampdu) || !(1..=31).contains(&self.amsdu) {
            return Err(FRAME);
        }
        Ok([5, self.ampdu, self.amsdu, 0])
    }
}

/// FRAG_DESC_BANK_CFG for one contiguous bank, without peer-pull flow
/// control. IDs run from zero to `entries - 1`.
pub fn bank(base: BusAddr, entries: u16) -> Result<[u8; 64]> {
    if !base.is_aligned(8) || base.0 == 0 || !valid_range(base, usize::from(entries) * EXT_BYTES) {
        return Err(MEMORY);
    }
    let mut out = [0u8; 64];
    out[0] = 6;
    out[2] = 1;
    out[3] = EXT_BYTES as u8;
    out[4..12].copy_from_slice(&base.0.to_le_bytes());
    out[38..40].copy_from_slice(&(entries - 1).to_le_bytes());
    out[60] = 1; // HTT_TX_Q_STATE_ENTRY_SIZE
    Ok(out)
}

/// RX_RING_CFG. All WCN3990 receive descriptor sections enabled.
/// `tail` can be zero at setup if the host posts buffers later.
pub fn ring(index: BusAddr, base: BusAddr, entries: u16, tail: u16) -> Result<[u8; 48]> {
    ring_for(Profile::Ath10k, index, base, entries, tail)
}

/// RX_RING_CFG with the selected descriptor size and DMA section enables.
pub fn ring_for(
    profile: Profile,
    index: BusAddr,
    base: BusAddr,
    entries: u16,
    tail: u16,
) -> Result<[u8; 48]> {
    use offset::{
        ATTENTION, FRAG_INFO, MAC, MPDU_END, MPDU_START, MSDU_END, MSDU_START, PPDU_END, PPDU_START,
    };
    if !profile.valid() {
        return Err(crate::Invalid::Ring.into());
    }
    if !entries.is_power_of_two()
        || !(128..=2048).contains(&entries)
        || tail >= entries
        || !base.is_aligned(8)
        || !valid_range(base, usize::from(entries) * 8)
        || !index.is_aligned(4)
        || !valid_range(index, 4)
    {
        return Err(MEMORY);
    }
    let mut out = [0u8; 48];
    out[0] = 2;
    out[1] = 1;
    out[4..12].copy_from_slice(&index.0.to_le_bytes());
    out[12..20].copy_from_slice(&base.0.to_le_bytes());
    out[20..22].copy_from_slice(&entries.to_le_bytes());
    out[22..24].copy_from_slice(&(profile.slot_bytes() as u16).to_le_bytes());
    // Basic delivery enables payload, MPDU and MSDU sections,
    // attention, fragments, unicast and multicast traffic.
    let flags = if profile.phy() { u16::MAX } else { 0x0ff2 };
    out[24..26].copy_from_slice(&flags.to_le_bytes());
    out[26..28].copy_from_slice(&tail.to_le_bytes());
    let offsets = [
        MAC,
        profile.payload_offset(),
        PPDU_START,
        PPDU_END,
        MPDU_START,
        MPDU_END,
        MSDU_START,
        MSDU_END,
        ATTENTION,
        FRAG_INFO,
    ];
    for (dst, offset) in out[28..].as_chunks_mut::<2>().0.iter_mut().zip(offsets) {
        *dst = ((offset / 4) as u16).to_le_bytes();
    }
    Ok(out)
}

/// Target response to the version command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Version {
    /// Supported major versions are 2 and 3.
    pub major: u8,
    /// Minor firmware revision.
    pub minor: u8,
}
impl Version {
    /// linux: ath10k_htt_verify_version.
    pub const fn supported(self) -> bool {
        matches!(self.major, 2 | 3)
    }
    /// The Adrastea setup sequence uses RFS_CONFIG, added in HTT 3.31.
    pub const fn supported_for(self, profile: Profile) -> bool {
        match profile {
            Profile::Ath10k => self.supported(),
            Profile::Adrastea { .. } => self.major == 3 && self.minor >= 31,
        }
    }
}

pub use super::completion::{Completion, Completions, Status};

/// One 64-bit in-order RX record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Address {
    /// DMA address of the buffer.
    pub addr: BusAddr,
    /// Length of this MSDU.
    pub len: u16,
    /// Firmware receive descriptor flags.
    pub flags: u8,
}
/// A validated physical-address RX_IN_ORD_PADDR_IND.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ordered<'a> {
    /// Peer ID.
    pub peer: u16,
    /// Virtual interface.
    pub vdev: u8,
    /// Traffic identifier.
    pub tid: u8,
    /// Firmware supplied a compact offload header.
    pub offload: bool,
    /// MPDU fragment indication.
    pub fragment: bool,
    records: &'a [[u8; 12]],
}
impl<'a> Ordered<'a> {
    fn parse(b: &'a [u8]) -> Result<Self> {
        let err = Fault::Htt(0x12);
        if b.len() < 8 {
            return Err(err.into());
        }
        let n = usize::from(b.u16_at(6));
        let records = b.get(8..8 + n * 12).ok_or(err)?.as_chunks::<12>().0;
        Ok(Self {
            peer: b.u16_at(2),
            vdev: b[4],
            tid: b[1] & 31,
            offload: b[1] & 32 != 0,
            fragment: b[1] & 64 != 0,
            records,
        })
    }
    /// Records in delivery order. This may be different from ring order.
    #[inline]
    pub fn records(self) -> impl ExactSizeIterator<Item = Address> + Clone + 'a {
        self.records.iter().map(|r| Address {
            addr: BusAddr(r.u64_at(0)),
            len: r.u16_at(8),
            flags: r[10],
        })
    }
}

/// Sequential-ring indication for firmware without full reordering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sequential {
    /// Peer ID.
    pub peer: u16,
    /// Traffic identifier.
    pub tid: u8,
    /// Count of MPDUs, each possibly aggregating several MSDUs.
    pub mpdus: u16,
    /// Fragment indication.
    pub fragment: bool,
}
impl Sequential {
    fn parse(b: &[u8]) -> Result<Self> {
        let err = Fault::Htt(b[0]);
        let fragment = b[0] == 0xa;
        let mpdus = if fragment {
            if b.len() < 12 || b.len() - 12 < usize::from(b.u16_at(8)) {
                return Err(err.into());
            }
            1
        } else {
            if b.len() < 48 {
                return Err(err.into());
            }
            let n = usize::from(b[7]);
            let off = 48 + usize::from(b.u16_at(44)).next_multiple_of(4);
            let ranges = b.get(off..off + n * 4).ok_or(err)?;
            ranges
                .as_chunks::<4>()
                .0
                .iter()
                .map(|r| u16::from(r[0]))
                .sum()
        };
        Ok(Self {
            peer: b.u16_at(2),
            tid: b[1] & 31,
            mpdus,
            fragment,
        })
    }
}

/// A peer identity shared with WMI.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peer {
    /// Firmware peer ID.
    pub id: u16,
    /// Virtual interface.
    pub vdev: u8,
    /// Station MAC.
    pub mac: [u8; 6],
}
/// Block acknowledgement session state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlockAck {
    /// Firmware peer ID.
    pub peer: u16,
    /// Traffic identifier.
    pub tid: u8,
    /// Admission window, absent for removal.
    pub window: Option<u8>,
}
/// TLV-firmware T2H event, beginning with the message type octet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event<'a> {
    /// VERSION_CONF.
    Version(Version),
    /// PEER_MAP.
    Peer(Peer),
    /// PEER_UNMAP.
    Unmap(u16),
    /// RX_ADDBA or RX_DELBA.
    BlockAck(BlockAck),
    /// Data TX statuses.
    Tx(Completions<'a>),
    /// In-order receive list.
    Ordered(Ordered<'a>),
    /// Sequential receive count.
    Sequential(Sequential),
    /// Packet log via HTT.
    Log(super::stats::Log<'a>),
    /// STATS_CONF.
    Statistics(super::stats::Confirmation<'a>),
    /// EXT_STATS_CONF.
    Extended(super::stats::Extended<'a>),
    /// PPDU_STATS_IND or PEER_STATS_IND.
    Ppdu(super::stats::Ppdu<'a>),
    /// WDI operation acknowledgement, counters or quota report.
    Offload(crate::wdi::Response),
    /// Channel change, frequencies in MHz and firmware PHY mode.
    Channel([u32; 4]),
    /// Other message. The slice includes the type byte.
    Other(&'a [u8]),
}

impl<'a> Event<'a> {
    /// Check counted arrays before returning any record.
    #[inline]
    pub fn parse(b: &'a [u8]) -> Result<Self> {
        let tag = *b.first().ok_or(Fault::Htt(0xff))?;
        if b.len() < 4 {
            return Err(Fault::Htt(tag).into());
        }
        Ok(match tag {
            0 => Self::Version(Version {
                minor: b[1],
                major: b[2],
            }),
            1 | 0xa => Self::Sequential(Sequential::parse(b)?),
            3 if b.len() >= 12 => Self::Peer(Peer {
                id: b.u16_at(2),
                vdev: b[1],
                mac: b.array_at(4),
            }),
            4 => Self::Unmap(b.u16_at(2)),
            5 | 6 => Self::BlockAck(BlockAck {
                peer: b.u16_at(2) >> 4,
                tid: b[2] & 15,
                window: (tag == 5).then_some(b[1]),
            }),
            7 => Self::Tx(Completions::parse(b)?),
            8 => Self::Log(super::stats::Log::parse(b)?),
            9 => Self::Statistics(super::stats::Confirmation::parse(b)?),
            0x1c => Self::Extended(super::stats::Extended::parse(b)?),
            0x1d | 0x23 => Self::Ppdu(super::stats::Ppdu::parse(b)?),
            0x12 => Self::Ordered(Ordered::parse(b)?),
            0x14 => Self::Offload(crate::wdi::Response::parse(b)?),
            0x15 if b.len() >= 20 => {
                Self::Channel([b.u32_at(4), b.u32_at(8), b.u32_at(12), b.u32_at(16)])
            }
            3 | 0x15 => return Err(Fault::Htt(tag).into()),
            _ => Self::Other(b),
        })
    }
}
