//! Messages between the host and the part of the firmware that owns the
//! radio's rings (HTT). Each is an array of words.
use crate::rx;

/// `HTT_H2T_MSG_TYPE_VERSION_REQ` with the version of the TCL metadata that
/// [`crate::desc::TclDataCmd`] has. linux: `ath12k_dp_tx_htt_h2t_ver_req_msg()`.
pub const VERSION_REQ: [u32; 2] = [0, 5 | 4 << 8 | 2 << 16];

/// Where a ring is, in bus addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ring {
    /// Of its entries.
    pub base: u64,
    /// Its size in words.
    pub size: u32,
    /// Words of an entry.
    pub entry: u32,
    /// Where the head pointer is written to, by whoever fills the ring.
    pub head: u64,
    /// Where the tail pointer is written to.
    pub tail: u64,
}
/// The rings of which the firmware hears
/// (`ath12k_dp_tx_get_ring_id_type()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RingId {
    /// `HTT_HOST1_TO_FW_RXBUF_RING`: buffers for all radios.
    HostToFwRxBuf,
    /// `HTT_RXDMA_HOST_BUF_RING` of one radio.
    RxDmaHostBuf {
        /// Which radio, from zero.
        mac: u8,
    },
    /// `HTT_RXDMA_NON_MONITOR_DEST_RING`: what the DMA could not deliver.
    RxDmaError {
        /// Which radio, from zero.
        mac: u8,
    },
    /// `HTT_RXDMA_MONITOR_STATUS_RING` of one radio.
    RxDmaMonitorStatus {
        /// Which radio, from zero.
        mac: u8,
    },
}
impl RingId {
    /// Pdev id, ring id and ring type. The radio's own rings count the radios
    /// from one.
    const fn parts(self) -> [u32; 3] {
        const HW_TO_SW: u32 = 0;
        const SW_TO_HW: u32 = 1;
        const SW_TO_SW: u32 = 2;
        match self {
            Self::HostToFwRxBuf => [0, 5, SW_TO_SW],
            Self::RxDmaHostBuf { mac } => [mac as u32 + 1, 0, SW_TO_HW],
            Self::RxDmaError { mac } => [mac as u32 + 1, 7, HW_TO_SW],
            Self::RxDmaMonitorStatus { mac } => [mac as u32 + 1, 1, SW_TO_HW],
        }
    }
}
/// When a ring interrupts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Interrupt {
    /// After so many entries.
    pub batch: u16,
    /// After so many microseconds.
    pub timer_us: u32,
    /// When fewer entries than this are left.
    pub low_threshold: u16,
    /// Bus address to write [`Self::data`] to. Zero for none.
    pub msi: u64,
    /// What is written there.
    pub data: u32,
}
const fn halves(v: u64) -> [u32; 2] {
    [v as u32, (v >> 32) as u32]
}
/// `HTT_H2T_MSG_TYPE_SRING_SETUP`. linux: `ath12k_dp_tx_htt_srng_setup()`.
#[must_use]
pub const fn srng_setup(id: RingId, ring: Ring, irq: Interrupt) -> [u32; 13] {
    const LOOP_CNT_DIS: u32 = 1 << 25;
    let [pdev, id, kind] = id.parts();
    let [base, base_high] = halves(ring.base);
    let [head, head_high] = halves(ring.head);
    let [tail, tail_high] = halves(ring.tail);
    let [msi, msi_high] = halves(irq.msi);
    [
        0xb | pdev << 8 | id << 16 | kind << 24,
        base,
        base_high,
        ring.size & 0xffff | (ring.entry & 0xff) << 16 | if kind == 1 { LOOP_CNT_DIS } else { 0 },
        head,
        head_high,
        tail,
        tail_high,
        msi,
        msi_high,
        irq.data,
        (irq.batch as u32).wrapping_mul(ring.entry) & 0x7fff | (irq.timer_us >> 3) << 16,
        irq.low_threshold as u32,
    ]
}
/// `HTT_H2T_MSG_TYPE_RX_RING_SELECTION_CFG` for the buffer ring of radio
/// `mac`: of data frames, what stands before each, as [`rx`] reads it. The
/// buffers have `buffer` bytes.
/// linux: `ath12k_dp_rxdma_ring_sel_config_qcc2072()`,
/// `ath12k_dp_tx_htt_rx_filter_setup()`.
#[must_use]
pub const fn rx_ring_selection(mac: u8, buffer: u16) -> [u32; 17] {
    const OFFSET_VALID: u32 = 1 << 26;
    const EN_RXMON: u32 = 1 << 28;
    /// `HTT_RX_FP_CTRL_PKT_FILTER_TLV_FLAGS2_BAR`.
    const CTRL_BAR: u32 = 1 << 24;
    /// `HTT_RX_FP_DATA_PKT_FILTER_TLV_FLASG3_{MCAST,UCAST,NULL_DATA}`.
    const DATA: u32 = 1 << 18 | 1 << 21 | 1 << 24;
    /// `HTT_RX_FILTER_TLV_FLAGS_{MPDU_START,MSDU_END,PACKET_HEADER}`.
    const TLVS: u32 = 1 | 1 << 2 | 1 << 3;
    let mut all = [0; 17];
    all[0] = 0xc | (mac as u32 + 1) << 8 | OFFSET_VALID | EN_RXMON;
    all[1] = buffer as u32;
    all[4] = CTRL_BAR;
    all[5] = DATA;
    all[6] = TLVS;
    all[7] = rx::SIZE as u32 | (rx::PKT_HDR as u32) << 16;
    all[8] = (rx::MPDU_START as u32) << 16;
    all[9] = rx::MSDU_END as u32;
    all
}
/// `HTT_H2T_MSG_TYPE_PPDU_STATS_CFG` of radio `mac`: tell how frames went.
/// linux: `ath12k_dp_tx_htt_h2t_ppdu_stats_req()`.
#[must_use]
pub const fn ppdu_stats(mac: u8, tlvs: u16) -> [u32; 1] {
    [0x11 | (1 << (mac & 7)) << 9 | (tlvs as u32) << 16]
}
/// `HTT_PPDU_STATS_TAG_DEFAULT`.
pub const PPDU_STATS_DEFAULT: u16 = 0x0e67;

/// What the firmware says about its peers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PeerEvent {
    /// `HTT_T2H_MSG_TYPE_PEER_MAP`, 2 and 3.
    Map {
        /// Virtual device.
        vdev: u8,
        /// Its address.
        mac: [u8; 6],
        /// The firmware's number for it.
        id: u16,
        /// `ast_idx`, for [`crate::desc::TclDataCmd::search_index`].
        ast_index: u16,
        /// `ast_hash`; its low four bits are
        /// [`crate::desc::TclDataCmd::cache_set`].
        ast_hash: u16,
    },
    /// `HTT_T2H_MSG_TYPE_PEER_UNMAP` and 2.
    Unmap {
        /// The firmware's number for it.
        id: u16,
    },
}
impl PeerEvent {
    /// `None` for another message or one that is too short.
    /// linux: `ath12k_dp_htt_htc_t2h_msg_handler()`.
    #[must_use]
    pub fn parse(message: &[u8]) -> Option<Self> {
        let word = |i: usize| {
            let four = message.get(i * 4..)?.first_chunk()?;
            Some(u32::from_le_bytes(*four))
        };
        let head = word(0)?;
        let (vdev, id) = ((head >> 8) as u8, (head >> 16) as u16);
        Some(match head as u8 {
            kind @ (0x03 | 0x1e | 0x2b) => {
                let (info1, info2) = (word(2)?, word(3)?);
                let (ast_index, ast_hash) = match kind {
                    0x2b => (info2 as u16, (info2 >> 16) as u16),
                    0x1e => ((info1 >> 16) as u16, info2 as u16),
                    _ => (0, 0),
                };
                Self::Map {
                    vdev,
                    mac: *message.get(4..)?.first_chunk()?,
                    id,
                    ast_index,
                    ast_hash,
                }
            }
            0x04 | 0x1f => Self::Unmap { id },
            _ => return None,
        })
    }
}
