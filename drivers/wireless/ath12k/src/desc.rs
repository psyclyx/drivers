//! Entries of the TCL, WBM and REO rings.
use crate::{bit, bits};
use hw::ByteSource;

/// Who gets a buffer back (`enum hal_rx_buf_return_buf_manager`).
pub mod rbm {
    /// `HAL_RX_BUF_RBM_WBM_CHIP0_IDLE_DESC_LIST`: link descriptors.
    pub const WBM_IDLE_DESC_LIST: u8 = 1;
    /// `HAL_RX_BUF_RBM_SW3_BM`: the host's receive buffers.
    pub const SW3_BM: u8 = 6;
    /// Of the three TCL rings, `ath12k_hal_tcl_to_wbm_rbm_map_wcn7850`.
    pub const TX: [u8; 3] = [5, 7, 9];
}
/// The WBM release ring in which each TCL ring's frames come back
/// (`ath12k_hal_tcl_to_wbm_rbm_map_wcn7850`).
pub const TX_COMPLETION_RING: [u8; 3] = [0, 2, 4];
/// `HAL_WBM2SW_REL_ERR_RING_NUM`.
pub const RX_RELEASE_RING: u8 = 3;

/// `struct ath12k_buffer_addr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct BufferAddr {
    /// Bus address, 40 bits.
    pub addr: u64,
    /// One of [`rbm`].
    pub manager: u8,
    /// `SW_COOKIE`, 20 bits that the chip hands back.
    pub cookie: u32,
}
impl BufferAddr {
    /// `ath12k_wifi7_hal_rx_buf_addr_info_set()`. Bits that the entry has no
    /// room for are left out.
    #[inline]
    #[must_use]
    pub const fn encode(self) -> [u32; 2] {
        [
            self.addr as u32,
            (self.addr >> 32) as u32 & 0xff
                | (self.manager as u32 & 0xf) << 8
                | (self.cookie & 0xf_ffff) << 12,
        ]
    }
    /// `ath12k_wifi7_hal_rx_buf_addr_info_get()`.
    #[inline]
    #[must_use]
    pub const fn decode([low, high]: [u32; 2]) -> Self {
        Self {
            addr: low as u64 | (high as u64 & 0xff) << 32,
            manager: bits(high, 8, 4) as u8,
            cookie: high >> 12,
        }
    }
}
/// The cookie of link descriptor `index` in memory bank `bank`
/// (`DP_LINK_DESC_COOKIE_SET`).
#[must_use]
pub const fn link_cookie(index: u32, bank: u32) -> u32 {
    /// `DP_LINK_DESC_START`.
    const START: u32 = 0x4000;
    (index + START) << 3 | bank & 7
}

/// `struct hal_tcl_data_cmd` for an Ethernet frame to a known peer. Bank 0
/// has the rules ([`bank_config`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TclDataCmd {
    /// The frame.
    pub buffer: BufferAddr,
    /// Its length.
    pub len: u16,
    /// Virtual device.
    pub vdev: u8,
    /// Priority.
    pub tid: u8,
    /// The chip fills in the IP, TCP and UDP checksums.
    pub checksum: bool,
    /// The peer's `ast_idx`.
    pub search_index: u32,
    /// The peer's `ast_hash`.
    pub cache_set: u8,
    /// Use `search_index` whatever the receiver's address is: a group frame
    /// (`IDX_LOOKUP_OVERRIDE`).
    pub index_override: bool,
}
impl TclDataCmd {
    /// linux: `ath12k_wifi7_dp_tx()`, `ath12k_wifi7_hal_tx_cmd_desc_setup()`.
    #[inline]
    #[must_use]
    pub const fn encode(self) -> [u32; 8] {
        /// `HAL_TCL_DATA_CMD_INFO2_*_CKSUM_EN`.
        const CKSUM_EN: u32 = 0x1f << 16;
        const TID_OVERWRITE: u32 = 1;
        // HTT_TCL_META_DATA_TYPE_VDEV_BASED and HTT_TCL_META_DATA_VDEV_ID.
        let meta = 1 | (self.vdev as u32) << 3;
        let [low, high] = self.buffer.encode();
        [
            low,
            high,
            0,
            meta << 16,
            self.len as u32 | if self.checksum { CKSUM_EN } else { 0 },
            TID_OVERWRITE | (self.tid as u32 & 0xf) << 4 | (self.vdev as u32) << 24,
            self.search_index & 0xf_ffff
                | (self.cache_set as u32 & 0xf) << 20
                | (self.index_override as u32) << 24,
            0,
        ]
    }
}
/// `HAL_TCL_SW_CONFIG_BANK_ADDR` for a station's Ethernet frames.
/// linux: `ath12k_wifi7_dp_tx_get_vdev_bank_config()`.
#[must_use]
pub const fn bank_config() -> u32 {
    const ENCAP_ETHERNET: u32 = 2 << 1;
    const INDEX_LOOKUP_EN: u32 = 1 << 9;
    const ADDRY_EN: u32 = 1 << 11;
    const VDEV_ID_CHECK_EN: u32 = 1 << 14;
    ENCAP_ETHERNET | INDEX_LOOKUP_EN | ADDRY_EN | VDEV_ID_CHECK_EN
}

/// Who let go of a buffer (`enum hal_wbm_rel_src_module`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// The transmit queue manager.
    Tqm,
    /// The receive DMA.
    RxDma,
    /// The reorder engine.
    Reo,
    /// The firmware. The words of its completion mean something else
    /// (`struct hal_wbm_release_ring` with HTT status).
    Firmware,
    /// The host.
    Host,
    /// No module that Linux knows.
    Other(u8),
}
impl Source {
    const fn decode(info0: u32) -> Self {
        match bits(info0, 0, 3) {
            0 => Self::Tqm,
            1 => Self::RxDma,
            2 => Self::Reo,
            3 => Self::Firmware,
            4 => Self::Host,
            n => Self::Other(n as u8),
        }
    }
}

/// `struct hal_wbm_completion_ring_tx`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxCompletion {
    /// The frame's buffer, with its cookie.
    pub buffer: BufferAddr,
    /// Who released it.
    pub source: Source,
    /// `enum hal_wbm_tqm_rel_reason`, or the `HTT_TX_WBM_COMP_STATUS` of the
    /// firmware. Zero is an acknowledged frame.
    pub status: u8,
    /// How often it was sent. Not of the firmware's.
    pub transmit_count: u8,
    /// `ACK_FRAME_RSSI`, in dBm.
    pub ack_rssi: i8,
    /// `struct hal_tx_rate_stats` as one word.
    pub rate: u32,
    /// `PEER_ID`.
    pub peer: u16,
}
impl TxCompletion {
    /// linux: `ath12k_wifi7_dp_tx_completion_handler()`,
    /// `ath12k_wifi7_dp_tx_status_parse()`.
    #[inline]
    #[must_use]
    pub const fn decode(d: [u32; 8]) -> Self {
        Self {
            buffer: BufferAddr::decode([d[0], d[1]]),
            source: Source::decode(d[2]),
            status: bits(d[2], 13, 4) as u8,
            transmit_count: bits(d[3], 24, 7) as u8,
            ack_rssi: d[4] as i8,
            rate: d[5],
            peer: d[7] as u16,
        }
    }
}

/// `struct rx_msdu_desc`, what a ring entry says about one buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MsduInfo(pub u32);
impl MsduInfo {
    /// `RX_MSDU_DESC_INFO0_MSDU_CONTINUATION`: the frame goes on in the next
    /// buffer.
    #[must_use]
    pub const fn continues(self) -> bool {
        bit(self.0, 2)
    }
}
/// `struct hal_reo_dest_ring`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReoDest {
    /// The frame's buffer, or the [link descriptor](msdu_link) if
    /// [`Self::is_link`].
    pub buffer: BufferAddr,
    /// About the buffer.
    pub msdu: MsduInfo,
    /// `RX_MPDU_DESC_INFO0_FRAG_FLAG`.
    pub fragment: bool,
    /// `RX_MPDU_DESC_INFO0_AMPDU_FLAG`.
    pub ampdu: bool,
    /// `HAL_REO_DEST_RING_INFO0_BUFFER_TYPE`.
    pub is_link: bool,
    /// `enum hal_reo_dest_ring_push_reason`.
    pub push_reason: u8,
    /// `enum hal_reo_dest_ring_error_code`.
    pub error_code: u8,
    /// All of `info0`, for a report.
    pub info0: u32,
}
impl ReoDest {
    /// linux: `ath12k_wifi7_dp_rx_process()`.
    #[inline]
    #[must_use]
    pub const fn decode(d: [u32; 8]) -> Self {
        Self {
            buffer: BufferAddr::decode([d[0], d[1]]),
            msdu: MsduInfo(d[4]),
            fragment: bit(d[2], 8),
            ampdu: bit(d[2], 10),
            is_link: bit(d[7], 0),
            push_reason: bits(d[7], 1, 2) as u8,
            error_code: bits(d[7], 3, 5) as u8,
            info0: d[7],
        }
    }
    /// `HAL_REO_DEST_RING_PUSH_REASON_ROUTING_INSTRUCTION`: a good frame.
    #[must_use]
    pub const fn routed(&self) -> bool {
        self.push_reason == 1
    }
    /// `HAL_REO_DEST_RING_ERROR_CODE_DESC_ADDR_ZERO` of a whole frame: it had
    /// no reorder queue, and nothing else is wrong.
    /// linux: `ath12k_wifi7_dp_rx_h_null_q_desc()`.
    #[must_use]
    pub const fn no_queue(&self) -> bool {
        self.push_reason == 0 && self.error_code == 0 && !self.fragment
    }
}

/// Bytes of a link descriptor (`HAL_LINK_DESC_SIZE`).
pub const LINK_DESC_SIZE: usize = 128;
/// Buffers in one (`HAL_NUM_RX_MSDUS_PER_LINK_DESC`).
pub const MSDUS_PER_LINK_DESC: usize = 6;
/// The buffers in the `struct hal_rx_msdu_link` at `at` of `mem`, up to the
/// first empty place. linux: `ath12k_wifi7_hal_rx_msdu_link_info_get()`.
pub fn msdu_link<S: ByteSource + ?Sized>(
    mem: &S,
    at: usize,
) -> impl Iterator<Item = (BufferAddr, MsduInfo)> + '_ {
    const FIRST: usize = 32;
    let end = at.checked_add(LINK_DESC_SIZE);
    let fits = end.is_some_and(|end| end <= mem.len());
    (0..if fits { MSDUS_PER_LINK_DESC } else { 0 })
        .map(move |i| {
            let word = |n: usize| mem.u32_at(at + FIRST + i * 16 + n * 4);
            (BufferAddr::decode([word(0), word(1)]), MsduInfo(word(2)))
        })
        .take_while(|(b, _)| b.addr != 0)
}

/// `struct hal_wbm_release_ring_rx`: a received frame that the DMA or the
/// reorder engine gave up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WbmRelease {
    /// The frame's buffer.
    pub buffer: BufferAddr,
    /// Who released it.
    pub source: Source,
    /// Of the reorder engine: why.
    pub reo_push_reason: u8,
    /// Of the reorder engine: what was wrong.
    pub reo_error_code: u8,
    /// About the buffer.
    pub msdu: MsduInfo,
}
impl WbmRelease {
    /// linux: `ath12k_wifi7_hal_wbm_desc_parse_err()`.
    #[inline]
    #[must_use]
    pub const fn decode(d: [u32; 8]) -> Self {
        Self {
            buffer: BufferAddr::decode([d[0], d[1]]),
            source: Source::decode(d[2]),
            reo_push_reason: bits(d[2], 24, 2) as u8,
            reo_error_code: bits(d[2], 26, 5) as u8,
            msdu: MsduInfo(d[5]),
        }
    }
    /// As [`ReoDest::no_queue`].
    #[must_use]
    pub const fn no_queue(&self) -> bool {
        matches!(self.source, Source::Reo) && self.reo_push_reason == 0 && self.reo_error_code == 0
    }
}
/// The host gives a link descriptor back to the idle list, by the address of
/// the entry that led to it. linux: `ath12k_wifi7_hal_rx_msdu_link_desc_set()`
#[must_use]
pub const fn release_link(link: BufferAddr) -> [u32; 8] {
    const FROM_HOST: u32 = 4;
    // HAL_WBM_REL_BM_ACT_PUT_IN_IDLE is zero.
    const MSDU_LINK: u32 = 1 << 6;
    let [low, high] = link.encode();
    [low, high, FROM_HOST | MSDU_LINK, 0, 0, 0, 0, 0]
}
