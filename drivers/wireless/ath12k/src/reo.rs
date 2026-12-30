//! Reorder queues: one for each priority of a peer, in host memory, which the
//! chip keeps, and the commands on the REO command ring that change them.

/// Priority of frames that have none (`HAL_DESC_REO_NON_QOS_TID`).
pub const NON_QOS_TID: u8 = 16;
/// Bytes of a queue for the largest window: `struct hal_rx_reo_queue` and
/// three of `struct hal_rx_reo_queue_ext`, with the room Linux gives them.
pub const QUEUE_SIZE: usize = 128 * 12;
/// `HAL_LINK_DESC_ALIGN`.
pub const QUEUE_ALIGN: usize = 128;
const WORDS: usize = QUEUE_SIZE / 4;

/// Words of a command with its header (`struct hal_tlv_hdr`,
/// `struct hal_reo_update_rx_queue`).
pub const COMMAND_WORDS: usize = 10;
/// Words of an entry of the status ring.
pub const STATUS_WORDS: usize = 28;

/// A new queue for frames of `tid`, with room for `window` of them (0 and 1
/// without block acknowledgement), as the words to write to its memory. The
/// chip checks no packet numbers until [`Update::PnCheck`].
/// linux: `ath12k_wifi7_hal_reo_qdesc_setup()`.
#[must_use]
pub fn queue(tid: u8, window: u16) -> [u32; WORDS] {
    const OWNER_REO: u32 = 4;
    /// `HAL_DESC_REO_QUEUE_DESC`, `REO_QUEUE_DESC_MAGIC_DEBUG_PATTERN_0`.
    const HEADER: u32 = OWNER_REO | 8 << 4 | 0x00dd_beef << 8;
    /// `HAL_DESC_REO_QUEUE_EXT_DESC`.
    const EXT: u32 = OWNER_REO | 9 << 4;
    const VLD: u32 = 1;
    const ASSOC_LNK_DESC_COUNTER: u32 = 1 << 1;
    const RETRY: u32 = 1 << 8;
    const IGNORE_AMPDU_FLG: u32 = 1 << 27;
    let window = match window {
        0 | 1 if tid == NON_QOS_TID => 1,
        // Such frames have a sequence number as well.
        0 | 1 => 2,
        n => {
            if n > 1024 {
                1024
            } else {
                n as u32
            }
        }
    };
    // linux: ath12k_tid_to_ac()
    let ac = match tid {
        1 | 2 => 1,
        4 | 5 => 2,
        6 | 7 => 3,
        _ => 0,
    };
    let mut all = [0; WORDS];
    all[0] = HEADER;
    all[1] = tid as u32;
    all[2] = VLD | ASSOC_LNK_DESC_COUNTER | ac << 5 | (window - 1) << 11 | IGNORE_AMPDU_FLG;
    if window == 1 {
        all[2] |= RETRY;
    }
    if tid != NON_QOS_TID {
        // REO_QUEUE_DESC_MAGIC_DEBUG_PATTERN_1 to 3
        all[32] = EXT | 0x00ad_beef << 8;
        all[64] = EXT | 0x00bd_beef << 8;
        all[96] = EXT | 0x00cd_beef << 8;
    }
    all
}

/// A change of a queue (`HAL_REO_CMD_UPDATE_RX_QUEUE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Update {
    /// Another window, and the first sequence number in it.
    /// linux: `ath12k_wifi7_peer_rx_tid_reo_update()`.
    Window {
        /// Frames.
        size: u16,
        /// `SSN`.
        ssn: Option<u16>,
    },
    /// Refuse a packet number that does not grow, 48 bits wide.
    /// linux: `ath12k_wifi7_dp_setup_pn_check_reo_cmd()`.
    PnCheck,
}
impl Update {
    /// The command for the queue at bus address `queue`. The chip answers with
    /// `number`. linux: `ath12k_wifi7_hal_reo_cmd_update_rx_queue()`.
    #[must_use]
    pub const fn encode(self, queue: u64, number: u16) -> [u32; COMMAND_WORDS] {
        /// `HAL_REO_UPDATE_RX_REO_QUEUE` and the length, `HAL_TLV_HDR_*`.
        const HEADER: u32 = 339 << 1 | 36 << 10;
        const STATUS_REQUIRED: u32 = 1 << 16;
        const UPD_BA_WINDOW_SIZE: u32 = 1 << 18;
        const UPD_PN_CHECK: u32 = 1 << 19;
        const UPD_PN_SIZE: u32 = 1 << 23;
        const UPD_SVLD: u32 = 1 << 25;
        const UPD_SSN: u32 = 1 << 26;
        const UPD_PN_VALID: u32 = 1 << 29;
        const UPD_PN: u32 = 1 << 30;
        const PN_CHECK: u32 = 1 << 27;
        const PN_SIZE_48: u32 = 1 << 10;
        let (info0, info1, info2) = match self {
            Self::Window { size, ssn } => {
                // One less than two only without block acknowledgement, and
                // then the queue has two as well.
                let size = if size < 2 { 1 } else { size as u32 - 1 } & 0x3ff;
                match ssn {
                    Some(n) => (
                        UPD_BA_WINDOW_SIZE | UPD_SSN,
                        0,
                        size | (n as u32 & 0xfff) << 13,
                    ),
                    None => (UPD_BA_WINDOW_SIZE, 0, size),
                }
            }
            Self::PnCheck => (
                UPD_PN | UPD_PN_SIZE | UPD_PN_VALID | UPD_PN_CHECK | UPD_SVLD,
                PN_CHECK,
                1 | PN_SIZE_48,
            ),
        };
        [
            HEADER,
            number as u32 | STATUS_REQUIRED,
            queue as u32,
            (queue >> 32) as u32 & 0xff | info0,
            info1,
            info2,
            0,
            0,
            0,
            0,
        ]
    }
}
