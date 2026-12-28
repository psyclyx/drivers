//! Messages and their DPCD windows.
//!
//! linux: sde_hdcp_2x.c hdcp_msg_lookup. The parts of each message are
//! adjacent, so one window holds a message without its leading identifier.
use dp::hdcp::modern as d;

/// Message identifiers.
/// linux: sde_hdcp_2x.c "all message IDs". `Type` is no protocol message.
/// Qualcomm uses its number for the stream type write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Message {
    /// Transmitter nonce and capabilities.
    Init = 2,
    /// Receiver certificate, nonce and capabilities.
    Certificate = 3,
    /// New master key, encrypted for the receiver.
    FreshKey = 4,
    /// Master key of an earlier pairing.
    StoredKey = 5,
    /// H prime.
    Hash = 7,
    /// Pairing information.
    Pairing = 8,
    /// Locality nonce.
    Locality = 9,
    /// L prime.
    LocalityHash = 10,
    /// Session key.
    SessionKey = 11,
    /// Receivers behind a repeater.
    Receivers = 12,
    /// Acknowledgement of the receiver list.
    Acknowledge = 15,
    /// Types of the content streams.
    Streams = 16,
    /// M prime.
    StreamsReady = 17,
    /// Type of the only stream for a sink that is no repeater.
    Type = 18,
}
/// Largest message to the application with its identifier.
/// linux: hdcp_main.h MAX_RX_MESSAGE_SIZE.
pub const REQUEST: usize = 534;
/// Largest message from the application with its identifier.
/// linux: hdcp_main.h MAX_TX_MESSAGE_SIZE.
pub const RESPONSE: usize = 129;
/// Bytes of a stream list ahead of its entries.
const LIST: usize = 5;

impl Message {
    /// Message with this identifier.
    #[must_use]
    pub const fn parse(id: u8) -> Option<Self> {
        Some(match id {
            2 => Self::Init,
            3 => Self::Certificate,
            4 => Self::FreshKey,
            5 => Self::StoredKey,
            7 => Self::Hash,
            8 => Self::Pairing,
            9 => Self::Locality,
            10 => Self::LocalityHash,
            11 => Self::SessionKey,
            12 => Self::Receivers,
            15 => Self::Acknowledge,
            16 => Self::Streams,
            17 => Self::StreamsReady,
            18 => Self::Type,
            _ => return None,
        })
    }
    /// DPCD address and length without the identifier. The length of
    /// [`Message::Streams`] is that of a list with one stream, see
    /// [`Message::length`].
    #[must_use]
    pub const fn window(self) -> (u32, usize) {
        match self {
            Self::Init => (d::RTX, 8 + 3),
            Self::Certificate => (d::CERT_RX, 522 + 8 + 3),
            Self::FreshKey => (d::EKPUB_KM, 128),
            Self::StoredKey => (d::EKH_KM_WR, 16 + 16),
            Self::Hash => (d::H_PRIME, 32),
            Self::Pairing => (d::EKH_KM_RD, 16),
            Self::Locality => (d::RN, 8),
            Self::LocalityHash => (d::L_PRIME, 32),
            Self::SessionKey => (d::EDKEY_KS, 16 + 8),
            Self::Receivers => (d::RX_INFO, 2 + 3 + 16 + 155),
            Self::Acknowledge => (d::V, 16),
            Self::Streams => (d::SEQ_NUM_M, LIST + 2),
            Self::StreamsReady => (d::M_PRIME, 32),
            Self::Type => (d::STREAM_TYPE, 1),
        }
    }
    /// Bytes to write for a message from the application. `None` if it is
    /// incomplete, or a stream list that is empty or does not fit.
    ///
    /// Linux writes the whole stream window of 131 bytes from a buffer of
    /// 129. Only the announced entries are written here.
    #[must_use]
    pub fn length(self, body: &[u8]) -> Option<usize> {
        let mut len = self.window().1;
        if self == Self::Streams {
            let count = streams(body)?;
            if count == 0 {
                return None;
            }
            len = LIST + usize::from(count) * 2;
        }
        (len <= body.len()).then_some(len)
    }
}
/// Announced number of streams, big endian on the wire.
pub(crate) fn streams(body: &[u8]) -> Option<u16> {
    match body {
        [_, _, _, high, low, ..] => Some(u16::from_be_bytes([*high, *low])),
        _ => None,
    }
}
