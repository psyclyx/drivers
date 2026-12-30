//! What the chip writes into a buffer before the frame
//! (`struct hal_rx_desc_qcc2072`; Peach's is the same).
//!
//! The order of the words in `rx_mpdu_start` is not that of QCN9274 and
//! WCN7850: `info2` and the packet number come before `info4`.
use crate::{bit, bits};
use hw::ByteSource;

/// Offset of the `rx_msdu_end` TLV, for the firmware
/// ([`crate::htt::rx_ring_selection`]).
pub const MSDU_END: usize = 0;
/// Offset of the `rx_mpdu_start` TLV.
pub const MPDU_START: usize = 140;
/// Offset of the `rx_pkt_hdr` TLV.
pub const PKT_HDR: usize = 264;
/// `sizeof(struct hal_rx_desc_qcc2072)`: the payload begins here, after
/// [`l3_padding`].
pub const SIZE: usize = 392;

/// Frame format (`RX_MSDU_END_INFO11_DECAP_FORMAT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Decap {
    /// As on the air, with its trailer.
    Raw,
    /// An 802.11 header without its cipher parts.
    NativeWifi,
    /// Ethernet II.
    Ethernet,
    /// 802.3 with a length.
    Ieee8023,
}
/// `enum hal_encrypt_type`.
pub mod encrypt {
    /// `HAL_ENCRYPT_TYPE_CCMP_128`.
    pub const CCMP_128: u8 = 6;
    /// `HAL_ENCRYPT_TYPE_OPEN`.
    pub const OPEN: u8 = 7;
}

hw::flags! {
    /// What was wrong with a frame: the error bits of
    /// `RX_MSDU_END_INFO13`, where they are there.
    pub struct RxError(u32) {
        /// More than the buffers had room for.
        OVERFLOW = 16, "RX_MSDU_END_INFO13_OVERFLOW_ERR";
        /// The length does not fit its MPDU.
        MSDU_LEN = 17, "RX_MSDU_END_INFO13_MSDU_LEN_ERR";
        /// TCP or UDP checksum.
        L4_CKSUM = 18, "RX_MSDU_END_INFO13_TCP_UDP_CKSUM_FAIL";
        /// IP header checksum.
        IP_CKSUM = 19, "RX_MSDU_END_INFO13_IP_CKSUM_FAIL";
        /// The length of the MPDU.
        MPDU_LEN = 27, "RX_MSDU_END_INFO13_MPDU_LEN_ERR";
        /// The check of TKIP.
        TKIP_MIC = 28, "RX_MSDU_END_INFO13_TKIP_MIC_ERR";
        /// It could not be decrypted.
        DECRYPT = 29, "RX_MSDU_END_INFO13_DECRYPT_ERR";
        /// The frame check sequence.
        FCS = 31, "RX_MSDU_END_INFO13_FCS_ERR";
    }
}

/// `rx_msdu_end`. Of a frame in several buffers only the last one has it,
/// except for [`l3_padding`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MsduEnd {
    /// `MSDU_DONE`. Without it the chip has not written the rest yet.
    pub done: bool,
    /// Length of the whole frame.
    pub len: u16,
    /// Priority.
    pub tid: u8,
    /// First of its MPDU, whose [`MpduStart`] is valid then.
    pub first: bool,
    /// Last of its MPDU.
    pub last: bool,
    /// Its format.
    pub decap: Decap,
    /// `USER_RSSI`, in dBm.
    pub rssi: i8,
    /// `MCAST_BCAST`.
    pub multicast: bool,
    /// `NON_QOS`.
    pub non_qos: bool,
    /// `NULL_DATA`.
    pub null_data: bool,
    /// `MGMT_TYPE`.
    pub management: bool,
    /// `CTRL_TYPE`.
    pub control: bool,
    /// What was wrong with it.
    pub errors: RxError,
    /// `DECRYPT_STATUS_CODE`. Zero (`RX_DESC_DECRYPT_STATUS_CODE_OK`) if the
    /// chip has opened an encrypted frame.
    pub decrypt_status: u8,
}
const ERRORS: u32 = 0xb80f_0000;
const END: usize = MSDU_END + 4;
const START: usize = MPDU_START + 4;

/// Bytes between the descriptor and the frame. Valid in its first buffer.
/// `None` if `mem` is too short.
#[inline]
pub fn l3_padding<S: ByteSource + ?Sized>(mem: &S, at: usize) -> Option<u8> {
    fits(mem, at)?;
    Some((mem.u16_at(at + END + 42) >> 10 & 3) as u8)
}
fn fits<S: ByteSource + ?Sized>(mem: &S, at: usize) -> Option<()> {
    (at.checked_add(SIZE)? <= mem.len()).then_some(())
}
impl MsduEnd {
    /// Of the buffer at `at`. `None` if `mem` is too short.
    /// linux: `ath12k_wifi7_hal_extract_rx_desc_data_qcc2072()`.
    #[inline]
    pub fn read<S: ByteSource + ?Sized>(mem: &S, at: usize) -> Option<Self> {
        fits(mem, at)?;
        let word = |o: usize| mem.u32_at(at + END + o);
        let info5 = u32::from(mem.u16_at(at + END + 42));
        let (info13, info14) = (word(120), word(124));
        Some(Self {
            done: bit(info14, 31),
            len: bits(word(72), 0, 14) as u16,
            tid: bits(info5, 3, 4) as u8,
            first: bit(info5, 12),
            last: bit(info5, 13),
            decap: match bits(word(76), 8, 2) {
                0 => Decap::Raw,
                1 => Decap::NativeWifi,
                2 => Decap::Ethernet,
                _ => Decap::Ieee8023,
            },
            rssi: word(88) as i8,
            multicast: bit(info13, 2),
            non_qos: bit(info13, 6),
            null_data: bit(info13, 7),
            management: bit(info13, 8),
            control: bit(info13, 9),
            errors: RxError(info13 & ERRORS),
            decrypt_status: bits(info14, 10, 3) as u8,
        })
    }
}

/// How a frame was encrypted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Seal {
    /// One of [`encrypt`].
    pub cipher: u8,
    /// The packet number, lowest byte first.
    pub pn: [u8; 6],
    /// `KEY_ID`.
    pub key: u8,
}
/// `rx_mpdu_start`, valid in the buffer that has [`MsduEnd::first`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MpduStart {
    /// `SW_PEER_ID`.
    pub peer: u16,
    /// `None` for an open frame.
    pub seal: Option<Seal>,
    /// Sequence number, if the frame has one.
    pub sequence: Option<u16>,
    /// `FIRST_MPDU` of what came at once.
    pub first: bool,
    /// `MCAST_BCAST`.
    pub multicast: bool,
    /// `FRAGMENT`.
    pub fragment: bool,
}
impl MpduStart {
    /// Of the buffer at `at`. `None` if `mem` is too short.
    #[inline]
    pub fn read<S: ByteSource + ?Sized>(mem: &S, at: usize) -> Option<Self> {
        fits(mem, at)?;
        let word = |o: usize| mem.u32_at(at + START + o);
        let (info2, info4, info6) = (word(4), word(32), word(52));
        let cipher = bits(info2, 2, 4) as u8;
        // MPDU_START_INFO4_ENCRYPT_INFO_VALID, MPDU_START_INFO4_ENCRYPTED.
        let sealed = bit(info4, 9) && bit(info4, 18) && cipher != encrypt::OPEN;
        Some(Self {
            peer: mem.u16_at(at + START + 42),
            seal: sealed.then(|| {
                let mut pn = [0; 6];
                mem.read_into(at + START + 16, &mut pn);
                let key = bits(word(48), 0, 2) as u8;
                Seal { cipher, pn, key }
            }),
            sequence: bit(info4, 6).then_some(bits(info4, 20, 12) as u16),
            first: bit(info6, 14),
            multicast: bit(info6, 15),
            fragment: bit(info6, 25),
        })
    }
}
