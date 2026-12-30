//! Decoding the WCN3990 v2 receive descriptor. A controller record
//! accompanies each MSDU. Firmware-offloaded frames use a compact
//! seven-byte header in place of the full descriptor.
//!
//! linux: ath10k/htt.h `htt_rx_desc_v2` and `htt_rx_offload_msdu`,
//! ath10k/rx_desc.h, ath10k_htt_rx_h_csum.
use super::wire::offset;
use crate::{
    Fault, Invalid, Profile, Result,
    error::{FRAME, Flaw},
};
use eth::frame::{ETH_HLEN, Header};
use hw::ByteSource;
use wlan::frame::{Data, Frame, Msdu};

/// Hardware decapsulation mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Format {
    /// IEEE 802.11 MPDU including its FCS.
    Raw = 0,
    /// Native Wi-Fi header and LLC payload.
    Native = 1,
    /// Ethernet II.
    Ethernet = 2,
    /// Length-framed 802.3 with LLC.
    Snap = 3,
}

/// Ciphers as the receive descriptor numbers them, in [`Info::cipher`].
/// WMI has another list for giving keys, [`crate::wmi::peer::Cipher`], where
/// CCMP is 4, which is TKIP here.
///
/// linux: ath10k/rx_desc.h `htt_rx_mpdu_encrypt_type`.
pub mod encryption {
    /// HTT_RX_MPDU_ENCRYPT_TKIP_WPA.
    pub const TKIP: u8 = 4;
    /// HTT_RX_MPDU_ENCRYPT_AES_CCM_WPA2.
    pub const CCMP: u8 = 6;
    /// HTT_RX_MPDU_ENCRYPT_NONE.
    pub const NONE: u8 = 7;
}

hw::flags! {
    /// RX_ATTENTION_FLAGS. Preserve raw bits for consumers with
    /// hardware-specific receive policies.
    pub struct Attention(u32){
        /// First MPDU in a PPDU.
        FIRST_MPDU=0,"RX_ATTENTION_FLAGS_FIRST_MPDU";
        /// Last MPDU in a PPDU.
        LAST_MPDU=1,"RX_ATTENTION_FLAGS_LAST_MPDU";
        /// Group destination.
        MCAST_BCAST=2,"RX_ATTENTION_FLAGS_MCAST_BCAST";
        /// No address-search match.
        PEER_IDX_INVALID=3,"RX_ATTENTION_FLAGS_PEER_IDX_INVALID";
        /// Missing QoS field.
        NON_QOS=6,"RX_ATTENTION_FLAGS_NON_QOS";
        /// Null frame.
        NULL_DATA=7,"RX_ATTENTION_FLAGS_NULL_DATA";
        /// Management frame.
        MGMT_TYPE=8,"RX_ATTENTION_FLAGS_MGMT_TYPE";
        /// Control frame.
        CTRL_TYPE=9,"RX_ATTENTION_FLAGS_CTRL_TYPE";
        /// Fragment of a larger MPDU.
        FRAGMENT=13,"RX_ATTENTION_FLAGS_FRAGMENT";
        /// Receive overflow.
        OVERFLOW_ERR=16,"RX_ATTENTION_FLAGS_OVERFLOW_ERR";
        /// Invalid MSDU length.
        MSDU_LENGTH_ERR=17,"RX_ATTENTION_FLAGS_MSDU_LENGTH_ERR";
        /// TCP or UDP checksum failed.
        TCP_UDP_CHKSUM_FAIL=18,"RX_ATTENTION_FLAGS_TCP_UDP_CHKSUM_FAIL";
        /// IP checksum failed.
        IP_CHKSUM_FAIL=19,"RX_ATTENTION_FLAGS_IP_CHKSUM_FAIL";
        /// Missing required encryption.
        ENCRYPT_REQUIRED=24,"RX_ATTENTION_FLAGS_ENCRYPT_REQUIRED";
        /// Multi-buffer MSDU.
        BUFFER_FRAGMENT=26,"RX_ATTENTION_FLAGS_BUFFER_FRAGMENT";
        /// Invalid MPDU length.
        MPDU_LENGTH_ERR=27,"RX_ATTENTION_FLAGS_MPDU_LENGTH_ERR";
        /// Invalid TKIP message integrity code.
        TKIP_MIC_ERR=28,"RX_ATTENTION_FLAGS_TKIP_MIC_ERR";
        /// Hardware decryption failure.
        DECRYPT_ERR=29,"RX_ATTENTION_FLAGS_DECRYPT_ERR";
        /// Frame checksum failed.
        FCS_ERR=30,"RX_ATTENTION_FLAGS_FCS_ERR";
        /// Hardware completed the descriptor.
        MSDU_DONE=31,"RX_ATTENTION_FLAGS_MSDU_DONE";
    }
}
impl Attention {
    /// Any integrity, encryption or framing error that prevents passing
    /// this payload into the normal network stack.
    pub const fn failed(self) -> bool {
        self.0 & 0x7903_0000 != 0
    }
}

/// Per-MSDU metadata. The sequence and encryption fields of an aggregate
/// are valid on its first MSDU. The final MSDU carries the MPDU status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info {
    /// Payload bytes excluding the DMA descriptor.
    pub len: u16,
    /// Over-the-air peer.
    pub peer: u16,
    /// Firmware virtual interface if supplied.
    pub vdev: Option<u8>,
    /// Traffic identifier.
    pub tid: u8,
    /// Physical framing in the buffer.
    pub format: Format,
    /// Optional sequence number.
    pub sequence: Option<u16>,
    /// Protected MPDU cipher, one of [`encryption`], and packet number when
    /// present.
    pub cipher: Option<(u8, [u8; 6])>,
    /// Number of the key that the protected MPDU names, zero to three. Absent
    /// for a profile on which its place has not been measured.
    pub key: Option<u8>,
    /// Descriptor status.
    pub attention: Attention,
    /// Firmware classification byte.
    pub firmware: u8,
    /// RSSI in hardware units at PPDU start.
    pub rssi: Option<i8>,
    /// TSF low word at PPDU end.
    pub timestamp: Option<u32>,
    /// Number of extra RX slots in the MSDU.
    pub chained: u8,
    /// True if this MSDU opens an aggregate or is a singleton.
    pub first: bool,
    /// True if this MSDU closes an aggregate or is a singleton.
    pub last: bool,
    /// True only for IPv4/IPv6 TCP/UDP with both verifications successful.
    pub checksum: bool,
    /// Compact firmware delivery header.
    pub offloaded: bool,
}

impl Profile {
    /// The key number in the byte that the headers call key_id_octet (linux:
    /// ath10k/rx_desc.h rx_msdu_end_common, valid only with first_msdu).
    ///
    /// They describe it as that octet of the IV, with the number in bits 6 and
    /// 7. The WCN3990 with Adrastea firmware writes the plain number: measured
    /// on a phone, WPA3 with CCMP, frames for everybody with key 1 have 0x01
    /// there and not 0x60. No other key has been seen yet. Another chip or
    /// firmware may do as the headers say. Measure it and add it here; the
    /// byte alone does not tell which of the two it is.
    const fn key(self, byte: u8) -> Option<u8> {
        match self {
            Self::Adrastea { .. } => Some(byte & 3),
            Self::Ath10k => None,
        }
    }
}

impl Info {
    /// Decode the fixed descriptor after the ownership test and DMA
    /// acquire fence. Does not trust the length for any memory read.
    #[inline]
    pub fn decode(b: &(impl ByteSource + ?Sized), off: usize) -> Result<Self> {
        Self::decode_for(Profile::Ath10k, b, off)
    }
    /// Decode a normal descriptor, reading only sections enabled by
    /// the corresponding receive ring configuration.
    #[inline]
    pub fn decode_for(
        profile: Profile,
        b: &(impl ByteSource + ?Sized),
        off: usize,
    ) -> Result<Self> {
        if b.len().saturating_sub(off) < profile.payload_offset() {
            return Err(Fault::Packet(Flaw::Descriptor(b.len().saturating_sub(off))).into());
        }
        let flags = Attention(b.u32_at(off + offset::ATTENTION));
        if !flags.contains(Attention::MSDU_DONE) {
            return Err(Fault::Incomplete.into());
        }
        let mpdu = b.u32_at(off + offset::MPDU_START);
        let msdu = b.u32_at(off + offset::MSDU_START);
        let proto = b.u32_at(off + offset::MSDU_START + 8);
        let end = b.u32_at(off + offset::MSDU_END + 16);
        let format = match (proto >> 8) & 3 {
            0 => Format::Raw,
            1 => Format::Native,
            2 => Format::Ethernet,
            _ => Format::Snap,
        };
        let cipher = (mpdu >> 28) as u8;
        let first = end & (1 << 14) != 0;
        let sealed = first && mpdu & (1 << 13) != 0 && cipher != encryption::NONE;
        let rssi = (profile.phy() && flags.contains(Attention::FIRST_MPDU))
            .then(|| b.u8_at(off + offset::PPDU_START + 16).cast_signed())
            .filter(|&sample| sample != i8::MIN);
        // linux: qcacld-3.0/core/dp/htt/rx_desc.h TSF_TIMESTAMP.
        // HeliumPlus supplies rx_pkt_end.phy_timestamp_1_lower_32.
        let tsf = match profile {
            Profile::Ath10k => 64,
            Profile::Adrastea { .. } => 84,
        };
        let bad = Attention::TCP_UDP_CHKSUM_FAIL | Attention::IP_CHKSUM_FAIL;
        Ok(Self {
            len: (msdu & 0x3fff) as u16,
            peer: (mpdu & 0x7ff) as u16,
            vdev: None,
            tid: (b.u32_at(off + offset::MPDU_START + 8) >> 28) as u8,
            format,
            sequence: first.then_some(((mpdu >> 16) & 0xfff) as u16),
            cipher: sealed.then(|| (cipher, b.array_at(off + offset::MPDU_START + 4))),
            key: sealed
                .then(|| profile.key(b.u8_at(off + offset::MSDU_END + 4)))
                .flatten(),
            attention: flags,
            firmware: b.u8_at(off),
            rssi,
            timestamp: (profile.phy() && flags.contains(Attention::LAST_MPDU))
                .then(|| b.u32_at(off + offset::PPDU_END + tsf)),
            chained: b.u8_at(off + offset::FRAG_INFO + 2),
            first,
            last: end & (1 << 15) != 0,
            checksum: proto & 0xc00 != 0
                && proto & 0x3000 != 0
                && !flags.intersects(bad)
                && !flags.failed(),
            offloaded: false,
        })
    }

    /// Decode the compact delivery header.
    #[inline]
    pub fn offload(b: &(impl ByteSource + ?Sized), off: usize) -> Result<Self> {
        if b.len().saturating_sub(off) < 7 {
            return Err(Fault::Packet(Flaw::Compact(b.len().saturating_sub(off))).into());
        }
        Ok(Self {
            len: b.u16_at(off),
            peer: b.u16_at(off + 2),
            vdev: Some(b.u8_at(off + 4)),
            tid: b.u8_at(off + 5),
            format: Format::Native,
            sequence: None,
            cipher: None,
            key: None,
            attention: Attention::NONE,
            firmware: b.u8_at(off + 6),
            rssi: None,
            timestamp: None,
            chained: 0,
            first: true,
            last: true,
            checksum: false,
            offloaded: true,
        })
    }
    /// Convert an accepted single data payload into Ethernet. Protected
    /// native frames, raw aggregates, fragments and non-data traffic
    /// require explicit MAC processing by the caller.
    pub fn ethernet(self, payload: &[u8], out: &mut [u8]) -> Result<usize> {
        if self.attention.failed()
            || self.attention.intersects(
                Attention::FRAGMENT
                    | Attention::MGMT_TYPE
                    | Attention::CTRL_TYPE
                    | Attention::NULL_DATA,
            )
        {
            return Err(FRAME);
        }
        let bytes = payload.get(..usize::from(self.len)).ok_or(FRAME)?;
        let msdu = match self.format {
            Format::Ethernet => {
                Header::decode(bytes).ok_or(FRAME)?;
                out.get_mut(..bytes.len())
                    .ok_or(Invalid::Space)?
                    .copy_from_slice(bytes);
                return Ok(bytes.len());
            }
            Format::Snap => {
                let h = Header::decode(bytes).ok_or(FRAME)?;
                let body = bytes[ETH_HLEN..]
                    .get(..usize::from(h.ethertype))
                    .ok_or(FRAME)?;
                Msdu {
                    destination: h.dst.0,
                    source: h.src.0,
                    body,
                }
            }
            Format::Native | Format::Raw => {
                let b = if self.format == Format::Raw {
                    bytes
                        .get(..bytes.len().checked_sub(4).ok_or(FRAME)?)
                        .ok_or(FRAME)?
                } else {
                    bytes
                };
                let f = Frame::parse(b).map_err(|_| FRAME)?;
                let Data::Single(msdu) = f.data().map_err(|_| FRAME)? else {
                    return Err(FRAME);
                };
                msdu
            }
        };
        msdu.ethernet(out).map_err(|e| {
            if e == wlan::Error::Space {
                Invalid::Space.into()
            } else {
                FRAME
            }
        })
    }
}
