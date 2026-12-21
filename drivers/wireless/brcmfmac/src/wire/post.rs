//! Extended TX work items and RX packet metadata.
//!
//! linux: `include/{bcmpcie,bcmmsgbuf}.h`, `dhd_pcie.h` TXCSO_ACTIVE,
//! ART_ACTIVE, `dhd_msgbuf.c` dhd_prot_get_h2d_txpost_size,
//! dhd_fill_art_info and `dhd_linux_tx.c` dhd_fill_cso_info.
use crate::{Invalid, Result, Unsupported};
use eth::frame::{ETH_P_IP, ETH_P_IPV6, Header};
use hw::ByteSource;
use raw_ip::{Headers, Transport, Version};
use wondertap::{Fragment, Tx};

mod llc;
pub use llc::{HostFrame, Offloads};

/// PCIE_SHARED2_TXPOST_EXT.
pub(crate) const EXTENDED: u32 = 0x0040_0000;

hw::flags! {
    /// Supported device_txpost_ext_tags_bitmask and host_cap3 bits.
    pub struct TxTags(u32){
        /// TCP and UDP transport checksum offload.
        CHECKSUM=1,"TXPOST_EXT_TAG_TYPE_CSO";
        /// Active radiotap interface using a native QoS header.
        ART=3,"TXPOST_EXT_TAG_TYPE_ART";
    }
}
impl TxTags {
    /// Decode the firmware extension advertisement. CSO requires both
    /// TXCSO and TXPOST_EXT. ART requires TXPOST_EXT plus the ART tag.
    #[must_use]
    pub const fn advertised(flags2: u32, device_tags: u32) -> Self {
        if flags2 & EXTENDED == 0 {
            return Self::NONE;
        }
        let tags = Self(device_tags & Self::ART.0);
        if flags2 & 0x0020_0000 != 0 {
            tags.with(Self::CHECKSUM)
        } else {
            tags
        }
    }
    /// Fixed stride of each flow TX work item, including padding.
    #[must_use]
    pub const fn item_bytes(self) -> usize {
        let cso = if self.contains(Self::CHECKSUM) { 4 } else { 0 };
        let art = if self.contains(Self::ART) { 30 } else { 0 };
        (48usize + cso + art).next_multiple_of(8)
    }
    pub(crate) fn negotiated(self, available: Self) -> Result<u32> {
        if !available.contains(self) {
            return Err(Unsupported::Ipc.into());
        }
        let mut bits = if self.is_empty() { 0 } else { 1 << 27 };
        if self.contains(Self::CHECKSUM) {
            bits |= 1 << 24;
        }
        Ok(bits)
    }
}

/// Validated four-byte CSO tag. The source must be the exact IP packet
/// to map as one TX segment. Supply a transport checksum field seeded
/// with the uncomplemented pseudo-header sum, for example via
/// [`raw_ip::repair`] with [`raw_ip::Checksum::Partial`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Checksum {
    tag: [u8; 4],
    length: u16,
    ethertype: u16,
}
impl Checksum {
    /// Validate unfragmented IPv4 or IPv6 with TCP or UDP, including
    /// network and transport lengths. IPv6 extension chains require
    /// software checksumming. Inputs exclude any link-layer padding.
    pub fn partial(packet: &(impl ByteSource + ?Sized)) -> Result<Self> {
        let h = Headers::parse(packet).map_err(|_| Invalid::Frame)?;
        let length = u16::try_from(packet.len()).map_err(|_| Invalid::Frame)?;
        if h.packet().total() != packet.len() || h.packet().fragment().is_some() {
            return Err(Invalid::Frame.into());
        }
        let (network, ethertype) = match h.version() {
            Version::V4 => (1, ETH_P_IP),
            Version::V6 if h.ip_len() == 40 => (2, ETH_P_IPV6),
            Version::V6 => return Err(Invalid::Frame.into()),
        };
        let transport = match h.transport() {
            Transport::Tcp => 4,
            Transport::Udp => 8,
        };
        let pseudo = raw_ip::pseudo(packet, h, h.payload_len()).map_err(|_| Invalid::Frame)?;
        let seed = u16::from_be_bytes(packet.array_at(h.checksum()));
        if seed != pseudo {
            return Err(Invalid::Frame.into());
        }
        let tag = [
            1,
            0x20 | network | transport,
            h.ip_len() as u8,
            h.transport_len() as u8,
        ];
        Ok(Self {
            tag,
            length,
            ethertype,
        })
    }
    /// On-wire tag at byte 48.
    #[must_use]
    pub const fn tag(self) -> [u8; 4] {
        self.tag
    }
    /// Required Ethernet type and segment length in bytes.
    #[must_use]
    pub const fn matches(self, header: &Header, bytes: u32) -> bool {
        self.ethertype == header.ethertype && self.length as u32 == bytes
    }
}

/// Largest padded tail with CSO and ART.
pub(crate) struct Extra(pub [u8; 40]);
impl Extra {
    pub(crate) const EMPTY: Self = Self([0; 40]);
    pub(crate) fn checksum(checksum: Checksum, tags: TxTags) -> Result<Self> {
        if !tags.contains(TxTags::CHECKSUM) {
            return Err(Unsupported::Ipc.into());
        }
        let mut tail = Self::EMPTY;
        tail.0[..4].copy_from_slice(&checksum.tag);
        Ok(tail)
    }
    pub(crate) fn art(tx: &Tx<'_>, tags: TxTags) -> Result<Self> {
        if !tags.contains(TxTags::ART) {
            return Err(Unsupported::Ipc.into());
        }
        let mut tail = Self::EMPTY;
        let start = if tags.contains(TxTags::CHECKSUM) {
            // An unused CSO tag still precedes the ART header.
            tail.0[0] = 1;
            4
        } else {
            0
        };
        tail.0[start] = 3;
        tail.0[start + 4..start + 30].copy_from_slice(tx.header());
        Ok(tail)
    }
}
/// Frame class in a receive completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Receive {
    /// Ethernet including a checksum-valid indication.
    Ethernet {
        /// Both IP and transport checksum checks passed in hardware.
        checked: bool,
    },
    /// Active radiotap data or a split portion of a packet.
    Radio(Fragment),
}
impl Receive {
    /// Decode the `BCMPCIE_PKT_FLAGS` bits of an RX completion. Check
    /// the completion status before trusting offload metadata.
    #[must_use]
    pub const fn decode(flags: u16) -> Self {
        if flags & 2 == 0 {
            Self::Ethernet {
                checked: flags & 0x800 != 0,
            }
        } else {
            Self::Radio(match flags >> 8 & 3 {
                0 => Fragment::Single,
                1 => Fragment::First,
                2 => Fragment::Middle,
                _ => Fragment::Last,
            })
        }
    }
}
