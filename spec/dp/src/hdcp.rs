//! Content-protection fields in the native DisplayPort address space.
//! These codecs describe the wire only. Authentication, revocation and
//! cipher decisions require the trusted content-protection provider.
//!
//! linux: `include/drm/display/drm_dp.h`, `hdcp/samsung/auth13.c`,
//! `auth22.c` and `auth22-repeater.c`.

/// HDCP 1.x DPCD addressing.
pub mod legacy {
    /// Receiver key selection vector.
    pub const BKSV: u32 = 0x68000;
    /// Receiver link verification response.
    pub const RI_PRIME: u32 = 0x68005;
    /// Transmitter key selection vector.
    pub const AKSV: u32 = 0x68007;
    /// Transmitter nonce.
    pub const AN: u32 = 0x6800c;
    /// Twenty-byte repeater response.
    pub const V_PRIME: u32 = 0x68014;
    /// Receiver capabilities.
    pub const BCAPS: u32 = 0x68028;
    /// Link integrity and readiness.
    pub const BSTATUS: u32 = 0x68029;
    /// Little-endian two-byte repeater topology.
    pub const BINFO: u32 = 0x6802a;
    /// Repeated-address selector FIFO.
    pub const KSV_FIFO: u32 = 0x6802c;
    /// Bytes per full read of [`KSV_FIFO`].
    pub const FIFO_BYTES: u8 = 15;
    /// Maximum bytes of selectors in a seven-bit device count.
    pub const MAX_LIST: usize = 127 * 5;
    /// Check the bit count of a public selector. The trusted service
    /// must separately verify its authenticity and revocation status.
    pub const fn well_formed(selector: [u8; 5]) -> bool {
        let [b0, b1, b2, b3, b4] = selector;
        u64::from_le_bytes([b0, b1, b2, b3, b4, 0, 0, 0]).count_ones() == 20
    }
}

/// HDCP 2.2 DPCD addressing.
pub mod modern {
    /// Transmitter random value.
    pub const RTX: u32 = 0x69000;
    /// Transmitter capabilities.
    pub const TX_CAPS: u32 = 0x69008;
    /// Receiver certificate.
    pub const CERT_RX: u32 = 0x6900b;
    /// Receiver random value.
    pub const RRX: u32 = 0x69215;
    /// Receiver capabilities.
    pub const RX_CAPS: u32 = 0x6921d;
    /// Wrapped fresh exchange.
    pub const EKPUB_KM: u32 = 0x69220;
    /// Stored pairing exchange.
    pub const EKH_KM_WR: u32 = 0x692a0;
    /// Companion value for the stored pairing.
    pub const M: u32 = 0x692b0;
    /// Authentication response.
    pub const H_PRIME: u32 = 0x692c0;
    /// Pairing information from the receiver.
    pub const EKH_KM_RD: u32 = 0x692e0;
    /// Locality challenge.
    pub const RN: u32 = 0x692f0;
    /// Locality response.
    pub const L_PRIME: u32 = 0x692f8;
    /// Wrapped session exchange.
    pub const EDKEY_KS: u32 = 0x69318;
    /// Session initialization vector.
    pub const RIV: u32 = 0x69328;
    /// Big-endian two-byte repeater topology.
    pub const RX_INFO: u32 = 0x69330;
    /// Repeater list sequence number.
    pub const SEQ_NUM_V: u32 = 0x69332;
    /// First half of the repeater response.
    pub const V_PRIME: u32 = 0x69335;
    /// Downstream receiver identifiers.
    pub const RECEIVER_ID_LIST: u32 = 0x69345;
    /// Repeater acknowledgement.
    pub const V: u32 = 0x693e0;
    /// Stream management sequence number.
    pub const SEQ_NUM_M: u32 = 0x693f0;
    /// Stream count.
    pub const K: u32 = 0x693f3;
    /// Stream identifier and content type pairs.
    pub const STREAM_ID_TYPE: u32 = 0x693f5;
    /// Stream verification response.
    pub const M_PRIME: u32 = 0x69473;
    /// Receiver status.
    pub const RX_STATUS: u32 = 0x69493;
    /// Content type on a non-repeating receiver.
    pub const STREAM_TYPE: u32 = 0x69494;
    /// Maximum bytes of receiver identifiers in a five-bit device count.
    pub const MAX_LIST: usize = 31 * 5;
}

/// Wire authentication protocol.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Version {
    /// HDCP 1.3 over DisplayPort.
    V13,
    /// HDCP 2.2 over DisplayPort.
    V22,
}

/// Receiver capability interpretation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capabilities {
    /// The advertised protocol is available.
    pub capable: bool,
    /// The receiver authenticates downstream devices.
    pub repeater: bool,
}
impl Capabilities {
    /// BCAPS byte.
    pub const fn legacy(value: u8) -> Self {
        Self {
            capable: value & 1 != 0,
            repeater: value & 2 != 0,
        }
    }
    /// RX_CAPS version and capability bytes.
    pub const fn modern(value: [u8; 3]) -> Self {
        Self {
            capable: value[0] == 2 && value[2] & 2 != 0,
            repeater: value[2] & 1 != 0,
        }
    }
}

/// Version-specific interpretation of BSTATUS or RX_STATUS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Which wire protocol produced this byte.
    pub version: Version,
    /// Raw status.
    pub raw: u8,
}
impl Status {
    /// Repeater list ready.
    pub const fn ready(self) -> bool {
        self.raw & 1 != 0
    }
    /// Receiver R0 response ready.
    pub const fn r_prime(self) -> bool {
        matches!(self.version, Version::V13) && self.raw & 2 != 0
    }
    /// H prime response ready.
    pub const fn h_prime(self) -> bool {
        matches!(self.version, Version::V22) && self.raw & 2 != 0
    }
    /// Pairing information available.
    pub const fn pairing(self) -> bool {
        matches!(self.version, Version::V22) && self.raw & 4 != 0
    }
    /// The receiver requests a fresh authentication.
    pub const fn reauthenticate(self) -> bool {
        self.raw & 8 != 0
    }
    /// Authentication is no longer valid on the link.
    pub const fn failed(self) -> bool {
        self.raw
            & match self.version {
                Version::V13 => 4,
                Version::V22 => 16,
            }
            != 0
    }
}

/// Repeater limits and declared list length.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Topology {
    version: Version,
    raw: u16,
}
impl Topology {
    /// Decode BINFO or RX_INFO in wire order.
    pub const fn parse(version: Version, bytes: [u8; 2]) -> Self {
        let raw = match version {
            Version::V13 => u16::from_le_bytes(bytes),
            Version::V22 => u16::from_be_bytes(bytes),
        };
        Self { version, raw }
    }
    /// Host-order word for diagnostics.
    pub const fn raw(self) -> u16 {
        self.raw
    }
    /// Number of downstream devices.
    pub const fn count(self) -> u8 {
        match self.version {
            Version::V13 => (self.raw & 0x7f) as u8,
            Version::V22 => ((self.raw >> 4) & 0x1f) as u8,
        }
    }
    /// Bytes of public selectors or receiver identifiers.
    pub const fn bytes(self) -> usize {
        self.count() as usize * 5
    }
    /// Downstream tree depth.
    pub const fn depth(self) -> u8 {
        let shift = match self.version {
            Version::V13 => 8,
            Version::V22 => 9,
        };
        ((self.raw >> shift) & 7) as u8
    }
    /// Device count or cascade depth exceeded a protocol limit.
    pub const fn overflow(self) -> bool {
        self.raw
            & match self.version {
                Version::V13 => 0x880,
                Version::V22 => 0x0c,
            }
            != 0
    }
    /// A modern repeater advertises 2.0 or 1.x downstream devices.
    pub const fn older_downstream(self) -> bool {
        matches!(self.version, Version::V22) && self.raw & 3 != 0
    }
}
