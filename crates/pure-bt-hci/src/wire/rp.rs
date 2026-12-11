//! Return parameters of the commands the bring-up sequence sends
//! (`struct hci_rp_*`), each decoded from a Command Complete's parameter
//! bytes (status first). `parse` returns `None` when the bytes are fewer
//! than the structure, as `hci_cc_func`'s `min_len` check rejects them.

use super::addr::BdAddr;

fn u16_at(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}

fn arr<const N: usize>(b: &[u8], at: usize) -> [u8; N] {
    let mut a = [0u8; N];
    a.copy_from_slice(&b[at..at + N]);
    a
}

macro_rules! need {
    ($b:expr, $n:expr) => {
        if $b.len() < $n {
            return None;
        }
    };
}

/// `struct hci_rp_read_local_version`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct LocalVersion {
    /// Status.
    pub status: u8,
    /// HCI version (`BLUETOOTH_VER_*`).
    pub hci_ver: u8,
    /// HCI revision.
    pub hci_rev: u16,
    /// LMP/LL version.
    pub lmp_ver: u8,
    /// Company identifier.
    pub manufacturer: u16,
    /// LMP/LL subversion.
    pub lmp_subver: u16,
}

impl LocalVersion {
    /// Size of the structure.
    pub const SIZE: usize = 9;
    /// Decode.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        need!(b, Self::SIZE);
        Some(Self {
            status: b[0],
            hci_ver: b[1],
            hci_rev: u16_at(b, 2),
            lmp_ver: b[4],
            manufacturer: u16_at(b, 5),
            lmp_subver: u16_at(b, 7),
        })
    }
    /// Encode (for models and tests).
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let r = self.hci_rev.to_le_bytes();
        let m = self.manufacturer.to_le_bytes();
        let s = self.lmp_subver.to_le_bytes();
        [
            self.status,
            self.hci_ver,
            r[0],
            r[1],
            self.lmp_ver,
            m[0],
            m[1],
            s[0],
            s[1],
        ]
    }
}

/// `struct hci_rp_read_local_commands`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LocalCommands {
    /// Status.
    pub status: u8,
    /// The 64-octet bit map.
    pub commands: [u8; 64],
}

impl LocalCommands {
    /// Size of the structure.
    pub const SIZE: usize = 65;
    /// Decode.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        need!(b, Self::SIZE);
        Some(Self {
            status: b[0],
            commands: arr(b, 1),
        })
    }
}

/// `struct hci_rp_read_local_features` / `hci_rp_le_read_local_features`
/// / `hci_rp_le_read_supported_states`: status and eight octets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Octets8 {
    /// Status.
    pub status: u8,
    /// The octets.
    pub bytes: [u8; 8],
}

impl Octets8 {
    /// Size of the structure.
    pub const SIZE: usize = 9;
    /// Decode.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        need!(b, Self::SIZE);
        Some(Self {
            status: b[0],
            bytes: arr(b, 1),
        })
    }
}

/// `struct hci_rp_read_local_ext_features`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct LocalExtFeatures {
    /// Status.
    pub status: u8,
    /// Page returned.
    pub page: u8,
    /// Highest page the controller has.
    pub max_page: u8,
    /// The page.
    pub features: [u8; 8],
}

impl LocalExtFeatures {
    /// Size of the structure.
    pub const SIZE: usize = 11;
    /// Decode.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        need!(b, Self::SIZE);
        Some(Self {
            status: b[0],
            page: b[1],
            max_page: b[2],
            features: arr(b, 3),
        })
    }
}

/// `struct hci_rp_read_buffer_size`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct BufferSize {
    /// Status.
    pub status: u8,
    /// ACL data packet length.
    pub acl_mtu: u16,
    /// SCO data packet length.
    pub sco_mtu: u8,
    /// ACL packets the controller buffers.
    pub acl_max_pkt: u16,
    /// SCO packets the controller buffers.
    pub sco_max_pkt: u16,
}

impl BufferSize {
    /// Size of the structure.
    pub const SIZE: usize = 8;
    /// Decode.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        need!(b, Self::SIZE);
        Some(Self {
            status: b[0],
            acl_mtu: u16_at(b, 1),
            sco_mtu: b[3],
            acl_max_pkt: u16_at(b, 4),
            sco_max_pkt: u16_at(b, 6),
        })
    }
}

/// `struct hci_rp_read_bd_addr`.
#[must_use]
pub fn bd_addr(b: &[u8]) -> Option<(u8, BdAddr)> {
    need!(b, 7);
    Some((b[0], BdAddr(arr(b, 1))))
}

/// `struct hci_rp_le_read_buffer_size`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct LeBufferSize {
    /// Status.
    pub status: u8,
    /// LE ACL data packet length (0 = share the BR/EDR buffers).
    pub le_mtu: u16,
    /// LE ACL packets.
    pub le_max_pkt: u8,
}

impl LeBufferSize {
    /// Size of the structure.
    pub const SIZE: usize = 4;
    /// Decode.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        need!(b, Self::SIZE);
        Some(Self {
            status: b[0],
            le_mtu: u16_at(b, 1),
            le_max_pkt: b[3],
        })
    }
}

/// `struct hci_rp_le_read_buffer_size_v2`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct LeBufferSizeV2 {
    /// Status.
    pub status: u8,
    /// LE ACL data packet length.
    pub acl_mtu: u16,
    /// LE ACL packets.
    pub acl_max_pkt: u8,
    /// ISO data packet length.
    pub iso_mtu: u16,
    /// ISO packets.
    pub iso_max_pkt: u8,
}

impl LeBufferSizeV2 {
    /// Size of the structure.
    pub const SIZE: usize = 7;
    /// Decode.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        need!(b, Self::SIZE);
        Some(Self {
            status: b[0],
            acl_mtu: u16_at(b, 1),
            acl_max_pkt: b[3],
            iso_mtu: u16_at(b, 4),
            iso_max_pkt: b[6],
        })
    }
}

/// `struct hci_rp_le_read_max_data_len`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct LeMaxDataLen {
    /// Status.
    pub status: u8,
    /// Max TX octets.
    pub tx_len: u16,
    /// Max TX time.
    pub tx_time: u16,
    /// Max RX octets.
    pub rx_len: u16,
    /// Max RX time.
    pub rx_time: u16,
}

impl LeMaxDataLen {
    /// Size of the structure.
    pub const SIZE: usize = 9;
    /// Decode.
    #[must_use]
    pub fn parse(b: &[u8]) -> Option<Self> {
        need!(b, Self::SIZE);
        Some(Self {
            status: b[0],
            tx_len: u16_at(b, 1),
            tx_time: u16_at(b, 3),
            rx_len: u16_at(b, 5),
            rx_time: u16_at(b, 7),
        })
    }
}

/// Status plus one byte (`hci_rp_read_num_supported_iac`,
/// `hci_rp_le_read_accept_list_size`, `.._resolv_list_size`,
/// `.._num_supported_adv_sets`, `hci_rp_read_page_scan_type`,
/// `hci_rp_read_def_err_data_reporting`, `hci_rp_read_inq_rsp_tx_power`,
/// `hci_rp_le_read_adv_tx_power`).
#[must_use]
pub fn status_u8(b: &[u8]) -> Option<(u8, u8)> {
    need!(b, 2);
    Some((b[0], b[1]))
}

/// Status plus one `u16` (`hci_rp_read_voice_setting`).
#[must_use]
pub fn status_u16(b: &[u8]) -> Option<(u8, u16)> {
    need!(b, 3);
    Some((b[0], u16_at(b, 1)))
}

/// Status plus two `u16`s (`hci_rp_read_page_scan_activity`,
/// `hci_rp_le_read_def_data_len`, `hci_rp_read_stored_link_key`).
#[must_use]
pub fn status_u16x2(b: &[u8]) -> Option<(u8, u16, u16)> {
    need!(b, 5);
    Some((b[0], u16_at(b, 1), u16_at(b, 3)))
}

/// Status plus three bytes (`hci_rp_read_class_of_dev`).
#[must_use]
pub fn status_class(b: &[u8]) -> Option<(u8, [u8; 3])> {
    need!(b, 4);
    Some((b[0], arr(b, 1)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts() {
        let v = LocalVersion {
            status: 0,
            hci_ver: 9,
            hci_rev: 0x1234,
            lmp_ver: 9,
            manufacturer: 2,
            lmp_subver: 0x5678,
        };
        assert_eq!(LocalVersion::parse(&v.to_bytes()), Some(v));
        assert_eq!(LocalVersion::parse(&v.to_bytes()[..8]), None);
        let b = BufferSize::parse(&[0, 0xfd, 0x03, 0x40, 0x08, 0, 0x0a, 0]).unwrap();
        assert_eq!(
            (b.acl_mtu, b.sco_mtu, b.acl_max_pkt, b.sco_max_pkt),
            (1021, 64, 8, 10)
        );
        assert_eq!(
            bd_addr(&[0, 1, 2, 3, 4, 5, 6]),
            Some((0, BdAddr([1, 2, 3, 4, 5, 6])))
        );
        let l = LeBufferSizeV2::parse(&[0, 0xfb, 0, 3, 0x64, 0, 2]).unwrap();
        assert_eq!(
            (l.acl_mtu, l.acl_max_pkt, l.iso_mtu, l.iso_max_pkt),
            (251, 3, 100, 2)
        );
    }

    proptest! {
        #[test]
        fn decoders_total(b in proptest::collection::vec(any::<u8>(), 0..80)) {
            prop_assert_eq!(LocalVersion::parse(&b).is_some(), b.len() >= 9);
            prop_assert_eq!(LocalCommands::parse(&b).is_some(), b.len() >= 65);
            prop_assert_eq!(BufferSize::parse(&b).is_some(), b.len() >= 8);
            prop_assert_eq!(LocalExtFeatures::parse(&b).is_some(), b.len() >= 11);
            prop_assert_eq!(LeBufferSize::parse(&b).is_some(), b.len() >= 4);
            prop_assert_eq!(LeMaxDataLen::parse(&b).is_some(), b.len() >= 9);
            prop_assert_eq!(bd_addr(&b).is_some(), b.len() >= 7);
            prop_assert_eq!(status_u16x2(&b).is_some(), b.len() >= 5);
        }
    }
}
