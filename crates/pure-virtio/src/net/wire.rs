//! virtio-net on-the-wire structures (`include/uapi/linux/virtio_net.h`):
//! the packet header, the control-queue header and payloads, the
//! configuration space offsets. Pure codecs over bytes.

use pure_hw::ByteSource;

/// `ETH_ALEN`.
pub const ETH_ALEN: usize = 6;
/// `ETH_HLEN`.
pub const ETH_HLEN: u32 = 14;
/// `VLAN_HLEN`.
pub const VLAN_HLEN: u32 = 4;
/// `ETH_DATA_LEN`: the default MTU.
pub const ETH_DATA_LEN: u32 = 1500;
/// `ETH_MIN_MTU`.
pub const ETH_MIN_MTU: u32 = 68;
/// `ETH_MAX_MTU`.
pub const ETH_MAX_MTU: u32 = 0xffff;
/// `IP_MAX_MTU`.
pub const IP_MAX_MTU: u32 = 0xffff;
/// `GOOD_PACKET_LEN`: `ETH_HLEN + VLAN_HLEN + ETH_DATA_LEN`.
pub const GOOD_PACKET_LEN: u32 = ETH_HLEN + VLAN_HLEN + ETH_DATA_LEN;
/// `PAGE_SIZE` as virtio_net sizes big and mergeable buffers by it.
pub const PAGE_SIZE: u32 = 4096;
/// `L1_CACHE_BYTES`, the mergeable buffer length granularity.
pub const L1_CACHE_BYTES: u32 = 64;
/// `MAX_SKB_FRAGS`.
pub const MAX_SKB_FRAGS: u16 = 17;

/// `sizeof(struct virtio_net_hdr_mrg_rxbuf)` = `sizeof(struct virtio_net_hdr_v1)`.
pub const HDR_LEN_V1: usize = 12;
/// `sizeof(struct virtio_net_hdr)`: legacy without `MRG_RXBUF`.
pub const HDR_LEN_LEGACY: usize = 10;

/// `VIRTIO_NET_HDR_F_NEEDS_CSUM`.
pub const HDR_F_NEEDS_CSUM: u8 = 1;
/// `VIRTIO_NET_HDR_F_DATA_VALID`.
pub const HDR_F_DATA_VALID: u8 = 2;
/// `VIRTIO_NET_HDR_F_RSC_INFO`.
pub const HDR_F_RSC_INFO: u8 = 4;
/// `VIRTIO_NET_HDR_GSO_NONE`.
pub const HDR_GSO_NONE: u8 = 0;
/// `VIRTIO_NET_HDR_GSO_TCPV4`.
pub const HDR_GSO_TCPV4: u8 = 1;
/// `VIRTIO_NET_HDR_GSO_UDP`.
pub const HDR_GSO_UDP: u8 = 3;
/// `VIRTIO_NET_HDR_GSO_TCPV6`.
pub const HDR_GSO_TCPV6: u8 = 4;
/// `VIRTIO_NET_HDR_GSO_UDP_L4`.
pub const HDR_GSO_UDP_L4: u8 = 5;
/// `VIRTIO_NET_HDR_GSO_ECN`.
pub const HDR_GSO_ECN: u8 = 0x80;

/// `struct virtio_net_hdr_v1` (and `virtio_net_hdr_mrg_rxbuf`, which is
/// the same bytes; the legacy `virtio_net_hdr` is the first 10).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct NetHdr {
    /// `VIRTIO_NET_HDR_F_*`.
    pub flags: u8,
    /// `VIRTIO_NET_HDR_GSO_*`.
    pub gso_type: u8,
    /// Ethernet + IP + transport header length.
    pub hdr_len: u16,
    /// Bytes to append to `hdr_len` per segment.
    pub gso_size: u16,
    /// Where checksumming starts.
    pub csum_start: u16,
    /// Where the checksum goes, from `csum_start`.
    pub csum_offset: u16,
    /// Merged receive buffers (mergeable rx only; 0 on transmit).
    pub num_buffers: u16,
}

impl NetHdr {
    /// Encode as the 12-byte v1 header.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; HDR_LEN_V1] {
        let mut b = [0u8; HDR_LEN_V1];
        b[0] = self.flags;
        b[1] = self.gso_type;
        b[2..4].copy_from_slice(&self.hdr_len.to_le_bytes());
        b[4..6].copy_from_slice(&self.gso_size.to_le_bytes());
        b[6..8].copy_from_slice(&self.csum_start.to_le_bytes());
        b[8..10].copy_from_slice(&self.csum_offset.to_le_bytes());
        b[10..12].copy_from_slice(&self.num_buffers.to_le_bytes());
        b
    }
    /// Decode a header of `hdr_len` bytes (10 or 12): `num_buffers` is
    /// read only when present.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B, hdr_len: usize) -> Self {
        Self {
            flags: b.u8_at(0),
            gso_type: b.u8_at(1),
            hdr_len: b.u16_at(2),
            gso_size: b.u16_at(4),
            csum_start: b.u16_at(6),
            csum_offset: b.u16_at(8),
            num_buffers: if hdr_len >= HDR_LEN_V1 {
                b.u16_at(10)
            } else {
                1
            },
        }
    }
    /// Does the device/driver ask for the checksum to be completed?
    #[inline(always)]
    #[must_use]
    pub const fn needs_csum(&self) -> bool {
        self.flags & HDR_F_NEEDS_CSUM != 0
    }
    /// Did the device validate the checksum?
    #[inline(always)]
    #[must_use]
    pub const fn data_valid(&self) -> bool {
        self.flags & HDR_F_DATA_VALID != 0
    }
    /// Is this a GSO packet?
    #[inline(always)]
    #[must_use]
    pub const fn is_gso(&self) -> bool {
        self.gso_type & !HDR_GSO_ECN != HDR_GSO_NONE
    }
}

/// `VIRTIO_NET_S_LINK_UP`.
pub const S_LINK_UP: u16 = 1;
/// `VIRTIO_NET_S_ANNOUNCE`.
pub const S_ANNOUNCE: u16 = 2;

/// `struct virtio_net_config` field offsets.
pub mod config {
    /// `mac[6]`.
    pub const MAC: usize = 0;
    /// `status` (`VIRTIO_NET_F_STATUS`).
    pub const STATUS: usize = 6;
    /// `max_virtqueue_pairs` (`VIRTIO_NET_F_MQ`).
    pub const MAX_VIRTQUEUE_PAIRS: usize = 8;
    /// `mtu` (`VIRTIO_NET_F_MTU`).
    pub const MTU: usize = 10;
    /// `speed` (`VIRTIO_NET_F_SPEED_DUPLEX`), Mb/s.
    pub const SPEED: usize = 12;
    /// `duplex`.
    pub const DUPLEX: usize = 16;
    /// `rss_max_key_size`.
    pub const RSS_MAX_KEY_SIZE: usize = 17;
    /// `rss_max_indirection_table_length`.
    pub const RSS_MAX_INDIRECTION_TABLE_LENGTH: usize = 18;
    /// `supported_hash_types`.
    pub const SUPPORTED_HASH_TYPES: usize = 20;
    /// `sizeof(struct virtio_net_config)`.
    pub const LEN: usize = 24;
}

/// `DUPLEX_HALF`.
pub const DUPLEX_HALF: u8 = 0;
/// `DUPLEX_FULL`.
pub const DUPLEX_FULL: u8 = 1;
/// `SPEED_UNKNOWN` as virtio reports it (any value above `INT_MAX`).
pub const SPEED_UNKNOWN: u32 = u32::MAX;

/// `struct virtio_net_ctrl_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CtrlHdr {
    /// `VIRTIO_NET_CTRL_*`.
    pub class: u8,
    /// The command within the class.
    pub cmd: u8,
}

impl CtrlHdr {
    /// Encode.
    #[inline(always)]
    #[must_use]
    pub const fn encode(&self) -> [u8; 2] {
        [self.class, self.cmd]
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            class: b.u8_at(0),
            cmd: b.u8_at(1),
        }
    }
}

/// `sizeof(struct virtio_net_ctrl_hdr)`.
pub const CTRL_HDR_LEN: usize = 2;
/// `sizeof(virtio_net_ctrl_ack)`.
pub const CTRL_ACK_LEN: usize = 1;
/// `VIRTIO_NET_OK`.
pub const NET_OK: u8 = 0;
/// `VIRTIO_NET_ERR`.
pub const NET_ERR: u8 = 1;

/// `VIRTIO_NET_CTRL_RX`.
pub const CTRL_RX: u8 = 0;
/// `VIRTIO_NET_CTRL_RX_PROMISC`.
pub const CTRL_RX_PROMISC: u8 = 0;
/// `VIRTIO_NET_CTRL_RX_ALLMULTI`.
pub const CTRL_RX_ALLMULTI: u8 = 1;
/// `VIRTIO_NET_CTRL_RX_ALLUNI`.
pub const CTRL_RX_ALLUNI: u8 = 2;
/// `VIRTIO_NET_CTRL_RX_NOMULTI`.
pub const CTRL_RX_NOMULTI: u8 = 3;
/// `VIRTIO_NET_CTRL_RX_NOUNI`.
pub const CTRL_RX_NOUNI: u8 = 4;
/// `VIRTIO_NET_CTRL_RX_NOBCAST`.
pub const CTRL_RX_NOBCAST: u8 = 5;
/// `VIRTIO_NET_CTRL_MAC`.
pub const CTRL_MAC: u8 = 1;
/// `VIRTIO_NET_CTRL_MAC_TABLE_SET`.
pub const CTRL_MAC_TABLE_SET: u8 = 0;
/// `VIRTIO_NET_CTRL_MAC_ADDR_SET`.
pub const CTRL_MAC_ADDR_SET: u8 = 1;
/// `VIRTIO_NET_CTRL_VLAN`.
pub const CTRL_VLAN: u8 = 2;
/// `VIRTIO_NET_CTRL_VLAN_ADD`.
pub const CTRL_VLAN_ADD: u8 = 0;
/// `VIRTIO_NET_CTRL_VLAN_DEL`.
pub const CTRL_VLAN_DEL: u8 = 1;
/// `VIRTIO_NET_CTRL_ANNOUNCE`.
pub const CTRL_ANNOUNCE: u8 = 3;
/// `VIRTIO_NET_CTRL_ANNOUNCE_ACK`.
pub const CTRL_ANNOUNCE_ACK: u8 = 0;
/// `VIRTIO_NET_CTRL_MQ`.
pub const CTRL_MQ: u8 = 4;
/// `VIRTIO_NET_CTRL_MQ_VQ_PAIRS_SET`.
pub const CTRL_MQ_VQ_PAIRS_SET: u8 = 0;
/// `VIRTIO_NET_CTRL_MQ_VQ_PAIRS_MIN`.
pub const CTRL_MQ_VQ_PAIRS_MIN: u16 = 1;
/// `VIRTIO_NET_CTRL_MQ_VQ_PAIRS_MAX`.
pub const CTRL_MQ_VQ_PAIRS_MAX: u16 = 0x8000;
/// `VIRTIO_NET_CTRL_GUEST_OFFLOADS`.
pub const CTRL_GUEST_OFFLOADS: u8 = 5;
/// `VIRTIO_NET_CTRL_GUEST_OFFLOADS_SET`.
pub const CTRL_GUEST_OFFLOADS_SET: u8 = 0;

/// Encode a `struct virtio_net_ctrl_mac` (`entries` then `macs[]`) into
/// `out`; returns the bytes written, or `None` if `out` is too small.
#[must_use]
pub fn encode_mac_table(macs: &[[u8; ETH_ALEN]], out: &mut [u8]) -> Option<usize> {
    let need = 4 + macs.len() * ETH_ALEN;
    if out.len() < need {
        return None;
    }
    out[0..4].copy_from_slice(&(macs.len() as u32).to_le_bytes());
    for (i, m) in macs.iter().enumerate() {
        out[4 + i * ETH_ALEN..4 + (i + 1) * ETH_ALEN].copy_from_slice(m);
    }
    Some(need)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn header_bytes_follow_the_struct() {
        let h = NetHdr {
            flags: HDR_F_NEEDS_CSUM,
            gso_type: HDR_GSO_TCPV4 | HDR_GSO_ECN,
            hdr_len: 54,
            gso_size: 1448,
            csum_start: 34,
            csum_offset: 16,
            num_buffers: 3,
        };
        let b = h.encode();
        assert_eq!(&b[..2], &[1, 0x81]);
        assert_eq!(&b[2..4], &54u16.to_le_bytes());
        assert_eq!(&b[10..12], &[3, 0]);
        assert!(h.needs_csum() && h.is_gso() && !h.data_valid());
        assert_eq!(NetHdr::decode(&b, HDR_LEN_V1), h);
        let legacy = NetHdr::decode(&b[..HDR_LEN_LEGACY], HDR_LEN_LEGACY);
        assert_eq!(legacy.num_buffers, 1);
        assert_eq!(
            CtrlHdr {
                class: CTRL_MQ,
                cmd: CTRL_MQ_VQ_PAIRS_SET
            }
            .encode(),
            [4, 0]
        );
        let mut out = [0u8; 32];
        assert_eq!(
            encode_mac_table(&[[1, 2, 3, 4, 5, 6], [7, 8, 9, 10, 11, 12]], &mut out),
            Some(16)
        );
        assert_eq!(
            &out[..16],
            &[2, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
        );
        assert_eq!(encode_mac_table(&[[0; 6]; 5], &mut out), None);
        assert_eq!(config::LEN, 24);
        assert_eq!(GOOD_PACKET_LEN, 1518);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn header_roundtrips(flags: u8, gso: u8, hl: u16, gs: u16, cs: u16, co: u16, nb: u16) {
            let h = NetHdr { flags, gso_type: gso, hdr_len: hl, gso_size: gs, csum_start: cs, csum_offset: co, num_buffers: nb };
            prop_assert_eq!(NetHdr::decode(&h.encode(), HDR_LEN_V1), h);
            let c = CtrlHdr { class: flags, cmd: gso };
            prop_assert_eq!(CtrlHdr::decode(&c.encode()), c);
        }
    }
}
