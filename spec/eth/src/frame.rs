//! Ethernet II framing and 802.1Q tags (IEEE 802.3 clause 3; IEEE
//! 802.1Q §9.6; Linux `include/uapi/linux/if_ether.h`,
//! `include/linux/if_vlan.h`).

use crate::MacAddr;

/// `ETH_ALEN`: octets in an address.
pub const ETH_ALEN: usize = 6;
/// `ETH_HLEN`: destination, source and EtherType.
pub const ETH_HLEN: usize = 14;
/// `ETH_ZLEN`: the minimum frame without FCS; shorter frames are padded.
pub const ETH_ZLEN: usize = 60;
/// `ETH_DATA_LEN`: the standard MTU.
pub const ETH_DATA_LEN: usize = 1500;
/// `ETH_FRAME_LEN`: the maximum standard frame without FCS.
pub const ETH_FRAME_LEN: usize = 1514;
/// `ETH_FCS_LEN`: the frame check sequence.
pub const ETH_FCS_LEN: usize = 4;
/// `VLAN_HLEN`: one 802.1Q tag (TPID + TCI).
pub const VLAN_HLEN: usize = 4;
/// `VLAN_ETH_HLEN`: an Ethernet header with one tag.
pub const VLAN_ETH_HLEN: usize = 18;

/// `ETH_P_IP`: IPv4.
pub const ETH_P_IP: u16 = 0x0800;
/// `ETH_P_ARP`: ARP.
pub const ETH_P_ARP: u16 = 0x0806;
/// `ETH_P_8021Q`: an 802.1Q VLAN tag (customer TPID).
pub const ETH_P_8021Q: u16 = 0x8100;
/// `ETH_P_IPV6`: IPv6.
pub const ETH_P_IPV6: u16 = 0x86dd;
/// `ETH_P_PAUSE`: 802.3x MAC control (PAUSE frames).
pub const ETH_P_PAUSE: u16 = 0x8808;
/// `ETH_P_8021AD`: an 802.1ad service tag (QinQ).
pub const ETH_P_8021AD: u16 = 0x88a8;
/// `ETH_P_1588`: IEEE 1588 (PTP) over Ethernet.
pub const ETH_P_1588: u16 = 0x88f7;
/// `ETH_P_LLDP`: LLDP.
pub const ETH_P_LLDP: u16 = 0x88cc;

/// An Ethernet II header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// Destination address.
    pub dst: MacAddr,
    /// Source address.
    pub src: MacAddr,
    /// EtherType (or the TPID of a tag), host order.
    pub ethertype: u16,
}

impl Header {
    /// The 14 header bytes.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; ETH_HLEN] {
        let mut b = [0u8; ETH_HLEN];
        let mut i = 0;
        while i < ETH_ALEN {
            b[i] = self.dst.0[i];
            b[ETH_ALEN + i] = self.src.0[i];
            i += 1;
        }
        let t = self.ethertype.to_be_bytes();
        b[12] = t[0];
        b[13] = t[1];
        b
    }

    /// The header at the start of `frame`, if it is long enough.
    #[inline]
    #[must_use]
    pub fn decode(frame: &[u8]) -> Option<Self> {
        let b: &[u8; ETH_HLEN] = frame.get(..ETH_HLEN)?.try_into().ok()?;
        let mut dst = [0u8; ETH_ALEN];
        let mut src = [0u8; ETH_ALEN];
        dst.copy_from_slice(&b[..6]);
        src.copy_from_slice(&b[6..12]);
        Some(Self {
            dst: MacAddr(dst),
            src: MacAddr(src),
            ethertype: u16::from_be_bytes([b[12], b[13]]),
        })
    }
}

/// An 802.1Q tag control information word: priority code point (3 bits),
/// drop eligible indicator, VLAN id (12 bits).
#[inline]
#[must_use]
pub const fn tci(pcp: u8, dei: bool, vid: u16) -> u16 {
    ((pcp as u16 & 7) << 13) | ((dei as u16) << 12) | (vid & 0x0fff)
}

/// The VLAN id of a TCI (`VLAN_VID_MASK`).
#[inline]
#[must_use]
pub const fn tci_vid(tci: u16) -> u16 {
    tci & 0x0fff
}

/// The priority code point of a TCI (`VLAN_PRIO_MASK >> VLAN_PRIO_SHIFT`).
#[inline]
#[must_use]
pub const fn tci_pcp(tci: u16) -> u8 {
    (tci >> 13) as u8
}

/// The drop-eligible bit of a TCI (`VLAN_CFI_MASK`).
#[inline]
#[must_use]
pub const fn tci_dei(tci: u16) -> bool {
    tci & 0x1000 != 0
}

/// Write a frame (`dst`, `src`, `ethertype`, then `payload`) into `out`;
/// returns its length, or `None` if `out` is too short. No padding and no
/// FCS: the NIC appends both.
#[inline]
#[must_use]
pub fn write(
    out: &mut [u8],
    dst: MacAddr,
    src: MacAddr,
    ethertype: u16,
    payload: &[u8],
) -> Option<usize> {
    let len = ETH_HLEN.checked_add(payload.len())?;
    let o = out.get_mut(..len)?;
    o[..ETH_HLEN].copy_from_slice(
        &Header {
            dst,
            src,
            ethertype,
        }
        .encode(),
    );
    o[ETH_HLEN..].copy_from_slice(payload);
    Some(len)
}

/// Insert an 802.1Q tag after the source address of the frame in
/// `out[..len]` (what a NIC does on transmit with tag insertion); returns
/// the new length, or `None` if `out` has no room or the frame has no
/// header.
#[inline]
#[must_use]
pub fn insert_tag(out: &mut [u8], len: usize, tpid: u16, tci: u16) -> Option<usize> {
    if len < ETH_HLEN {
        return None;
    }
    let new = len.checked_add(VLAN_HLEN)?;
    let o = out.get_mut(..new)?;
    o.copy_within(12..len, 12 + VLAN_HLEN);
    o[12..14].copy_from_slice(&tpid.to_be_bytes());
    o[14..16].copy_from_slice(&tci.to_be_bytes());
    Some(new)
}

/// The TCI of a frame carrying an 802.1Q or 802.1ad tag, and the
/// EtherType inside it.
#[inline]
#[must_use]
pub fn tag_of(frame: &[u8]) -> Option<(u16, u16)> {
    let h = Header::decode(frame)?;
    if h.ethertype != ETH_P_8021Q && h.ethertype != ETH_P_8021AD {
        return None;
    }
    let t = frame.get(14..18)?;
    Some((
        u16::from_be_bytes([t[0], t[1]]),
        u16::from_be_bytes([t[2], t[3]]),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn header_roundtrip(d: [u8; 6], s: [u8; 6], t: u16, rest in prop::collection::vec(any::<u8>(), 0..8)) {
            let h = Header { dst: MacAddr(d), src: MacAddr(s), ethertype: t };
            let mut f = h.encode().to_vec();
            f.extend_from_slice(&rest);
            prop_assert_eq!(Header::decode(&f), Some(h));
            prop_assert_eq!(Header::decode(&f[..13]), None);
        }

        #[test]
        fn tci_roundtrip(pcp in 0u8..8, dei: bool, vid in 0u16..4096) {
            let t = tci(pcp, dei, vid);
            prop_assert_eq!((tci_pcp(t), tci_dei(t), tci_vid(t)), (pcp, dei, vid));
        }

        #[test]
        fn tag_insert_then_read(payload in prop::collection::vec(any::<u8>(), 0..32), t: u16) {
            let mut buf = [0u8; 64];
            let n = write(&mut buf, MacAddr::BROADCAST, MacAddr([2, 0, 0, 0, 0, 1]), ETH_P_IP, &payload).unwrap();
            let m = insert_tag(&mut buf, n, ETH_P_8021Q, t).unwrap();
            prop_assert_eq!(m, n + VLAN_HLEN);
            prop_assert_eq!(tag_of(&buf[..m]), Some((t, ETH_P_IP)));
            prop_assert_eq!(&buf[18..m], &payload[..]);
        }
    }

    #[test]
    fn write_rejects_short_buffers() {
        let mut b = [0u8; 15];
        assert_eq!(
            write(&mut b, MacAddr::ZERO, MacAddr::ZERO, 1, &[1, 2]),
            None
        );
        assert_eq!(
            write(&mut b, MacAddr::ZERO, MacAddr::ZERO, 1, &[1]),
            Some(15)
        );
    }
}
