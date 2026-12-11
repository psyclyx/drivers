//! ARP for IPv4 over Ethernet (RFC 826; Linux
//! `include/uapi/linux/if_arp.h`).

use crate::MacAddr;
use crate::frame::{ETH_HLEN, ETH_P_ARP, ETH_P_IP, ETH_ZLEN, Header};

/// Octets in an Ethernet/IPv4 ARP packet.
pub const ARP_LEN: usize = 28;
/// `ARPHRD_ETHER`: the hardware type.
pub const ARPHRD_ETHER: u16 = 1;
/// `ARPOP_REQUEST`.
pub const ARPOP_REQUEST: u16 = 1;
/// `ARPOP_REPLY`.
pub const ARPOP_REPLY: u16 = 2;

/// An ARP packet for IPv4 over Ethernet (`struct arphdr` plus its
/// addresses).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ArpPacket {
    /// `ARPOP_*`.
    pub op: u16,
    /// Sender hardware address.
    pub sha: MacAddr,
    /// Sender protocol address.
    pub spa: [u8; 4],
    /// Target hardware address.
    pub tha: MacAddr,
    /// Target protocol address.
    pub tpa: [u8; 4],
}

impl ArpPacket {
    /// The 28 packet bytes.
    #[must_use]
    pub fn encode(&self) -> [u8; ARP_LEN] {
        let mut b = [0u8; ARP_LEN];
        b[0..2].copy_from_slice(&ARPHRD_ETHER.to_be_bytes());
        b[2..4].copy_from_slice(&ETH_P_IP.to_be_bytes());
        b[4] = 6;
        b[5] = 4;
        b[6..8].copy_from_slice(&self.op.to_be_bytes());
        b[8..14].copy_from_slice(&self.sha.0);
        b[14..18].copy_from_slice(&self.spa);
        b[18..24].copy_from_slice(&self.tha.0);
        b[24..28].copy_from_slice(&self.tpa);
        b
    }

    /// An Ethernet/IPv4 ARP packet at the start of `b`; `None` for any
    /// other hardware or protocol type.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        let b = b.get(..ARP_LEN)?;
        let be = |i: usize| u16::from_be_bytes([b[i], b[i + 1]]);
        if be(0) != ARPHRD_ETHER || be(2) != ETH_P_IP || b[4] != 6 || b[5] != 4 {
            return None;
        }
        let mac = |i: usize| {
            let mut m = [0u8; 6];
            m.copy_from_slice(&b[i..i + 6]);
            MacAddr(m)
        };
        let ip = |i: usize| {
            let mut a = [0u8; 4];
            a.copy_from_slice(&b[i..i + 4]);
            a
        };
        Some(Self {
            op: be(6),
            sha: mac(8),
            spa: ip(14),
            tha: mac(18),
            tpa: ip(24),
        })
    }
}

/// A broadcast "who has `tpa`, tell `spa`" frame from `sha`, zero-padded
/// to `ETH_ZLEN`.
#[must_use]
pub fn request_frame(sha: MacAddr, spa: [u8; 4], tpa: [u8; 4]) -> [u8; ETH_ZLEN] {
    let mut f = [0u8; ETH_ZLEN];
    f[..ETH_HLEN].copy_from_slice(
        &Header {
            dst: MacAddr::BROADCAST,
            src: sha,
            ethertype: ETH_P_ARP,
        }
        .encode(),
    );
    let p = ArpPacket {
        op: ARPOP_REQUEST,
        sha,
        spa,
        tha: MacAddr::ZERO,
        tpa,
    };
    f[ETH_HLEN..ETH_HLEN + ARP_LEN].copy_from_slice(&p.encode());
    f
}

/// If `frame` is an ARP reply to `us` for `our_ip`, the sender's hardware
/// and protocol addresses.
#[must_use]
pub fn reply_from(frame: &[u8], us: MacAddr, our_ip: [u8; 4]) -> Option<(MacAddr, [u8; 4])> {
    if Header::decode(frame)?.ethertype != ETH_P_ARP {
        return None;
    }
    let p = ArpPacket::decode(frame.get(ETH_HLEN..)?)?;
    (p.op == ARPOP_REPLY && p.tha == us && p.tpa == our_ip).then_some((p.sha, p.spa))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn packet_roundtrip(op: u16, sha: [u8; 6], spa: [u8; 4], tha: [u8; 6], tpa: [u8; 4]) {
            let p = ArpPacket { op, sha: MacAddr(sha), spa, tha: MacAddr(tha), tpa };
            prop_assert_eq!(ArpPacket::decode(&p.encode()), Some(p));
        }
    }

    #[test]
    fn request_and_reply() {
        let us = MacAddr([0x52, 0x54, 0, 0x12, 0x34, 0x56]);
        let gw = MacAddr([0x52, 0x55, 0x0a, 0, 2, 2]);
        let req = request_frame(us, [10, 0, 2, 15], [10, 0, 2, 2]);
        assert_eq!(&req[..6], &[0xff; 6]);
        assert_eq!(&req[12..14], &[0x08, 0x06]);
        let asked = ArpPacket::decode(&req[14..]).unwrap();
        assert_eq!((asked.op, asked.tpa), (ARPOP_REQUEST, [10, 0, 2, 2]));
        // The gateway's answer.
        let mut rep = [0u8; 60];
        rep[..14].copy_from_slice(
            &Header {
                dst: us,
                src: gw,
                ethertype: ETH_P_ARP,
            }
            .encode(),
        );
        let a = ArpPacket {
            op: ARPOP_REPLY,
            sha: gw,
            spa: [10, 0, 2, 2],
            tha: us,
            tpa: [10, 0, 2, 15],
        };
        rep[14..42].copy_from_slice(&a.encode());
        assert_eq!(
            reply_from(&rep, us, [10, 0, 2, 15]),
            Some((gw, [10, 0, 2, 2]))
        );
        assert_eq!(reply_from(&rep, gw, [10, 0, 2, 15]), None);
        assert_eq!(reply_from(&req, us, [10, 0, 2, 15]), None);
    }
}
