//! Transmit: the header a frame is prepended with and the chain it goes
//! out as (Linux `xmit_skb()`, `virtio_net_hdr_from_skb()`).
//!
//! Linux pushes the header into the frame's headroom when the device
//! allows any layout; here the header is always its own segment, written
//! by the caller into memory it owns, so the same chain works on every
//! device (`can_push = false` path: `sg_set_buf(sq->sg, hdr, hdr_len)` then
//! the frame).

use hw::{Barrier, Segment};

use crate::error::Invalid;
use crate::net::wire::{
    HDR_F_NEEDS_CSUM, HDR_GSO_ECN, HDR_GSO_NONE, HDR_GSO_TCPV4, HDR_GSO_TCPV6, HDR_GSO_UDP,
    HDR_GSO_UDP_L4, MAX_SKB_FRAGS, NetHdr,
};
use crate::ring::{AddError, Slot, Virtqueue};

/// The most segments a frame may be sent as: the header plus
/// `MAX_SKB_FRAGS + 1` (linear part and fragments).
pub const MAX_TX_SEGMENTS: usize = MAX_SKB_FRAGS as usize + 2;

/// Segmentation offload kinds (`VIRTIO_NET_HDR_GSO_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GsoType {
    /// TCP over IPv4 (TSO).
    TcpV4,
    /// TCP over IPv6.
    TcpV6,
    /// UDP fragmentation (UFO).
    Udp,
    /// UDP segmentation (USO).
    UdpL4,
}

impl GsoType {
    /// The header's `gso_type` value.
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            Self::TcpV4 => HDR_GSO_TCPV4,
            Self::TcpV6 => HDR_GSO_TCPV6,
            Self::Udp => HDR_GSO_UDP,
            Self::UdpL4 => HDR_GSO_UDP_L4,
        }
    }
}

/// What the device should do to the frame (`skb->ip_summed`,
/// `skb_shinfo(skb)->gso_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TxOffload {
    /// Nothing: the frame is complete.
    #[default]
    None,
    /// Complete one checksum (`CHECKSUM_PARTIAL`): sum from `start` and
    /// store at `start + offset`.
    Csum {
        /// `skb_checksum_start_offset()`.
        start: u16,
        /// `skb->csum_offset`.
        offset: u16,
    },
    /// Segment (`SKB_GSO_*`), with the checksum the segments need.
    Gso {
        /// The protocol.
        kind: GsoType,
        /// ECN marked (`SKB_GSO_TCP_ECN`).
        ecn: bool,
        /// `skb_headlen` worth of headers (`hdr_len`).
        hdr_len: u16,
        /// `gso_size`.
        gso_size: u16,
        /// Checksum start.
        csum_start: u16,
        /// Checksum offset.
        csum_offset: u16,
    },
}

/// `virtio_net_hdr_from_skb()`'s output for `offload`; `num_buffers` is 0
/// on transmit ("if (vi->mergeable_rx_bufs) hdr->num_buffers = 0").
#[inline]
#[must_use]
pub const fn tx_header(offload: TxOffload) -> NetHdr {
    match offload {
        TxOffload::None => NetHdr {
            flags: 0,
            gso_type: HDR_GSO_NONE,
            hdr_len: 0,
            gso_size: 0,
            csum_start: 0,
            csum_offset: 0,
            num_buffers: 0,
        },
        TxOffload::Csum { start, offset } => NetHdr {
            flags: HDR_F_NEEDS_CSUM,
            gso_type: HDR_GSO_NONE,
            hdr_len: 0,
            gso_size: 0,
            csum_start: start,
            csum_offset: offset,
            num_buffers: 0,
        },
        TxOffload::Gso {
            kind,
            ecn,
            hdr_len,
            gso_size,
            csum_start,
            csum_offset,
        } => NetHdr {
            flags: HDR_F_NEEDS_CSUM,
            gso_type: kind.code() | if ecn { HDR_GSO_ECN } else { 0 },
            hdr_len,
            gso_size,
            csum_start,
            csum_offset,
            num_buffers: 0,
        },
    }
}

/// The out-chain for one frame: `hdr` (the caller wrote
/// [`tx_header`]`.encode()` there) followed by the payload segments, into
/// `scratch`. Fails if the payload has no segments, an empty one, or more
/// than [`MAX_TX_SEGMENTS`]` - 1`.
#[inline]
pub fn chain<'a>(
    hdr: Segment,
    payload: &[Segment],
    scratch: &'a mut [Segment],
) -> Result<&'a [Segment], Invalid> {
    if payload.is_empty() {
        return Err(Invalid::EmptyChain);
    }
    let n = payload.len() + 1;
    if n > scratch.len() || n > MAX_TX_SEGMENTS {
        return Err(Invalid::TooManySegments {
            have: payload.len() as u32,
            max: (MAX_TX_SEGMENTS - 1) as u32,
        });
    }
    scratch[0] = hdr;
    for (s, p) in scratch[1..n].iter_mut().zip(payload) {
        if p.is_empty() {
            return Err(Invalid::EmptyChain);
        }
        *s = *p;
    }
    Ok(&scratch[..n])
}

/// Queue one frame (`xmit_skb()`): build the chain and add it. Does not
/// kick; batch with [`Virtqueue::kick`].
#[inline]
pub fn transmit<B: Barrier + ?Sized, T: Copy, Q: Virtqueue<T>>(
    vq: &mut Q,
    hal: &B,
    hdr: Segment,
    payload: &[Segment],
    token: T,
) -> Result<Slot, AddError> {
    let mut scratch = [Segment::default(); MAX_TX_SEGMENTS];
    let out = chain(hdr, payload, &mut scratch)?;
    vq.add(hal, out, &[], token)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;

    #[test]
    fn headers_follow_virtio_net_hdr_from_skb() {
        assert_eq!(tx_header(TxOffload::None), NetHdr::default());
        let h = tx_header(TxOffload::Csum {
            start: 34,
            offset: 16,
        });
        assert_eq!(
            (h.flags, h.gso_type, h.csum_start, h.csum_offset),
            (HDR_F_NEEDS_CSUM, 0, 34, 16)
        );
        let h = tx_header(TxOffload::Gso {
            kind: GsoType::TcpV6,
            ecn: true,
            hdr_len: 74,
            gso_size: 1440,
            csum_start: 54,
            csum_offset: 16,
        });
        assert_eq!(h.gso_type, HDR_GSO_TCPV6 | HDR_GSO_ECN);
        assert_eq!((h.hdr_len, h.gso_size, h.num_buffers), (74, 1440, 0));
        assert_eq!(GsoType::Udp.code(), 3);
        assert_eq!(GsoType::UdpL4.code(), 5);
        assert_eq!(GsoType::TcpV4.code(), 1);
    }

    #[test]
    fn chain_is_header_then_payload() {
        let hdr = Segment::new(BusAddr(0x100), 12);
        let p = [
            Segment::new(BusAddr(0x1000), 60),
            Segment::new(BusAddr(0x2000), 1400),
        ];
        let mut scratch = [Segment::default(); MAX_TX_SEGMENTS];
        let c = chain(hdr, &p, &mut scratch).unwrap();
        assert_eq!(c, &[hdr, p[0], p[1]]);
        assert_eq!(chain(hdr, &[], &mut scratch), Err(Invalid::EmptyChain));
        assert_eq!(
            chain(hdr, &[Segment::new(BusAddr(1), 0)], &mut scratch),
            Err(Invalid::EmptyChain)
        );
        let many = [Segment::new(BusAddr(1), 1); MAX_TX_SEGMENTS];
        assert!(matches!(
            chain(hdr, &many, &mut scratch),
            Err(Invalid::TooManySegments { .. })
        ));
        let mut small = [Segment::default(); 2];
        assert!(matches!(
            chain(hdr, &p, &mut small),
            Err(Invalid::TooManySegments { .. })
        ));
    }
}
