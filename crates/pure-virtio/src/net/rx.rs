//! Receive: buffer sizing per mode and the mergeable-buffer reassembly
//! state machine (Linux `virtio_net.c`: `mergeable_min_buf_len()`,
//! `get_mergeable_buf_len()`, `add_recvbuf_small()`, `add_recvbuf_big()`,
//! `receive_buf()`, `receive_mergeable()`).
//!
//! The driver posts caller buffers as single in-segments and gets used
//! entries back; the header the device wrote lives in the caller's buffer,
//! so the caller reads it (through [`pure_hw::ByteSource`]) and feeds it to
//! [`Reassembler::used`], which decides when a packet is complete.

use crate::net::wire::{
    ETH_HLEN, GOOD_PACKET_LEN, IP_MAX_MTU, L1_CACHE_BYTES, NetHdr, PAGE_SIZE, VLAN_HLEN,
};

/// How receive buffers are laid out, as `virtnet_probe()` decides from the
/// features (`mergeable_rx_bufs`, `big_packets`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxMode {
    /// `VIRTIO_NET_F_MRG_RXBUF`: one buffer per descriptor, a packet may
    /// span `num_buffers` of them.
    Mergeable,
    /// Guest GSO or a large MTU without mergeable buffers: a chain of a
    /// header buffer and `pages` page buffers per packet
    /// (`add_recvbuf_big()`).
    Big {
        /// `big_packets_num_skbfrags`.
        pages: u16,
    },
    /// One buffer of `hdr_len + GOOD_PACKET_LEN` per packet
    /// (`add_recvbuf_small()`).
    Small,
}

/// `mergeable_min_buf_len()`: the payload bytes each mergeable buffer must
/// hold so that a maximum-size packet fits in a full ring, at least
/// `GOOD_PACKET_LEN`. `packet_len` is `IP_MAX_MTU` with big packets, else
/// the device's maximum MTU.
#[inline]
#[must_use]
pub const fn mergeable_min_buf_len(hdr_len: u32, ring_size: u16, packet_len: u32) -> u32 {
    let buf_len = hdr_len + ETH_HLEN + VLAN_HLEN + packet_len;
    let ring = if ring_size == 0 { 1 } else { ring_size as u32 };
    let min_buf_len = buf_len.div_ceil(ring);
    let m = if min_buf_len > hdr_len {
        min_buf_len
    } else {
        hdr_len
    };
    let m = m - hdr_len;
    if m > GOOD_PACKET_LEN {
        m
    } else {
        GOOD_PACKET_LEN
    }
}

/// `get_mergeable_buf_len()` without XDP room: `hdr_len +
/// clamp(avg_pkt_len, min_buf_len, PAGE_SIZE - hdr_len)` rounded up to
/// `L1_CACHE_BYTES`. A caller without a packet-length EWMA passes
/// `min_buf_len` as the average.
#[inline]
#[must_use]
pub const fn mergeable_buf_len(hdr_len: u32, min_buf_len: u32, avg_pkt_len: u32) -> u32 {
    let hi = PAGE_SIZE - hdr_len;
    let v = if avg_pkt_len < min_buf_len {
        min_buf_len
    } else if avg_pkt_len > hi {
        hi
    } else {
        avg_pkt_len
    };
    (hdr_len + v + L1_CACHE_BYTES - 1) & !(L1_CACHE_BYTES - 1)
}

/// `add_recvbuf_small()`'s posted length: `hdr_len + GOOD_PACKET_LEN`.
#[inline]
#[must_use]
pub const fn small_buf_len(hdr_len: u32) -> u32 {
    hdr_len + GOOD_PACKET_LEN
}

/// `virtnet_set_big_packets()`: with any guest GSO feature or an MTU above
/// `ETH_DATA_LEN`, use big packets of `MAX_SKB_FRAGS - 1` pages (GSO) or
/// `ceil(mtu / PAGE_SIZE)` pages.
#[inline]
#[must_use]
pub const fn big_packets(mtu: u32, guest_gso: bool) -> Option<u16> {
    if mtu > crate::net::wire::ETH_DATA_LEN || guest_gso {
        Some(if guest_gso {
            crate::net::wire::MAX_SKB_FRAGS - 1
        } else {
            mtu.div_ceil(PAGE_SIZE) as u16
        })
    } else {
        None
    }
}

/// The packet length the mergeable sizing assumes.
#[inline]
#[must_use]
pub const fn mergeable_packet_len(big: bool, max_mtu: u32) -> u32 {
    if big { IP_MAX_MTU } else { max_mtu }
}

/// Why a used buffer did not become (part of) a packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxDrop {
    /// Shorter than a header plus an Ethernet header (`receive_buf()`:
    /// "short packet").
    Short {
        /// The used length.
        len: u32,
    },
    /// The header announces more buffers than the reassembler can hold.
    TooManyBuffers {
        /// `num_buffers`.
        num_buffers: u16,
    },
    /// A buffer belonging to a packet already dropped.
    Discarded,
}

/// A complete received packet: the header and the buffers it spans. The
/// frame starts `hdr_len` bytes into the first buffer and continues
/// through the rest; `len` counts the header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a, T> {
    /// The header the device wrote.
    pub hdr: NetHdr,
    /// `(token, used length)` of each buffer, in order.
    pub bufs: &'a [(T, u32)],
    /// Total used bytes across the buffers, header included.
    pub len: u32,
}

/// The outcome of feeding one used entry to the [`Reassembler`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxStep<'a, T> {
    /// A packet is complete; its buffers are the caller's to read and
    /// re-post.
    Packet(Packet<'a, T>),
    /// More buffers of the current packet are expected.
    Partial,
    /// The buffer carried nothing deliverable; re-post it.
    Dropped {
        /// Why.
        reason: RxDrop,
        /// The buffers to re-post (the one just used, plus any held for a
        /// packet that is being abandoned).
        bufs: &'a [(T, u32)],
    },
}

/// `receive_mergeable()` as a state machine over used entries: collects
/// `num_buffers` buffers per packet, up to `MAX`. For the small and big
/// modes every used entry is one packet (`num_buffers` is taken as 1).
#[derive(Debug)]
pub struct Reassembler<T, const MAX: usize> {
    hdr_len: u32,
    mergeable: bool,
    hdr: NetHdr,
    bufs: [(T, u32); MAX],
    count: usize,
    remaining: u16,
    discard: u16,
    len: u32,
}

impl<T: Copy + Default, const MAX: usize> Reassembler<T, MAX> {
    /// For a device with `hdr_len`-byte headers, merging when `mergeable`.
    #[must_use]
    pub fn new(hdr_len: u32, mergeable: bool) -> Self {
        Self {
            hdr_len,
            mergeable,
            hdr: NetHdr::default(),
            bufs: [(T::default(), 0); MAX],
            count: 0,
            remaining: 0,
            discard: 0,
            len: 0,
        }
    }

    /// Is a packet partially collected?
    #[inline(always)]
    #[must_use]
    pub const fn in_progress(&self) -> bool {
        self.count != 0
    }
    /// Buffers still being thrown away from an abandoned packet.
    #[inline(always)]
    #[must_use]
    pub const fn discarding(&self) -> u16 {
        self.discard
    }

    /// Forget any partial packet (after a queue reset).
    pub fn reset(&mut self) {
        self.count = 0;
        self.remaining = 0;
        self.discard = 0;
        self.len = 0;
    }

    /// One used entry: `token` and the device's `len`. `hdr` is called
    /// only for the first buffer of a packet, to read the header the
    /// device wrote there (the caller owns that memory).
    pub fn used(&mut self, token: T, len: u32, hdr: impl FnOnce() -> NetHdr) -> RxStep<'_, T> {
        if self.discard > 0 {
            self.discard -= 1;
            self.bufs[0] = (token, len);
            return RxStep::Dropped {
                reason: RxDrop::Discarded,
                bufs: &self.bufs[..1],
            };
        }
        if self.count == 0 {
            if len < self.hdr_len + ETH_HLEN {
                self.bufs[0] = (token, len);
                return RxStep::Dropped {
                    reason: RxDrop::Short { len },
                    bufs: &self.bufs[..1],
                };
            }
            let h = hdr();
            let num = if self.mergeable {
                h.num_buffers.max(1)
            } else {
                1
            };
            if num as usize > MAX {
                // Drop this and the rest of the packet's buffers as they come.
                self.discard = num - 1;
                self.bufs[0] = (token, len);
                return RxStep::Dropped {
                    reason: RxDrop::TooManyBuffers { num_buffers: num },
                    bufs: &self.bufs[..1],
                };
            }
            self.hdr = h;
            self.remaining = num;
            self.len = 0;
        }
        self.bufs[self.count] = (token, len);
        self.count += 1;
        self.remaining -= 1;
        self.len = self.len.wrapping_add(len);
        if self.remaining == 0 {
            let n = self.count;
            self.count = 0;
            RxStep::Packet(Packet {
                hdr: self.hdr,
                bufs: &self.bufs[..n],
                len: self.len,
            })
        } else {
            RxStep::Partial
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::net::wire::HDR_LEN_V1;

    fn hdr(n: u16) -> NetHdr {
        NetHdr {
            num_buffers: n,
            ..NetHdr::default()
        }
    }

    #[test]
    fn sizing_matches_virtio_net() {
        // virtio-net with mergeable buffers, 256-entry ring, 1500 MTU, no GSO.
        assert_eq!(mergeable_min_buf_len(12, 256, 1500), GOOD_PACKET_LEN);
        // Big packets: 65535 over a 64-entry ring.
        assert_eq!(
            mergeable_min_buf_len(12, 64, IP_MAX_MTU),
            GOOD_PACKET_LEN,
            "1013 < GOOD_PACKET_LEN"
        );
        let m = mergeable_min_buf_len(12, 32, IP_MAX_MTU);
        assert_eq!(m, (12 + 14 + 4 + 65535u32).div_ceil(32) - 12);
        assert_eq!(
            mergeable_buf_len(12, GOOD_PACKET_LEN, GOOD_PACKET_LEN),
            1536
        );
        assert_eq!(mergeable_buf_len(12, 100, 10_000), 4096);
        assert_eq!(small_buf_len(12), 1530);
        assert_eq!(big_packets(1500, false), None);
        assert_eq!(big_packets(9000, false), Some(3));
        assert_eq!(big_packets(0, true), Some(16));
        assert_eq!(mergeable_packet_len(true, 1500), IP_MAX_MTU);
        assert_eq!(mergeable_packet_len(false, 1500), 1500);
        assert_eq!(mergeable_min_buf_len(12, 0, 1500), GOOD_PACKET_LEN);
    }

    #[test]
    fn reassembles_across_buffers_and_drops_right() {
        let mut r = Reassembler::<u32, 4>::new(HDR_LEN_V1 as u32, true);
        assert!(matches!(
            r.used(1, 10, || hdr(1)),
            RxStep::Dropped {
                reason: RxDrop::Short { len: 10 },
                bufs: &[(1, 10)]
            }
        ));
        assert_eq!(r.used(2, 1000, || hdr(3)), RxStep::Partial);
        assert!(r.in_progress());
        assert_eq!(
            r.used(3, 1000, || panic!("header read twice")),
            RxStep::Partial
        );
        match r.used(4, 500, || panic!()) {
            RxStep::Packet(p) => {
                assert_eq!(p.bufs, &[(2, 1000), (3, 1000), (4, 500)]);
                assert_eq!(p.len, 2500);
                assert_eq!(p.hdr.num_buffers, 3);
            }
            other => panic!("{other:?}"),
        }
        assert!(!r.in_progress());
        // num_buffers 0 is taken as 1.
        assert!(matches!(
            r.used(5, 100, || hdr(0)),
            RxStep::Packet(Packet {
                bufs: &[(5, 100)],
                ..
            })
        ));
        // Too many: first dropped, the rest discarded as they arrive.
        assert!(matches!(
            r.used(6, 100, || hdr(6)),
            RxStep::Dropped {
                reason: RxDrop::TooManyBuffers { num_buffers: 6 },
                ..
            }
        ));
        assert_eq!(r.discarding(), 5);
        for t in 7..12 {
            assert!(matches!(
                r.used(t, 100, || panic!()),
                RxStep::Dropped {
                    reason: RxDrop::Discarded,
                    bufs: &[(_, 100)]
                }
            ));
        }
        assert_eq!(r.discarding(), 0);
        assert!(matches!(r.used(12, 100, || hdr(1)), RxStep::Packet(_)));
        // Non-mergeable: num_buffers ignored.
        let mut r = Reassembler::<u32, 4>::new(HDR_LEN_V1 as u32, false);
        assert!(matches!(
            r.used(1, 100, || hdr(5)),
            RxStep::Packet(Packet {
                bufs: &[(1, 100)],
                ..
            })
        ));
        r.used(2, 100, || hdr(2));
        r.reset();
        assert!(!r.in_progress());
    }
}
