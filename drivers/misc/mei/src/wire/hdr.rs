//! The MEI message header (`struct mei_msg_hdr`, `hw.h`) and the slot
//! arithmetic of the circular buffers (`mei_dev.h`, `hw-me.c`).
//!
//! Every message on either circular buffer starts with one header slot:
//! the ME client address, the host client address, the length in bytes of
//! what follows (9 bits), and the flags. Address pair `(0, 0)` is the host
//! bus (HBM); `(me, 0)` with `me != 0` a fixed-address client. A message
//! longer than the host buffer is sent as several fragments, all but the
//! last with `MSG_COMPLETE` clear.

use hw::bitfield;

/// `MEI_SLOT_SIZE`: one circular-buffer slot, a dword.
pub const MEI_SLOT_SIZE: usize = 4;
/// The header itself, in bytes (`sizeof(struct mei_msg_hdr)`).
pub const MEI_MSG_HDR_SIZE: usize = 4;
/// The most the 9-bit `length` field can say.
pub const MEI_MSG_MAX_LEN: usize = 0x1ff;
/// `MEI_MSG_MAX_LEN_MASK` (`GENMASK(9, 0)`), what Linux masks the host
/// buffer's byte count with before planning a write.
pub const MEI_MSG_MAX_LEN_MASK: usize = 0x3ff;
/// `MEI_RD_MSG_BUF_SIZE`: Linux's receive scratch buffer, 128 slots. One
/// message (header excluded) always fits: its length is at most
/// [`MEI_MSG_MAX_LEN`].
pub const MEI_RD_MSG_BUF_SIZE: usize = 128 * MEI_SLOT_SIZE;

bitfield! {
    /// `struct mei_msg_hdr` as the dword on the wire (little-endian
    /// bitfields, `hw.h`).
    pub struct MsgHdr(u32) {
        /// `me_addr`: the ME client's address (0: the bus).
        ME_ADDR: [0..8],
        /// `host_addr`: the host client's address (0: the bus or a
        /// fixed-address client).
        HOST_ADDR: [8..16],
        /// `length`: bytes after this header (extended header included).
        LENGTH: [16..25],
        /// `reserved`: must be zero.
        RESERVED: [25..28],
        /// `extended`: an extended header (`struct mei_ext_meta_hdr`) follows.
        EXTENDED: [28],
        /// `dma_ring`: the payload is on the DMA ring (not implemented).
        DMA_RING: [29],
        /// `internal`: a message the bus layer sent for itself.
        INTERNAL: [30],
        /// `msg_complete`: the last fragment of a message.
        MSG_COMPLETE: [31],
    }
}

impl MsgHdr {
    /// A header for `length` bytes between `me_addr` and `host_addr`.
    #[inline]
    #[must_use]
    pub const fn new(me_addr: u8, host_addr: u8, length: u16, complete: bool) -> Self {
        Self(
            me_addr as u32
                | (host_addr as u32) << 8
                | ((length as u32) & 0x1ff) << 16
                | (complete as u32) << 31,
        )
    }
    /// `mei_hbm_hdr()`: a complete host-bus message of `length` bytes.
    #[inline]
    #[must_use]
    pub const fn hbm(length: u16) -> Self {
        Self::new(0, 0, length, true)
    }
    /// The ME client address.
    #[inline]
    #[must_use]
    pub const fn me_addr(self) -> u8 {
        self.get(Self::ME_ADDR) as u8
    }
    /// The host client address.
    #[inline]
    #[must_use]
    pub const fn host_addr(self) -> u8 {
        self.get(Self::HOST_ADDR) as u8
    }
    /// Bytes after the header.
    #[inline]
    #[must_use]
    pub const fn length(self) -> usize {
        self.get(Self::LENGTH) as usize
    }
    /// The last fragment of its message.
    #[inline]
    #[must_use]
    pub const fn complete(self) -> bool {
        self.is_set(Self::MSG_COMPLETE)
    }
    /// An extended header follows.
    #[inline]
    #[must_use]
    pub const fn extended(self) -> bool {
        self.is_set(Self::EXTENDED)
    }
    /// `hdr_is_hbm()`: addressed to the host bus.
    #[inline]
    #[must_use]
    pub const fn is_hbm(self) -> bool {
        self.me_addr() == 0 && self.host_addr() == 0
    }
    /// `hdr_is_fixed()`: from a fixed-address ME client.
    #[inline]
    #[must_use]
    pub const fn is_fixed(self) -> bool {
        self.host_addr() == 0 && self.me_addr() != 0
    }
    /// `hdr_is_valid()`: non-zero, reserved bits clear, and long enough
    /// for the extra header slots its flags announce.
    #[inline]
    #[must_use]
    pub const fn is_valid(self) -> bool {
        if self.0 == 0 || self.get(Self::RESERVED) != 0 {
            return false;
        }
        let mut expected = 0;
        if self.is_set(Self::DMA_RING) {
            expected += MEI_SLOT_SIZE;
        }
        if self.extended() {
            expected += MEI_SLOT_SIZE;
        }
        self.length() >= expected
    }
}

impl core::fmt::Display for MsgHdr {
    /// `MEI_HDR_FMT`.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "hdr:host={:02} me={:02} len={} dma={} ext={} internal={} comp={}",
            self.host_addr(),
            self.me_addr(),
            self.length(),
            self.get(Self::DMA_RING),
            self.get(Self::EXTENDED),
            self.get(Self::INTERNAL),
            self.get(Self::MSG_COMPLETE),
        )
    }
}

/// `mei_data2slots()`: slots holding `len` bytes.
#[inline]
#[must_use]
pub const fn data2slots(len: usize) -> usize {
    len.div_ceil(MEI_SLOT_SIZE)
}

/// `mei_hbm2slots()`: slots a host-bus message of `len` bytes takes,
/// header included.
#[inline]
#[must_use]
pub const fn hbm2slots(len: usize) -> usize {
    data2slots(MEI_MSG_HDR_SIZE + len)
}

/// `mei_hbuf_filled_slots()` / the `filled_slots` of
/// `mei_me_count_full_read_slots()`: slots between the read and write
/// pointers, modulo 256 (the pointers are 8-bit counters).
#[inline]
#[must_use]
pub const fn filled_slots(read_ptr: u8, write_ptr: u8) -> u8 {
    write_ptr.wrapping_sub(read_ptr)
}

/// `mei_me_hbuf_empty_slots()`: free slots of a buffer `depth` deep with
/// `filled` used, or `None` when `filled > depth` (`-EOVERFLOW`: the
/// pointers are inconsistent and Linux resets the link).
#[inline]
#[must_use]
pub const fn empty_slots(depth: u8, filled: u8) -> Option<u8> {
    if filled > depth {
        None
    } else {
        Some(depth - filled)
    }
}

/// One fragment the host buffer can take now.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chunk {
    /// Payload bytes of this fragment.
    pub len: usize,
    /// The last fragment (`msg_complete`).
    pub complete: bool,
}

/// The split rule of `mei_cl_irq_write()` / `mei_cl_write()` without the
/// DMA ring: the next fragment of a message with `remaining` bytes left,
/// given a header of `hdr_len` bytes (4, plus any extended header) and a
/// host buffer `depth` slots deep with `empty` free.
///
/// * The rest fits: send it, complete.
/// * Otherwise, only into a completely empty buffer ("split the message
///   only if we can write the whole host buffer"): as much as fits, not
///   complete.
/// * Otherwise nothing now (`None`): wait for the buffer to drain.
///
/// Linux masks the buffer's byte count with [`MEI_MSG_MAX_LEN_MASK`] (10
/// bits) while the header's `length` holds 9; for every depth up to 128
/// slots the two agree. This keeps every fragment's `length` within the
/// field ([`MEI_MSG_MAX_LEN`]) for deeper buffers too.
#[inline]
#[must_use]
pub const fn plan_chunk(hdr_len: usize, remaining: usize, empty: u8, depth: u8) -> Option<Chunk> {
    let mut hbuf_len = (empty as usize * MEI_SLOT_SIZE) & MEI_MSG_MAX_LEN_MASK;
    let cap = MEI_MSG_HDR_SIZE + MEI_MSG_MAX_LEN;
    if hbuf_len > cap {
        hbuf_len = cap;
    }
    if hdr_len + remaining <= hbuf_len {
        return Some(Chunk {
            len: remaining,
            complete: true,
        });
    }
    if empty == depth && hbuf_len > hdr_len {
        return Some(Chunk {
            len: hbuf_len - hdr_len,
            complete: false,
        });
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;

    #[test]
    fn header_layout_matches_struct_mei_msg_hdr() {
        let h = MsgHdr::new(7, 3, 0x1ff, true);
        assert_eq!(h.0, 0x81ff_0307);
        assert_eq!(MsgHdr::hbm(4).0, 0x8004_0000);
        assert!(MsgHdr::hbm(4).is_hbm());
        assert!(MsgHdr::new(5, 0, 8, true).is_fixed());
        assert!(!MsgHdr(0).is_valid());
        assert!(!MsgHdr(1 << 25 | 4 << 16).is_valid());
        assert!(!MsgHdr(1 << 28 | 2 << 16).is_valid());
        assert!(MsgHdr(1 << 28 | 4 << 16).is_valid());
        assert_eq!(
            std::format!("{}", MsgHdr::new(1, 2, 3, false)),
            "hdr:host=02 me=01 len=3 dma=0 ext=0 internal=0 comp=0"
        );
    }

    #[test]
    fn slot_math() {
        assert_eq!(data2slots(0), 0);
        assert_eq!(data2slots(1), 1);
        assert_eq!(data2slots(4), 1);
        assert_eq!(data2slots(5), 2);
        assert_eq!(hbm2slots(4), 2);
        assert_eq!(hbm2slots(8), 3);
        assert_eq!(filled_slots(250, 4), 10);
        assert_eq!(empty_slots(128, 10), Some(118));
        assert_eq!(empty_slots(128, 129), None);
    }

    #[test]
    fn linux_split_examples() {
        // A 4-byte message into an empty 128-slot buffer: whole.
        assert_eq!(
            plan_chunk(4, 4, 128, 128),
            Some(Chunk {
                len: 4,
                complete: true
            })
        );
        // 1000 bytes into an empty 128-slot buffer: 508, not complete.
        assert_eq!(
            plan_chunk(4, 1000, 128, 128),
            Some(Chunk {
                len: 508,
                complete: false
            })
        );
        // Not enough room and the buffer is not empty: wait.
        assert_eq!(plan_chunk(4, 1000, 100, 128), None);
    }

    proptest! {
        /// The plan never overruns the buffer, never overflows the length
        /// field, never sends more than is left, and makes progress into
        /// an empty buffer that can hold more than the header.
        #[test]
        fn plan_is_sound(hdr in prop::sample::select(vec![4usize, 8, 12]),
                         remaining in 0usize..5000, depth in 1u8..=255, filled in 0u8..=255) {
            let Some(empty) = empty_slots(depth, filled) else { return Ok(()) };
            if let Some(c) = plan_chunk(hdr, remaining, empty, depth) {
                    prop_assert!(c.len <= remaining);
                    prop_assert!(data2slots(hdr + c.len) <= usize::from(empty));
                    prop_assert!(hdr - MEI_MSG_HDR_SIZE + c.len <= MEI_MSG_MAX_LEN);
                    prop_assert_eq!(c.complete, c.len == remaining);
                    prop_assert!(c.complete || c.len > 0);
            } else {
                    let room = (usize::from(empty) * 4).min(MEI_MSG_HDR_SIZE + MEI_MSG_MAX_LEN);
                    prop_assert!(hdr + remaining > room);
                    prop_assert!(empty != depth || room <= hdr);
            }
        }

        #[test]
        fn header_round_trips(me: u8, host: u8, len in 0u16..=0x1ff, complete: bool) {
            let h = MsgHdr::new(me, host, len, complete);
            prop_assert_eq!(h.me_addr(), me);
            prop_assert_eq!(h.host_addr(), host);
            prop_assert_eq!(h.length(), usize::from(len));
            prop_assert_eq!(h.complete(), complete);
            prop_assert_eq!(h.get(MsgHdr::RESERVED), 0);
        }
    }
}
