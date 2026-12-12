//! The WFDMA descriptor (`struct mt76_desc`, `dma.h`): four little-endian
//! dwords `buf0`, `ctrl`, `buf1`, `info` shared by every transmit and
//! receive ring, and the pure rules Linux fills and reads them by
//! (`mt76_dma_add_buf()`, `mt76_dma_add_rx_buf()`, `mt76_dma_get_buf()`,
//! `mt76_dma_should_drop_buf()`).
//!
//! A transmit descriptor carries up to two buffers (`SD_LEN0`/`SD_LEN1`):
//! a frame of `n` segments takes `ceil(n / 2)` descriptors, and the last
//! one marks its last buffer with `LAST_SEC0` or `LAST_SEC1`. A receive
//! descriptor carries one buffer; the device writes the received length
//! into `SD_LEN0`, sets `LAST_SEC0` on the last buffer of a frame and
//! `DMA_DONE` when it hands the descriptor back.

use hw::{BusAddr, Segment};

/// `sizeof(struct mt76_desc)`.
pub const DESC_SIZE: usize = 16;
/// `log2(DESC_SIZE)`.
pub const DESC_SHIFT: u8 = 4;

hw::bitfield! {
    /// `ctrl` (`MT_DMA_CTL_*`).
    pub struct Ctrl(u32) {
        /// `MT_DMA_CTL_SD_LEN1`: the second buffer's length.
        SD_LEN1: [0..14],
        /// `MT_DMA_CTL_LAST_SEC1`: the second buffer ends the frame.
        LAST_SEC1: [14],
        /// `MT_DMA_CTL_M_DONE` (WED v3 transmit-free rings).
        M_DONE: [15],
        /// `MT_DMA_CTL_SD_LEN0`: the first buffer's length.
        SD_LEN0: [16..30],
        /// `MT_DMA_CTL_LAST_SEC0`: the first buffer ends the frame.
        LAST_SEC0: [30],
        /// `MT_DMA_CTL_DMA_DONE`: the device is done with the descriptor.
        DMA_DONE: [31],
    }
}

/// `MT_DMA_CTL_TO_HOST` (receive `ctrl`, WED).
pub const MT_DMA_CTL_TO_HOST: u32 = 1 << 8;
/// `MT_DMA_CTL_TO_HOST_A`: dropped by hardware.
pub const MT_DMA_CTL_TO_HOST_A: u32 = 1 << 12;
/// `MT_DMA_CTL_DROP`.
pub const MT_DMA_CTL_DROP: u32 = 1 << 14;
/// `MT_DMA_CTL_PN_CHK_FAIL`.
pub const MT_DMA_CTL_PN_CHK_FAIL: u32 = 1 << 13;
/// `MT_DMA_CTL_VER_MASK`: the WED indication fields are valid.
pub const MT_DMA_CTL_VER_MASK: u32 = 1 << 7;
/// `MT_DMA_INFO_DMA_FRAG`.
pub const MT_DMA_INFO_DMA_FRAG: u32 = 1 << 9;
/// `MT_DMA_WED_IND_REASON` (in `buf1`).
pub const MT_DMA_WED_IND_REASON_SHIFT: u32 = 12;
/// `MT_DMA_CTL_SDP0_H`: bits 35:32 of buffer 0 (transmit `info`, receive
/// `buf1`).
pub const SDP0_H_SHIFT: u32 = 0;
/// `MT_DMA_CTL_SDP1_H`: bits 35:32 of buffer 1 (transmit `info`).
pub const SDP1_H_SHIFT: u32 = 16;
/// The largest buffer length a descriptor field holds (14 bits).
pub const MAX_LEN: u32 = (1 << 14) - 1;
/// The widest bus address a descriptor carries: 32 bits in `buf0`/`buf1`
/// plus four in `SDPx_H`.
pub const MAX_ADDR: u64 = (1 << 36) - 1;

/// One descriptor, as plain values.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Desc {
    /// `buf0`: bits 31:0 of the first buffer.
    pub buf0: u32,
    /// `ctrl`.
    pub ctrl: Ctrl,
    /// `buf1`: bits 31:0 of the second buffer (transmit), or `SDP0_H`
    /// and the WED fields (receive).
    pub buf1: u32,
    /// `info`: `SDP0_H`/`SDP1_H` (transmit) or the receive info word.
    pub info: u32,
}

impl Desc {
    /// The 16 bytes as the device reads them.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; DESC_SIZE] {
        let mut b = [0; DESC_SIZE];
        b[0..4].copy_from_slice(&self.buf0.to_le_bytes());
        b[4..8].copy_from_slice(&self.ctrl.0.to_le_bytes());
        b[8..12].copy_from_slice(&self.buf1.to_le_bytes());
        b[12..16].copy_from_slice(&self.info.to_le_bytes());
        b
    }
    /// Decode 16 bytes.
    #[must_use]
    pub fn from_bytes(b: &[u8; DESC_SIZE]) -> Self {
        let w = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        Self {
            buf0: w(0),
            ctrl: Ctrl(w(4)),
            buf1: w(8),
            info: w(12),
        }
    }
}

/// Why a segment cannot go into a descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SegError {
    /// Longer than [`MAX_LEN`] (or empty, which the device cannot take).
    Length(u32),
    /// Beyond [`MAX_ADDR`].
    Address(u64),
}

/// Check one segment against what a descriptor field holds.
pub const fn check_segment(s: &Segment) -> Result<(), SegError> {
    if s.len == 0 || s.len > MAX_LEN {
        return Err(SegError::Length(s.len));
    }
    if s.addr.0 > MAX_ADDR || s.addr.0 + s.len as u64 - 1 > MAX_ADDR {
        return Err(SegError::Address(s.addr.0));
    }
    Ok(())
}

/// Descriptors a frame of `segments` buffers takes: two per descriptor.
#[must_use]
pub const fn descs_for(segments: usize) -> usize {
    segments.div_ceil(2)
}

/// `mt76_dma_add_buf()`: descriptor `i` of a transmit frame made of
/// `segs` (already [`check_segment`]ed), carrying `segs[2 i]` and, when
/// there is one, `segs[2 i + 1]`. `LAST_SEC0`/`LAST_SEC1` mark the frame's
/// last buffer; `DMA_DONE` is clear (the device sets it when done).
///
/// Linux ORs each pair's `SDPx_H` into one `info` word that carries over
/// from pair to pair; here every descriptor carries its own pair's high
/// bits (identical for addresses below 4 GiB, which is all an MT7921 is
/// given: `dma_set_mask(DMA_BIT_MASK(32))`).
#[must_use]
pub const fn tx_desc(segs: &[Segment], i: usize) -> Desc {
    let n = segs.len();
    let a = segs[2 * i];
    let mut ctrl = (a.len & MAX_LEN) << 16;
    let mut info = ((a.addr.0 >> 32) as u32 & 0xf) << SDP0_H_SHIFT;
    let mut buf1 = 0;
    if 2 * i + 1 < n {
        let b = segs[2 * i + 1];
        buf1 = b.addr.0 as u32;
        ctrl |= b.len & MAX_LEN;
        info |= ((b.addr.0 >> 32) as u32 & 0xf) << SDP1_H_SHIFT;
    }
    if 2 * i == n - 1 {
        ctrl |= 1 << 30;
    } else if 2 * i + 1 == n - 1 {
        ctrl |= 1 << 14;
    }
    Desc {
        buf0: a.addr.0 as u32,
        ctrl: Ctrl(ctrl),
        buf1,
        info,
    }
}

/// `mt76_dma_add_rx_buf()`: a receive descriptor offering `buf` (no WED
/// token, no RRO magic count): `SD_LEN0` the buffer's length, `SDP0_H` in
/// `buf1`, `DMA_DONE` clear.
#[must_use]
pub const fn rx_desc(buf: Segment) -> Desc {
    Desc {
        buf0: buf.addr.0 as u32,
        ctrl: Ctrl((buf.len & MAX_LEN) << 16),
        buf1: ((buf.addr.0 >> 32) as u32 & 0xf) << SDP0_H_SHIFT,
        info: 0,
    }
}

/// A descriptor as `mt76_dma_queue_reset()` leaves it: `DMA_DONE` only,
/// owned by nobody.
pub const RESET_DESC: Desc = Desc {
    buf0: 0,
    ctrl: Ctrl(1 << 31),
    buf1: 0,
    info: 0,
};

/// What the device reported in a receive descriptor
/// (`mt76_dma_get_buf()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxDone {
    /// `SD_LEN0`: bytes the device wrote.
    pub len: u32,
    /// `!LAST_SEC0`: the frame continues in the next descriptor.
    pub more: bool,
    /// `mt76_dma_should_drop_buf()`.
    pub drop: bool,
    /// `info` (the MAC layer's: `MT_DMA_INFO_*`).
    pub info: u32,
}

/// `mt76_dma_should_drop_buf()`: should the host drop this buffer?
#[must_use]
pub const fn should_drop(ctrl: u32, buf1: u32, info: u32) -> bool {
    let drop = ctrl & (MT_DMA_CTL_TO_HOST_A | MT_DMA_CTL_DROP) != 0;
    if ctrl & MT_DMA_CTL_VER_MASK == 0 {
        return drop;
    }
    match (buf1 >> MT_DMA_WED_IND_REASON_SHIFT) & 0xf {
        // MT_DMA_WED_IND_REASON_REPEAT
        1 => true,
        // MT_DMA_WED_IND_REASON_OLDPKT
        2 => info & MT_DMA_INFO_DMA_FRAG == 0,
        _ => ctrl & MT_DMA_CTL_PN_CHK_FAIL != 0,
    }
}

/// `mt76_dma_get_buf()`: read what the device reported in a receive
/// descriptor whose `DMA_DONE` is set.
#[must_use]
pub const fn rx_done(d: &Desc) -> RxDone {
    RxDone {
        len: d.ctrl.get(Ctrl::SD_LEN0),
        more: !d.ctrl.is_set(Ctrl::LAST_SEC0),
        drop: should_drop(d.ctrl.0, d.buf1, d.info),
        info: d.info,
    }
}

/// The full bus address of buffer 0 of a receive descriptor.
#[must_use]
pub const fn rx_addr(d: &Desc) -> BusAddr {
    BusAddr(d.buf0 as u64 | ((((d.buf1 >> SDP0_H_SHIFT) & 0xf) as u64) << 32))
}

/// The bus address and length of buffer `which` (0 or 1) of a transmit
/// descriptor, `None` when it has no such buffer (what the device reads).
#[must_use]
pub const fn tx_buffer(d: &Desc, which: u8) -> Option<Segment> {
    if which == 0 {
        let hi = (d.info >> SDP0_H_SHIFT) & 0xf;
        Some(Segment::new(
            BusAddr(d.buf0 as u64 | ((hi as u64) << 32)),
            d.ctrl.get(Ctrl::SD_LEN0),
        ))
    } else if d.ctrl.is_set(Ctrl::LAST_SEC0) {
        None
    } else {
        let hi = (d.info >> SDP1_H_SHIFT) & 0xf;
        Some(Segment::new(
            BusAddr(d.buf1 as u64 | ((hi as u64) << 32)),
            d.ctrl.get(Ctrl::SD_LEN1),
        ))
    }
}

/// Does this transmit descriptor end its frame?
#[must_use]
pub const fn tx_last(d: &Desc) -> bool {
    d.ctrl.is_set(Ctrl::LAST_SEC0) || d.ctrl.is_set(Ctrl::LAST_SEC1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn field_positions_match_dma_h() {
        let m = |f: hw::Field<u32>| (((1u64 << f.width) - 1) << f.shift) as u32;
        assert_eq!(m(Ctrl::SD_LEN1), 0x0000_3fff);
        assert_eq!(m(Ctrl::LAST_SEC1), 1 << 14);
        assert_eq!(m(Ctrl::M_DONE), 1 << 15);
        assert_eq!(m(Ctrl::SD_LEN0), 0x3fff_0000);
        assert_eq!(m(Ctrl::LAST_SEC0), 1 << 30);
        assert_eq!(m(Ctrl::DMA_DONE), 1 << 31);
    }

    #[test]
    fn one_two_three_segments() {
        let s = |a: u64, l: u32| Segment::new(BusAddr(a), l);
        let one = [s(0x1000, 100)];
        let d = tx_desc(&one, 0);
        assert_eq!(d.ctrl.0, (100 << 16) | (1 << 30));
        assert_eq!((d.buf0, d.buf1), (0x1000, 0));
        let two = [s(0x1000, 64), s(0x2000, 1500)];
        let d = tx_desc(&two, 0);
        assert_eq!(d.ctrl.0, (64 << 16) | 0x5dc | (1 << 14));
        assert_eq!((d.buf0, d.buf1), (0x1000, 0x2000));
        let three = [s(0x1000, 64), s(0x2000, 10), s(0x3_0000_3000, 20)];
        assert_eq!(tx_desc(&three, 0).ctrl.0, (64 << 16) | 0xa);
        let d = tx_desc(&three, 1);
        assert_eq!(d.ctrl.0, (20 << 16) | (1 << 30));
        assert_eq!((d.buf0, d.info), (0x3000, 3));
        assert_eq!(tx_buffer(&d, 0), Some(s(0x3_0000_3000, 20)));
        assert_eq!(tx_buffer(&d, 1), None);
    }

    #[test]
    fn drop_rules() {
        assert!(!should_drop(0, 0, 0));
        assert!(should_drop(MT_DMA_CTL_DROP, 0, 0));
        assert!(should_drop(MT_DMA_CTL_TO_HOST_A, 0, 0));
        assert!(should_drop(MT_DMA_CTL_VER_MASK, 1 << 12, 0));
        assert!(should_drop(MT_DMA_CTL_VER_MASK, 2 << 12, 0));
        assert!(!should_drop(
            MT_DMA_CTL_VER_MASK,
            2 << 12,
            MT_DMA_INFO_DMA_FRAG
        ));
        assert!(should_drop(
            MT_DMA_CTL_VER_MASK | MT_DMA_CTL_PN_CHK_FAIL,
            0,
            0
        ));
    }

    fn seg() -> impl Strategy<Value = Segment> {
        (0u64..=MAX_ADDR - MAX_LEN as u64, 1u32..=MAX_LEN)
            .prop_map(|(a, l)| Segment::new(BusAddr(a), l))
    }

    proptest! {
        /// Reading the descriptors back yields the segments, in order, and
        /// exactly the last descriptor ends the frame.
        #[test]
        fn tx_pack_round_trips(segs in proptest::collection::vec(seg(), 1..9)) {
            for s in &segs {
                prop_assert_eq!(check_segment(s), Ok(()));
            }
            let n = descs_for(segs.len());
            let mut back = Vec::new();
            for i in 0..n {
                let d = Desc::from_bytes(&tx_desc(&segs, i).to_bytes());
                prop_assert!(!d.ctrl.is_set(Ctrl::DMA_DONE));
                prop_assert_eq!(tx_last(&d), i == n - 1);
                back.extend(tx_buffer(&d, 0));
                back.extend(tx_buffer(&d, 1));
            }
            prop_assert_eq!(back, segs);
        }

        #[test]
        fn rx_desc_offers_the_buffer(s in seg()) {
            let d = rx_desc(s);
            prop_assert_eq!(rx_addr(&d), s.addr);
            prop_assert_eq!(d.ctrl.get(Ctrl::SD_LEN0), s.len);
            prop_assert!(!d.ctrl.is_set(Ctrl::DMA_DONE));
        }

        #[test]
        fn bytes_round_trip(a: u32, c: u32, b: u32, i: u32) {
            let d = Desc { buf0: a, ctrl: Ctrl(c), buf1: b, info: i };
            prop_assert_eq!(Desc::from_bytes(&d.to_bytes()), d);
        }

        #[test]
        fn segment_checks(a: u64, l: u32) {
            let s = Segment::new(BusAddr(a), l);
            let ok = l != 0 && l <= MAX_LEN && a.checked_add(u64::from(l) - 1).is_some_and(|e| e <= MAX_ADDR);
            prop_assert_eq!(check_segment(&s).is_ok(), ok);
        }
    }
}
