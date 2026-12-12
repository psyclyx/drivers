//! The DWC_usb3 Transfer Request Block (`struct dwc3_trb`, databook 4.2.3)
//! and the index arithmetic of an endpoint's TRB ring (`dwc3_ep_inc_trb()`,
//! `dwc3_calc_trbs_left()`).
//!
//! A TRB is 16 bytes, little-endian: buffer pointer low and high, a size
//! word (length, packet count, status) and a control word whose bit 0
//! (`HWO`) hands it to the controller. An endpoint's ring is
//! [`TRB_NUM`] TRBs with a Link TRB in the last slot pointing back at the
//! first; the Link TRB's `HWO` is never cleared.

use hw::bitfield;

/// Bytes in one TRB.
pub const TRB_SIZE: usize = 16;
/// `DWC3_TRB_NUM`: TRBs in an endpoint's ring, Link TRB included.
pub const TRB_NUM: usize = 256;
/// The Link TRB's slot.
pub const LINK_SLOT: u8 = (TRB_NUM - 1) as u8;
/// Bytes of one endpoint's TRB ring.
pub const RING_BYTES: usize = TRB_NUM * TRB_SIZE;

bitfield! {
    /// The TRB size word (DW8-B).
    pub struct TrbSize(u32) {
        /// `DWC3_TRB_SIZE_LENGTH(n)`: bytes to move; on completion, bytes
        /// *not* moved.
        LENGTH: [0..24],
        /// `DWC3_TRB_SIZE_PCM1(n)`: packets per microframe minus one
        /// (high-speed isochronous).
        PCM1: [24..26],
        /// `DWC3_TRB_SIZE_TRBSTS(n)`: completion status.
        TRBSTS: [28..32],
    }
}

/// `DWC3_TRB_SIZE_MASK`.
pub const TRB_SIZE_MASK: u32 = 0x00ff_ffff;

bitfield! {
    /// The TRB control word (DWC-F).
    pub struct TrbCtrl(u32) {
        /// `DWC3_TRB_CTRL_HWO`: the controller owns this TRB.
        HWO: [0],
        /// `DWC3_TRB_CTRL_LST`: last TRB of the transfer.
        LST: [1],
        /// `DWC3_TRB_CTRL_CHN`: chained to the next TRB.
        CHN: [2],
        /// `DWC3_TRB_CTRL_CSP`: continue on short packet.
        CSP: [3],
        /// `DWC3_TRB_CTRL_TRBCTL(n)`: the TRB type ([`TrbType`]).
        TRBCTL: [4..10],
        /// `DWC3_TRB_CTRL_ISP_IMI`: interrupt on short packet / missed isoc.
        ISP_IMI: [10],
        /// `DWC3_TRB_CTRL_IOC`: interrupt on completion.
        IOC: [11],
        /// `DWC3_TRB_CTRL_SID_SOFN(n)`: stream id or (micro)frame number.
        SID_SOFN: [14..30],
    }
}

/// `DWC3_TRBCTL_*`: what a TRB is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum TrbType {
    /// `DWC3_TRBCTL_NORMAL`: bulk and interrupt data.
    Normal = 1,
    /// `DWC3_TRBCTL_CONTROL_SETUP`.
    ControlSetup = 2,
    /// `DWC3_TRBCTL_CONTROL_STATUS2`: status of a two-stage transfer.
    ControlStatus2 = 3,
    /// `DWC3_TRBCTL_CONTROL_STATUS3`: status of a three-stage transfer.
    ControlStatus3 = 4,
    /// `DWC3_TRBCTL_CONTROL_DATA`.
    ControlData = 5,
    /// `DWC3_TRBCTL_ISOCHRONOUS_FIRST`.
    IsochronousFirst = 6,
    /// `DWC3_TRBCTL_ISOCHRONOUS`.
    Isochronous = 7,
    /// `DWC3_TRBCTL_LINK_TRB`.
    Link = 8,
}

impl TrbType {
    /// Decode a `TRBCTL` field value.
    #[must_use]
    pub const fn from_raw(v: u32) -> Option<Self> {
        Some(match v {
            1 => Self::Normal,
            2 => Self::ControlSetup,
            3 => Self::ControlStatus2,
            4 => Self::ControlStatus3,
            5 => Self::ControlData,
            6 => Self::IsochronousFirst,
            7 => Self::Isochronous,
            8 => Self::Link,
            _ => return None,
        })
    }
}

/// `DWC3_TRBSTS_*`: the completion status in [`TrbSize::TRBSTS`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum TrbStatus {
    /// `DWC3_TRBSTS_OK`.
    Ok,
    /// `DWC3_TRBSTS_MISSED_ISOC`.
    MissedIsoc,
    /// `DWC3_TRBSTS_SETUP_PENDING`: a SETUP arrived instead of this
    /// control data/status stage.
    SetupPending,
    /// `DWC3_TRB_STS_XFER_IN_PROG`: ended by End Transfer mid-way.
    XferInProgress,
    /// Any other value.
    Reserved(u8),
}

impl TrbStatus {
    /// Decode the four-bit field.
    #[must_use]
    pub const fn from_raw(v: u32) -> Self {
        match v & 0xf {
            0 => Self::Ok,
            1 => Self::MissedIsoc,
            2 => Self::SetupPending,
            4 => Self::XferInProgress,
            r => Self::Reserved(r as u8),
        }
    }
}

/// One TRB as its four words.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Trb {
    /// DW0-3: buffer pointer, low half.
    pub bpl: u32,
    /// DW4-7: buffer pointer, high half.
    pub bph: u32,
    /// DW8-B: [`TrbSize`].
    pub size: TrbSize,
    /// DWC-F: [`TrbCtrl`].
    pub ctrl: TrbCtrl,
}

impl Trb {
    /// A TRB of `kind` moving `len` bytes at `addr` (control bits besides
    /// the type left clear). Lengths beyond 24 bits are truncated as the
    /// hardware field is.
    #[must_use]
    pub const fn new(addr: u64, len: u32, kind: TrbType) -> Self {
        Self {
            bpl: addr as u32,
            bph: (addr >> 32) as u32,
            size: TrbSize(len & TRB_SIZE_MASK),
            ctrl: TrbCtrl(0).with(TrbCtrl::TRBCTL, kind as u32),
        }
    }
    /// The Link TRB the last slot of a ring holds, pointing at `first`
    /// (`__dwc3_gadget_ep_enable()`: "The HWO bit is never reset").
    #[must_use]
    pub const fn link(first: u64) -> Self {
        let t = Self::new(first, 0, TrbType::Link);
        Self {
            ctrl: t.ctrl.with(TrbCtrl::HWO, 1),
            ..t
        }
    }
    /// The buffer address.
    #[must_use]
    pub const fn addr(&self) -> u64 {
        (self.bpl as u64) | ((self.bph as u64) << 32)
    }
    /// The size field: bytes to move, or after completion bytes left.
    #[must_use]
    pub const fn length(&self) -> u32 {
        self.size.0 & TRB_SIZE_MASK
    }
    /// The completion status.
    #[must_use]
    pub const fn status(&self) -> TrbStatus {
        TrbStatus::from_raw(self.size.get(TrbSize::TRBSTS))
    }
    /// The TRB type, if valid.
    #[must_use]
    pub const fn kind(&self) -> Option<TrbType> {
        TrbType::from_raw(self.ctrl.get(TrbCtrl::TRBCTL))
    }
    /// Does the controller own it?
    #[must_use]
    pub const fn hwo(&self) -> bool {
        self.ctrl.is_set(TrbCtrl::HWO)
    }
    /// Encode little-endian.
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; TRB_SIZE] {
        let a = self.bpl.to_le_bytes();
        let b = self.bph.to_le_bytes();
        let c = self.size.0.to_le_bytes();
        let d = self.ctrl.0.to_le_bytes();
        [
            a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], c[0], c[1], c[2], c[3], d[0], d[1],
            d[2], d[3],
        ]
    }
    /// Decode little-endian.
    #[must_use]
    pub const fn from_bytes(x: &[u8; TRB_SIZE]) -> Self {
        Self {
            bpl: u32::from_le_bytes([x[0], x[1], x[2], x[3]]),
            bph: u32::from_le_bytes([x[4], x[5], x[6], x[7]]),
            size: TrbSize(u32::from_le_bytes([x[8], x[9], x[10], x[11]])),
            ctrl: TrbCtrl(u32::from_le_bytes([x[12], x[13], x[14], x[15]])),
        }
    }
}

/// `dwc3_ep_inc_trb()`: the slot after `i`, skipping the Link TRB.
#[inline]
#[must_use]
pub const fn next_slot(i: u8) -> u8 {
    let n = i.wrapping_add(1);
    if n == LINK_SLOT { 0 } else { n }
}

/// The slot before `i` (`dwc3_ep_prev_trb()`), skipping the Link TRB.
#[inline]
#[must_use]
pub const fn prev_slot(i: u8) -> u8 {
    if i == 0 { LINK_SLOT - 1 } else { i - 1 }
}

/// `dwc3_calc_trbs_left()`: free TRB slots between `enqueue` and
/// `dequeue`. When they are equal the ring is empty unless `busy` (a
/// started request still holds TRBs), in which case it is full.
///
/// Linux's arithmetic is over a 256-slot `u8` index with the Link TRB at
/// 255: `(deq - enq) & 255`, minus one when `deq < enq` (the wrap passes
/// the Link TRB). Never more than [`TRB_NUM`]` - 1`.
#[inline]
#[must_use]
pub const fn trbs_left(enqueue: u8, dequeue: u8, busy: bool) -> u32 {
    if enqueue == dequeue {
        return if busy { 0 } else { (TRB_NUM - 1) as u32 };
    }
    let mut left = dequeue.wrapping_sub(enqueue) as u32;
    if dequeue < enqueue {
        left -= 1;
    }
    left
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn link_trb() {
        let l = Trb::link(0x1_2345_6000);
        assert!(l.hwo());
        assert_eq!(l.kind(), Some(TrbType::Link));
        assert_eq!(l.addr(), 0x1_2345_6000);
        assert_eq!(l.ctrl.0, 0x81);
    }

    #[test]
    fn slots_skip_the_link() {
        assert_eq!(next_slot(253), 254);
        assert_eq!(next_slot(254), 0);
        assert_eq!(prev_slot(0), 254);
        assert_eq!(trbs_left(0, 0, false), 255);
        assert_eq!(trbs_left(0, 0, true), 0);
        assert_eq!(trbs_left(5, 0, false), 250);
        assert_eq!(trbs_left(0, 5, false), 5);
    }

    /// A model of the ring: walk `next_slot` from enqueue to dequeue and
    /// count, the way a reader of the databook would.
    fn walk(enq: u8, deq: u8) -> u32 {
        let mut n = 0;
        let mut i = enq;
        while i != deq {
            i = next_slot(i);
            n += 1;
        }
        n
    }

    proptest! {
        #[test]
        fn roundtrip(bpl: u32, bph: u32, size: u32, ctrl: u32) {
            let t = Trb { bpl, bph, size: TrbSize(size), ctrl: TrbCtrl(ctrl) };
            prop_assert_eq!(Trb::from_bytes(&t.to_bytes()), t);
        }

        #[test]
        fn new_keeps_address_and_length(addr: u64, len in 0u32..(1 << 24)) {
            let t = Trb::new(addr, len, TrbType::Normal);
            prop_assert_eq!(t.addr(), addr);
            prop_assert_eq!(t.length(), len);
            prop_assert!(!t.hwo());
            prop_assert_eq!(t.kind(), Some(TrbType::Normal));
        }

        /// Linux's arithmetic equals walking the ring, for every pair of
        /// usable slots (the Link slot is never an index).
        #[test]
        fn trbs_left_counts_free_slots(enq in 0u8..LINK_SLOT, deq in 0u8..LINK_SLOT) {
            if enq != deq {
                prop_assert_eq!(trbs_left(enq, deq, false), walk(enq, deq));
            }
        }
    }
}
