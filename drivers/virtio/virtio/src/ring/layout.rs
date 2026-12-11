//! Where the parts of a ring live inside one caller buffer.
//!
//! Split rings use the legacy contiguous layout `vring_init()` describes
//! (descriptor table, available ring, padding to `align`, used ring),
//! which both transports accept: the legacy one requires exactly it with
//! `VIRTIO_PCI_VRING_ALIGN` (4096), the modern one takes the three
//! addresses it yields (Linux uses `SMP_CACHE_BYTES` there). Packed rings
//! put the descriptor ring first and the two event suppression structures
//! after it, each on its own cache line.

use crate::ring::wire::{DESC_SIZE, PACKED_EVENT_SIZE, USED_ELEM_SIZE};

/// `VIRTIO_PCI_VRING_ALIGN`: the alignment the legacy transport requires
/// between the available and used parts (and of the whole ring).
pub const LEGACY_ALIGN: usize = 4096;
/// The alignment Linux uses for modern rings (`SMP_CACHE_BYTES` on most
/// architectures) and this crate's default.
pub const MODERN_ALIGN: usize = 64;
/// `VRING_DESC_ALIGN_SIZE`.
pub const DESC_ALIGN: usize = 16;
/// `VRING_AVAIL_ALIGN_SIZE`.
pub const AVAIL_ALIGN: usize = 2;
/// `VRING_USED_ALIGN_SIZE`.
pub const USED_ALIGN: usize = 4;
/// Largest queue size the 16-bit indices allow (`queue_size` is a power
/// of two up to 32768).
pub const MAX_QUEUE_SIZE: u16 = 1 << 15;

/// Byte offsets of a split ring's parts inside one buffer (`vring_init()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SplitLayout {
    /// Descriptor table (always 0).
    pub desc: usize,
    /// `struct vring_avail`: flags, idx, ring\[num\], used_event.
    pub avail: usize,
    /// `struct vring_used`: flags, idx, ring\[num\], avail_event.
    pub used: usize,
    /// Total bytes (`vring_size()`).
    pub total: usize,
}

impl SplitLayout {
    /// The layout for `num` descriptors with the used ring aligned to
    /// `align` (a power of two).
    #[must_use]
    pub const fn new(num: u16, align: usize) -> Self {
        let num = num as usize;
        let desc = 0;
        let avail = DESC_SIZE * num;
        // flags + idx + ring[num] + used_event
        let avail_end = avail + 2 * (3 + num);
        let used = (avail_end + align - 1) & !(align - 1);
        // flags + idx + ring[num] + avail_event
        let total = used + 2 * 3 + USED_ELEM_SIZE * num;
        Self {
            desc,
            avail,
            used,
            total,
        }
    }
    /// `vring_size(num, align)`.
    #[must_use]
    pub const fn size(num: u16, align: usize) -> usize {
        Self::new(num, align).total
    }
    /// Offset of `avail.flags`.
    #[inline(always)]
    #[must_use]
    pub const fn avail_flags(&self) -> usize {
        self.avail
    }
    /// Offset of `avail.idx`.
    #[inline(always)]
    #[must_use]
    pub const fn avail_idx(&self) -> usize {
        self.avail + 2
    }
    /// Offset of `avail.ring[i]`.
    #[inline(always)]
    #[must_use]
    pub const fn avail_ring(&self, i: u16) -> usize {
        self.avail + 4 + 2 * i as usize
    }
    /// Offset of `used_event` (`vring_used_event()`: `avail.ring[num]`).
    #[inline(always)]
    #[must_use]
    pub const fn used_event(&self, num: u16) -> usize {
        self.avail + 4 + 2 * num as usize
    }
    /// Offset of `used.flags`.
    #[inline(always)]
    #[must_use]
    pub const fn used_flags(&self) -> usize {
        self.used
    }
    /// Offset of `used.idx`.
    #[inline(always)]
    #[must_use]
    pub const fn used_idx(&self) -> usize {
        self.used + 2
    }
    /// Offset of `used.ring[i]`.
    #[inline(always)]
    #[must_use]
    pub const fn used_ring(&self, i: u16) -> usize {
        self.used + 4 + USED_ELEM_SIZE * i as usize
    }
    /// Offset of `avail_event` (`vring_avail_event()`: `used.ring[num]`).
    #[inline(always)]
    #[must_use]
    pub const fn avail_event(&self, num: u16) -> usize {
        self.used + 4 + USED_ELEM_SIZE * num as usize
    }
    /// Offset of descriptor `i`.
    #[inline(always)]
    #[must_use]
    pub const fn desc(&self, i: u16) -> usize {
        self.desc + DESC_SIZE * i as usize
    }
}

/// Byte offsets of a packed ring's parts inside one buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PackedLayout {
    /// Descriptor ring (always 0).
    pub desc: usize,
    /// Driver event suppression (`struct vring_packed_desc_event`).
    pub driver: usize,
    /// Device event suppression.
    pub device: usize,
    /// Total bytes.
    pub total: usize,
}

impl PackedLayout {
    /// The layout for `num` descriptors; the two event structures follow
    /// the ring on separate [`MODERN_ALIGN`]-byte lines so the device's
    /// writes never share a line with the driver's.
    #[must_use]
    pub const fn new(num: u16) -> Self {
        let desc = 0;
        let driver = DESC_SIZE * num as usize;
        let device = driver + MODERN_ALIGN;
        Self {
            desc,
            driver,
            device,
            total: device + PACKED_EVENT_SIZE,
        }
    }
    /// Total bytes for `num` descriptors.
    #[must_use]
    pub const fn size(num: u16) -> usize {
        Self::new(num).total
    }
    /// Offset of descriptor `i`.
    #[inline(always)]
    #[must_use]
    pub const fn desc(&self, i: u16) -> usize {
        self.desc + DESC_SIZE * i as usize
    }
    /// Offset of `driver.off_wrap`.
    #[inline(always)]
    #[must_use]
    pub const fn driver_off_wrap(&self) -> usize {
        self.driver
    }
    /// Offset of `driver.flags`.
    #[inline(always)]
    #[must_use]
    pub const fn driver_flags(&self) -> usize {
        self.driver + 2
    }
    /// Offset of `device.off_wrap`.
    #[inline(always)]
    #[must_use]
    pub const fn device_off_wrap(&self) -> usize {
        self.device
    }
    /// Offset of `device.flags`.
    #[inline(always)]
    #[must_use]
    pub const fn device_flags(&self) -> usize {
        self.device + 2
    }
}

/// Is `num` a legal queue size: a power of two in `1..=MAX_QUEUE_SIZE`
/// (`vring_alloc_queue_split()`: "Bad virtqueue length")?
#[inline]
#[must_use]
pub const fn valid_queue_size(num: u16) -> bool {
    num != 0 && num.is_power_of_two() && num <= MAX_QUEUE_SIZE
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// `vring_size()` from the header, verbatim.
    fn vring_size(num: usize, align: usize) -> usize {
        ((16 * num + 2 * (3 + num) + align - 1) & !(align - 1)) + 2 * 3 + 8 * num
    }

    #[test]
    fn matches_vring_init_and_size() {
        let l = SplitLayout::new(256, LEGACY_ALIGN);
        assert_eq!(l.avail, 4096);
        assert_eq!(l.used, 8192);
        assert_eq!(l.total, vring_size(256, 4096));
        assert_eq!(l.used_event(256), 4096 + 4 + 512);
        assert_eq!(l.avail_event(256), 8192 + 4 + 2048);
        assert_eq!(l.avail_idx(), 4098);
        assert_eq!(l.used_idx(), 8194);
        assert_eq!(l.used_ring(3), 8192 + 4 + 24);
        assert_eq!(l.desc(2), 32);
        let m = SplitLayout::new(8, MODERN_ALIGN);
        assert_eq!(m.avail, 128);
        assert_eq!(m.used, 192);
        assert_eq!(m.total, 192 + 6 + 64);
        let p = PackedLayout::new(8);
        assert_eq!((p.driver, p.device, p.total), (128, 192, 196));
        assert_eq!(p.device_flags(), 194);
        assert!(valid_queue_size(1) && valid_queue_size(32768));
        assert!(!valid_queue_size(0) && !valid_queue_size(48) && !valid_queue_size(0xffff));
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn size_is_vring_size_and_parts_are_aligned(num_log in 0u32..16, align_log in 1u32..13) {
            let num = 1u16 << num_log;
            let align = 1usize << align_log;
            let l = SplitLayout::new(num, align);
            prop_assert_eq!(l.total, vring_size(num as usize, align));
            prop_assert_eq!(l.used % align, 0);
            prop_assert_eq!(l.avail % AVAIL_ALIGN, 0);
            prop_assert!(l.avail_event(num) + 2 <= l.total);
            prop_assert!(l.used_event(num) + 2 <= l.used);
            let p = PackedLayout::new(num);
            prop_assert!(p.device_flags() + 2 <= p.total);
            prop_assert_eq!(p.driver % 4, 0);
        }
    }
}
