//! Feature bits (`include/uapi/linux/virtio_config.h`,
//! `virtio_ring.h`) and the transport's negotiation policy
//! (`vring_transport_features()`, `vp_transport_features()`).
//!
//! Features are a 64-bit set: device-type bits in 0..24 and 42..64,
//! transport bits in `VIRTIO_TRANSPORT_F_START..VIRTIO_TRANSPORT_F_END`
//! (28..42). Device-type sets ([`crate::net::NetFeatures`],
//! [`crate::blk::BlkFeatures`]) share the representation and convert to
//! and from [`Features`].

use pure_hw::flags;

flags! {
    /// A 64-bit feature set, with the transport bits named as Linux does.
    pub struct Features(u64) {
        /// Legacy: notify even when suppressed if the ring is completely used.
        NOTIFY_ON_EMPTY = 24, "VIRTIO_F_NOTIFY_ON_EMPTY";
        /// Legacy: any descriptor layout (a header may share a buffer).
        ANY_LAYOUT = 27, "VIRTIO_F_ANY_LAYOUT";
        /// Indirect descriptor tables.
        RING_INDIRECT_DESC = 28, "VIRTIO_RING_F_INDIRECT_DESC";
        /// `used_event`/`avail_event` suppression.
        RING_EVENT_IDX = 29, "VIRTIO_RING_F_EVENT_IDX";
        /// Virtio 1.0 compliant device.
        VERSION_1 = 32, "VIRTIO_F_VERSION_1";
        /// The device goes through the platform's DMA translation.
        ACCESS_PLATFORM = 33, "VIRTIO_F_ACCESS_PLATFORM";
        /// Packed virtqueue layout.
        RING_PACKED = 34, "VIRTIO_F_RING_PACKED";
        /// Buffers are used in the order they were made available.
        IN_ORDER = 35, "VIRTIO_F_IN_ORDER";
        /// Memory accesses are ordered as the platform says (strong barriers).
        ORDER_PLATFORM = 36, "VIRTIO_F_ORDER_PLATFORM";
        /// SR-IOV.
        SR_IOV = 37, "VIRTIO_F_SR_IOV";
        /// The driver passes the next available index in notifications.
        NOTIFICATION_DATA = 38, "VIRTIO_F_NOTIFICATION_DATA";
        /// The driver uses `queue_notify_data` as the queue identifier.
        NOTIF_CONFIG_DATA = 39, "VIRTIO_F_NOTIF_CONFIG_DATA";
        /// Individual queue reset.
        RING_RESET = 40, "VIRTIO_F_RING_RESET";
        /// Administration virtqueue.
        ADMIN_VQ = 41, "VIRTIO_F_ADMIN_VQ";
    }
}

/// `VIRTIO_TRANSPORT_F_START`.
pub const TRANSPORT_F_START: u32 = 28;
/// `VIRTIO_TRANSPORT_F_END`.
pub const TRANSPORT_F_END: u32 = 42;

impl Features {
    /// The set containing only bit `n`.
    #[inline]
    #[must_use]
    pub const fn bit(n: u32) -> Self {
        Self(1u64 << n)
    }
    /// Is bit `n` set (`virtio_has_feature()`)?
    #[inline]
    #[must_use]
    pub const fn has(self, n: u32) -> bool {
        self.0 & (1u64 << n) != 0
    }
    /// Every transport bit (`VIRTIO_TRANSPORT_F_START..END`).
    pub const TRANSPORT_MASK: Self =
        Self(((1u64 << TRANSPORT_F_END) - 1) & !((1u64 << TRANSPORT_F_START) - 1));
    /// The transport bits this crate implements and accepts from a device
    /// (the `case` arms of `vring_transport_features()` and
    /// `vp_transport_features()`, minus `IN_ORDER` and `SR_IOV`, which
    /// this crate does not implement, and `ADMIN_VQ`/`NOTIF_CONFIG_DATA`).
    pub const RING_SUPPORTED: Self = Self(
        Self::RING_INDIRECT_DESC.0
            | Self::RING_EVENT_IDX.0
            | Self::VERSION_1.0
            | Self::ACCESS_PLATFORM.0
            | Self::RING_PACKED.0
            | Self::ORDER_PLATFORM.0
            | Self::NOTIFICATION_DATA.0
            | Self::RING_RESET.0,
    );
    /// The low 32 bits, all a legacy device has.
    #[inline]
    #[must_use]
    pub const fn low32(self) -> u32 {
        self.0 as u32
    }
    /// Only the transport bits.
    #[inline]
    #[must_use]
    pub const fn transport(self) -> Self {
        Self(self.0 & Self::TRANSPORT_MASK.0)
    }
    /// Only the device-type bits.
    #[inline]
    #[must_use]
    pub const fn device(self) -> Self {
        Self(self.0 & !Self::TRANSPORT_MASK.0)
    }
    /// Intersection.
    #[inline]
    #[must_use]
    pub const fn and(self, other: Self) -> Self {
        Self(self.0 & other.0)
    }
}

/// What the driver ends up with, given what the device offers, what the
/// device-type code wants and which transport bits this build accepts
/// (`virtio_dev_probe()` + `vring_transport_features()`):
///
/// * device-type bits: `offered & wanted`;
/// * transport bits: every one the device offers that is in `accept`
///   (Linux keeps every offered transport bit and then clears the ones it
///   does not understand; `accept` is where a caller refuses, say,
///   `RING_PACKED` because its queues are split).
#[inline]
#[must_use]
pub const fn negotiate(offered: Features, wanted: Features, accept: Features) -> Features {
    Features(
        (offered.0 & wanted.0 & !Features::TRANSPORT_MASK.0)
            | (offered.0 & accept.0 & Features::TRANSPORT_MASK.0),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transport_mask_is_28_to_41() {
        assert_eq!(Features::TRANSPORT_MASK.0, 0x3ff_f000_0000);
        for b in 0..64 {
            assert_eq!(
                Features::TRANSPORT_MASK.has(b),
                (TRANSPORT_F_START..TRANSPORT_F_END).contains(&b)
            );
        }
        assert_eq!(
            Features::RING_SUPPORTED.transport(),
            Features::RING_SUPPORTED
        );
        assert!(
            !Features::RING_SUPPORTED.has(35),
            "IN_ORDER not implemented"
        );
    }

    #[test]
    fn negotiation_keeps_offered_transport_bits_only_if_accepted() {
        let offered = Features::bit(0)
            | Features::bit(5)
            | Features::VERSION_1
            | Features::RING_PACKED
            | Features::IN_ORDER;
        let wanted = Features::bit(5) | Features::bit(7);
        let got = negotiate(offered, wanted, Features::RING_SUPPORTED);
        assert_eq!(
            got,
            Features::bit(5) | Features::VERSION_1 | Features::RING_PACKED
        );
        let got = negotiate(
            offered,
            wanted,
            Features::RING_SUPPORTED.without(Features::RING_PACKED),
        );
        assert_eq!(got, Features::bit(5) | Features::VERSION_1);
        assert_eq!(got.low32(), 1 << 5);
        assert_eq!(got.device(), Features::bit(5));
    }
}
