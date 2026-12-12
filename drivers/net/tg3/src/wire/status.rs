//! The host status block (`struct tg3_hw_status`, `TG3_HW_STATUS_SIZE`
//! bytes) the host coalescing engine DMAs to the host: what happened
//! (`SD_STATUS_*`), the tag that names this update, and the ring indices
//! (standard ring consumer, return ring producer, send ring consumer).
//!
//! Little-endian layout: `status` @0, `status_tag` @4,
//! `rx_jumbo_consumer` @8, `rx_consumer` @10, `rx_mini_consumer` @12,
//! then `idx[16]` of `{ rx_producer, tx_consumer }` from @16.

use super::{le16, le32};

/// `TG3_HW_STATUS_SIZE`.
pub const HW_STATUS_SIZE: usize = 0x50;

/// `SD_STATUS_UPDATED`: the block changed since the host cleared the bit.
pub const SD_STATUS_UPDATED: u32 = 0x1;
/// `SD_STATUS_LINK_CHG`.
pub const SD_STATUS_LINK_CHG: u32 = 0x2;
/// `SD_STATUS_ERROR`.
pub const SD_STATUS_ERROR: u32 = 0x4;

/// Byte offsets.
pub mod off {
    /// `status`.
    pub const STATUS: usize = 0;
    /// `status_tag`.
    pub const STATUS_TAG: usize = 4;
    /// `rx_jumbo_consumer`.
    pub const RX_JUMBO_CONSUMER: usize = 8;
    /// `rx_consumer` (the standard ring).
    pub const RX_CONSUMER: usize = 10;
    /// `rx_mini_consumer`.
    pub const RX_MINI_CONSUMER: usize = 12;
    /// `idx[0].rx_producer`: the return ring's producer.
    pub const RX_PRODUCER: usize = 16;
    /// `idx[0].tx_consumer`: the send ring's consumer.
    pub const TX_CONSUMER: usize = 18;
}

/// A status block snapshot: plain data the poll owner hands to the queues.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Status {
    /// `status` (`SD_STATUS_*`).
    pub status: u32,
    /// `status_tag`: tell the chip how far the host processed by writing
    /// it back (`tg3_int_reenable()`).
    pub tag: u8,
    /// `rx_consumer`: standard ring BDs the chip has taken.
    pub rx_std_consumer: u16,
    /// `idx[0].rx_producer`: return ring BDs the chip has written.
    pub rx_producer: u16,
    /// `idx[0].tx_consumer`: send ring BDs the chip has finished.
    pub tx_consumer: u16,
}

impl Status {
    /// Decode a block's bytes.
    #[must_use]
    pub const fn decode(b: &[u8; HW_STATUS_SIZE]) -> Self {
        Self {
            status: le32(b, off::STATUS),
            tag: le32(b, off::STATUS_TAG) as u8,
            rx_std_consumer: le16(b, off::RX_CONSUMER),
            rx_producer: le16(b, off::RX_PRODUCER),
            tx_consumer: le16(b, off::TX_CONSUMER),
        }
    }
    /// Encode (what a device model DMAs).
    #[must_use]
    pub const fn encode(&self) -> [u8; HW_STATUS_SIZE] {
        let mut out = [0u8; HW_STATUS_SIZE];
        let status = self.status.to_le_bytes();
        let tag = (self.tag as u32).to_le_bytes();
        let mut i = 0;
        while i < 4 {
            out[off::STATUS + i] = status[i];
            out[off::STATUS_TAG + i] = tag[i];
            i += 1;
        }
        let std = self.rx_std_consumer.to_le_bytes();
        let ret = self.rx_producer.to_le_bytes();
        let tx = self.tx_consumer.to_le_bytes();
        out[off::RX_CONSUMER] = std[0];
        out[off::RX_CONSUMER + 1] = std[1];
        out[off::RX_PRODUCER] = ret[0];
        out[off::RX_PRODUCER + 1] = ret[1];
        out[off::TX_CONSUMER] = tx[0];
        out[off::TX_CONSUMER + 1] = tx[1];
        out
    }
    /// `SD_STATUS_UPDATED`.
    #[inline]
    #[must_use]
    pub const fn updated(&self) -> bool {
        self.status & SD_STATUS_UPDATED != 0
    }
    /// `SD_STATUS_LINK_CHG`: the control context should look at the link
    /// (`tg3_poll_link()`).
    #[inline]
    #[must_use]
    pub const fn link_changed(&self) -> bool {
        self.status & SD_STATUS_LINK_CHG != 0
    }
    /// `SD_STATUS_ERROR`: the control context should run
    /// [`Controller::process_error`](crate::ctrl::Controller::process_error).
    #[inline]
    #[must_use]
    pub const fn error(&self) -> bool {
        self.status & SD_STATUS_ERROR != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn round_trips(status: u32, tag: u8, c: u16, p: u16, x: u16) {
            let s = Status { status, tag, rx_std_consumer: c, rx_producer: p, tx_consumer: x };
            prop_assert_eq!(Status::decode(&s.encode()), s);
        }
    }

    #[test]
    fn layout() {
        let s = Status {
            status: 3,
            tag: 0x7f,
            rx_std_consumer: 0x102,
            rx_producer: 0x304,
            tx_consumer: 0x506,
        };
        let b = s.encode();
        assert_eq!(&b[0..8], &[3, 0, 0, 0, 0x7f, 0, 0, 0]);
        assert_eq!(&b[8..20], &[0, 0, 2, 1, 0, 0, 0, 0, 4, 3, 6, 5]);
        assert!(s.updated() && s.link_changed() && !s.error());
    }
}
