//! The notification endpoint: Linux `cdc_ncm_status` and
//! `cdc_ncm_speed_change` (carrier and link speed), with usbnet's
//! `EVENT_STS_SPLIT` for a CONNECTION_SPEED_CHANGE that arrives as two
//! 8-byte packets.
//!
//! Sync, no waiting, no formatting.

use hw::{Barrier, DmaBuffer, Fence};

use crate::wire::cdc::{Notification, SpeedChange, notify};

/// What a notification changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum LinkEvent {
    /// The carrier changed (`usbnet_link_change`); repeated identical
    /// NETWORK_CONNECTION notifications ("RTL8156 ... every 32ms") are
    /// absorbed.
    Carrier(bool),
    /// New link speeds in bits per second (`dev->rx_speed`, `tx_speed`).
    Speed {
        /// DLBitRRate: receive (IN pipe).
        rx: u32,
        /// ULBitRate: transmit (OUT pipe).
        tx: u32,
    },
    /// A notification this driver does not handle ("NCM: unexpected
    /// notification").
    Unexpected(u8),
}

/// Carrier and speed as the notifications left them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct LinkState {
    carrier: bool,
    split: bool,
    rx_speed: u32,
    tx_speed: u32,
}

impl LinkState {
    /// Carrier off, speeds unknown (usbnet starts with the carrier off
    /// for `FLAG_LINK_INTR` devices).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            carrier: false,
            split: false,
            rx_speed: 0,
            tx_speed: 0,
        }
    }
    /// The carrier.
    #[inline]
    #[must_use]
    pub const fn carrier(&self) -> bool {
        self.carrier
    }
    /// Receive speed in bit/s (0: not reported).
    #[inline]
    #[must_use]
    pub const fn rx_speed(&self) -> u32 {
        self.rx_speed
    }
    /// Transmit speed in bit/s (0: not reported).
    #[inline]
    #[must_use]
    pub const fn tx_speed(&self) -> u32 {
        self.tx_speed
    }
    /// Force the carrier (a device without `FLAG_LINK_INTR` is up once
    /// opened: usbnet leaves the carrier on).
    #[inline]
    pub const fn set_carrier(&mut self, on: bool) {
        self.carrier = on;
    }

    fn speed(&mut self, s: SpeedChange) -> LinkEvent {
        self.rx_speed = s.downlink;
        self.tx_speed = s.uplink;
        LinkEvent::Speed {
            rx: s.downlink,
            tx: s.uplink,
        }
    }

    /// `cdc_ncm_status`: one completed interrupt transfer of `data`.
    #[inline]
    pub fn status(&mut self, data: &[u8]) -> Option<LinkEvent> {
        let n = Notification::parse(data)?;
        if core::mem::take(&mut self.split) {
            // The second half of a split SPEED_CHANGE.
            return SpeedChange::parse(data).map(|s| self.speed(s));
        }
        match n.kind {
            notify::NETWORK_CONNECTION => {
                let on = n.value != 0;
                if self.carrier == on {
                    None
                } else {
                    self.carrier = on;
                    Some(LinkEvent::Carrier(on))
                }
            }
            notify::SPEED_CHANGE => {
                if data.len() < Notification::SIZE + SpeedChange::SIZE {
                    self.split = true;
                    None
                } else {
                    SpeedChange::parse(&data[Notification::SIZE..]).map(|s| self.speed(s))
                }
            }
            k => Some(LinkEvent::Unexpected(k)),
        }
    }

    /// [`status`](Self::status) for a completed notification transfer of
    /// `transferred` bytes in `buf` (`sync_for_cpu`, then `Fence::DmaRead`;
    /// at most 16 bytes are looked at).
    #[inline]
    pub fn receive<B: Barrier, D: DmaBuffer + ?Sized>(
        &mut self,
        hal: &B,
        buf: &D,
        transferred: u32,
    ) -> Option<LinkEvent> {
        let n = (transferred as usize).min(buf.len()).min(16);
        buf.sync_for_cpu(0, n);
        hal.fence(Fence::DmaRead);
        let mut b = [0u8; 16];
        buf.read_bytes(0, &mut b[..n]);
        self.status(&b[..n])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn n(kind: u8, value: u16) -> [u8; 8] {
        Notification {
            request_type: 0xa1,
            kind,
            value,
            index: 0,
            length: 0,
        }
        .to_bytes()
    }

    #[test]
    fn carrier_and_speed() {
        let mut l = LinkState::new();
        assert_eq!(
            l.status(&n(notify::NETWORK_CONNECTION, 1)),
            Some(LinkEvent::Carrier(true))
        );
        assert_eq!(l.status(&n(notify::NETWORK_CONNECTION, 1)), None);
        assert_eq!(
            l.status(&n(notify::NETWORK_CONNECTION, 0)),
            Some(LinkEvent::Carrier(false))
        );
        let mut full = [0u8; 16];
        full[..8].copy_from_slice(&n(notify::SPEED_CHANGE, 0));
        full[8..].copy_from_slice(
            &SpeedChange {
                downlink: 5_000_000_000u64 as u32,
                uplink: 1_000_000,
            }
            .to_bytes(),
        );
        assert!(matches!(
            l.status(&full),
            Some(LinkEvent::Speed { tx: 1_000_000, .. })
        ));
        // Split into two packets.
        assert_eq!(l.status(&full[..8]), None);
        assert_eq!(
            l.status(&full[8..]),
            Some(LinkEvent::Speed {
                rx: 5_000_000_000u64 as u32,
                tx: 1_000_000
            })
        );
        assert_eq!(l.status(&[0u8; 7]), None);
        assert_eq!(l.status(&n(0x20, 0)), Some(LinkEvent::Unexpected(0x20)));
        assert!(!l.carrier());
    }
}
