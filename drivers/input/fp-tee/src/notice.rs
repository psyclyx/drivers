//! Notification record of the unified driver (`uff`).
//!
//! linux: fingerprint_event.h struct fingerprint_message_t and
//! fingerprint_event.c send_fingerprint_msg.

/// Longest detail in one record. linux: MAX_MESSAGE_SIZE.
pub const DETAIL: usize = 128;
/// Encoded record, three words, an unused input area, a length and detail.
pub const RECORD_SIZE: usize = 12 + DETAIL + 4 + DETAIL;

/// What happened. Each value fixes the source and the event number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Notice {
    /// Sensor interrupt.
    Interrupt,
    /// Finger down or up over the sensor.
    Contact(bool),
    /// The display shows the illuminated spot.
    Ready,
    /// The display removed the spot.
    Vanished,
    /// Result of the display's light register check.
    Light,
    /// Wake a blocked reader without a sensor event.
    Stop,
    /// Screen protector estimate from touch.
    Film,
    /// Submerged screen estimate from touch.
    Water,
    /// Phone gripped or released, from touch.
    Grip(bool),
}
impl Notice {
    /// Source and event numbers. linux: enum fingerprint_event_module and
    /// enum fingerprint_event.
    pub const fn code(self) -> (u8, u8) {
        match self {
            Self::Contact(true) => (0, 4),
            Self::Contact(false) => (0, 5),
            Self::Ready => (1, 6),
            Self::Vanished => (1, 7),
            Self::Light => (1, 14),
            Self::Stop => (2, 8),
            Self::Interrupt => (3, 1),
            Self::Film => (4, 10),
            Self::Water => (4, 13),
            Self::Grip(false) => (5, 11),
            Self::Grip(true) => (5, 12),
        }
    }
    /// Encode a record. The interrupt and stop events carry no detail, as
    /// in Linux. Longer detail is refused rather than cut.
    pub fn encode(self, detail: &[u8]) -> Option<[u8; RECORD_SIZE]> {
        let bare = matches!(self, Self::Interrupt | Self::Stop);
        if detail.len() > DETAIL || (bare && !detail.is_empty()) {
            return None;
        }
        let mut record = [0; RECORD_SIZE];
        let (module, event) = self.code();
        record[0] = module;
        record[4] = event;
        record[12 + DETAIL] = detail.len() as u8;
        record[16 + DETAIL..][..detail.len()].copy_from_slice(detail);
        Some(record)
    }
}
