//! ST21 idle padding and power monitoring.
//! linux: st21nfc.c st21nfc_dev_read and st21nfc_power_stats_filter.
use nci::Tag;
/// Only leading characters in a header are padding. Preserve 0x7e
/// anywhere inside a payload, including its first byte.
pub const fn idle(header: [u8; 3]) -> usize {
    match header {
        [0x7e, 0x7e, 0x7e] => 3,
        [0x7e, 0x7e, _] => 2,
        [0x7e, _, _] => 1,
        _ => 0,
    }
}
/// Runtime state from PIDLE plus proprietary ST notifications.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Power {
    /// PIDLE low.
    Idle,
    /// Clocked.
    Active,
    /// Reader/writer field on.
    Reader,
}
impl Power {
    /// Apply a controller header to the current state.
    pub const fn event(self, tag: Tag) -> Self {
        match tag {
            Tag::Notification(0xf05) => Self::Reader,
            Tag::Notification(0xf06) => Self::Active,
            _ => self,
        }
    }
}
/// Validate the manufacturer-specific length in CORE_RESET_NTF.
pub fn reset(payload: &[u8]) -> Option<(u8, u8)> {
    let ([_, _, version, id, count], extra) = payload.split_first_chunk::<5>()?;
    (extra.len() == usize::from(*count)).then_some((*version, *id))
}
