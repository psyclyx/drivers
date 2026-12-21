//! Per-destination confirmation windows. linux: qrtr_tx_wait and qrtr_tx_resume.
use qrtr::Address;
/// Request an acknowledgement at the low water mark.
pub const LOW: u8 = 5;
/// No more unconfirmed datagrams once this threshold is reached.
pub const HIGH: u8 = 10;
/// Next count and confirmation flag, or None when this destination is blocked.
#[inline]
pub const fn next(pending: u8) -> Option<(u8, bool)> {
    if pending >= HIGH {
        return None;
    }
    Some((pending + 1, pending + 1 == LOW))
}
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Flow {
    pub address: Option<Address>,
    pub pending: u8,
}
impl Flow {
    pub(crate) const EMPTY: Self = Self {
        address: None,
        pending: 0,
    };
}
/// Try an existing entry, then an unoccupied slot.
pub(crate) fn find(flows: &[Flow], address: Address) -> Option<usize> {
    flows
        .iter()
        .position(|f| f.address == Some(address))
        .or_else(|| flows.iter().position(|f| f.address.is_none()))
}
