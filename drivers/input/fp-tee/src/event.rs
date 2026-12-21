//! Goodix status events and their host notification payload.
/// Optical touch notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Touch {
    /// True for contact, false for release.
    pub down: bool,
    /// Reported area fraction.
    pub area_rate: u8,
    /// Horizontal coordinate.
    pub x: u16,
    /// Vertical coordinate.
    pub y: u16,
}

/// A host notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Sensor IRQ.
    Interrupt,
    /// Display on or off.
    Screen(bool),
    /// Optical contact transition.
    Touch(Touch),
    /// UI prepared for capture.
    Ready,
}

/// Netlink payload including padding, excluding the netlink header.
pub const NOTICE_SIZE: usize = 32;
impl Event {
    /// Goodix event code. linux: GF_NET_EVENT_*.
    pub const fn code(self) -> u8 {
        match self {
            Self::Interrupt => 1,
            Self::Screen(false) => 2,
            Self::Screen(true) => 3,
            Self::Touch(t) => {
                if t.down {
                    4
                } else {
                    5
                }
            }
            Self::Ready => 6,
        }
    }
    /// Encode the Goodix payload with optional contact detail. Padding
    /// and unused fields always contain zero. linux: sendnlmsg.
    pub const fn encode(self, detail: bool) -> [u8; NOTICE_SIZE] {
        let mut message = [0; NOTICE_SIZE];
        message[0] = self.code();
        if let Self::Touch(t) = self
            && detail
        {
            message[2] = t.down as u8;
            message[3] = t.area_rate;
            let [xl, xh] = t.x.to_le_bytes();
            let [yl, yh] = t.y.to_le_bytes();
            message[4] = xl;
            message[5] = xh;
            message[6] = yl;
            message[7] = yh;
        }
        message
    }
}
