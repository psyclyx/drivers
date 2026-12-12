//! Status packets from the VideoControl interrupt endpoint (UVC 1.5
//! 2.4.2.2, Linux `struct uvc_status`), decoded with
//! `uvc_status_complete`'s, `uvc_event_control`'s and
//! `uvc_event_streaming`'s rules.

/// `sizeof(struct uvc_status)`: the interrupt transfer Linux posts.
pub const SIZE: usize = 16;

/// `UVC_STATUS_TYPE_CONTROL`.
pub const TYPE_CONTROL: u8 = 1;
/// `UVC_STATUS_TYPE_STREAMING`.
pub const TYPE_STREAMING: u8 = 2;

/// `bAttribute` of a control status packet (`UVC_CTRL_*_CHANGE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Attribute {
    /// `UVC_CTRL_VALUE_CHANGE`.
    Value,
    /// `UVC_CTRL_INFO_CHANGE`.
    Info,
    /// `UVC_CTRL_FAILURE_CHANGE`.
    Failure,
    /// `UVC_CTRL_MIN_CHANGE`.
    Min,
    /// `UVC_CTRL_MAX_CHANGE`.
    Max,
}

impl Attribute {
    /// From `bAttribute`; `None` past `MAX_CHANGE`.
    #[must_use]
    pub const fn from_code(c: u8) -> Option<Self> {
        Some(match c {
            0 => Self::Value,
            1 => Self::Info,
            2 => Self::Failure,
            3 => Self::Min,
            4 => Self::Max,
            _ => return None,
        })
    }
    /// The code.
    #[must_use]
    pub const fn code(self) -> u8 {
        self as u8
    }
}

/// A decoded status packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Status {
    /// A control of entity `originator` changed (`bStatusType` 1).
    Control {
        /// `bOriginator`: the entity id.
        originator: u8,
        /// `bSelector`.
        selector: u8,
        /// `bAttribute`.
        attribute: Attribute,
        /// `bValue[]` (what the packet carries of it).
        value: [u8; 11],
        /// Bytes of `value` present (`len - 5`).
        value_len: u8,
    },
    /// The still-image button of streaming interface `interface` changed
    /// (`bStatusType` 2, `bEvent` 0).
    Button {
        /// `bOriginator`: the streaming interface.
        interface: u8,
        /// Pressed (Linux reports `KEY_CAMERA`).
        pressed: bool,
    },
    /// A stream error event (`bStatusType` 2, `bEvent` != 0).
    StreamError {
        /// `bOriginator`.
        interface: u8,
        /// `bEvent`.
        event: u8,
    },
    /// A packet Linux logs as invalid and ignores ("Invalid control status
    /// event received", a streaming event too short).
    Invalid,
    /// An unknown `bStatusType` (low nibble), ignored.
    Unknown(u8),
}

/// Decode the first `len` bytes of a status transfer (`len == 0` yields
/// `None`: Linux only resubmits).
#[must_use]
pub fn decode(b: &[u8; SIZE], len: usize) -> Option<Status> {
    if len == 0 {
        return None;
    }
    let len = len.min(SIZE);
    Some(match b[0] & 0x0f {
        TYPE_CONTROL => {
            let Some(attribute) = Attribute::from_code(b[4]) else {
                return Some(Status::Invalid);
            };
            if len < 6 || b[2] != 0 {
                return Some(Status::Invalid);
            }
            let mut value = [0u8; 11];
            value[..len - 5].copy_from_slice(&b[5..len]);
            Status::Control {
                originator: b[1],
                selector: b[3],
                attribute,
                value,
                value_len: (len - 5) as u8,
            }
        }
        TYPE_STREAMING => {
            // offsetof(bEvent) is 2, offsetof(streaming) is 3.
            if len <= 2 {
                Status::Invalid
            } else if b[2] == 0 {
                if len <= 3 {
                    Status::Invalid
                } else {
                    Status::Button {
                        interface: b[1],
                        pressed: b[3] != 0,
                    }
                }
            } else {
                Status::StreamError {
                    interface: b[1],
                    event: b[2],
                }
            }
        }
        t => Status::Unknown(t),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_rules() {
        let mut b = [0u8; SIZE];
        b[..7].copy_from_slice(&[1, 2, 0, 0x02, 0, 0x34, 0x12]);
        assert_eq!(
            decode(&b, 7),
            Some(Status::Control {
                originator: 2,
                selector: 2,
                attribute: Attribute::Value,
                value: [0x34, 0x12, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                value_len: 2
            })
        );
        assert_eq!(decode(&b, 5), Some(Status::Invalid));
        b[4] = 5;
        assert_eq!(decode(&b, 7), Some(Status::Invalid));
        b[..4].copy_from_slice(&[2, 1, 0, 1]);
        assert_eq!(
            decode(&b, 4),
            Some(Status::Button {
                interface: 1,
                pressed: true
            })
        );
        assert_eq!(decode(&b, 3), Some(Status::Invalid));
        b[2] = 4;
        assert_eq!(
            decode(&b, 3),
            Some(Status::StreamError {
                interface: 1,
                event: 4
            })
        );
        assert_eq!(decode(&b, 0), None);
        b[0] = 0x37;
        assert_eq!(decode(&b, 9), Some(Status::Unknown(7)));
    }

    proptest! {
        #[test]
        fn total(b: [u8; SIZE], len in 0usize..40) {
            if let Some(Status::Control { value_len, .. }) = decode(&b, len) {
                prop_assert!(value_len as usize <= 11 && len >= 6);
            }
        }
    }
}
