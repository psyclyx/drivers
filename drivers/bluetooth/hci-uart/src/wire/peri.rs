//! Requests and events of the peripheral core that Bluetooth and UWB share
//! on WCN786x, and of the security core (TME-L) behind it.
//!
//! No published source describes them. The formats were read off the stock
//! library `android.hardware.bluetooth@1.0-impl-qti.so`: requests in
//! PeriPatchDLManager::FramePeriHciPkt and DataHandler::sendCommandWait,
//! events in ProcessPeriEdlPatchEvt, HandleEdlCmdResEvt, GetVsHciEvent and
//! ReadVsAsyncEvent.
use super::qca::{Baud, SEGMENT, Version};
use crate::{Fault, Result};

/// H:4 indicator of a request.
pub const REQUEST: u8 = 0x31;
/// H:4 indicator of an event.
pub const EVENT: u8 = 0x34;
/// Requests about firmware.
const EDL: u16 = 0xfff0;
/// Requests about the running core.
const GENERAL: u16 = 0xfff1;

/// Core that a request or an event is about.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Subsystem {
    /// Shared peripheral core.
    Peripheral = 0,
    /// Bluetooth, asleep until activated.
    Bluetooth = 1,
    /// Trust management engine, light variant.
    Security = 3,
}
/// Firmware state of a core, as arbitration reports it. The host that sees
/// [`Load::Unpatched`] has to download the firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Load {
    /// Nobody loaded it, and this host now may.
    Unpatched,
    /// Another subsystem is loading it. A notification follows.
    Busy,
    /// Loaded.
    Patched,
    /// The security core takes no firmware or the other subsystem left it
    /// out. Setup goes on.
    Absent,
}
impl Load {
    /// Decode an arbitration result.
    #[must_use]
    pub const fn parse(code: u8) -> Option<Self> {
        match code {
            0 => Some(Self::Unpatched),
            0x0b => Some(Self::Busy),
            0x17 => Some(Self::Patched),
            5 | 6 => Some(Self::Absent),
            _ => None,
        }
    }
}

/// Host request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request<'a> {
    /// Version of a core.
    Version(Subsystem),
    /// Up to [`SEGMENT`] bytes of a firmware file.
    Segment(Subsystem, &'a [u8]),
    /// Ask who loads the firmware.
    Arbitrate(Subsystem),
    /// Firmware label.
    Label(Subsystem),
    /// Board ID.
    Board,
    /// Start or stop Bluetooth.
    Activate(bool),
    /// Change the line speed.
    Speed(Baud),
    /// Start the downloaded firmware.
    Reset,
}
impl Request<'_> {
    /// Opcode and the request byte after the length, both echoed by the
    /// completion.
    #[must_use]
    pub const fn id(self) -> (u16, u8) {
        match self {
            Self::Version(_) => (EDL, 5),
            Self::Segment(..) => (EDL, 6),
            Self::Arbitrate(_) => (EDL, 8),
            Self::Label(_) => (EDL, 9),
            Self::Board => (EDL, 0x0a),
            Self::Activate(_) => (GENERAL, 0),
            Self::Speed(_) => (GENERAL, 2),
            Self::Reset => (GENERAL, 3),
        }
    }
    /// Longest encoded request.
    pub const MAX: usize = 8 + SEGMENT;
    /// Write the packet including its indicator. Returns its length, or
    /// none if a segment is too long or the slice too short.
    pub fn encode(self, out: &mut [u8]) -> Option<usize> {
        let (op, code) = self.id();
        let mut params = [0; 2];
        let (fixed, data): (usize, &[u8]) = match self {
            Self::Segment(ss, data) => {
                if data.len() > SEGMENT {
                    return None;
                }
                params = [ss as u8, data.len() as u8];
                (2, data)
            }
            Self::Arbitrate(ss) => {
                params[0] = ss as u8;
                (2, &[])
            }
            Self::Version(ss) | Self::Label(ss) => {
                params[0] = ss as u8;
                (1, &[])
            }
            Self::Activate(on) => {
                params = [Subsystem::Bluetooth as u8, on as u8];
                (2, &[])
            }
            Self::Speed(baud) => {
                params[0] = baud.code();
                (1, &[])
            }
            Self::Board | Self::Reset => (0, &[]),
        };
        let total = 6 + fixed + data.len();
        let out = out.get_mut(..total)?;
        let [low, high] = op.to_le_bytes();
        // The second byte is the host's ID, zero for this one.
        let head = [REQUEST, 0, low, high, (total - 5) as u8, code];
        out[..6].copy_from_slice(&head);
        out[6..6 + fixed].copy_from_slice(&params[..fixed]);
        out[6 + fixed..].copy_from_slice(data);
        Some(total)
    }
}

/// Event of the peripheral core.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event<'a> {
    /// Request accepted or refused before its execution.
    Status {
        /// Zero on acceptance.
        status: u8,
        /// Opcode it answers.
        opcode: u16,
    },
    /// Request finished.
    Complete {
        /// Opcode and request byte.
        id: (u16, u8),
        /// Outcome. Its meaning depends on the request.
        status: u8,
        /// What follows the request byte.
        data: &'a [u8],
    },
    /// A subsystem was started or stopped.
    Activated {
        /// Subsystem number.
        subsystem: u8,
        /// Started.
        on: bool,
    },
    /// Firmware download by any subsystem has ended.
    Patched {
        /// Zero on success.
        status: u8,
        /// Core number.
        subsystem: u8,
    },
    /// Crash dump and other events setup has no use for.
    Other(u8),
}
impl<'a> Event<'a> {
    /// Decode a packet without its indicator.
    #[must_use]
    pub fn parse(packet: &'a [u8]) -> Option<Self> {
        let [_, 0xff, len, body @ ..] = packet else {
            return None;
        };
        if usize::from(*len) != body.len() {
            return None;
        }
        match body {
            [0xf0, 0, status, _, low, high, ..] => Some(Self::Status {
                status: *status,
                opcode: u16::from_le_bytes([*low, *high]),
            }),
            [0xf0, 1, _, low, high, status, code, data @ ..] => Some(Self::Complete {
                id: (u16::from_le_bytes([*low, *high]), *code),
                status: *status,
                data,
            }),
            [0xf0, 2, subsystem, action, ..] => Some(Self::Activated {
                subsystem: *subsystem,
                on: *action == 1,
            }),
            [0xf0, 3, status, subsystem, ..] => Some(Self::Patched {
                status: *status,
                subsystem: *subsystem,
            }),
            [0xf0, 0..=3, ..] => None,
            [0xf0, kind, ..] => Some(Self::Other(*kind)),
            _ => None,
        }
    }
}

/// Version out of the data of a completion. It has the fields of the
/// Bluetooth one. A security version may follow.
pub fn version(from: Subsystem, data: &[u8]) -> Result<Version> {
    match data.split_first() {
        Some((&ss, rest)) if ss == from as u8 && rest.len() >= 12 => Version::decode(&rest[..12]),
        _ => Err(Fault::Reply.into()),
    }
}
/// Board ID out of the data of a completion.
#[must_use]
pub const fn board(data: &[u8]) -> Option<u16> {
    match data {
        [2, high, low, ..] => Some(u16::from_be_bytes([*high, *low])),
        _ => None,
    }
}
/// Firmware label out of the data of a completion.
#[must_use]
pub fn label(data: &[u8]) -> Option<&[u8]> {
    let [_, n, text @ ..] = data else {
        return None;
    };
    text.get(..usize::from(*n))
}
