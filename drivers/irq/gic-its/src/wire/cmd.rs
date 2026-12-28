//! The commands of the queue (`its_encode_*`, `its_build_*_cmd`).

/// Bytes of one command.
pub const COMMAND_BYTES: usize = 32;

/// One command. `target` is the value of `Target::command`, bits 16 to 51.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// `GITS_CMD_MAPD`: a device uses the translation table at `itt`.
    MapDevice {
        /// Device number.
        device: u32,
        /// Bits of an event number, 1 to 32.
        bits: u8,
        /// Address, a multiple of 256.
        itt: u64,
        /// Or it no longer does.
        valid: bool,
    },
    /// `GITS_CMD_MAPC`: a collection belongs to a redistributor.
    MapCollection {
        /// Collection number.
        collection: u16,
        /// The redistributor.
        target: u64,
        /// Or it no longer does.
        valid: bool,
    },
    /// `GITS_CMD_MAPTI`: an event is this LPI, in this collection.
    MapEvent {
        /// Device number.
        device: u32,
        /// Event number.
        event: u32,
        /// The LPI.
        lpi: u32,
        /// Collection number.
        collection: u16,
    },
    /// `GITS_CMD_MOVI`: an event goes to another collection.
    Move {
        /// Device number.
        device: u32,
        /// Event number.
        event: u32,
        /// Collection number.
        collection: u16,
    },
    /// `GITS_CMD_DISCARD`: an event has no LPI any more.
    Discard {
        /// Device number.
        device: u32,
        /// Event number.
        event: u32,
    },
    /// `GITS_CMD_INV`: read the properties of the event's LPI again.
    Invalidate {
        /// Device number.
        device: u32,
        /// Event number.
        event: u32,
    },
    /// `GITS_CMD_INVALL`: the same for a whole collection.
    InvalidateAll {
        /// Collection number.
        collection: u16,
    },
    /// `GITS_CMD_INT`: as if the device had written the event.
    Trigger {
        /// Device number.
        device: u32,
        /// Event number.
        event: u32,
    },
    /// `GITS_CMD_CLEAR`: the event's LPI is not pending any more.
    Clear {
        /// Device number.
        device: u32,
        /// Event number.
        event: u32,
    },
    /// `GITS_CMD_SYNC`: wait for the redistributor to see all before.
    Sync {
        /// The redistributor.
        target: u64,
    },
}

const VALID: u64 = 1 << 63;
/// Address bits 8 to 51.
const ITT: u64 = 0x000f_ffff_ffff_ff00;
/// Bits 16 to 51.
const TARGET: u64 = 0x000f_ffff_ffff_0000;

const fn at(device: u32, event: u32, code: u64) -> [u64; 4] {
    [code | (device as u64) << 32, event as u64, 0, 0]
}

impl Command {
    /// The four words, in memory little endian.
    #[must_use]
    pub const fn encode(self) -> [u64; 4] {
        match self {
            Self::MapDevice {
                device,
                bits,
                itt,
                valid,
            } => {
                let v = if valid { VALID } else { 0 };
                [
                    0x08 | (device as u64) << 32,
                    bits.wrapping_sub(1) as u64 & 0x1f,
                    (itt & ITT) | v,
                    0,
                ]
            }
            Self::MapCollection {
                collection,
                target,
                valid,
            } => {
                let v = if valid { VALID } else { 0 };
                [0x09, 0, collection as u64 | (target & TARGET) | v, 0]
            }
            Self::MapEvent {
                device,
                event,
                lpi,
                collection,
            } => [
                0x0a | (device as u64) << 32,
                event as u64 | (lpi as u64) << 32,
                collection as u64,
                0,
            ],
            Self::Move {
                device,
                event,
                collection,
            } => [
                0x01 | (device as u64) << 32,
                event as u64,
                collection as u64,
                0,
            ],
            Self::Discard { device, event } => at(device, event, 0x0f),
            Self::Invalidate { device, event } => at(device, event, 0x0c),
            Self::InvalidateAll { collection } => [0x0d, 0, collection as u64, 0],
            Self::Trigger { device, event } => at(device, event, 0x03),
            Self::Clear { device, event } => at(device, event, 0x04),
            Self::Sync { target } => [0x05, 0, target & TARGET, 0],
        }
    }

    /// The command of four words, for a model or a trace. Codes that this
    /// crate never writes give `None`.
    #[must_use]
    pub const fn decode(w: [u64; 4]) -> Option<Self> {
        let device = (w[0] >> 32) as u32;
        let event = w[1] as u32;
        let collection = w[2] as u16;
        let valid = w[2] & VALID != 0;
        let target = w[2] & TARGET;
        Some(match w[0] & 0xff {
            0x08 => Self::MapDevice {
                device,
                bits: (w[1] & 0x1f) as u8 + 1,
                itt: w[2] & ITT,
                valid,
            },
            0x09 => Self::MapCollection {
                collection,
                target,
                valid,
            },
            0x0a => Self::MapEvent {
                device,
                event,
                lpi: (w[1] >> 32) as u32,
                collection,
            },
            0x01 => Self::Move {
                device,
                event,
                collection,
            },
            0x0f => Self::Discard { device, event },
            0x0c => Self::Invalidate { device, event },
            0x0d => Self::InvalidateAll { collection },
            0x03 => Self::Trigger { device, event },
            0x04 => Self::Clear { device, event },
            0x05 => Self::Sync { target },
            _ => return None,
        })
    }
}
