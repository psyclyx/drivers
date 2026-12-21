//! Commands on the AoC `control` queue.
//!
//! Linux aoc-interface-zuma.h and aoc_control_dev.c. Request and reply
//! structures are packed. Zero every unused and output-only field on
//! send. Command and no-ack headers have independent wrapping counters.
use crate::{HEADER, Header, Kind, Packet};

/// Playback service backed by the AAudio output heap.
pub const AAUDIO_PLAYBACK: &str = "audio_playback0";
/// Capture service backed by the AAudio input heap.
pub const AAUDIO_CAPTURE: &str = "audio_capture1";
/// Decoder service backed by its own downstream ring.
pub const OFFLOAD: &str = "audio_playback6";
/// Decoder end-of-stream notification ring.
pub const OFFLOAD_EOF: &str = "decoder_eof";
/// Length of the standard offload mapping in aoc.h. Always check the
/// actual service extent before granting pages.
pub const OFFLOAD_BYTES: u32 = 8 << 20;

/// Largest control command, including its header.
pub const MAX: usize = HEADER + 4 + 2 * 64;

/// Control-specific validation failure.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Error {
    /// Invalid command envelope or insufficient space.
    Frame(crate::Error),
    /// Unknown command, bad width or malformed fields.
    Format,
    /// Incorrect command identity or echoed request.
    Mismatch,
}
type Result<T> = core::result::Result<T, Error>;
const BAD: Error = Error::Format;

/// Application processor power notification.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[repr(u8)]
pub enum Transition {
    /// Enter deep sleep.
    Sleep = 0,
    /// Leave deep sleep.
    Wake = 1,
    /// Enter system idle clock down.
    EnterSicd = 2,
    /// Leave system idle clock down.
    ExitSicd = 3,
}

/// An individual physically contiguous allocation in AoC address space.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Region {
    /// Nonzero heap allocation handle.
    pub handle: u32,
    /// Translated AoC address.
    pub base: u32,
    /// Length of the allocation on the wire, in bytes.
    pub size: u32,
}
impl Region {
    /// The final byte must fit in the 32-bit AoC address space.
    pub const fn valid(self) -> bool {
        self.handle != 0 && self.size != 0 && self.base.checked_add(self.size - 1).is_some()
    }
}

/// Firmware core selector.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[repr(i32)]
pub enum Core {
    /// A32.
    A32 = 1,
    /// F1.
    F1 = 2,
    /// HF.
    Hf = 3,
}
/// Under-display fingerprint sensor clock source.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[repr(u8)]
pub enum Source {
    /// Disable.
    None = 0,
    /// Oscillator.
    Oscillator = 1,
    /// Display.
    Display = 2,
}
/// Firmware metadata, sensor clock and activity counters.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Query {
    /// Core build hash and link time.
    Version(Core),
    /// Number of statistics.
    Total,
    /// Name and type by index.
    Info(u8),
    /// Timed status by index.
    Timed(u8),
    /// Transfer counters by index.
    Transfer(u8),
    /// Sensor clock frequency.
    Frequency(Source),
}
/// Control request.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Request {
    /// One-way notification.
    Transition(Transition),
    /// Establish or drop the identified allocation.
    Map {
        /// Same triple on allocation and release.
        region: Region,
        /// True on allocation.
        mapped: bool,
    },
    /// One-way clock selection. Uses a regular command header.
    Select(Source),
    /// Read data.
    Query(Query),
}
/// Counter format.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[repr(u8)]
pub enum Format {
    /// Timed status.
    Timed = 0,
    /// Data transfer.
    Transfer = 1,
}
/// Reply associated with the original request.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Reply {
    /// Firmware refused the command.
    Rejected(i16),
    /// Mapping change acknowledged.
    Ack,
    /// Core metadata, either field may fill its entire array.
    Version {
        /// Build identifier.
        version: [u8; 64],
        /// Link time.
        link_time: [u8; 64],
    },
    /// Number of accessible counters, 0 through 256.
    Total(u16),
    /// Name and type of counter.
    Info {
        /// Fixed-width name bytes, possibly without NUL termination.
        name: [u8; 7],
        /// Counter type.
        format: Format,
    },
    /// Timed status, in firmware units.
    Timed {
        /// Number of events.
        count: u64,
        /// Cumulative duration.
        time: u64,
        /// Latest entry timestamp.
        enter: u64,
        /// Latest exit timestamp.
        exit: u64,
    },
    /// Data transfer statistics.
    Transfer {
        /// Number of attempts.
        count: u64,
        /// Failed attempts.
        failed: u64,
        /// Transmitted bytes.
        tx: u64,
        /// Received bytes.
        rx: u64,
    },
    /// Sensor clock frequency in Hz.
    Frequency(u32),
}

impl Request {
    /// Command number and wire size including the common header.
    pub const fn layout(self) -> (u16, usize) {
        match self {
            Self::Query(Query::Version(_)) => (6, MAX),
            Self::Query(Query::Total) => (8, 16),
            Self::Query(Query::Info(_)) => (9, 24),
            Self::Query(Query::Timed(_)) => (10, 48),
            Self::Query(Query::Transfer(_)) => (11, 48),
            Self::Select(_) => (210, 9),
            Self::Query(Query::Frequency(_)) => (211, 13),
            Self::Map { .. } => (212, 25),
            Self::Transition(_) => (213, 9),
        }
    }

    /// Whether the Linux service waits for an acknowledgment.
    pub const fn waits(self) -> bool {
        matches!(self, Self::Map { .. } | Self::Query(_))
    }

    /// Fill one packed command including zeroed output fields.
    pub fn encode(self, counter: u8, dst: &mut [u8]) -> Result<usize> {
        if let Self::Map { region, .. } = self
            && !region.valid()
        {
            return Err(BAD);
        }
        let (id, len) = self.layout();
        let mut h = Header::command(counter, id, len - HEADER).map_err(Error::Frame)?;
        if matches!(self, Self::Transition(_)) {
            h.kind = Kind::NoAck;
        }
        h.write(dst).map_err(Error::Frame)?;
        dst[HEADER..len].fill(0);
        match self {
            Self::Map { region, mapped } => {
                dst[12..16].copy_from_slice(&region.handle.to_le_bytes());
                dst[16..20].copy_from_slice(&region.base.to_le_bytes());
                dst[20..24].copy_from_slice(&region.size.to_le_bytes());
                dst[24] = u8::from(mapped);
            }
            Self::Transition(t) => dst[8] = t as u8,
            Self::Select(src) => dst[8] = src as u8,
            Self::Query(Query::Frequency(src)) => dst[12] = src as u8,
            Self::Query(Query::Version(core)) => {
                dst[8..12].copy_from_slice(&(core as i32).to_le_bytes());
            }
            Self::Query(Query::Total) => {}
            Self::Query(Query::Info(i) | Query::Timed(i) | Query::Transfer(i)) => dst[12] = i,
        }
        Ok(len)
    }

    /// Parse one request with canonical fields, including output padding.
    pub fn parse(src: &[u8]) -> Result<(Self, u8)> {
        fn source(raw: u8) -> Result<Source> {
            match raw {
                0 => Ok(Source::None),
                1 => Ok(Source::Oscillator),
                2 => Ok(Source::Display),
                _ => Err(BAD),
            }
        }
        let h = Packet::parse(src).map_err(Error::Frame)?.header;
        let req = match (h.id, src.len()) {
            (6, MAX) => Self::Query(Query::Version(match src[8] {
                1 => Core::A32,
                2 => Core::F1,
                3 => Core::Hf,
                _ => return Err(BAD),
            })),
            (8, 16) => Self::Query(Query::Total),
            (9, 24) => Self::Query(Query::Info(src[12])),
            (10, 48) => Self::Query(Query::Timed(src[12])),
            (11, 48) => Self::Query(Query::Transfer(src[12])),
            (210, 9) => Self::Select(source(src[8])?),
            (211, 13) => Self::Query(Query::Frequency(source(src[12])?)),
            (212, 25) => Self::Map {
                region: Region {
                    handle: u32::from_le_bytes(array(&src[12..16])?),
                    base: u32::from_le_bytes(array(&src[16..20])?),
                    size: u32::from_le_bytes(array(&src[20..24])?),
                },
                mapped: src[24] == 1,
            },
            (213, 9) => Self::Transition(match src[8] {
                0 => Transition::Sleep,
                1 => Transition::Wake,
                2 => Transition::EnterSicd,
                3 => Transition::ExitSicd,
                _ => return Err(BAD),
            }),
            _ => return Err(BAD),
        };
        let mut expected = [0; MAX];
        let n = req.encode(h.counter, &mut expected)?;
        if &expected[..n] != src {
            return Err(BAD);
        }
        Ok((req, h.counter))
    }

    /// Check the reply identity before interpreting either a signed
    /// rejection or a successful command. A map ACK can be header-only
    /// or echo the complete command. Data replies must be full size.
    pub fn reply(self, counter: u8, src: &[u8]) -> Result<Reply> {
        let (id, n) = self.layout();
        if let Self::Map { region, .. } = self
            && !region.valid()
        {
            return Err(BAD);
        }
        let h = Packet::parse(src).map_err(Error::Frame)?.header;
        if !self.waits() || h.kind != Kind::Command || h.id != id || h.counter != counter {
            return Err(Error::Mismatch);
        }
        if src.len() == HEADER {
            return match (h.reply, self) {
                (0, Self::Map { .. }) => Ok(Reply::Ack),
                (0, _) => Err(BAD),
                (status, _) => Ok(Reply::Rejected(status)),
            };
        }
        if src.len() != n {
            return Err(BAD);
        }
        let field = |i: usize| Ok(u32::from_le_bytes(array(&src[i..i + 4])?));
        let matched = match self {
            Self::Map { region, mapped } => {
                field(8)? == 0
                    && field(12)? == region.handle
                    && field(16)? == region.base
                    && field(20)? == region.size
                    && src[24] == u8::from(mapped)
            }
            Self::Query(Query::Version(core)) => field(8)? == core as u32,
            Self::Query(Query::Total) => field(8)? == 0,
            Self::Query(Query::Frequency(source)) => src[12] == source as u8,
            Self::Query(Query::Info(i) | Query::Timed(i) | Query::Transfer(i)) => {
                field(8)? == 0 && field(12)? == u32::from(i)
            }
            _ => false,
        };
        if !matched {
            return Err(Error::Mismatch);
        }
        if h.reply != 0 {
            return Ok(Reply::Rejected(h.reply));
        }
        let word = |i: usize| Ok(u64::from_le_bytes(array(&src[i..i + 8])?));
        Ok(match self {
            Self::Map { .. } => Reply::Ack,
            Self::Query(Query::Frequency(_)) => {
                Reply::Frequency(u32::from_le_bytes(array(&src[8..12])?))
            }
            Self::Query(Query::Version(_)) => Reply::Version {
                version: array(&src[12..76])?,
                link_time: array(&src[76..140])?,
            },
            Self::Query(Query::Total) => {
                let total = i32::from_le_bytes(array(&src[12..16])?);
                if !(0..=256).contains(&total) {
                    return Err(BAD);
                }
                Reply::Total(u16::try_from(total).map_err(|_| BAD)?)
            }
            Self::Query(Query::Info(_)) => Reply::Info {
                name: array(&src[16..23])?,
                format: match src[23] {
                    0 => Format::Timed,
                    1 => Format::Transfer,
                    _ => return Err(BAD),
                },
            },
            Self::Query(Query::Timed(_)) => Reply::Timed {
                count: word(16)?,
                time: word(24)?,
                enter: word(32)?,
                exit: word(40)?,
            },
            Self::Query(Query::Transfer(_)) => Reply::Transfer {
                count: word(16)?,
                failed: word(24)?,
                tx: word(32)?,
                rx: word(40)?,
            },
            Self::Transition(_) | Self::Select(_) => return Err(BAD),
        })
    }
}
fn array<const N: usize>(src: &[u8]) -> Result<[u8; N]> {
    src.try_into().map_err(|_| BAD)
}
