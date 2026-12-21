//! Link headers, padding and scatter-friendly transmission plans.
//!
//! linux: `modem_io_device.c` exynos_build_fr_config, exynos_build_header,
//! sipc5_build_config and sipc5_build_header, plus
//! `include/exynos_ipc.h` modify_next_frame.
mod assembler;
mod plan;
pub use assembler::Assembler;
pub use plan::{Plan, Sequence};

use crate::{Error, Protocol, Result};
use hw::ByteSource;

/// Space for the largest header of either protocol.
pub const MAX_HEADER: usize = 12;
/// SIT fragment size limit including the header in Linux ipc_write.
pub const SIT_FRAME: u16 = 2048;
const SIT_SYNC: u16 = 0xabcd;
const SIPC5_SYNC: u8 = 0xf8;
const PAD: u8 = 4;
const EXTENDED: u8 = 2;
const MULTI: u8 = 3;
const START: u16 = 1 << 15;
const LAST: u16 = 1 << 14;

/// Padding granularity, selected independently for each direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Alignment {
    /// Packed frames.
    None = 1,
    /// Four-byte words.
    Word = 4,
    /// Eight-byte words.
    Dword = 8,
}
impl Alignment {
    /// Number of bytes following the body.
    pub const fn padding(self, len: usize) -> usize {
        len.wrapping_neg() & (self as usize - 1)
    }
}
/// Link settings. SIT implies an alignment independently of the
/// header. In SIPC5 the padding bit selects this alignment or packed
/// layout. A receiver configured with `None` rejects a padded SIPC5 frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Link format.
    pub protocol: Protocol,
    /// Padding on transmit and the receive alignment when enabled.
    pub alignment: Alignment,
}
impl Layout {
    /// Standard Exynos receive layout.
    pub const SIT: Self = Self {
        protocol: Protocol::Sit,
        alignment: Alignment::Dword,
    };
    /// SIPC5 with eight-byte padding on transmit. Unpadded frames
    /// are also accepted on receive.
    pub const SIPC5: Self = Self {
        protocol: Protocol::Sipc5,
        alignment: Alignment::Dword,
    };
    /// Minimum bytes needed to determine header size.
    pub const fn prefix(self) -> usize {
        match self.protocol {
            Protocol::Sit => 12,
            Protocol::Sipc5 => 4,
        }
    }
}
/// Per-frame wire controls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Control {
    /// SIT frame with a common and per-channel sequence.
    Sit {
        /// Common frame counter.
        sequence: u16,
        /// Per-channel counter.
        local: u8,
        /// Flags, packet number and remaining count.
        config: u16,
    },
    /// SIPC5 16-bit size.
    Short,
    /// SIPC5 32-bit size.
    Extended,
    /// SIPC5 multi-frame control byte.
    Multi {
        /// Seven-bit transfer identity.
        id: u8,
        /// More pieces follow.
        more: bool,
    },
}
impl Control {
    /// Number of header bytes.
    pub const fn size(self) -> usize {
        match self {
            Self::Sit { .. } => 12,
            Self::Short => 4,
            Self::Extended => 6,
            Self::Multi { .. } => 5,
        }
    }
    /// Fragment key, absent for a standalone message.
    pub const fn id(self) -> Option<u8> {
        match self {
            Self::Sit { config, .. } if config & (START | LAST) != (START | LAST) => {
                Some(((config >> 8) & 0x3f) as u8)
            }
            Self::Multi { id, .. } => Some(id),
            _ => None,
        }
    }
    /// Whether another fragment follows.
    pub const fn more(self) -> bool {
        match self {
            Self::Sit { config, .. } => config & LAST == 0,
            Self::Multi { more, .. } => more,
            _ => false,
        }
    }
    /// Number of SIT fragments after this one.
    pub const fn remaining(self) -> Option<u8> {
        match self {
            Self::Sit { config, .. } => Some(config as u8),
            _ => None,
        }
    }
}

/// A checked fixed header. [`Self::parse`] requires only the header
/// bytes, so the caller can use the lengths to check a circular queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    channel: u8,
    control: Control,
    align: Alignment,
    len: usize,
}
impl Header {
    /// Inspect the channel.
    pub const fn channel(self) -> u8 {
        self.channel
    }
    /// Link controls.
    pub const fn control(self) -> Control {
        self.control
    }
    /// Effective padding settings.
    pub const fn layout(self) -> Layout {
        Layout {
            protocol: if matches!(self.control, Control::Sit { .. }) {
                Protocol::Sit
            } else {
                Protocol::Sipc5
            },
            alignment: self.align,
        }
    }
    /// Header bytes alone.
    pub const fn size(self) -> usize {
        self.control.size()
    }
    /// Declared frame length including the header.
    pub const fn frame_len(self) -> usize {
        self.len
    }
    /// Payload length without trailing padding.
    pub const fn payload_len(self) -> usize {
        self.len - self.size()
    }
    /// Number of trailing bytes consumed from the queue.
    pub const fn padding(self) -> usize {
        self.align.padding(self.len)
    }
    /// Space consumed on the link.
    pub const fn wire_len(self) -> usize {
        self.len + self.padding()
    }

    /// Validate the frame shape and wire field widths.
    pub fn new(
        channel: u8,
        control: Control,
        alignment: Alignment,
        payload: usize,
    ) -> Result<Self> {
        let len = payload.checked_add(control.size()).ok_or(Error::Length)?;
        Self::checked(channel, control, alignment, len)
    }
    fn checked(channel: u8, control: Control, align: Alignment, len: usize) -> Result<Self> {
        if channel == 0 || channel == 255 {
            return Err(Error::Channel);
        }
        let max = if control == Control::Extended {
            u32::MAX as usize
        } else {
            u16::MAX as usize
        };
        if len < control.size() || len > max || len.checked_add(align.padding(len)).is_none() {
            return Err(Error::Length);
        }
        match control {
            Control::Multi { id, .. } if id >= 128 => return Err(Error::Field),
            Control::Sit { config, .. } if (config as u8 == 0) != (config & LAST != 0) => {
                return Err(Error::Fragment);
            }
            _ => (),
        }
        Ok(Self {
            channel,
            control,
            align,
            len,
        })
    }
    /// Read only the supplied header prefix through [`ByteSource`].
    /// The payload can be discontiguous or still in shared memory.
    pub fn parse<B: ByteSource + ?Sized>(layout: Layout, src: &B) -> Result<Self> {
        if src.len() < layout.prefix() {
            return Err(Error::Short);
        }
        match layout.protocol {
            Protocol::Sit => {
                if src.u16_at(0) != SIT_SYNC {
                    return Err(Error::Sync);
                }
                let control = Control::Sit {
                    sequence: src.u16_at(2),
                    local: src.u8_at(9),
                    config: src.u16_at(4),
                };
                Self::checked(
                    src.u8_at(8),
                    control,
                    layout.alignment,
                    src.u16_at(6) as usize,
                )
            }
            Protocol::Sipc5 => {
                let cfg = src.u8_at(0);
                if cfg & SIPC5_SYNC != SIPC5_SYNC {
                    return Err(Error::Sync);
                }
                let align = if cfg & PAD == 0 {
                    Alignment::None
                } else if layout.alignment == Alignment::None {
                    return Err(Error::Field);
                } else {
                    layout.alignment
                };
                let (control, len) = match cfg & MULTI {
                    0 => (Control::Short, src.u16_at(2) as usize),
                    EXTENDED if src.len() >= 6 => (Control::Extended, src.u32_at(2) as usize),
                    MULTI if src.len() >= 5 => {
                        let value = src.u8_at(4);
                        (
                            Control::Multi {
                                id: value & 0x7f,
                                more: value & 0x80 != 0,
                            },
                            src.u16_at(2) as usize,
                        )
                    }
                    EXTENDED | MULTI => return Err(Error::Short),
                    _ => return Err(Error::Field),
                };
                Self::checked(src.u8_at(1), control, align, len)
            }
        }
    }
    /// Emit just the link header. The two reserved SIT bytes are zero.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        let dst = dst.get_mut(..self.size()).ok_or(Error::Short)?;
        if let Control::Sit {
            sequence,
            local,
            config,
        } = self.control
        {
            dst[..2].copy_from_slice(&SIT_SYNC.to_le_bytes());
            dst[2..4].copy_from_slice(&sequence.to_le_bytes());
            dst[4..6].copy_from_slice(&config.to_le_bytes());
            dst[6..8].copy_from_slice(&(self.len as u16).to_le_bytes());
            dst[8] = self.channel;
            dst[9] = local;
            dst[10..12].fill(0);
        } else {
            dst[0] = SIPC5_SYNC
                | if self.align == Alignment::None {
                    0
                } else {
                    PAD
                };
            dst[1] = self.channel;
            if self.control == Control::Extended {
                dst[0] |= EXTENDED;
                dst[2..6].copy_from_slice(&(self.len as u32).to_le_bytes());
            } else {
                dst[2..4].copy_from_slice(&(self.len as u16).to_le_bytes());
                if let Control::Multi { id, more } = self.control {
                    dst[0] |= MULTI;
                    dst[4] = id | (u8::from(more) << 7);
                }
            }
        }
        Ok(self.size())
    }
    /// Attach an exact-length body to this header.
    pub fn frame(self, body: &[u8]) -> Result<Frame<'_>> {
        if body.len() != self.payload_len() {
            return Err(Error::Length);
        }
        Ok(Frame { header: self, body })
    }
}
/// One borrowed complete frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame<'a> {
    header: Header,
    body: &'a [u8],
}
impl<'a> Frame<'a> {
    /// Split a single complete frame off the beginning of `src`.
    pub fn prefix(layout: Layout, src: &'a [u8]) -> Result<(Self, &'a [u8])> {
        let header = Header::parse(layout, src)?;
        let (bytes, tail) = src
            .split_at_checked(header.wire_len())
            .ok_or(Error::Short)?;
        Ok((
            Self {
                header,
                body: &bytes[header.size()..header.frame_len()],
            },
            tail,
        ))
    }
    /// Require one complete frame and no trailing bytes.
    pub fn parse(layout: Layout, src: &'a [u8]) -> Result<Self> {
        let (frame, rest) = Self::prefix(layout, src)?;
        if !rest.is_empty() {
            return Err(Error::Length);
        }
        Ok(frame)
    }
    /// Its validated header.
    pub const fn header(self) -> Header {
        self.header
    }
    /// Its body, excluding all link headers and padding.
    pub const fn body(self) -> &'a [u8] {
        self.body
    }
    /// Emit the complete frame, clearing any padding.
    pub fn write(self, dst: &mut [u8]) -> Result<usize> {
        let h = self.header;
        let dst = dst.get_mut(..h.wire_len()).ok_or(Error::Short)?;
        h.write(dst)?;
        dst[h.size()..h.frame_len()].copy_from_slice(self.body);
        dst[h.frame_len()..].fill(0);
        Ok(dst.len())
    }
}
