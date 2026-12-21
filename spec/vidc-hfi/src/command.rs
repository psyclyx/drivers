//! HFI host commands. Layout references in `hfi_packetization.c`.
//!
//! Reserved fields, the trailing rgData word and padding in system
//! properties are initialized explicitly.
use crate::{
    Action, Buffer, COMMAND_BYTES, Codec, Domain, Error, Flags, Flush, Opcode, Packet, Result,
    property,
};
/// One DMA buffer in the firmware address space.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Region {
    /// IOVA.
    pub addr: u32,
    /// Length in bytes.
    pub len: u32,
}
/// One input or output frame submitted to the codec.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Frame {
    /// Primary DMA allocation.
    pub data: Region,
    /// Optional metadata. Set both fields to zero for none.
    pub extra: Region,
    /// First payload byte inside the primary allocation.
    pub offset: u32,
    /// Valid bytes after the offset.
    pub filled: u32,
    /// Host cookie returned by firmware.
    pub tag: u32,
    /// Timestamp in microseconds.
    pub time: u64,
    /// Source flags.
    pub flags: Flags,
}
/// Registered buffer addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Address {
    /// Primary allocation.
    pub data: u32,
    /// Paired metadata for output buffers.
    pub extra: u32,
}
/// List of equally sized buffers of one kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Registration<'a> {
    /// Firmware buffer type.
    pub kind: Buffer,
    /// Size of each primary allocation.
    pub bytes: u32,
    /// Size of the optional output metadata allocation.
    pub extra_bytes: u32,
    /// One element per allocation.
    pub addresses: &'a [Address],
}
/// System-cache resource.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Cache {
    /// Subcache ID.
    pub id: u32,
    /// Capacity in KiB.
    pub size: u32,
}

impl Region {
    /// Non-empty addressable range with a non-null starting IOVA.
    #[inline]
    pub const fn valid(self) -> bool {
        self.addr != 0 && self.len != 0 && self.addr.checked_add(self.len - 1).is_some()
    }
    /// A disabled optional range has a zero address and length.
    #[inline]
    pub const fn absent(self) -> bool {
        self.addr == 0 && self.len == 0
    }
}
impl Frame {
    /// Check data and metadata ranges and payload length.
    #[inline]
    pub const fn valid(self) -> bool {
        self.data.valid()
            && (self.extra.absent() || self.extra.valid())
            && self.offset <= self.data.len
            && self.filled <= self.data.len - self.offset
    }
}
impl Registration<'_> {
    fn words(self) -> Result<usize> {
        let stride = if self.kind.output() { 2 } else { 1 };
        if self.addresses.is_empty() || (!self.kind.output() && self.extra_bytes != 0) {
            return Err(Error::Value);
        }
        let n = self
            .addresses
            .len()
            .checked_mul(stride)
            .ok_or(Error::Length)?;
        if n > COMMAND_BYTES as usize / 4 - 8 {
            return Err(Error::Length);
        }
        for a in self.addresses {
            let data = Region {
                addr: a.data,
                len: self.bytes,
            };
            let extra = Region {
                addr: a.extra,
                len: self.extra_bytes,
            };
            if !data.valid() || (!extra.valid() && !extra.absent()) {
                return Err(Error::Value);
            }
        }
        Ok(n)
    }
    fn write(self, dst: &mut [u32], sid: u32, response: Option<bool>) -> Result<usize> {
        let n = self.words()?;
        let (op, argument) = if let Some(ack) = response {
            (Opcode::Unregister, u32::from(ack))
        } else {
            (Opcode::Register, self.bytes)
        };
        let mut body = begin(
            dst,
            op as u32,
            &[
                sid,
                self.kind as u32,
                self.bytes,
                self.extra_bytes,
                argument,
                self.addresses.len() as u32,
            ],
            n,
        )?;
        for a in self.addresses {
            body[0] = a.data;
            if self.kind.output() {
                body[1] = a.extra;
                body = &mut body[2..];
            } else {
                body = &mut body[1..];
            }
        }
        Ok(8 + n)
    }
}

/// Command body with one or more borrowed arguments.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command<'a> {
    /// Initialize OX.
    Init,
    /// Request preparation for power collapse.
    Collapse,
    /// Ask firmware to echo a cookie.
    Ping(u32),
    /// Set one system property.
    SystemSet {
        /// Property ID from [`crate::property`].
        key: u32,
        /// Property-specific words.
        value: &'a [u32],
    },
    /// Read a system property.
    SystemGet(u32),
    /// Register a system-cache resource.
    RegisterCache {
        /// Host resource cookie.
        handle: u32,
        /// One to four subcaches.
        entries: &'a [Cache],
    },
    /// Release a system-cache cookie.
    ReleaseCache(u32),
    /// Open a codec session.
    Open {
        /// Session ID.
        sid: u32,
        /// Codec direction.
        domain: Domain,
        /// Bitstream codec.
        codec: Codec,
    },
    /// Change session state.
    Session {
        /// Session ID.
        sid: u32,
        /// Lifecycle action.
        action: Action,
    },
    /// Set one session property.
    Set {
        /// Session ID.
        sid: u32,
        /// Property ID from [`crate::property`].
        key: u32,
        /// Property-specific words.
        value: &'a [u32],
    },
    /// Read a session property.
    Get {
        /// Session ID.
        sid: u32,
        /// Property ID from [`crate::property`].
        key: u32,
    },
    /// Flush buffers.
    Flush {
        /// Session ID.
        sid: u32,
        /// Queues to drain.
        queues: Flush,
    },
    /// Make memory available to a session.
    Register {
        /// Session ID.
        sid: u32,
        /// Buffer set.
        registration: Registration<'a>,
    },
    /// Withdraw previously registered memory.
    Unregister {
        /// Session ID.
        sid: u32,
        /// Buffer set.
        registration: Registration<'a>,
        /// Request a release completion.
        response: bool,
    },
    /// Queue an input buffer.
    Empty {
        /// Session ID.
        sid: u32,
        /// Codec direction.
        domain: Domain,
        /// Frame descriptor.
        frame: Frame,
    },
    /// Queue a destination buffer.
    Fill {
        /// Session ID.
        sid: u32,
        /// Use the secondary output.
        secondary: bool,
        /// Frame descriptor.
        frame: Frame,
    },
}

#[inline]
fn begin<'a>(dst: &'a mut [u32], code: u32, fields: &[u32], more: usize) -> Result<&'a mut [u32]> {
    let count = fields.len() + 2;
    if count > COMMAND_BYTES as usize / 4 || more > COMMAND_BYTES as usize / 4 - count {
        return Err(Error::Length);
    }
    let n = count + more;
    let dst = dst.get_mut(..n).ok_or(Error::Space)?;
    dst[0] = 4 * n as u32;
    dst[1] = code;
    dst[2..count].copy_from_slice(fields);
    Ok(&mut dst[count..])
}
#[inline]
fn fixed(dst: &mut [u32], op: Opcode, fields: &[u32]) -> Result<usize> {
    begin(dst, op as u32, fields, 0)?;
    Ok(fields.len() + 2)
}
impl Command<'_> {
    /// Encode a complete command. On failure the destination is unchanged.
    #[inline]
    pub fn write(self, dst: &mut [u32]) -> Result<Packet<'_>> {
        let n = match self {
            Self::Init => fixed(dst, Opcode::Init, &[1])?,
            Self::Collapse => fixed(dst, Opcode::Collapse, &[])?,
            Self::Ping(cookie) => fixed(dst, Opcode::Ping, &[cookie])?,
            Self::SystemSet { key, value } => {
                // These Linux HFI system-property packets include one reserved
                // word beyond their payload. Coverage has no such word.
                let pad = usize::from(matches!(
                    key,
                    property::SYS_CODEC_POWER_PLANE_CTRL
                        | property::SYS_DEBUG_CONFIG
                        | property::SYS_UBWC_CONFIG
                ));
                let body = begin(dst, Opcode::SystemSet as u32, &[1, key], value.len() + pad)?;
                body[..value.len()].copy_from_slice(value);
                body[value.len()..].fill(0);
                4 + body.len()
            }
            Self::SystemGet(key) => fixed(dst, Opcode::SystemGet, &[1, key])?,
            Self::RegisterCache { handle, entries } => {
                if !(1..=4).contains(&entries.len()) || entries.iter().any(|e| e.size == 0) {
                    return Err(Error::Value);
                }
                let body = begin(
                    dst,
                    Opcode::RegisterCache as u32,
                    &[handle, 2, entries.len() as u32],
                    entries.len() * 2,
                )?;
                for (dst, e) in body.as_chunks_mut::<2>().0.iter_mut().zip(entries) {
                    dst.copy_from_slice(&[e.id, e.size]);
                }
                5 + body.len()
            }
            Self::ReleaseCache(handle) => fixed(dst, Opcode::ReleaseCache, &[2, handle])?,
            Self::Open { sid, domain, codec } => {
                fixed(dst, Opcode::Open, &[sid, domain as u32, codec as u32])?
            }
            Self::Session { sid, action } => {
                begin(dst, action as u32, &[sid], 0)?;
                3
            }
            Self::Set { sid, key, value } => {
                begin(dst, Opcode::Set as u32, &[sid, 1, key], value.len())?.copy_from_slice(value);
                5 + value.len()
            }
            Self::Get { sid, key } => fixed(dst, Opcode::Get, &[sid, 1, key])?,
            Self::Flush { sid, queues } => fixed(dst, Opcode::Flush, &[sid, queues as u32])?,
            Self::Register { sid, registration } => registration.write(dst, sid, None)?,
            Self::Unregister {
                sid,
                registration,
                response,
            } => registration.write(dst, sid, Some(response))?,
            Self::Empty {
                sid,
                domain,
                frame: f,
            } => {
                if !f.valid() {
                    return Err(Error::Value);
                }
                let (hi, lo) = ((f.time >> 32) as u32, f.time as u32);
                match domain {
                    Domain::Decoder if f.extra.absent() => fixed(
                        dst,
                        Opcode::Empty,
                        &[
                            sid,
                            hi,
                            lo,
                            f.flags.0,
                            0xff,
                            0xff,
                            f.offset,
                            f.data.len,
                            f.filled,
                            f.tag,
                            f.data.addr,
                            0,
                            0,
                        ],
                    )?,
                    Domain::Encoder => fixed(
                        dst,
                        Opcode::Empty,
                        &[
                            sid,
                            0,
                            hi,
                            lo,
                            f.flags.0,
                            0xff,
                            0xff,
                            f.data.len,
                            f.filled,
                            f.offset,
                            f.tag,
                            f.data.addr,
                            f.extra.addr,
                            f.extra.len,
                        ],
                    )?,
                    _ => return Err(Error::Value),
                }
            }
            Self::Fill {
                sid,
                secondary,
                frame: f,
            } => {
                if !f.valid() {
                    return Err(Error::Value);
                }
                fixed(
                    dst,
                    Opcode::Fill,
                    &[
                        sid,
                        u32::from(secondary),
                        f.offset,
                        f.data.len,
                        f.filled,
                        f.tag,
                        f.data.addr,
                        f.extra.addr,
                        f.extra.len,
                    ],
                )?
            }
        };
        Ok(Packet(&dst[..n]))
    }
}
