//! Outer USF datagrams, request correlation, batches and fragmentation.
//! One independently rooted FlatBuffer per transport packet. Each
//! envelope and payload is another byte vector with its own root offset.
use crate::{
    Compact, Error, Fault, Result,
    error::{ENVELOPE, REQUEST, SEQUENCE, STORAGE, decode, encode},
};
use flatbuffers::{Builder, Field, Offset, Table, Tables};

/// Maximum unfragmented packet in the AoC USF service.
pub const MTU: usize = 1012;
/// Server manager. All other handles come from the peer.
pub const MANAGER: u32 = 1;
/// USF status for unknown servers.
pub const NOT_FOUND: u32 = 7;
/// USF status for unsupported operations.
pub const UNSUPPORTED: u32 = 8;
/// Transport event identifying a shared FIFO head change.
pub const FIFO_HEAD: u32 = 6;
const REQUEST_TYPE: u32 = 1;
const RESPONSE_TYPE: u32 = 2;
const FRAGMENT: u32 = 3;
const BATCH: u32 = 4;
const EVENT: u32 = 5;
const COMPACT: u32 = 9;

/// Fields echoed by a response.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Key {
    /// Server message number.
    pub opcode: u32,
    /// Nonzero request ID.
    pub request: u32,
}

/// Request envelope.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Call<'a> {
    /// Correlation key.
    pub key: Key,
    /// Destination server handle.
    pub server: u32,
    /// Nested server request, when present.
    pub payload: Option<&'a [u8]>,
}

/// Response envelope.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply<'a> {
    /// Echoed request key.
    pub key: Key,
    /// Zero for success.
    pub status: u32,
    /// Nested response bytes, when present.
    pub payload: Option<&'a [u8]>,
}

/// Transport event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event<'a> {
    /// Event number.
    pub kind: u32,
    /// Associated payload, when present.
    pub payload: Option<&'a [u8]>,
}

/// One contiguous fragment of a larger USF message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fragment<'a> {
    /// Length of the full unfragmented message.
    pub total: u32,
    /// Position within the original message.
    pub offset: u32,
    /// Nonempty fragment.
    pub bytes: &'a [u8],
}

/// Complete outer packet after checking the immediate fields.
#[derive(Clone, Copy, Debug)]
pub enum Frame<'a> {
    /// Inbound server request.
    Request(Call<'a>),
    /// Correlate both fields of the key.
    Response(Reply<'a>),
    /// In-order piece of a larger packet.
    Fragment(Fragment<'a>),
    /// Tables whose field zero is a byte vector with another frame.
    Batch(Tables<'a>),
    /// Transport notification.
    Event(Event<'a>),
    /// Packed sample matrix.
    Compact(Compact<'a>),
    /// Firmware-specific message number and raw data.
    Other(u32, &'a [u8]),
}
impl<'a> Frame<'a> {
    /// Parse a datagram or reassembled frame without recursively visiting batches.
    pub fn parse(src: &'a [u8]) -> Result<Self> {
        let root = Table::root(src).map_err(decode)?;
        let tag = root.scalar(0, 0u32).map_err(decode)?;
        let data = root.required_bytes(1).map_err(decode)?;
        let nested = || Table::root(data).map_err(decode);
        match tag {
            REQUEST_TYPE | RESPONSE_TYPE => {
                let t = nested()?;
                let key = Key {
                    opcode: t.scalar(0, 0).map_err(decode)?,
                    request: t.scalar(1, 0).map_err(decode)?,
                };
                let route = t.scalar(2, 0).map_err(decode)?;
                let payload = t.bytes(3).map_err(decode)?;
                if key.request == 0 || key.opcode == 0 || tag == REQUEST_TYPE && route == 0 {
                    return Err(ENVELOPE);
                }
                Ok(if tag == REQUEST_TYPE {
                    Self::Request(Call {
                        key,
                        server: route,
                        payload,
                    })
                } else {
                    Self::Response(Reply {
                        key,
                        status: route,
                        payload,
                    })
                })
            }
            FRAGMENT => {
                let t = nested()?;
                if t.scalar(0, 0u32).map_err(decode)? != 1 {
                    return Err(SEQUENCE);
                }
                let f = Fragment {
                    total: t.scalar(1, 0).map_err(decode)?,
                    offset: t.scalar(2, 0).map_err(decode)?,
                    bytes: t.required_bytes(3).map_err(decode)?,
                };
                f.end().ok_or(SEQUENCE)?;
                Ok(Self::Fragment(f))
            }
            BATCH => Ok(Self::Batch(
                nested()?.tables(0).map_err(decode)?.ok_or(ENVELOPE)?,
            )),
            EVENT => {
                let t = nested()?;
                Ok(Self::Event(Event {
                    kind: t.scalar(0, 0).map_err(decode)?,
                    payload: t.bytes(1).map_err(decode)?,
                }))
            }
            COMPACT => Compact::parse(data).map(Self::Compact),
            _ => Ok(Self::Other(tag, data)),
        }
    }
}

/// Write an outer message whose body is a raw byte vector.
pub fn raw(dst: &mut [u8], tag: u32, data: &[u8]) -> Result<usize> {
    let mut b = Builder::new(dst);
    let bytes = b.bytes(data).map_err(encode)?;
    finish(b, tag, bytes)
}
fn finish(mut b: Builder<'_>, tag: u32, data: Offset) -> Result<usize> {
    let root = b.table(&[Field::U32(tag), data.into()]).map_err(encode)?;
    b.finish_into(root).map_err(encode)
}
fn wrapped(
    dst: &mut [u8],
    tag: u32,
    build: impl FnOnce(&mut Builder<'_>) -> flatbuffers::Result<Offset>,
) -> Result<usize> {
    let mut b = Builder::new(dst);
    let data = b.nested(build).map_err(encode)?;
    finish(b, tag, data)
}
fn envelope(
    dst: &mut [u8],
    tag: u32,
    key: Key,
    route: u32,
    build: impl FnOnce(&mut Builder<'_>) -> flatbuffers::Result<Option<Offset>>,
) -> Result<usize> {
    if key.request == 0 || key.opcode == 0 || tag == REQUEST_TYPE && route == 0 {
        return Err(REQUEST);
    }
    wrapped(dst, tag, |b| {
        let data = build(b)?;
        b.table(&[
            Field::U32(key.opcode),
            Field::U32(key.request),
            Field::U32(route).when(route != 0),
            data.into(),
        ])
    })
}
pub(crate) fn request(
    dst: &mut [u8],
    key: Key,
    server: u32,
    build: impl FnOnce(&mut Builder<'_>) -> flatbuffers::Result<Option<Offset>>,
) -> Result<usize> {
    envelope(dst, REQUEST_TYPE, key, server, build)
}
impl Call<'_> {
    /// Encode a complete request into the prefix of the supplied storage.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        request(dst, self.key, self.server, |b| {
            self.payload.map(|p| b.bytes(p)).transpose()
        })
    }
}
impl Reply<'_> {
    /// Encode a complete reply, omitting the success status.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        envelope(dst, RESPONSE_TYPE, self.key, self.status, |b| {
            self.payload.map(|p| b.bytes(p)).transpose()
        })
    }
}
impl Event<'_> {
    /// Encode a transport notification.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        wrapped(dst, EVENT, |b| {
            let data = self.payload.map(|p| b.bytes(p)).transpose()?;
            b.table(&[Field::U32(self.kind), data.into()])
        })
    }
}
impl<'a> Fragment<'a> {
    fn end(self) -> Option<usize> {
        let end = self.bytes.len().checked_add(self.offset as usize)?;
        (!self.bytes.is_empty() && end <= self.total as usize).then_some(end)
    }
    /// Largest payload that fits this builder's two local vtables,
    /// length prefixes, root offsets and eight-byte root alignment.
    pub const fn capacity(mtu: usize) -> usize {
        (mtu & !7).saturating_sub(68)
    }
    /// Split the next range of a complete encoded message.
    pub fn next(message: &'a [u8], offset: usize, mtu: usize) -> Result<Self> {
        let start = message.get(offset..).ok_or(REQUEST)?;
        let n = start.len().min(Self::capacity(mtu));
        if n == 0 {
            return Err(REQUEST);
        }
        Ok(Self {
            total: u32::try_from(message.len()).map_err(|_| REQUEST)?,
            offset: offset as u32,
            bytes: &start[..n],
        })
    }
    /// Write a single fragment, including the outer header.
    pub fn encode(self, dst: &mut [u8]) -> Result<usize> {
        self.end().ok_or(REQUEST)?;
        wrapped(dst, FRAGMENT, |b| {
            let data = b.bytes(self.bytes)?;
            b.table(&[
                Field::U32(1),
                Field::U32(self.total),
                Field::U32(self.offset),
                data.into(),
            ])
        })
    }
}

/// One ordered inbound fragment stream. A new fragment at offset zero
/// discards any incomplete predecessor.
pub struct Assembly<'a> {
    dst: &'a mut [u8],
    used: usize,
    total: usize,
}
impl<'a> Assembly<'a> {
    /// Reserve storage for the largest expected complete message.
    pub fn new(dst: &'a mut [u8]) -> Self {
        Self {
            dst,
            used: 0,
            total: 0,
        }
    }
    /// Number of bytes accumulated in an incomplete packet.
    pub const fn buffered(&self) -> usize {
        self.used
    }
    /// Abandon an incomplete packet after a transport loss or reset.
    pub fn clear(&mut self) {
        self.used = 0;
        self.total = 0;
    }
    pub(crate) fn discard(&mut self) {
        self.clear();
        self.dst.fill(0);
    }
    /// Append exactly the next range. An invalid sequence or oversize
    /// message resets the assembly and requires a new first fragment.
    pub fn append(&mut self, fragment: Fragment<'_>) -> Result<Option<&[u8]>> {
        let used = self.used;
        let total = self.total;
        self.clear();
        let end = fragment.end().ok_or(SEQUENCE)?;
        let offset = fragment.offset as usize;
        if offset != 0 && (offset != used || total != fragment.total as usize) {
            return Err(SEQUENCE);
        }
        if fragment.total as usize > self.dst.len() {
            return Err(Error::Device(Fault::Length(fragment.total as usize)));
        }
        self.dst[offset..end].copy_from_slice(fragment.bytes);
        if end == fragment.total as usize {
            return Ok(Some(&self.dst[..end]));
        }
        self.total = fragment.total as usize;
        self.used = end;
        Ok(None)
    }
}
/// Encode an outer batch of complete frames in order. Offset storage
/// comes from the output slice, without an extra array on the stack.
pub fn batch(dst: &mut [u8], messages: &[&[u8]]) -> Result<usize> {
    if messages.is_empty() {
        return Err(STORAGE);
    }
    wrapped(dst, BATCH, |b| {
        let data = b.tables(messages, |entry, m| {
            let raw = entry.bytes(m)?;
            entry.table(&[raw.into()])
        })?;
        b.table(&[data.into()])
    })
}
/// Wrap a compact report, validating its extent first.
pub fn compact(dst: &mut [u8], data: &[u8]) -> Result<usize> {
    Compact::parse(data)?;
    raw(dst, COMPACT, data)
}
