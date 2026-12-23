//! Firmware replies and notifications from `hfi_response_handler.c`.
use crate::{
    Address, Domain, Error, EventId, Flags, Flush, MessageId, Packet, Requirements, Result,
    Sequence, Status, property,
};
/// Optional worst-case bandwidth and complexity report.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Compression {
    /// Firmware validity flag.
    pub valid: bool,
    /// Worst compression ratio in firmware units.
    pub ratio: u32,
    /// Worst complexity number.
    pub complexity: u32,
}
/// Input completion including reconstruction statistics.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EmptyDone {
    /// Returned allocation addresses.
    pub address: Address,
    /// Input tag.
    pub tag: u32,
    /// Payload offset.
    pub offset: u32,
    /// Returned payload length.
    pub filled: u32,
    /// Buffer flags.
    pub flags: Flags,
    /// Reconstruction index.
    pub index: u32,
    /// UBWC compression-ratio bins.
    pub histogram: [u32; 7],
    /// Complexity estimate.
    pub complexity: u32,
}
/// Output completion. The caller must validate addresses and ranges against a live output lease.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FillDone {
    /// Inferred from completion layout.
    pub domain: Domain,
    /// Zero for the primary output.
    pub stream: u32,
    /// Decoder view field. AR50 also uses bit zero here to indicate extended statistics.
    pub view: u32,
    /// Presentation timestamp in microseconds.
    pub time: u64,
    /// Returned allocation addresses.
    pub address: Address,
    /// First valid byte.
    pub offset: u32,
    /// Primary allocation length.
    pub capacity: u32,
    /// Returned payload bytes.
    pub filled: u32,
    /// Buffer flags.
    pub flags: Flags,
    /// Source tags.
    pub input: [u32; 2],
    /// Output tag.
    pub tag: u32,
    /// Raw [`crate::Picture`] value.
    pub picture: u32,
    /// Raw frame width and height.
    pub size: [u32; 2],
    /// Raw frame left and top coordinates.
    pub origin: [u32; 2],
    /// Optional compression statistics.
    pub compression: Option<Compression>,
}
/// A property-list header and the raw words that follow it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Properties<'a> {
    /// Declared number of properties.
    pub count: u32,
    /// Property IDs interleaved with their type-specific data.
    pub words: &'a [u32],
}
/// One checked response. All payloads borrow the original packet or copy fixed-width data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message<'a> {
    /// Response or notification type.
    pub id: MessageId,
    /// Session for instance-specific messages.
    pub sid: Option<u32>,
    /// Raw firmware completion status, including error-event status.
    pub status: Status,
    /// Typed data.
    pub payload: Payload<'a>,
}

/// Content of an unsolicited notification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// Fault type and additional firmware detail. Status is in [`Message::status`].
    Error(EventId, u32),
    /// The elementary stream changed.
    Sequence(Sequence),
    /// A previously retained output can be recycled. Includes the output tag.
    Reference(Address, u32),
    /// Long-term reference use failed. Both event words are preserved.
    LtrUseFailed([u32; 2]),
    /// Property-change arguments and data.
    Property([u32; 2], &'a [u32]),
}

/// Typed message body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Payload<'a> {
    /// Acknowledgement with no additional fields.
    Ack,
    /// Ping or resource cookie.
    Cookie(u32),
    /// Configuration reply.
    Properties(Properties<'a>),
    /// Unsolicited event.
    Event(Event<'a>),
    /// Queues flushed.
    Flushed(Flush),
    /// Count of buffers withdrawn and raw address words.
    Released(u32, &'a [u32]),
    /// Input returned.
    Empty(EmptyDone),
    /// Output returned.
    Fill(FillDone),
    /// Diagnostic or coverage payload.
    Report(Report<'a>),
}
/// Firmware debug or coverage payload, with byte-exact size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report<'a> {
    /// Message type for diagnostics. Coverage has no type field.
    pub kind: Option<u32>,
    /// Firmware timestamp.
    pub time: u64,
    words: &'a [u32],
    len: usize,
}
impl Report<'_> {
    /// Data bytes in wire order including any terminal zero.
    pub fn bytes(&self) -> impl Iterator<Item = u8> + '_ {
        self.words
            .iter()
            .flat_map(|v| v.to_le_bytes())
            .take(self.len)
    }
}
#[inline]
const fn timestamp(hi: u32, lo: u32) -> u64 {
    ((hi as u64) << 32) | lo as u64
}
impl<'a> Properties<'a> {
    fn parse(count: u32, words: &'a [u32]) -> Result<Self> {
        if count as usize > words.len() {
            return Err(Error::Length);
        }
        Ok(Self { count, words })
    }
    /// Require exactly one property of the requested type.
    pub fn single(self, key: u32) -> Result<&'a [u32]> {
        if self.count != 1 || self.words.first() != Some(&key) {
            return Err(Error::Value);
        }
        Ok(&self.words[1..])
    }
    /// Buffer requirements from a session-property reply.
    pub fn requirements(self) -> Result<Requirements<'a>> {
        Requirements::parse(self.single(property::CONFIG_BUFFER_REQUIREMENTS)?)
    }
    /// Extract the 128-byte firmware image version in wire order.
    pub fn version(self) -> Result<[u8; 128]> {
        let data = self
            .single(property::SYS_IMAGE_VERSION)?
            .get(..32)
            .ok_or(Error::Length)?;
        let mut raw = [0; 128];
        for (dst, word) in raw.as_chunks_mut::<4>().0.iter_mut().zip(data) {
            dst.copy_from_slice(&word.to_le_bytes());
        }
        Ok(raw)
    }
}
impl FillDone {
    // Linux hfi_process_session_ftb_done distinguishes domains by size.
    // Each layout has either one reserved word or three UBWC statistics.
    fn parse(words: &[u32]) -> Result<Self> {
        let (mut result, stats, tail) = match words.len() {
            19 | 21 => (
                Self {
                    domain: Domain::Encoder,
                    stream: 0,
                    view: 0,
                    time: timestamp(words[3], words[4]),
                    address: Address {
                        data: words[16],
                        extra: words[17],
                    },
                    offset: words[10],
                    capacity: words[11],
                    filled: words[12],
                    flags: Flags(words[6]),
                    input: [words[13], 0],
                    tag: words[14],
                    picture: words[15],
                    size: [0, 0],
                    origin: [0, 0],
                    compression: None,
                },
                words[9],
                &words[18..],
            ),
            26 | 28 => (
                Self {
                    domain: Domain::Decoder,
                    stream: words[3],
                    view: words[4],
                    time: timestamp(words[6], words[7]),
                    address: Address {
                        data: words[23],
                        extra: words[24],
                    },
                    offset: words[14],
                    capacity: words[12],
                    filled: words[13],
                    flags: Flags(words[8]),
                    input: [words[19], words[20]],
                    tag: words[21],
                    picture: words[22],
                    size: [words[15], words[16]],
                    origin: [words[17], words[18]],
                    compression: None,
                },
                words[11],
                &words[25..],
            ),
            _ => return Err(Error::Length),
        };
        // hfi_process_session_ftb_done uses the decoder view field
        // for this indication. Also honor the dedicated stats flag.
        // Without a picture the view field may be stale.
        let extended = result.view == 1 && (result.filled != 0 || tail.len() == 3);
        if stats == 1 || result.domain == Domain::Decoder && extended {
            let &[valid, ratio, complexity] = tail else {
                return Err(Error::Length);
            };
            result.compression = Some(Compression {
                valid: valid != 0,
                ratio,
                complexity,
            });
        }
        Ok(result)
    }
}

impl<'a> Message<'a> {
    /// Decode one exact packet. A well-formed error response is an
    /// ordinary message with a nonzero [`Self::status`].
    #[inline]
    pub fn parse(words: &'a [u32]) -> Result<Self> {
        use MessageId as Id;
        let packet = Packet::parse(words)?;
        let id = Id::from_raw(packet.code()).ok_or(Error::Unknown)?;
        let mut sid = None;
        let mut status = Status::NONE;
        let payload = match (id, packet.data()) {
            (Id::Init, &[error, count, ref data @ ..]) => {
                status = Status(error);
                Payload::Properties(Properties::parse(count, data)?)
            }
            (Id::Open, &[session, error, count, ref data @ ..]) => {
                sid = Some(session);
                status = Status(error);
                Payload::Properties(Properties::parse(count, data)?)
            }
            (Id::Collapse, &[error]) => {
                status = Status(error);
                Payload::Ack
            }
            (Id::Idle, []) => Payload::Ack,
            (Id::Ping, &[cookie]) => Payload::Cookie(cookie),
            (Id::ReleaseCache, &[cookie, error]) => {
                status = Status(error);
                Payload::Cookie(cookie)
            }
            (Id::SystemGet, &[count, ref data @ ..]) if count != 0 => {
                Payload::Properties(Properties::parse(count, data)?)
            }
            (Id::Get, &[session, count, ref data @ ..]) if count != 0 => {
                sid = Some(session);
                Payload::Properties(Properties::parse(count, data)?)
            }
            (
                Id::Load
                | Id::Start
                | Id::Stop
                | Id::Suspend
                | Id::Resume
                | Id::Release
                | Id::End
                | Id::Abort,
                &[session, error],
            ) => {
                sid = Some(session);
                status = Status(error);
                Payload::Ack
            }
            (Id::Flush, &[session, error, queues]) => {
                sid = Some(session);
                status = Status(error);
                Payload::Flushed(Flush::from_raw(queues).ok_or(Error::Value)?)
            }
            (Id::Unregister, &[session, error, count, ref data @ ..]) => {
                if count == 0 || count as usize > data.len() {
                    return Err(Error::Length);
                }
                sid = Some(session);
                status = Status(error);
                Payload::Released(count, data)
            }
            (
                Id::Empty,
                &[
                    session,
                    error,
                    offset,
                    filled,
                    tag,
                    data,
                    extra,
                    flags,
                    index,
                    ref tail @ ..,
                ],
            ) if tail.len() >= 9 => {
                sid = Some(session);
                status = Status(error);
                let mut histogram = [0; 7];
                histogram.copy_from_slice(&tail[..7]);
                Payload::Empty(EmptyDone {
                    address: Address { data, extra },
                    tag,
                    offset,
                    filled,
                    flags: Flags(flags),
                    index,
                    histogram,
                    complexity: tail[7],
                })
            }
            (Id::Fill, _) => {
                let fill = FillDone::parse(words)?;
                sid = Some(words[2]);
                status = Status(words[5]);
                Payload::Fill(fill)
            }
            (Id::Event, &[session, event, x, y, ref data @ ..]) => {
                let event = EventId::from_raw(event).ok_or(Error::Unknown)?;
                if event != EventId::Fatal {
                    sid = Some(session);
                }
                Payload::Event(match event {
                    EventId::Fatal | EventId::Session => {
                        status = Status(x);
                        Event::Error(event, y)
                    }
                    EventId::Sequence => Event::Sequence(Sequence::parse(x, y, data)?),
                    EventId::Reference => {
                        let &[data, extra, tag, ..] = data else {
                            return Err(Error::Length);
                        };
                        Event::Reference(Address { data, extra }, tag)
                    }
                    EventId::LtrUseFailed => Event::LtrUseFailed([x, y]),
                    EventId::Property => Event::Property([x, y], data),
                })
            }
            (Id::Debug | Id::Coverage, body) => {
                let (kind, rest) = if id == Id::Debug {
                    let (&kind, rest) = body.split_first().ok_or(Error::Length)?;
                    (Some(kind), rest)
                } else {
                    (None, body)
                };
                let &[len, hi, lo, ref data @ ..] = rest else {
                    return Err(Error::Length);
                };
                let len = len as usize;
                if len > data.len() * 4 {
                    return Err(Error::Length);
                }
                Payload::Report(Report {
                    kind,
                    time: timestamp(hi, lo),
                    words: data,
                    len,
                })
            }
            _ => return Err(Error::Length),
        };
        Ok(Self {
            id,
            sid,
            status,
            payload,
        })
    }
}
