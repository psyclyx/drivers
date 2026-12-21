//! CSI-2 frame generation, packet sequence checks and payload views.
//!
//! Use one [Tracker] per stream. Feed every packet on the link to each
//! tracker, or use [Frame::inspect] over a contiguous trace for one
//! stream. The tracker's virtual channel determines which FS, FE, LS and
//! LE markers apply. Only the selected long data type contributes rows.
//! Other data types on the same channel may carry embedded metadata.
//! All selected rows must have one common nonzero byte count.

pub(crate) mod multiplex;
use crate::{
    DataType, Lanes, PacketId,
    wire::{self, Checksum, Header, Packet, Repair},
};
pub use multiplex::{Encoder, Multiplex};

/// Frame framing, count or integrity failure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Malformed packet or a checksum mismatch in strict mode.
    Wire(wire::Error),
    /// A short data type cannot supply image rows.
    DataType,
    /// Unsupported shape, destination length or arithmetic overflow.
    Length,
    /// Multiple streams disagree about the physical lane group.
    Lanes,
    /// A duplicate filter or multiple line marker sources share a channel.
    Ambiguous,
    /// A second frame started before the current frame ended.
    Nested,
    /// Image or end marker arrived outside an active frame.
    MissingStart,
    /// No complete frame in the supplied byte span.
    Incomplete,
    /// A frame ended without any selected rows.
    Empty,
    /// Frame numbers at start and end disagreed.
    FrameNumber,
    /// Improperly paired or mismatched optional line markers.
    LineNumber,
    /// A selected packet changed the previous line length.
    WordCount,
}

impl From<wire::Error> for Error {
    fn from(e: wire::Error) -> Self {
        Self::Wire(e)
    }
}

/// Geometry for encoding a primary image. The serialized size includes
/// frame markers, any line markers, checksums and C-PHY filler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Ordered physical data lanes.
    pub lanes: Lanes,
    /// Channel and long packet data type.
    pub id: PacketId,
    /// One long packet per row.
    pub rows: u16,
    /// Bytes per packet payload.
    pub word_count: u16,
    /// Emit LS and LE around each row, numbered from one.
    pub markers: bool,
}
impl Layout {
    /// Total payload bytes.
    #[must_use]
    pub const fn payload_bytes(self) -> usize {
        self.rows as usize * self.word_count as usize
    }

    /// Validate shape, channel, type and the complete wire size.
    pub fn encoded_bytes(self) -> Result<usize, Error> {
        if self.id.dt().short() {
            return Err(Error::DataType);
        }
        Header::new(self.id, self.word_count).validate(self.lanes)?;
        if self.rows == 0 || self.word_count == 0 {
            return Err(Error::Length);
        }
        let pair = self.lanes.header_bytes() * 2;
        let line =
            self.lanes.packet_bytes(Some(self.word_count)) + if self.markers { pair } else { 0 };
        line.checked_mul(usize::from(self.rows))
            .and_then(|v| v.checked_add(pair))
            .ok_or(Error::Length)
    }

    fn marker(self, dt: DataType, number: u16, out: &mut [u8]) -> Result<usize, Error> {
        Ok(Header::new(self.id.with_type(dt), number).write(self.lanes, out)?)
    }
    fn row(self, number: u16, data: &[u8], dst: &mut [u8]) -> Result<usize, Error> {
        let mut cursor = 0;
        if self.markers {
            cursor += self.marker(DataType::LS, number, dst)?;
        }
        cursor += Packet::write(self.lanes, self.id, data, &mut dst[cursor..])?;
        if self.markers {
            cursor += self.marker(DataType::LE, number, &mut dst[cursor..])?;
        }
        Ok(cursor)
    }
    /// Serialize a whole primary image. The size checks precede the
    /// first write. The return value excludes unused destination space.
    pub fn write(self, number: u16, payload: &[u8], dst: &mut [u8]) -> Result<usize, Error> {
        Multiplex::new([self])?.write(number, [payload], dst)
    }
}

/// Packet and checksum counters on the selected virtual channel.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Packets including FS and FE and any sideband data.
    pub packets: u32,
    /// Corrected D-PHY headers.
    pub repaired: u32,
    /// Total number of discarded C-PHY copies.
    pub discarded: u32,
    /// Long packets whose checksum did not match.
    pub damaged: u32,
    /// First bad checksum on this channel, if any.
    pub first_bad: Option<Checksum>,
}
impl Stats {
    fn observe(&mut self, p: Packet<'_>) {
        self.packets = self.packets.saturating_add(1);
        match p.repair {
            Repair::None => (),
            Repair::Dphy { .. } => self.repaired = self.repaired.saturating_add(1),
            Repair::Cphy { discarded } => {
                self.discarded = self.discarded.saturating_add(discarded.count_ones());
            }
        }
        if let Some(sum) = p.checksum
            && !sum.valid()
        {
            self.damaged = self.damaged.saturating_add(1);
            self.first_bad.get_or_insert(sum);
        }
    }
}

/// Finite result for a completed uniform image, including checksums.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// Primary image filter.
    pub id: PacketId,
    /// FS and FE sequence value.
    pub number: u16,
    /// Long packets of the selected type.
    pub rows: u16,
    /// Payload bytes in each of these packets.
    pub word_count: u16,
    /// Header correction and checksum report.
    pub stats: Stats,
    /// Received and computed CRC of the first selected row.
    pub first: Checksum,
}
impl Report {
    /// Number of bytes after stripping markers, sideband packets,
    /// headers, footers and filler.
    #[must_use]
    pub const fn payload_bytes(self) -> usize {
        self.rows as usize * self.word_count as usize
    }
    /// Interpret a user-defined packet as packed raw data with a
    /// caller-confirmed precision. Other data types cannot be remapped.
    #[must_use]
    pub const fn user_width(self, depth: crate::Raw) -> Option<u32> {
        if self.id.dt().is_user() {
            depth.pixels(self.word_count)
        } else {
            None
        }
    }
    /// Width for an uncompressed raw image in complete pixel groups.
    #[must_use]
    pub const fn width(self) -> Option<u32> {
        match self.id.dt().raw() {
            Some(raw) => raw.pixels(self.word_count),
            None => None,
        }
    }
}

/// Progress of one selected stream. Line numbers here are zero-based
/// row indexes, independent of optional LS and LE values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// Another stream, line marker, embedded data or generic packet.
    Other,
    /// The selected virtual channel has started.
    Start(u16),
    /// Complete line in packed wire order.
    Row {
        /// Number of preceding selected packets in the frame.
        index: u16,
        /// Payload, including damaged data in diagnostic mode.
        data: &'a [u8],
    },
    /// The frame ended and its report is complete.
    End(Report),
}

#[derive(Default)]
struct Open {
    number: u16,
    line: Option<u16>,
    count: u16,
    size: u16,
    first: Option<Checksum>,
    stats: Stats,
}
/// Per-image sequence decoder. A structural error aborts the current
/// frame. CRC errors accumulate in the report and leave rows available.
pub struct Tracker {
    id: PacketId,
    open: Option<Open>,
}
impl Tracker {
    /// Select a virtual channel and one primary data type.
    pub const fn new(id: PacketId) -> Result<Self, Error> {
        if id.dt().short() {
            return Err(Error::DataType);
        }
        Ok(Self { id, open: None })
    }
    /// Abort an incomplete frame, for example after a receiver reset.
    pub fn reset(&mut self) {
        self.open = None;
    }
    /// Sequence value of an open frame.
    #[must_use]
    pub const fn active(&self) -> Option<u16> {
        match &self.open {
            Some(open) => Some(open.number),
            None => None,
        }
    }
    /// Consume one decoded packet. On any structural error the next
    /// selected frame must restart with FS.
    pub fn push<'a>(&mut self, p: Packet<'a>) -> Result<Event<'a>, Error> {
        let result = self.consume(p);
        if result.is_err() {
            self.reset();
        }
        result
    }
    fn consume<'a>(&mut self, p: Packet<'a>) -> Result<Event<'a>, Error> {
        let Header { id, value } = p.header;
        if id.vc() != self.id.vc() {
            return Ok(Event::Other);
        }
        let dt = id.dt();
        if dt == DataType::FS {
            if self.open.is_some() {
                return Err(Error::Nested);
            }
            let mut opened = Open {
                number: value,
                ..Open::default()
            };
            opened.stats.observe(p);
            self.open = Some(opened);
            return Ok(Event::Start(value));
        }
        let Some(state) = &mut self.open else {
            return if id == self.id || matches!(dt, DataType::FE | DataType::LS | DataType::LE) {
                Err(Error::MissingStart)
            } else {
                Ok(Event::Other)
            };
        };
        state.stats.observe(p);
        match dt {
            DataType::FE => {
                if state.number != value {
                    return Err(Error::FrameNumber);
                }
                if state.line.is_some() {
                    return Err(Error::LineNumber);
                }
                let report = Report {
                    id: self.id,
                    number: value,
                    rows: state.count,
                    word_count: state.size,
                    stats: state.stats,
                    first: state.first.ok_or(Error::Empty)?,
                };
                self.reset();
                return Ok(Event::End(report));
            }
            DataType::LS => {
                if state.line.replace(value).is_some() {
                    return Err(Error::LineNumber);
                }
            }
            DataType::LE => {
                if state.line.take() != Some(value) {
                    return Err(Error::LineNumber);
                }
            }
            _ if id == self.id => {
                if value == 0 || usize::from(value) != p.payload.len() {
                    return Err(Error::Length);
                }
                if state.size != 0 && state.size != value {
                    return Err(Error::WordCount);
                }
                state.first.get_or_insert(p.checksum.ok_or(Error::Length)?);
                state.size = value;
                let index = state.count;
                state.count = index.checked_add(1).ok_or(Error::Length)?;
                return Ok(Event::Row {
                    index,
                    data: p.payload,
                });
            }
            _ => (),
        }
        Ok(Event::Other)
    }
}

/// Borrowed view of one complete selected frame in a multiplexed byte trace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    lanes: Lanes,
    span: &'a [u8],
    report: Report,
}
impl<'a> Frame<'a> {
    /// Return a complete frame and the bytes after its FE marker.
    /// Preserve rows whose CRC check failed for hardware diagnostics.
    pub fn inspect(lanes: Lanes, id: PacketId, bytes: &'a [u8]) -> Result<(Self, &'a [u8]), Error> {
        Header::new(id, 0).validate(lanes)?;
        let mut tracker = Tracker::new(id)?;
        let mut rest = bytes;
        let mut offset = 0;
        while !rest.is_empty() {
            let (packet, next) = Packet::inspect(lanes, rest)?;
            match tracker.push(packet)? {
                Event::Start(_) => offset = bytes.len() - rest.len(),
                Event::End(report) => {
                    let span = &bytes[offset..bytes.len() - next.len()];
                    return Ok((
                        Self {
                            lanes,
                            span,
                            report,
                        },
                        next,
                    ));
                }
                _ => (),
            }
            rest = next;
        }
        Err(Error::Incomplete)
    }
    /// Read a complete selected frame with strict checksum validation.
    pub fn read(lanes: Lanes, id: PacketId, bytes: &'a [u8]) -> Result<(Self, &'a [u8]), Error> {
        let pair = Self::inspect(lanes, id, bytes)?;
        if let Some(sum) = pair.0.report.stats.first_bad {
            return Err(wire::Error::Payload(sum).into());
        }
        Ok(pair)
    }
    /// Complete stream shape and integrity results.
    #[must_use]
    pub const fn report(self) -> Report {
        self.report
    }
    /// View only the primary image payloads, in order.
    #[must_use]
    pub const fn rows(self) -> Rows<'a> {
        Rows {
            lanes: self.lanes,
            rest: self.span,
            id: self.report.id,
        }
    }
    /// Copy the primary image into a linear destination.
    pub fn copy(self, dst: &mut [u8]) -> Result<usize, Error> {
        let n = self.report.payload_bytes();
        let out = dst.get_mut(..n).ok_or(Error::Length)?;
        for (line, row) in out
            .chunks_exact_mut(usize::from(self.report.word_count))
            .zip(self.rows())
        {
            line.copy_from_slice(row);
        }
        Ok(n)
    }
}
/// Iterator over previously validated packet spans.
pub struct Rows<'a> {
    lanes: Lanes,
    id: PacketId,
    rest: &'a [u8],
}
impl<'a> Iterator for Rows<'a> {
    type Item = &'a [u8];
    fn next(&mut self) -> Option<Self::Item> {
        while !self.rest.is_empty() {
            // No second payload CRC pass is needed on this immutable view.
            let (head, _) = Header::read(self.lanes, self.rest).ok()?;
            let (data, next) = self.rest.split_at_checked(head.packet_bytes(self.lanes))?;
            self.rest = next;
            if head.id == self.id {
                let start = self.lanes.header_bytes();
                return data.get(start..start + usize::from(head.value));
            }
        }
        None
    }
}
