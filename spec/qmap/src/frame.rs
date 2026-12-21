//! Bounded MAP frame views and construction over caller-owned bytes.
use crate::{Checksum, Error, HEADER, Insertion, Result, Trailer, coal::Coalesced, short};
use hw::ByteSource;

/// Choose zero padding or align to up to 64 bytes. The payload length
/// excludes all framing headers and checksum metadata.
pub const fn padding(bytes: usize, alignment: u8) -> Result<u8> {
    if !alignment.is_power_of_two() || alignment > 64 {
        return Err(Error::Padding);
    }
    Ok((bytes as u8).wrapping_neg() & (alignment - 1))
}
/// Common header. `length` covers padding but excludes all metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Multiplexer identifier.
    pub mux: u8,
    /// Command or data.
    pub command: bool,
    /// Another v5 header follows.
    pub next: bool,
    /// Bytes to ignore at the end of the data area.
    pub padding: u8,
    /// Padded data bytes in network byte order on the wire.
    pub length: u16,
}
impl Header {
    /// Validate geometry and return the unpadded data length.
    pub const fn payload(self) -> Result<usize> {
        if self.length == 0 {
            return Err(Error::Length);
        }
        if self.padding >= 64 || self.padding as u16 >= self.length {
            return Err(Error::Padding);
        }
        if self.command && self.next {
            return Err(Error::Mode);
        }
        Ok((self.length - self.padding as u16) as usize)
    }
    /// Read the four-byte header.
    pub fn read(b: [u8; HEADER]) -> Result<Self> {
        let header = Self {
            mux: b[1],
            command: b[0] & 128 != 0,
            next: b[0] & 64 != 0,
            padding: b[0] & 63,
            length: short(&b, 2),
        };
        header.payload()?;
        Ok(header)
    }
    /// Build the four-byte header.
    pub fn bytes(self) -> Result<[u8; HEADER]> {
        self.payload()?;
        let [a, b] = self.length.to_be_bytes();
        Ok([
            self.padding | u8::from(self.command) << 7 | u8::from(self.next) << 6,
            self.mux,
            a,
            b,
        ])
    }
}
/// Optional wire fields. A command on v4 downlink has a checksum
/// trailer even though its response on uplink has no checksum header.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Metadata {
    /// Plain MAP or a command.
    #[default]
    None,
    /// Four-byte pre-v5 uplink checksum header.
    Insert(Insertion),
    /// Eight-byte v4 downlink trailer.
    Trailer(Trailer),
    /// Four-byte v5 checksum header.
    Check(Checksum),
    /// Coalesced v5 downlink.
    Coalesced(Coalesced),
}
impl Metadata {
    /// Bytes before the payload, including the base header.
    pub const fn prefix(self) -> usize {
        HEADER
            + match self {
                Self::None | Self::Trailer(_) => 0,
                Self::Insert(_) | Self::Check(_) => 4,
                Self::Coalesced(_) => Coalesced::BYTES,
            }
    }
    /// Bytes following the padded payload.
    pub const fn suffix(self) -> usize {
        if matches!(self, Self::Trailer(_)) {
            Trailer::BYTES
        } else {
            0
        }
    }
}
/// A validated outgoing frame description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Envelope {
    header: Header,
    metadata: Metadata,
}
impl Envelope {
    /// Check the full outgoing geometry without writing anything.
    pub fn new(
        mux: u8,
        command: bool,
        metadata: Metadata,
        payload: usize,
        padding: u8,
    ) -> Result<Self> {
        let length = u16::try_from(payload)
            .ok()
            .and_then(|n| n.checked_add(u16::from(padding)))
            .ok_or(Error::Length)?;
        let next = matches!(metadata, Metadata::Check(_) | Metadata::Coalesced(_));
        let header = Header {
            mux,
            command,
            next,
            padding,
            length,
        };
        header.payload()?;
        if let Metadata::Insert(v) = metadata {
            if command {
                return Err(Error::Mode);
            }
            if !v.valid(payload) {
                return Err(Error::Checksum);
            }
        }
        Ok(Self { header, metadata })
    }
    /// Base header, with the padding and metadata flags applied.
    pub const fn header(self) -> Header {
        self.header
    }
    /// Checksum or coalescing fields.
    pub const fn metadata(self) -> Metadata {
        self.metadata
    }
    /// Unpadded payload bytes.
    pub const fn payload(self) -> usize {
        self.header.length as usize - self.header.padding as usize
    }
    /// Total transmitted bytes, including headers, padding and trailer.
    pub const fn size(self) -> usize {
        self.metadata.prefix() + self.header.length as usize + self.metadata.suffix()
    }
    /// Write just the prefix for scatter-gather transmit.
    pub fn prefix(self, dst: &mut [u8]) -> Result<usize> {
        let n = self.metadata.prefix();
        let out = dst.get_mut(..n).ok_or(Error::Space)?;
        out[..HEADER].copy_from_slice(&self.header.bytes()?);
        let meta = &mut out[HEADER..];
        match self.metadata {
            Metadata::Insert(v) => meta.copy_from_slice(&v.bytes()?),
            Metadata::Check(v) => meta.copy_from_slice(&v.bytes()),
            Metadata::Coalesced(v) => meta.copy_from_slice(&v.bytes()),
            Metadata::None | Metadata::Trailer(_) => {}
        }
        Ok(n)
    }
    /// Write all padding and any checksum trailer.
    pub fn suffix(self, dst: &mut [u8]) -> Result<usize> {
        let pad = usize::from(self.header.padding);
        let n = pad + self.metadata.suffix();
        let out = dst.get_mut(..n).ok_or(Error::Space)?;
        out[..pad].fill(0);
        if let Metadata::Trailer(v) = self.metadata {
            out[pad..].copy_from_slice(&v.bytes());
        }
        Ok(n)
    }
    /// Fill the complete framing and borrow the exact data range for
    /// an in-place encoder. The caller initializes every payload byte.
    pub fn prepare(self, dst: &mut [u8]) -> Result<&mut [u8]> {
        let out = dst.get_mut(..self.size()).ok_or(Error::Space)?;
        let start = self.prefix(out)?;
        let end = start + self.payload();
        self.suffix(&mut out[end..])?;
        Ok(&mut out[start..end])
    }
    /// Encode one packet. No writes on length or capacity failure.
    pub fn write(self, source: &(impl ByteSource + ?Sized), dst: &mut [u8]) -> Result<usize> {
        if source.len() != self.payload() {
            return Err(Error::Length);
        }
        source.read_into(0, self.prepare(dst)?);
        Ok(self.size())
    }
}
/// Validated subrange of any byte source, including DMA.
#[derive(Debug)]
pub struct View<'a, S: ?Sized> {
    source: &'a S,
    offset: usize,
    bytes: usize,
}
impl<S: ?Sized> Copy for View<'_, S> {}
impl<S: ?Sized> Clone for View<'_, S> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<'a, S: ByteSource + ?Sized> View<'a, S> {
    /// View a complete stable source.
    pub fn new(source: &'a S) -> Self {
        Self {
            source,
            offset: 0,
            bytes: source.len(),
        }
    }
    /// Offset relative to the original source.
    pub const fn offset(self) -> usize {
        self.offset
    }
    /// Narrow a view without touching packet data.
    #[inline]
    pub fn slice(self, at: usize, n: usize) -> Result<Self> {
        if at > self.bytes || n > self.bytes - at {
            return Err(Error::Short);
        }
        Ok(Self {
            source: self.source,
            offset: self.offset + at,
            bytes: n,
        })
    }
    /// Copy a fixed field after validating the full range.
    #[inline]
    pub fn field<const N: usize>(self, at: usize) -> Result<[u8; N]> {
        Ok(self.slice(at, N)?.array_at(0))
    }
    /// Copy the complete view to caller storage.
    pub fn copy(self, dst: &mut [u8]) -> Result<usize> {
        let out = dst.get_mut(..self.bytes).ok_or(Error::Space)?;
        self.source.read_into(self.offset, out);
        Ok(self.bytes)
    }
}
impl<S: ByteSource + ?Sized> ByteSource for View<'_, S> {
    fn len(&self) -> usize {
        self.bytes
    }
    #[inline]
    fn read_into(&self, at: usize, out: &mut [u8]) {
        assert!(at <= self.bytes && out.len() <= self.bytes - at);
        self.source.read_into(self.offset + at, out);
    }
}
/// Negotiated direction and extension framing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Unextended MAP.
    Plain,
    /// v4 uplink data carries an additional checksum insertion header.
    UplinkV4,
    /// v4 downlink carries a checksum trailer, including on commands.
    DownlinkV4,
    /// v5. The next-header bit selects a checksum or coalescing header.
    V5,
}
/// Borrowed packet with checked boundaries.
#[derive(Debug)]
pub struct Frame<'a, S: ?Sized> {
    envelope: Envelope,
    wire: View<'a, S>,
}
impl<S: ?Sized> Copy for Frame<'_, S> {}
impl<S: ?Sized> Clone for Frame<'_, S> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<'a, S: ByteSource + ?Sized> Frame<'a, S> {
    /// Entire wire packet including any trailers.
    pub const fn wire(self) -> View<'a, S> {
        self.wire
    }
    /// Header and metadata.
    pub const fn envelope(self) -> Envelope {
        self.envelope
    }
    /// Base header.
    pub const fn header(self) -> Header {
        self.envelope.header
    }
    /// Checksum or coalescing fields.
    pub const fn metadata(self) -> Metadata {
        self.envelope.metadata
    }
    /// Data without headers, padding or trailer.
    pub const fn payload(self) -> View<'a, S> {
        View {
            source: self.wire.source,
            offset: self.wire.offset + self.envelope.metadata.prefix(),
            bytes: self.envelope.payload(),
        }
    }
}
impl Mode {
    fn geometry<S: ByteSource + ?Sized>(self, src: View<'_, S>) -> Result<(Header, usize)> {
        let h = Header::read(src.field(0)?)?;
        let extra = match (self, h.next) {
            (Self::V5, true) => match src.field::<1>(HEADER)?[0] {
                v if v == Checksum::TYPE << 1 => 4,
                v if v == Coalesced::TYPE << 1 => Coalesced::BYTES,
                _ => return Err(Error::Extension),
            },
            (_, true) => return Err(Error::Mode),
            (Self::DownlinkV4, false) => Trailer::BYTES,
            (Self::UplinkV4, false) if !h.command => 4,
            _ => 0,
        };
        Ok((h, HEADER + usize::from(h.length) + extra))
    }
    /// Determine the complete record size from its first four or five bytes.
    /// Additional metadata and payload are checked by [`Self::at`].
    pub fn size(self, src: &(impl ByteSource + ?Sized)) -> Result<usize> {
        self.geometry(View::new(src)).map(|(_, n)| n)
    }
    /// Read one record starting at the supplied byte offset.
    pub fn at<S: ByteSource + ?Sized>(self, source: &S, at: usize) -> Result<Frame<'_, S>> {
        let src = View::new(source);
        let input = src.slice(at, src.len().saturating_sub(at))?;
        let (h, n) = self.geometry(input)?;
        let wire = input.slice(0, n)?;
        let metadata = match self {
            Self::DownlinkV4 => Metadata::Trailer(Trailer::read(wire.field(n - Trailer::BYTES)?)),
            Self::UplinkV4 if !h.command => Metadata::Insert(Insertion::read(wire.field(HEADER)?)),
            Self::V5 if h.next => {
                if n - HEADER - usize::from(h.length) == Coalesced::BYTES {
                    Metadata::Coalesced(Coalesced::read(&wire.field(HEADER)?)?)
                } else {
                    Metadata::Check(Checksum::read(wire.field(HEADER)?)?)
                }
            }
            _ => Metadata::None,
        };
        let envelope = Envelope::new(h.mux, h.command, metadata, h.payload()?, h.padding)?;
        Ok(Frame { envelope, wire })
    }
    /// Parse exactly one packet with no trailing bytes.
    pub fn parse<S: ByteSource + ?Sized>(self, source: &S) -> Result<Frame<'_, S>> {
        let frame = self.at(source, 0)?;
        if frame.wire.len() != source.len() {
            return Err(Error::Length);
        }
        Ok(frame)
    }
    /// Iterate over an aggregate. Stops at the first malformed frame.
    pub fn frames<S: ByteSource + ?Sized>(self, source: &S) -> Frames<'_, S> {
        Frames {
            source,
            mode: self,
            at: 0,
            failed: false,
        }
    }
}
/// Aggregate parser. The offset stays at the failing record.
#[derive(Debug)]
pub struct Frames<'a, S: ?Sized> {
    source: &'a S,
    mode: Mode,
    at: usize,
    failed: bool,
}
impl<S: ?Sized> Frames<'_, S> {
    /// Bytes successfully consumed.
    pub const fn consumed(&self) -> usize {
        self.at
    }
}
impl<'a, S: ByteSource + ?Sized> Iterator for Frames<'a, S> {
    type Item = Result<Frame<'a, S>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.failed || self.at == self.source.len() {
            return None;
        }
        let item = self.mode.at(self.source, self.at);
        match item {
            Ok(v) => self.at += v.wire.len(),
            Err(_) => self.failed = true,
        }
        Some(item)
    }
}
impl<S: ByteSource + ?Sized> core::iter::FusedIterator for Frames<'_, S> {}
