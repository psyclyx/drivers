//! A snapshot of the wire header and all arguments. The payload stays
//! in caller memory. linux: qcomtee_prepare_msg and qcomtee_update_args.
use crate::{Error, Object, Operation, Result, Status};
use hw::ByteSource;

/// Largest count in one nibble.
pub const MAX_PER_KIND: usize = 15;
/// Four independent parameter classes.
pub const MAX_ARGS: usize = MAX_PER_KIND * 4;
/// Message direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Call into the trusted world.
    Direct,
    /// Call into a host object with a leading status word.
    Callback,
}
impl Kind {
    /// Bytes preceding the argument array.
    pub const fn header(self) -> usize {
        match self {
            Self::Direct => 12,
            Self::Callback => 16,
        }
    }
}
/// Argument classes in table order.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// Input buffer.
    Input,
    /// Output buffer.
    Output,
    /// Input object.
    Object,
    /// Output object.
    Returned,
}
/// Four packed counts, each at most 15.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts(u16);
impl Counts {
    /// Empty argument table.
    pub const EMPTY: Self = Self(0);
    /// Construct a validated argument count.
    pub const fn new(input: usize, output: usize, objects: usize, returned: usize) -> Result<Self> {
        if input | output | objects | returned > MAX_PER_KIND {
            return Err(Error::Count);
        }
        Ok(Self(
            (input | (output << 4) | (objects << 8) | (returned << 12)) as u16,
        ))
    }
    /// Construct directly from the four packed nibbles.
    pub const fn packed(raw: u16) -> Self {
        Self(raw)
    }
    /// Reject nonzero reserved bits.
    pub const fn parse(raw: u32) -> Result<Self> {
        if raw > u16::MAX as u32 {
            return Err(Error::Count);
        }
        Ok(Self(raw as u16))
    }
    /// Combined count field.
    pub const fn raw(self) -> u32 {
        self.0 as u32
    }
    /// Number of arguments in one class.
    pub const fn count(self, class: Class) -> usize {
        ((self.0 >> (4 * class as u8)) & 15) as usize
    }
    /// Number of buffer descriptors.
    pub const fn buffers(self) -> usize {
        self.count(Class::Input) + self.count(Class::Output)
    }
    /// Number of eight-byte argument slots.
    pub const fn total(self) -> usize {
        self.buffers() + self.count(Class::Object) + self.count(Class::Returned)
    }
    /// First absolute table index for a class.
    pub const fn first(self, class: Class) -> usize {
        match class {
            Class::Input => 0,
            Class::Output => self.count(Class::Input),
            Class::Object => self.buffers(),
            Class::Returned => self.buffers() + self.count(Class::Object),
        }
    }
    /// Convert a class-relative index into a checked absolute index.
    pub const fn index(self, class: Class, index: usize) -> Result<usize> {
        if index >= self.count(class) {
            Err(Error::Count)
        } else {
            Ok(self.first(class) + index)
        }
    }
    /// Aligned start of buffer data or asynchronous tail.
    pub const fn payload(self, kind: Kind) -> usize {
        kind.header().next_multiple_of(8) + self.total() * 8
    }
}
/// Common transport metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Invoked object.
    pub object: Object,
    /// Requested method.
    pub operation: Operation,
    /// Size of the argument table.
    pub counts: Counts,
}

impl Header {
    /// Check the invocation direction and reserved reference methods.
    pub fn validate(self, kind: Kind) -> Result<Self> {
        if self.object == Object::NULL || self.object.local() != (kind == Kind::Callback) {
            return Err(Error::Object);
        }
        if self.operation.reference() && self.counts != Counts::EMPTY {
            return Err(Error::Count);
        }
        Ok(self)
    }
    /// Read just the message header and verify the argument table fits.
    pub fn read(kind: Kind, bytes: &(impl ByteSource + ?Sized)) -> Result<Self> {
        if bytes.len() < kind.header() {
            return Err(Error::Length);
        }
        let at = kind.header() - 12;
        let op = bytes.u32_at(at + 4);
        let counts = Counts::parse(bytes.u32_at(at + 8))?;
        if bytes.len() < counts.payload(kind) {
            return Err(Error::Length);
        }
        Self {
            object: Object(bytes.u32_at(at)),
            operation: Operation(u16::try_from(op).map_err(|_| Error::Operation)?),
            counts,
        }
        .validate(kind)
    }
}
/// Four sets of arguments in declaration order. Buffer lengths include
/// any caller-requested capacity for output.
#[derive(Debug, Clone, Copy, Default)]
pub struct Arguments<'a> {
    /// Input buffer byte lengths.
    pub input: &'a [u32],
    /// Output buffer capacities.
    pub output: &'a [u32],
    /// Object references passed to the recipient.
    pub objects: &'a [Object],
    /// Number of returned objects.
    pub returned: usize,
}
impl Arguments<'_> {
    /// Validate all argument counts.
    pub const fn counts(&self) -> Result<Counts> {
        Counts::new(
            self.input.len(),
            self.output.len(),
            self.objects.len(),
            self.returned,
        )
    }
}
/// One relative payload extent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buffer {
    /// Start of data within the corresponding region.
    pub offset: u32,
    /// Requested capacity or returned length.
    pub size: u32,
}

impl Buffer {
    const fn word(self) -> u64 {
        self.offset as u64 | ((self.size as u64) << 32)
    }
    const fn field(raw: u64) -> Self {
        Self {
            offset: raw as u32,
            size: (raw >> 32) as u32,
        }
    }
    pub(crate) fn next(self) -> Result<u32> {
        self.offset
            .checked_add(self.size)
            .and_then(|n| n.checked_next_multiple_of(8))
            .ok_or(Error::Length)
    }
}
/// Fixed-capacity header and descriptor snapshot. Construction validates
/// all offsets. The message carries no native pointers.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    header: Header,
    kind: Kind,
    status: Status,
    args: [u64; MAX_ARGS],
    end: u32,
}
impl Message {
    fn new(header: Header, kind: Kind) -> Self {
        Self {
            header,
            kind,
            status: Status::OK,
            args: [0; MAX_ARGS],
            end: header.counts.payload(kind) as u32,
        }
    }
    /// Build a request. Buffer payloads lie in declaration order, with
    /// each offset rounded up to an eight-byte boundary.
    pub fn plan(
        kind: Kind,
        object: Object,
        operation: Operation,
        args: Arguments<'_>,
    ) -> Result<Self> {
        let counts = args.counts()?;
        let header = Header {
            object,
            operation,
            counts,
        }
        .validate(kind)?;
        let mut msg = Self::new(header, kind);
        for (i, &size) in args.input.iter().chain(args.output).enumerate() {
            let b = Buffer {
                offset: msg.end,
                size,
            };
            msg.end = b.next()?;
            msg.args[i] = b.word();
        }
        for (i, obj) in args.objects.iter().enumerate() {
            msg.args[counts.buffers() + i] = u64::from(obj.0);
        }
        Ok(msg)
    }
    /// Message type.
    pub const fn kind(&self) -> Kind {
        self.kind
    }
    /// Target and argument counts.
    pub const fn header(&self) -> Header {
        self.header
    }
    /// Callback result. Direct operations receive status through SCM.
    pub const fn status(&self) -> Status {
        self.status
    }
    /// Aligned end of the reserved payload space. In a callback buffer
    /// the first asynchronous message may start here.
    pub const fn used(&self) -> usize {
        self.end as usize
    }
    /// Get a validated buffer argument.
    pub fn buffer(&self, class: Class, index: usize) -> Result<Buffer> {
        if !matches!(class, Class::Input | Class::Output) {
            return Err(Error::Count);
        }
        Ok(Buffer::field(
            self.args[self.header.counts.index(class, index)?],
        ))
    }
    /// Get an object reference by input or output index.
    pub fn object(&self, class: Class, index: usize) -> Result<Object> {
        if !matches!(class, Class::Object | Class::Returned) {
            return Err(Error::Count);
        }
        Ok(Object(
            self.args[self.header.counts.index(class, index)?] as u32,
        ))
    }
    /// Read a request including the complete argument table. Requiring
    /// canonical offsets keeps its tail distinct from callback payloads.
    pub fn read(kind: Kind, bytes: &(impl ByteSource + ?Sized)) -> Result<Self> {
        let header = Header::read(kind, bytes)?;
        let mut msg = Self::new(header, kind);
        if kind == Kind::Callback {
            msg.status = Status(bytes.u32_at(0).cast_signed());
        }
        let counts = header.counts;
        for i in 0..counts.total() {
            let at = kind.header() + i * 8;
            if i < counts.buffers() {
                let b = Buffer::field(bytes.u64_at(at));
                if b.offset != msg.end {
                    return Err(Error::Offset);
                }
                msg.end = b.next()?;
                if msg.used() > bytes.len() {
                    return Err(Error::Length);
                }
                msg.args[i] = b.word();
            } else {
                let id = bytes.u32_at(at);
                if i >= counts.first(Class::Returned) && id != 0 {
                    return Err(Error::Object);
                }
                msg.args[i] = u64::from(id);
            }
        }
        Ok(msg)
    }
    /// Validate a reply against the private original before any payload
    /// access. Only output lengths and output references may change.
    pub fn read_reply(&self, bytes: &(impl ByteSource + ?Sized)) -> Result<Self> {
        if self.used() > bytes.len() || Header::read(self.kind, bytes)? != self.header {
            return Err(Error::Reply);
        }
        let counts = self.header.counts;
        let mut msg = self.clone();
        if self.kind == Kind::Callback {
            msg.status = Status(bytes.u32_at(0).cast_signed());
        }
        for i in 0..counts.total() {
            let at = self.kind.header() + i * 8;
            if i < counts.buffers() {
                let old = Buffer::field(self.args[i]);
                let new = Buffer::field(bytes.u64_at(at));
                if new.offset != old.offset
                    || new.size > old.size
                    || (i < counts.first(Class::Output) && new.size != old.size)
                {
                    return Err(Error::Reply);
                }
                msg.args[i] = new.word();
            } else {
                let raw = u64::from(bytes.u32_at(at));
                if i < counts.first(Class::Returned) && raw != self.args[i] {
                    return Err(Error::Reply);
                }
                msg.args[i] = raw;
            }
        }
        Ok(msg)
    }
    /// Prepare a successful response in place, preserving the reservation
    /// for every output. SCM carries status for direct requests.
    pub fn answer(&mut self, lengths: &[u32], objects: &[Object]) -> Result<()> {
        let counts = self.header.counts;
        if lengths.len() != counts.count(Class::Output)
            || objects.len() != counts.count(Class::Returned)
        {
            return Err(Error::Count);
        }
        for (i, &size) in lengths.iter().enumerate() {
            if size > self.buffer(Class::Output, i)?.size {
                return Err(Error::Length);
            }
        }
        self.status = Status::OK;
        for (i, &size) in lengths.iter().enumerate() {
            let index = counts.first(Class::Output) + i;
            let mut buffer = Buffer::field(self.args[index]);
            buffer.size = size;
            self.args[index] = buffer.word();
        }
        for (i, obj) in objects.iter().enumerate() {
            self.args[counts.first(Class::Returned) + i] = u64::from(obj.0);
        }
        Ok(())
    }
    /// Set a nonzero callback result with no output references.
    pub fn reject(&mut self, status: Status) -> Result<()> {
        if self.kind != Kind::Callback || status.success() {
            return Err(Error::Result);
        }
        self.status = status;
        self.args[self.header.counts.first(Class::Returned)..].fill(0);
        Ok(())
    }
    /// Little-endian header and argument words in wire order, including
    /// the direct message's four-byte alignment padding.
    pub fn words(&self) -> impl ExactSizeIterator<Item = u32> + '_ {
        let header = self.header;
        let delta = usize::from(self.kind == Kind::Callback);
        (0..header.counts.payload(self.kind) / 4).map(move |i| {
            if i < delta {
                return self.status.0.cast_unsigned();
            }
            match i - delta {
                0 => header.object.0,
                1 => u32::from(header.operation.0),
                2 => header.counts.raw(),
                n => {
                    let index = n - 3;
                    if index >= header.counts.total() * 2 {
                        0
                    } else {
                        (self.args[index / 2] >> (32 * (index % 2))) as u32
                    }
                }
            }
        })
    }
    /// Write only the header and descriptors after checking the entire
    /// message fits. The caller supplies payload data and clears padding.
    pub fn encode(&self, dst: &mut [u8]) -> Result<()> {
        if self.used() > dst.len() {
            return Err(Error::Length);
        }
        for (i, w) in self.words().enumerate() {
            dst[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        Ok(())
    }
}
