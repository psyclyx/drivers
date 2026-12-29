//! MAP control commands, flow-enable/disable and downlink markers.
use crate::{Envelope, Error, Frame, HEADER, Metadata, Result, View, put, short, word};
use hw::ByteSource;
/// Control header after the common MAP header.
pub const BYTES: usize = 8;
/// Disable the corresponding virtual interface.
pub const DISABLE: u8 = 1;
/// Enable the corresponding virtual interface.
pub const ENABLE: u8 = 2;
/// Beginning of a downlink packet burst.
pub const START: u8 = 7;
/// End of a downlink packet burst.
pub const END: u8 = 8;
/// Bytes the modem still holds for the uplink grant row. New with the X85
/// generation, on the data path and without a reply.
pub const PENDING_BYTES: u8 = 35;
/// Control command type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// New request or notification.
    Request = 0,
    /// Positive acknowledgement.
    Ack = 1,
    /// Unknown command.
    Unsupported = 2,
    /// Rejected command.
    Invalid = 3,
}
impl Kind {
    const fn decode(v: u8) -> Self {
        match v & 3 {
            0 => Self::Request,
            1 => Self::Ack,
            2 => Self::Unsupported,
            _ => Self::Invalid,
        }
    }
}
/// The command header keeps the downstream marker extension bits intact.
/// DFC transaction numbers use network order. Marker users can recover
/// the native little-endian transaction with [`u32::swap_bytes`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Numeric command.
    pub code: u8,
    /// Request or acknowledgement type.
    pub kind: Kind,
    /// Downlink marker format field in the reserved bits.
    pub version: u8,
    /// Marker endianness bit.
    pub e: bool,
    /// Source identifier, little-endian 15-bit field.
    pub source: u16,
    /// Extended marker flag.
    pub extended: bool,
    /// Opaque transaction, network-order bytes represented as a host integer.
    pub transaction: u32,
}
impl Header {
    /// A plain request without marker extensions.
    pub const fn request(code: u8, transaction: u32) -> Self {
        Self {
            code,
            transaction,
            kind: Kind::Request,
            source: 0,
            version: 0,
            e: false,
            extended: false,
        }
    }
    /// Decode the exact header fields.
    pub fn read(bytes: [u8; BYTES]) -> Self {
        let source = u16::from_le_bytes([bytes[2], bytes[3]]);
        Self {
            code: bytes[0],
            kind: Kind::decode(bytes[1]),
            version: (bytes[1] >> 2) & 31,
            e: bytes[1] & 128 != 0,
            source: source & 0x7fff,
            extended: source & 0x8000 != 0,
            transaction: word(&bytes, 4),
        }
    }
    /// Pack all fields.
    pub fn bytes(self) -> Result<[u8; BYTES]> {
        if self.version >= 32 || self.source >= 0x8000 {
            return Err(Error::Value);
        }
        let mut b = [0; BYTES];
        b[0] = self.code;
        b[1] = self.kind as u8 | self.version << 2 | u8::from(self.e) << 7;
        b[2..4].copy_from_slice(&(self.source | (u16::from(self.extended) << 15)).to_le_bytes());
        put(&mut b, 4, self.transaction);
        Ok(b)
    }
    /// Write the base and control headers of an unpadded command. Return
    /// exactly `length` bytes for the caller to initialize.
    pub fn prepare(self, mux: u8, length: usize, dst: &mut [u8]) -> Result<&mut [u8]> {
        let header = self.bytes()?;
        let total = length.checked_add(BYTES).ok_or(Error::Length)?;
        let body = Envelope::new(mux, true, Metadata::None, total, 0)?.prepare(dst)?;
        body[..BYTES].copy_from_slice(&header);
        Ok(&mut body[BYTES..])
    }
    /// Write a command including the common MAP header.
    pub fn write(self, mux: u8, body: &[u8], dst: &mut [u8]) -> Result<usize> {
        self.prepare(mux, body.len(), dst)?.copy_from_slice(body);
        Ok(HEADER + BYTES + body.len())
    }
}
/// A command and the packet that carried it.
#[derive(Debug)]
pub struct Command<'a, S: ?Sized> {
    frame: Frame<'a, S>,
    body: View<'a, S>,
    header: Header,
}
impl<S: ?Sized> Copy for Command<'_, S> {}
impl<S: ?Sized> Clone for Command<'_, S> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<'a, S: ByteSource + ?Sized> Command<'a, S> {
    /// Read a command, including unrecognized command numbers.
    pub fn parse(frame: Frame<'a, S>) -> Result<Self> {
        if !frame.header().command {
            return Err(Error::Command);
        }
        let header = Header::read(frame.payload().field(0)?);
        let body = frame
            .payload()
            .slice(BYTES, frame.payload().len() - BYTES)?;
        Ok(Self {
            frame,
            body,
            header,
        })
    }
    /// Parent MAP packet.
    pub const fn frame(self) -> Frame<'a, S> {
        self.frame
    }
    /// Receiving logical interface.
    pub const fn mux(self) -> u8 {
        self.frame.header().mux
    }
    /// Command number and transaction.
    pub const fn header(self) -> Header {
        self.header
    }
    /// Command-specific bytes after both headers.
    pub const fn data(self) -> View<'a, S> {
        self.body
    }
    /// Echo the original request as an acknowledgement, preserving every
    /// header bit except the low command type. Strip any v4 downlink trailer.
    pub fn reply(self, kind: Kind, dst: &mut [u8]) -> Result<usize> {
        if self.header.kind != Kind::Request || kind == Kind::Request {
            return Err(Error::Command);
        }
        let size = HEADER + usize::from(self.frame.header().length);
        self.frame.wire().slice(0, size)?.copy(dst)?;
        dst[HEADER + 1] = (dst[HEADER + 1] & !3) | kind as u8;
        Ok(size)
    }
}
/// Legacy interface flow control payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flow {
    /// Enable or disable this interface.
    pub enabled: bool,
    /// Low two IP family bits.
    pub family: u8,
    /// Flow-control sequence number.
    pub sequence: u16,
    /// QoS identifier.
    pub qos: u32,
}
impl Flow {
    /// Read the payload of a flow request or acknowledgement.
    pub fn parse<S: ByteSource + ?Sized>(command: Command<'_, S>) -> Result<Self> {
        let enabled = match command.header.code {
            ENABLE => true,
            DISABLE => false,
            _ => return Err(Error::Command),
        };
        let b = command.data().field::<8>(0)?;
        Ok(Self {
            enabled,
            family: b[0] & 3,
            sequence: short(&b, 2),
            qos: word(&b, 4),
        })
    }
    /// Encode a legacy flow control request, including both headers.
    pub fn write(self, mux: u8, transaction: u32, dst: &mut [u8]) -> Result<usize> {
        if self.family > 3 {
            return Err(Error::Value);
        }
        let mut body = [0; 8];
        body[0] = self.family;
        body[2..4].copy_from_slice(&self.sequence.to_be_bytes());
        put(&mut body, 4, self.qos);
        Header::request(if self.enabled { ENABLE } else { DISABLE }, transaction)
            .write(mux, &body, dst)
    }
}
/// Marker summary byte order. The downstream LE structure uses network
/// order for the per-flow records and the BE structure uses the reverse.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Order {
    /// Little-endian summary and sequence.
    Little,
    /// Big-endian summary and sequence.
    Big,
}
impl Order {
    fn get(self, bytes: [u8; 4]) -> u32 {
        match self {
            Self::Little => u32::from_le_bytes(bytes),
            Self::Big => u32::from_be_bytes(bytes),
        }
    }
    fn put(self, dst: &mut [u8], at: usize, value: u32) {
        let bytes = match self {
            Self::Little => value.to_le_bytes(),
            Self::Big => value.to_be_bytes(),
        };
        dst[at..at + 4].copy_from_slice(&bytes);
    }
    const fn reverse(self) -> Self {
        match self {
            Self::Little => Self::Big,
            Self::Big => Self::Little,
        }
    }
}
/// Flow-specific downlink accounting.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Traffic {
    /// Logical interface number.
    pub mux: u32,
    /// Flow identifier.
    pub flow: u32,
    /// Byte count.
    pub bytes: u32,
    /// Packet count.
    pub packets: u32,
}
/// Summary of a downlink burst.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Burst {
    /// Sequence number echoed by the end marker.
    pub sequence: u32,
    /// Total bytes in the burst.
    pub bytes: u32,
    /// Total packets in the burst.
    pub packets: u32,
    /// Number of reported flows, possibly with no per-flow records.
    pub flows: u32,
}
impl Burst {
    /// Encode a complete start marker. Pass no traffic entries for a
    /// summary-only marker, or exactly the reported number.
    pub fn write(
        self,
        mux: u8,
        header: Header,
        order: Order,
        entries: &[Traffic],
        dst: &mut [u8],
    ) -> Result<usize> {
        if header.code != START {
            return Err(Error::Command);
        }
        if !entries.is_empty() && entries.len() != self.flows as usize {
            return Err(Error::Length);
        }
        let n = entries
            .len()
            .checked_add(1)
            .and_then(|v| v.checked_mul(16))
            .ok_or(Error::Length)?;
        let body = header.prepare(mux, n, dst)?;
        for (i, value) in [self.sequence, self.bytes, self.packets, self.flows]
            .into_iter()
            .enumerate()
        {
            order.put(body, 4 * i, value);
        }
        for (row, t) in body[16..].as_chunks_mut::<16>().0.iter_mut().zip(entries) {
            for (i, value) in [t.mux, t.flow, t.bytes, t.packets].into_iter().enumerate() {
                order.reverse().put(row, 4 * i, value);
            }
        }
        Ok(HEADER + BYTES + n)
    }
}
/// Encode a complete end marker.
pub fn end(mux: u8, header: Header, order: Order, sequence: u32, dst: &mut [u8]) -> Result<usize> {
    if header.code != END {
        return Err(Error::Command);
    }
    order.put(header.prepare(mux, 4, dst)?, 0, sequence);
    Ok(HEADER + BYTES + 4)
}
/// Checked view of the optional per-flow records.
#[derive(Debug)]
pub struct TrafficList<'a, S: ?Sized> {
    rows: View<'a, S>,
    order: Order,
}
impl<S: ?Sized> Copy for TrafficList<'_, S> {}
impl<S: ?Sized> Clone for TrafficList<'_, S> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<S: ByteSource + ?Sized> TrafficList<'_, S> {
    /// Number of present records.
    pub fn len(&self) -> usize {
        self.rows.len() / 16
    }
    /// Summary-only or no reported flows.
    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }
    /// Decode one record.
    pub fn get(&self, i: usize) -> Option<Traffic> {
        if i >= self.len() {
            return None;
        }
        let get = |off| self.order.get(self.rows.array_at(i * 16 + off));
        Some(Traffic {
            mux: get(0),
            flow: get(4),
            bytes: get(8),
            packets: get(12),
        })
    }
}
/// Beginning or end of a downlink burst.
#[derive(Debug)]
pub enum Marker<'a, S: ?Sized> {
    /// Summary followed by optional flow records.
    Start(Burst, TrafficList<'a, S>),
    /// Sequence number of the burst that ended.
    End(u32),
}
impl<'a, S: ByteSource + ?Sized> Marker<'a, S> {
    /// Decode the payload in negotiated byte order.
    pub fn parse(command: Command<'a, S>, order: Order) -> Result<Self> {
        let data = command.data();
        match command.header.code {
            START => {
                let hdr = data.slice(0, 16)?;
                let get = |at| order.get(hdr.array_at(at));
                let burst = Burst {
                    sequence: get(0),
                    bytes: get(4),
                    packets: get(8),
                    flows: get(12),
                };
                let rows = data.slice(16, data.len() - 16)?;
                if !rows.is_empty()
                    && (!rows.len().is_multiple_of(16) || rows.len() / 16 != burst.flows as usize)
                {
                    return Err(Error::Length);
                }
                Ok(Self::Start(
                    burst,
                    TrafficList {
                        rows,
                        order: order.reverse(),
                    },
                ))
            }
            END => {
                let sequence = order.get(data.field(0)?);
                if data.len() != 4 {
                    return Err(Error::Length);
                }
                Ok(Self::End(sequence))
            }
            _ => Err(Error::Command),
        }
    }
}
/// Pending bytes report. linux: sm8850 rmnet_map.h rmnet_map_pb_ind_hdr.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pending {
    /// Sequence number of this report.
    pub sequence: u32,
    /// Sequence number of the burst it belongs to.
    pub burst: u32,
    /// Pending bytes of the row.
    pub row: u32,
    /// Pending bytes of the flow-control queue.
    pub flow: u32,
}
impl Pending {
    /// Decode the report. Longer bodies are accepted, as Linux does.
    pub fn parse<S: ByteSource + ?Sized>(command: Command<'_, S>, order: Order) -> Result<Self> {
        if command.header.code != PENDING_BYTES {
            return Err(Error::Command);
        }
        let body = command.data().slice(0, 16)?;
        let get = |at| order.get(body.array_at(at));
        Ok(Self {
            sequence: get(0),
            burst: get(4),
            row: get(8),
            flow: get(12),
        })
    }
    /// Encode a complete report.
    pub fn write(self, mux: u8, header: Header, order: Order, dst: &mut [u8]) -> Result<usize> {
        if header.code != PENDING_BYTES {
            return Err(Error::Command);
        }
        let body = header.prepare(mux, 16, dst)?;
        for (i, v) in [self.sequence, self.burst, self.row, self.flow]
            .into_iter()
            .enumerate()
        {
            order.put(body, 4 * i, v);
        }
        Ok(HEADER + BYTES + 16)
    }
}
