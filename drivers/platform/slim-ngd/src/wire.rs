//! Word-aligned NGD messages, exclusive of the hardware checksum.
//!
//! linux: drivers/slimbus/slim-msm-ngd.c ngd_xfer_msg, ngd_allocbw,
//! ngd_get_laddr and ngd_slim_rx. See qcom-ngd-ctrl.c
//! qcom_slim_ngd_enable_stream for the DMAengine protocol numbering.
use crate::{Fault, Invalid, Result};
use slimbus::{Access, Command, Elemental, Flow, Framer, Logical, Transport, wire::MANAGER};

/// Maximum remaining length, encoded in five bits.
pub const MAX: usize = 31;
/// Size of one word-padded frame.
pub const PADDED: usize = 32;
/// Number of channels in one define operation.
pub const DEFINE_MAX: usize = MAX - 8;
/// Number of channels in one management operation.
pub const MANAGE_MAX: usize = MAX - 5;

/// Core message type.
pub const CORE: u8 = 0;
/// Destination-referred user message.
pub const DEST_USER: u8 = 2;
/// Source-referred user message.
pub const SOURCE_USER: u8 = 6;
/// Satellite startup solicitation and repeat-write request.
pub const CAPABILITY: u8 = 0;
/// Satellite capability report.
pub const REPORT: u8 = 1;
/// Protocol signature, version and capabilities.
pub const MAGIC: [u8; 4] = [0xd9, 0xc5, 1, 1];
/// Logical address query.
pub const QUERY: u8 = 0x0d;
/// Logical address reply.
pub const ADDRESS: u8 = 0x0e;
/// Define channels.
pub const DEFINE: u8 = 0x20;
/// Define and activate.
pub const DEFINE_ACTIVATE: u8 = 0x21;
/// Group control.
pub const CONTROL: u8 = 0x23;
/// Commit pending changes.
pub const RECONFIGURE: u8 = 0x24;
/// Generic manager response.
pub const ACK: u8 = 0x25;
/// Successful manager response bit.
pub const SUCCESS: u8 = 0x20;
/// Request message bandwidth.
pub const RESERVE: u8 = 0x28;
/// Associate a source.
pub const SOURCE: u8 = 0x2c;
/// Associate a sink.
pub const SINK: u8 = 0x2d;
/// Disconnect a port.
pub const DISCONNECT: u8 = 0x2e;

/// Manager definition format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dialect {
    /// Android slim-msm. Packed data format, protocol numbers 0,2,3.
    Sps,
    /// Mainline qcom-ngd-ctrl. Protocol numbers 0,1,2. The channel
    /// content flag is set only for isochronous transport.
    Linux,
}

/// One complete message. Padding is normalized to zero and never
/// interpreted as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame([u8; PADDED]);
impl Frame {
    /// Assemble a logical or broadcast frame. Validate the entire header
    /// and payload before publication.
    pub fn new(kind: u8, code: u8, destination: Option<u8>, payload: &[u8]) -> Result<Self> {
        let header = if destination.is_some() { 3 } else { 2 };
        if kind >= 8 || code >= 128 || payload.len() > MAX - header {
            return Err(Invalid::Message.into());
        }
        let mut bytes = [0; PADDED];
        bytes[0] = ((header + payload.len()) as u8) | (kind << 5);
        bytes[1] = code;
        if let Some(la) = destination {
            bytes[2] = la;
        } else {
            bytes[1] |= 0x80;
        }
        bytes[header..header + payload.len()].copy_from_slice(payload);
        Ok(Self(bytes))
    }
    /// Parse the first frame from an unpadded or word-padded buffer.
    pub fn parse(raw: &[u8]) -> Result<Self> {
        let &[first, second, ..] = raw else {
            return Err(Fault::Frame.into());
        };
        let n = usize::from(first & 31);
        if n < 2 + usize::from(second & 0x80 == 0) || raw.len() < n {
            return Err(Fault::Frame.into());
        }
        let mut frame = Self([0; PADDED]);
        frame.0[..n].copy_from_slice(&raw[..n]);
        Ok(frame)
    }
    /// Number of bytes including the header.
    #[must_use]
    pub const fn bytes(&self) -> usize {
        (self.0[0] & 31) as usize
    }
    /// Raw message type.
    #[must_use]
    pub const fn kind(&self) -> u8 {
        self.0[0] >> 5
    }
    /// Seven-bit message code.
    #[must_use]
    pub const fn code(&self) -> u8 {
        self.0[1] & 0x7f
    }
    /// Logical address, absent on broadcasts.
    #[must_use]
    pub const fn destination(&self) -> Option<u8> {
        if self.0[1] & 0x80 == 0 {
            Some(self.0[2])
        } else {
            None
        }
    }
    /// Full message excluding padding.
    #[must_use]
    pub fn raw(&self) -> &[u8] {
        &self.0[..self.bytes()]
    }
    /// Full message including padding for queue and PIO submission.
    #[must_use]
    pub fn padded(&self) -> &[u8] {
        &self.0[..self.bytes().next_multiple_of(4)]
    }
    /// Bytes after the logical address or broadcast header.
    #[must_use]
    pub fn payload(&self) -> &[u8] {
        &self.raw()[if self.destination().is_some() { 3 } else { 2 }..]
    }
    /// Master capability request.
    #[must_use]
    pub const fn capability(&self) -> bool {
        self.kind() == SOURCE_USER && self.code() == CAPABILITY
    }
    /// Host satellite report.
    pub fn report() -> Result<Self> {
        Self::new(SOURCE_USER, REPORT, Some(MANAGER), &MAGIC)
    }
    /// Logical address lookup.
    pub fn query(address: Elemental, tid: u8) -> Result<Self> {
        if address.0 == [0; 6] {
            return Err(Invalid::Message.into());
        }
        let mut q = [tid; 7];
        q[1..].copy_from_slice(&address.0);
        Self::new(DEST_USER, QUERY, Some(MANAGER), &q)
    }
    /// Encode a core element access. Writes omit the transaction ID.
    pub fn element(device: Logical, access: &Access<'_>, tid: u8) -> Result<Self> {
        let mut payload = [0; 19];
        let start = usize::from(access.operation().reply().is_some());
        payload[0] = tid;
        payload[start..start + 2].copy_from_slice(&access.element().code().to_le_bytes());
        let end = start + 2 + access.data().len();
        payload[start + 2..end].copy_from_slice(access.data());
        Self::new(
            CORE,
            access.operation() as u8,
            Some(device.get()),
            &payload[..end],
        )
    }
    /// Repeated change-value message to a vendor FIFO.
    pub fn repeat(device: Logical, offset: u16, data: &[u8]) -> Result<Self> {
        let element = slimbus::Element::new(offset, data.len()).map_err(|_| Invalid::Message)?;
        let mut payload = [0; 18];
        payload[..2].copy_from_slice(&element.code().to_le_bytes());
        payload[2..2 + data.len()].copy_from_slice(data);
        Self::new(DEST_USER, 0, Some(device.get()), &payload[..2 + data.len()])
    }
    /// Encode a single manager operation. Larger groups can be staged in
    /// chunks before reconfiguration. Packed owners must have unique low
    /// five bits in the active manager's reservation table.
    pub fn control(dialect: Dialect, framer: Framer, c: Command<'_>, tid: u8) -> Result<Self> {
        c.validate(framer).map_err(|_| Invalid::Message)?;
        let mut data = [0; MAX - 3];
        let (code, n) = match c {
            Command::Connect { port, channel } => {
                data[..4].copy_from_slice(&[port.device.get(), port.number, channel, tid]);
                (
                    if port.flow == Flow::Source {
                        SOURCE
                    } else {
                        SINK
                    },
                    4,
                )
            }
            Command::Disconnect { port } => {
                data[..3].copy_from_slice(&[port.device.get(), port.number, tid]);
                (DISCONNECT, 3)
            }
            Command::Define {
                owner,
                channels,
                schedule,
                activate,
            } => {
                if channels.len() > DEFINE_MAX {
                    return Err(Invalid::Message.into());
                }
                let fmt = schedule.format();
                let sps = dialect == Dialect::Sps;
                data[0] = if sps {
                    owner.get() & 31 | (fmt.data as u8) << 5
                } else {
                    owner.get()
                };
                data[1] = (fmt.bits / 4)
                    | u8::from(schedule.coefficient() == 3) << 5
                    | (fmt.aux as u8) << 6;
                let protocol = match schedule.transport() {
                    Transport::Iso => 0,
                    Transport::Pushed => 1 + u8::from(sps),
                    Transport::Pulled => 2 + u8::from(sps),
                };
                data[2] = schedule.exponent() << 4 | protocol;
                data[3] = schedule.presence() | u8::from(sps || protocol == 0) << 7;
                data[4] = tid;
                let n = channels.len() + 5;
                data[5..n].copy_from_slice(channels);
                (if activate { DEFINE_ACTIVATE } else { DEFINE }, n)
            }
            Command::Manage {
                owner,
                channels,
                action,
            } => {
                if channels.len() > MANAGE_MAX {
                    return Err(Invalid::Message.into());
                }
                data[0] = owner.get() & 31 | (action as u8) << 6;
                data[1] = tid;
                let n = channels.len() + 2;
                data[2..n].copy_from_slice(channels);
                (CONTROL, n)
            }
            Command::Reserve { owner, slots } => {
                data[..3].copy_from_slice(&[
                    owner.get() & 31 | ((slots & 7) as u8) << 5,
                    (slots >> 3) as u8,
                    tid,
                ]);
                (RESERVE, 3)
            }
            Command::Reconfigure { owner } => {
                data[..2].copy_from_slice(&[tid, owner.get()]);
                (RECONFIGURE, 2)
            }
        };
        Self::new(DEST_USER, code, Some(MANAGER), &data[..n])
    }
}

/// Reply validation retained across interrupted waits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Expected {
    Sent,
    Data { code: u8, bytes: usize, tid: u8 },
    Address { address: Elemental, tid: u8 },
    Ack(u8),
}
impl Expected {
    pub(crate) fn matches(self, frame: &Frame) -> bool {
        let (kind, code, tid) = match self {
            Self::Sent => return false,
            Self::Data { code, tid, .. } => (CORE, code, tid),
            Self::Address { tid, .. } => (SOURCE_USER, ADDRESS, tid),
            Self::Ack(tid) => (SOURCE_USER, ACK, tid),
        };
        frame.destination().is_some()
            && frame.kind() == kind
            && frame.code() == code
            && frame.payload().first() == Some(&tid)
    }
    /// Validate body only after matching the message and transaction ID.
    pub(crate) fn check(self, frame: &Frame) -> Result<()> {
        if !self.matches(frame) {
            return Err(Fault::Reply.into());
        }
        let data = &frame.payload()[1..];
        match self {
            Self::Data { bytes, .. } if data.len() == bytes => Ok(()),
            Self::Address { address, .. }
                if data.len() == 7 && (data[..6] == [0; 6] || data[..6] == address.0) =>
            {
                Ok(())
            }
            Self::Ack(_) if data.len() == 1 => {
                if data[0] & SUCCESS == 0 {
                    return Err(Fault::Nack(data[0]).into());
                }
                Ok(())
            }
            _ => Err(Fault::Reply.into()),
        }
    }
}
