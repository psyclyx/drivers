//! Data Port Mapper v01 over QRTR.
//!
//! A control port encodes a name before its endpoint. A software data
//! port places the endpoint first. Hardware ports carry numeric RX and
//! TX endpoint indices. Names are opaque octets on the wire.
use crate::{
    Builder, Header, Kind, Message, ServiceError, ServiceResult,
    data::Endpoint,
    packed::{Array, Element, Reader, Record, Sequence, Writer},
    service,
};
/// Data Port Mapper service.
pub const SERVICE: u32 = 0x2f;
/// Major version.
pub const VERSION: u8 = 1;
/// Register port mappings.
pub const OPEN: u16 = 0x20;
/// Remove the client's mappings.
pub const CLOSE: u16 = 0x21;
/// Maximum representable array or name length on this wire format.
pub const MAX: u16 = 255;
/// Named control port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Control<'a> {
    /// Transport port name.
    pub name: &'a [u8],
    /// Corresponding data endpoint.
    pub endpoint: Endpoint,
}
impl<'a> Element<'a> for Control<'a> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        Ok(Self {
            name: r.octets(MAX)?,
            endpoint: Endpoint::read(r.array()?),
        })
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.octets(self.name, MAX)?;
        w.bytes(&self.endpoint.bytes())
    }
}
/// Named data path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Software<'a> {
    /// Modem endpoint.
    pub endpoint: Endpoint,
    /// Transport port name.
    pub name: &'a [u8],
}
impl<'a> Element<'a> for Software<'a> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        Ok(Self {
            endpoint: Endpoint::read(r.array()?),
            name: r.octets(MAX)?,
        })
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.bytes(&self.endpoint.bytes())?;
        w.octets(self.name, MAX)
    }
}
/// Hardware-managed datapath pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hardware {
    /// Modem endpoint.
    pub endpoint: Endpoint,
    /// Receive endpoint number.
    pub rx: u32,
    /// Transmit endpoint number.
    pub tx: u32,
}
impl Record<16> for Hardware {
    fn read(b: &[u8; 16], tag: u8) -> ServiceResult<Self> {
        let mut r = Reader::new(b, tag);
        Ok(Self {
            endpoint: Endpoint::read(r.array()?),
            rx: r.u32()?,
            tx: r.u32()?,
        })
    }
    fn write(&self, b: &mut [u8; 16], _: u8) -> ServiceResult<()> {
        b[..8].copy_from_slice(&self.endpoint.bytes());
        b[8..12].copy_from_slice(&self.rx.to_le_bytes());
        b[12..].copy_from_slice(&self.tx.to_le_bytes());
        Ok(())
    }
}
/// One open request can combine all three classes of port.
#[derive(Clone, Copy, Debug, Default)]
pub struct Ports<'a> {
    /// Control names and endpoints.
    pub control: Option<Sequence<'a, Control<'a>>>,
    /// Numeric endpoint pairs.
    pub hardware: Option<Array<'a, Hardware, 16>>,
    /// Software data port names and endpoints.
    pub software: Option<Sequence<'a, Software<'a>>>,
}
/// Port lifecycle request.
#[derive(Clone, Copy, Debug)]
pub enum Request<'a> {
    /// Open several related ports.
    Open(Ports<'a>),
    /// Close the ports associated with this client.
    Close,
}
impl<'a> Request<'a> {
    /// Request message number.
    pub const fn id(self) -> u16 {
        match self {
            Self::Open(_) => OPEN,
            Self::Close => CLOSE,
        }
    }
    /// Encode into a caller buffer.
    pub fn write(self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, self.id()))?;
        if let Self::Open(p) = self {
            if let Some(v) = p.control {
                v.write(&mut w, 0x10, MAX)?;
            }
            if let Some(v) = p.hardware {
                v.write(&mut w, 0x11, MAX)?;
            }
            if let Some(v) = p.software {
                v.write(&mut w, 0x12, MAX)?;
            }
        }
        Ok(w.finish()?)
    }
    /// Read a complete port request.
    pub fn parse(msg: Message<'a>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, msg.header.id)?;
        match msg.header.id {
            OPEN => {
                msg.validate(&[], &[0x10, 0x11, 0x12])?;
                Ok(Self::Open(Ports {
                    control: Sequence::optional(msg, 0x10, MAX)?,
                    hardware: Array::optional(msg, 0x11, MAX)?,
                    software: Sequence::optional(msg, 0x12, MAX)?,
                }))
            }
            CLOSE => {
                msg.validate(&[], &[])?;
                Ok(Self::Close)
            }
            _ => Err(ServiceError::Unexpected(msg.header)),
        }
    }
}
