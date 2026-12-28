//! v01 initialization requests, responses and readiness indication.
use super::{COMPLETE, INIT, LOADED, REGISTER};
use crate::{Builder, Header, Kind, Message, RESPONSE, ServiceResult, Status, service};
/// Range with inclusive limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bounds {
    /// First local byte offset.
    pub start: u32,
    /// Last local byte offset or highest route index.
    pub end: u32,
}
impl Bounds {
    fn bytes(self) -> [u8; 8] {
        let mut b = [0; 8];
        b[..4].copy_from_slice(&self.start.to_le_bytes());
        b[4..].copy_from_slice(&self.end.to_le_bytes());
        b
    }
    fn read(b: [u8; 8]) -> Self {
        Self {
            start: super::word(&b, 0),
            end: super::word(&b, 4),
        }
    }
}

/// Local SRAM allocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span {
    /// First local byte offset.
    pub start: u32,
    /// Byte count.
    pub size: u32,
}
impl Span {
    fn bytes(self) -> [u8; 8] {
        let mut b = [0; 8];
        b[..4].copy_from_slice(&self.start.to_le_bytes());
        b[4..].copy_from_slice(&self.size.to_le_bytes());
        b
    }
    fn read(b: [u8; 8]) -> Self {
        Self {
            start: super::word(&b, 0),
            size: super::word(&b, 4),
        }
    }
}

/// Modem memory and endpoint description.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Init {
    /// Platform identifier, 3 for MSM Android.
    pub platform: Option<u32>,
    /// Modem packet header memory.
    pub headers: Option<Bounds>,
    /// IPv4 route array.
    pub route_v4: Option<Bounds>,
    /// IPv6 route array.
    pub route_v6: Option<Bounds>,
    /// IPv4 filter table offset.
    pub filter_v4: Option<u32>,
    /// IPv6 filter table offset.
    pub filter_v6: Option<u32>,
    /// Modem scratch space.
    pub memory: Option<Span>,
    /// AP consumer for control traffic.
    pub destination: Option<u32>,
    /// Preserve running microcontroller on restart.
    pub skip: Option<bool>,
    /// Modem header processing contexts.
    pub contexts: Option<Bounds>,
    /// Compression contexts.
    pub compression: Option<Bounds>,
    /// Hashed IPv4 route array.
    pub hashed_route_v4: Option<Bounds>,
    /// Hashed IPv6 route array.
    pub hashed_route_v6: Option<Bounds>,
    /// Hashed IPv4 filter array.
    pub hashed_filter_v4: Option<u32>,
    /// Hashed IPv6 filter array.
    pub hashed_filter_v6: Option<u32>,
    /// Offset of modem quota statistics.
    pub quota: Option<u32>,
    /// Size of modem quota statistics.
    pub quota_size: Option<u32>,
    /// Offset of drop statistics.
    pub drops: Option<u32>,
    /// Size of drop statistics.
    pub drops_size: Option<u32>,
}
impl Init {
    /// Write the modem memory and endpoint description.
    pub fn write(&self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, INIT))?;
        self.fill(&mut w)?;
        Ok(w.finish()?)
    }
    fn fill(&self, w: &mut Builder<'_>) -> ServiceResult<()> {
        if let Some(v) = self.platform {
            w.u32(0x10, v)?;
        }
        if let Some(v) = self.headers {
            w.bytes(0x11, &v.bytes())?;
        }
        if let Some(v) = self.route_v4 {
            w.bytes(0x12, &v.bytes())?;
        }
        if let Some(v) = self.route_v6 {
            w.bytes(0x13, &v.bytes())?;
        }
        if let Some(v) = self.filter_v4 {
            w.u32(0x14, v)?;
        }
        if let Some(v) = self.filter_v6 {
            w.u32(0x15, v)?;
        }
        if let Some(v) = self.memory {
            w.bytes(0x16, &v.bytes())?;
        }
        if let Some(v) = self.destination {
            w.u32(0x17, v)?;
        }
        if let Some(v) = self.skip {
            w.u8(0x18, u8::from(v))?;
        }
        if let Some(v) = self.contexts {
            w.bytes(0x19, &v.bytes())?;
        }
        if let Some(v) = self.compression {
            w.bytes(0x1a, &v.bytes())?;
        }
        if let Some(v) = self.hashed_route_v4 {
            w.bytes(0x1b, &v.bytes())?;
        }
        if let Some(v) = self.hashed_route_v6 {
            w.bytes(0x1c, &v.bytes())?;
        }
        if let Some(v) = self.hashed_filter_v4 {
            w.u32(0x1d, v)?;
        }
        if let Some(v) = self.hashed_filter_v6 {
            w.u32(0x1e, v)?;
        }
        if let Some(v) = self.quota {
            w.u32(0x1f, v)?;
        }
        if let Some(v) = self.quota_size {
            w.u32(0x20, v)?;
        }
        if let Some(v) = self.drops {
            w.u32(0x21, v)?;
        }
        if let Some(v) = self.drops_size {
            w.u32(0x22, v)?;
        }
        Ok(())
    }
    /// Read the modem memory and endpoint description.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, INIT)?;
        msg.validate(
            &[],
            &[
                0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d,
                0x1e, 0x1f, 0x20, 0x21, 0x22,
            ],
        )?;
        Self::fields(msg)
    }
    fn fields(msg: Message<'_>) -> ServiceResult<Self> {
        Ok(Self {
            platform: msg.optional_u32(0x10)?,
            headers: msg.optional::<8>(0x11)?.map(Bounds::read),
            route_v4: msg.optional::<8>(0x12)?.map(Bounds::read),
            route_v6: msg.optional::<8>(0x13)?.map(Bounds::read),
            filter_v4: msg.optional_u32(0x14)?,
            filter_v6: msg.optional_u32(0x15)?,
            memory: msg.optional::<8>(0x16)?.map(Span::read),
            destination: msg.optional_u32(0x17)?,
            skip: super::flag(msg, 0x18)?,
            contexts: msg.optional::<8>(0x19)?.map(Bounds::read),
            compression: msg.optional::<8>(0x1a)?.map(Bounds::read),
            hashed_route_v4: msg.optional::<8>(0x1b)?.map(Bounds::read),
            hashed_route_v6: msg.optional::<8>(0x1c)?.map(Bounds::read),
            hashed_filter_v4: msg.optional_u32(0x1d)?,
            hashed_filter_v6: msg.optional_u32(0x1e)?,
            quota: msg.optional_u32(0x1f)?,
            quota_size: msg.optional_u32(0x20)?,
            drops: msg.optional_u32(0x21)?,
            drops_size: msg.optional_u32(0x22)?,
        })
    }
}

/// Rule counter allocation of the modem.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counters {
    /// First local byte offset of the shared counter array.
    pub start: u32,
    /// Bytes available to the modem.
    pub size: u32,
    /// First counter index of the modem.
    pub first: u8,
    /// Last counter index of the modem.
    pub last: u8,
}
impl Counters {
    fn bytes(self) -> [u8; 10] {
        let mut b = [0; 10];
        b[..4].copy_from_slice(&self.start.to_le_bytes());
        b[4..8].copy_from_slice(&self.size.to_le_bytes());
        b[8] = self.first;
        b[9] = self.last;
        b
    }
    fn read(b: [u8; 10]) -> Self {
        Self {
            start: super::word(&b, 0),
            size: super::word(&b, 4),
            first: b[8],
            last: b[9],
        }
    }
}

/// The memory description with the fields later firmware adds.
/// linux: the downstream ipa_init_modem_driver_req_msg_v01.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Extended {
    /// Local SRAM and endpoints.
    pub init: Init,
    /// Modem part of the rule counters.
    pub counters: Option<Counters>,
    /// Shared memory reserved for the modem's IPA driver.
    pub shared: Option<Span>,
    /// Shared memory for periodic statistics, as a bus address.
    pub periodic: Option<Span>,
}
impl Extended {
    /// Write the complete description.
    pub fn write(&self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, INIT))?;
        self.init.fill(&mut w)?;
        if let Some(v) = self.counters {
            w.bytes(0x23, &v.bytes())?;
        }
        if let Some(v) = self.shared {
            w.bytes(0x24, &v.bytes())?;
        }
        if let Some(v) = self.periodic {
            w.bytes(0x25, &v.bytes())?;
        }
        Ok(w.finish()?)
    }
    /// Read a description of either size.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, INIT)?;
        let mut known = [0; 22];
        for (id, k) in (0x10..).zip(&mut known) {
            *k = id;
        }
        msg.validate(&[], &known)?;
        Ok(Self {
            init: Init::fields(msg)?,
            counters: msg.optional::<10>(0x23)?.map(Counters::read),
            shared: msg.optional::<8>(0x24)?.map(Span::read),
            periodic: msg.optional::<8>(0x25)?.map(Span::read),
        })
    }
}

/// Indication subscription.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Registration {
    /// AP initialization complete.
    pub complete: Option<bool>,
    /// Usage quota reached.
    pub quota: Option<bool>,
    /// MHI ready.
    pub mhi: Option<bool>,
    /// Endpoint state changes.
    pub endpoints: Option<bool>,
    /// Bandwidth changes.
    pub bandwidth: Option<bool>,
}
impl Registration {
    /// Write the indication subscription.
    pub fn write(&self, dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        let mut w = Builder::new(dst, Header::request(transaction, REGISTER))?;
        if let Some(v) = self.complete {
            w.u8(0x10, u8::from(v))?;
        }
        if let Some(v) = self.quota {
            w.u8(0x11, u8::from(v))?;
        }
        if let Some(v) = self.mhi {
            w.u8(0x12, u8::from(v))?;
        }
        if let Some(v) = self.endpoints {
            w.u8(0x13, u8::from(v))?;
        }
        if let Some(v) = self.bandwidth {
            w.u8(0x14, u8::from(v))?;
        }
        Ok(w.finish()?)
    }
    /// Read the indication subscription.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Request, REGISTER)?;
        msg.validate(&[], &[0x10, 0x11, 0x12, 0x13, 0x14])?;
        Ok(Self {
            complete: super::flag(msg, 0x10)?,
            quota: super::flag(msg, 0x11)?,
            mhi: super::flag(msg, 0x12)?,
            endpoints: super::flag(msg, 0x13)?,
            bandwidth: super::flag(msg, 0x14)?,
        })
    }
}

/// Modem driver initialization reply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ready {
    /// Standard QMI result.
    pub status: Status,
    /// Remote control pipe.
    pub control: Option<u32>,
    /// Suggested default pipe.
    pub default: Option<u32>,
    /// Additional completion request expected.
    pub pending: Option<bool>,
}

impl Ready {
    /// Success with no additional data.
    pub const OK: Self = Self {
        status: Status::OK,
        control: None,
        default: None,
        pending: None,
    };
    /// Write the modem reply.
    pub fn write(self, dst: &mut [u8], req: Header) -> ServiceResult<usize> {
        let mut w = super::response(dst, req, INIT, self.status)?;
        if let Some(v) = self.control {
            w.u32(0x10, v)?;
        }
        if let Some(v) = self.default {
            w.u32(0x11, v)?;
        }
        if let Some(v) = self.pending {
            w.u8(0x12, u8::from(v))?;
        }
        Ok(w.finish()?)
    }
    /// Read the reply.
    pub fn parse(msg: Message<'_>) -> ServiceResult<Self> {
        service::expect(msg, Kind::Response, INIT)?;
        msg.validate(&[RESPONSE], &[0x10, 0x11, 0x12])?;
        Ok(Self {
            status: msg.status()?,
            control: msg.optional_u32(0x10)?,
            default: msg.optional_u32(0x11)?,
            pending: super::flag(msg, 0x12)?,
        })
    }
}
/// Write the modem's explicit load-completion request.
pub fn loaded(dst: &mut [u8], transaction: u16, ready: bool) -> ServiceResult<usize> {
    let mut w = Builder::new(dst, Header::request(transaction, LOADED))?;
    w.u8(1, u8::from(ready))?;
    Ok(w.finish()?)
}
/// Check the modem load-completion status.
pub fn load_status(msg: Message<'_>) -> ServiceResult<bool> {
    service::expect(msg, Kind::Request, LOADED)?;
    msg.validate(&[1], &[])?;
    Ok(msg.u8(1)? != 0)
}
/// Write the final AP initialization indication.
pub fn complete(dst: &mut [u8], transaction: u16, status: Status) -> ServiceResult<usize> {
    let mut w = Builder::new(
        dst,
        Header {
            kind: Kind::Indication,
            transaction,
            id: COMPLETE,
        },
    )?;
    w.status(status)?;
    Ok(w.finish()?)
}
/// Check the final AP initialization indication.
pub fn completion(msg: Message<'_>) -> ServiceResult<Status> {
    service::expect(msg, Kind::Indication, COMPLETE)?;
    msg.validate(&[RESPONSE], &[])?;
    Ok(msg.status()?)
}
