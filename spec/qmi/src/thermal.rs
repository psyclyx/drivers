//! Thermal sensor (TS) and mitigation device (TMD) services.
//!
//! Both use nested QMI strings, including in single-device requests.
//! TS threshold values and temperatures carry raw binary32 Celsius bits.
//! The firmware defines the meaning of each mitigation level.
//!
//! linux: drivers/thermal/qcom/thermal_{sensor,mitigation_device}_service_v01.c.
use crate::{
    Builder, Error, Header, Kind, Message, RESPONSE, ServiceError, ServiceResult, Status, service,
};
pub mod cooling;
pub mod sensor;
/// QMI service major version.
pub const VERSION: u8 = 1;
/// Maximum nested name length.
pub const NAME: usize = 32;
/// Number of names in the base list.
pub const BASE: usize = 32;
/// Additional sensor names in the optional extension.
pub const EXT: usize = 64;
/// Enumerate devices.
pub const LIST: u16 = 0x20;
/// Choose a device list schema.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    /// TS sensor identifiers.
    Sensor,
    /// TMD cooling devices with maximum mitigation levels.
    Cooling,
}
impl Service {
    /// QRTR service number.
    pub const fn id(self) -> u32 {
        match self {
            Self::Sensor => sensor::SERVICE,
            Self::Cooling => cooling::SERVICE,
        }
    }
    /// Largest legal response or indication for this service including
    /// the seven-byte QMI header.
    pub const fn receive(self) -> usize {
        match self {
            Self::Sensor => sensor::MAX_RECEIVE,
            Self::Cooling => cooling::MAX_RECEIVE,
        }
    }
    /// Total addressable devices, including the extension array.
    pub const fn capacity(self) -> usize {
        match self {
            Self::Sensor => BASE + EXT,
            Self::Cooling => BASE,
        }
    }
    /// Encode the common device list request.
    pub fn list(dst: &mut [u8], transaction: u16) -> ServiceResult<usize> {
        Ok(Header::request(transaction, LIST).encode(dst, &[])?)
    }
    /// Validate the common list request.
    pub fn query(msg: Message<'_>) -> ServiceResult<()> {
        service::expect(msg, Kind::Request, LIST)?;
        Ok(msg.validate(&[], &[])?)
    }
    /// Encode a list reply. Preserve the distinction between an absent
    /// and a present but empty device list.
    pub fn write(
        self,
        dst: &mut [u8],
        request: Header,
        status: Status,
        entries: Option<&[Device<'_>]>,
    ) -> ServiceResult<usize> {
        if request.kind != Kind::Request || request.id != LIST {
            return Err(ServiceError::Unexpected(request));
        }
        let mut w = Builder::new(dst, request.response())?;
        w.status(status)?;
        if let Some(devices) = entries {
            if devices.len() > self.capacity() {
                return Err(ServiceError::Value(0x10));
            }
            let (base, ext) = devices.split_at(BASE.min(devices.len()));
            self.encode(&mut w, 0x10, base)?;
            if !ext.is_empty() {
                self.encode(&mut w, 0x11, ext)?;
            }
        }
        Ok(w.finish()?)
    }
    fn encode(self, w: &mut Builder<'_>, tag: u8, devices: &[Device<'_>]) -> ServiceResult<()> {
        let cooling = self == Self::Cooling;
        let mut size = 1;
        for d in devices {
            check(d.name, tag)?;
            if d.maximum.is_some() != cooling {
                return Err(ServiceError::Value(tag));
            }
            size += d.name.len() + 1 + usize::from(cooling);
        }
        let buf = w.reserve(tag, size)?;
        buf[0] = devices.len() as u8;
        let mut pos = 1;
        for d in devices {
            buf[pos] = d.name.len() as u8;
            pos += 1;
            buf[pos..pos + d.name.len()].copy_from_slice(d.name);
            pos += d.name.len();
            if let Some(level) = d.maximum {
                buf[pos] = level;
                pos += 1;
            }
        }
        Ok(())
    }
    /// Validate both arrays completely before exposing an iterator.
    pub fn parse(self, msg: Message<'_>) -> ServiceResult<Inventory<'_>> {
        service::expect(msg, Kind::Response, LIST)?;
        let sensor = self == Self::Sensor;
        msg.validate(&[RESPONSE], if sensor { &[0x10, 0x11] } else { &[0x10] })?;
        let a = msg.get(0x10)?;
        let b = if sensor { msg.get(0x11)? } else { None };
        let base = page(a, 0x10, BASE, !sensor)?;
        let extension = page(b, 0x11, EXT, false)?;
        Ok(Inventory {
            status: msg.status()?,
            present: a.is_some() || b.is_some(),
            base,
            extension,
        })
    }
}
fn check(name: &[u8], tag: u8) -> ServiceResult<()> {
    if name.is_empty() || name.len() > NAME || name.contains(&0) {
        return Err(ServiceError::Value(tag));
    }
    Ok(())
}
fn put(w: &mut Builder<'_>, name: &[u8]) -> ServiceResult<()> {
    check(name, 1)?;
    let buf = w.reserve(1, 1 + name.len())?;
    buf[0] = name.len() as u8;
    buf[1..].copy_from_slice(name);
    Ok(())
}
fn name(msg: Message<'_>) -> ServiceResult<&[u8]> {
    let value = service::counted(msg.bytes(1)?, 1, NAME as u8, 1)?;
    check(value, 1)?;
    Ok(value)
}
/// Enumerated device record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Device<'a> {
    /// Firmware identifier.
    pub name: &'a [u8],
    /// Maximum legal cooling vote. Absent for sensors.
    pub maximum: Option<u8>,
}
fn take(bytes: &[u8], tag: u8, cooling: bool) -> ServiceResult<(Device<'_>, &[u8])> {
    let (&size, tail) = bytes.split_first().ok_or(Error::Width(tag))?;
    let (name, tail) = tail
        .split_at_checked(usize::from(size))
        .ok_or(Error::Width(tag))?;
    check(name, tag)?;
    let (maximum, tail) = if cooling {
        let (&m, tail) = tail.split_first().ok_or(Error::Width(tag))?;
        (Some(m), tail)
    } else {
        (None, tail)
    };
    Ok((Device { name, maximum }, tail))
}
#[derive(Clone, Debug, PartialEq, Eq)]
struct Page<'a> {
    bytes: &'a [u8],
    cooling: bool,
}
fn page(raw: Option<&[u8]>, tag: u8, limit: usize, cooling: bool) -> ServiceResult<Page<'_>> {
    let Some(raw) = raw else {
        return Ok(Page {
            bytes: &[],
            cooling,
        });
    };
    let (&len, bytes) = raw.split_first().ok_or(Error::Width(tag))?;
    if usize::from(len) > limit {
        return Err(ServiceError::Value(tag));
    }
    let mut tail = bytes;
    for _ in 0..len {
        tail = take(tail, tag, cooling)?.1;
    }
    if !tail.is_empty() {
        return Err(Error::Width(tag).into());
    }
    Ok(Page { bytes, cooling })
}
impl<'a> Iterator for Page<'a> {
    type Item = Device<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let (item, tail) = take(self.bytes, 0, self.cooling).ok()?;
        self.bytes = tail;
        Some(item)
    }
}
/// Validated list response.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Inventory<'a> {
    /// Remote status.
    pub status: Status,
    /// Whether a list field was present.
    pub present: bool,
    base: Page<'a>,
    extension: Page<'a>,
}
impl<'a> Inventory<'a> {
    /// All devices in firmware order.
    pub fn devices(&self) -> impl Iterator<Item = Device<'a>> {
        self.base.clone().chain(self.extension.clone())
    }
}
