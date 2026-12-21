//! Partition manager command layout. Word zero is reserved for transport tags.
use crate::{Error, Fault, Invalid, Result, Unsupported, error::bus};
use hw::{Diag, Sleep};
use ipc::Rpc;
/// Physical partition ID space.
pub const PARTITIONS: usize = 64;
/// Cache size notification units.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Granule {
    /// 4 KiB.
    Kib4,
    /// 8 KiB.
    Kib8,
}

impl Granule {
    /// Convert a 22-bit allocation into bytes.
    pub const fn bytes(self, units: u32) -> u64 {
        (units as u64) << if matches!(self, Self::Kib8) { 13 } else { 12 }
    }
}
/// Partition allocation parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Firmware virtual partition ID.
    pub virtual_id: u8,
    /// Allowed sizes, bit zero requests no allocation.
    pub sizes: u32,
    /// Initial allocation priority.
    pub priority: u8,
    /// Twelve-bit page based hardware attribute.
    pub pbha: u16,
}

impl Config {
    /// Allocate with zero initial capacity. Firmware takes the low
    /// eight PBHA bits while clients retain the complete attribute.
    pub const fn allocate(self) -> Result<[u32; 8]> {
        if self.pbha > 0xfff || self.sizes == 0 {
            return Err(Error::Invalid(Invalid::Config));
        }
        let value = (self.priority as u32)
            | ((self.virtual_id as u32) << 8)
            | (((self.pbha as u32) & 255) << 16);
        Ok(command(0xd001, value, 1))
    }
    /// Request the selected capacity or retain the ID with zero size.
    pub const fn resize(self, id: u8, enabled: bool) -> Result<[u32; 8]> {
        if id >= 64 || self.sizes == 0 || self.pbha > 0xfff {
            return Err(Error::Invalid(Invalid::Config));
        }
        let value = ((id as u32) << 8) | ((self.virtual_id as u32) << 16);
        Ok(command(0xd004, value, if enabled { self.sizes } else { 1 }))
    }
}
/// Supported firmware revision.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Version {
    /// Minor version of major version one.
    pub minor: u16,
}

impl Version {
    /// Accept the known major and all compatible minor versions.
    pub const fn parse(word: u32) -> Result<Self> {
        if word >> 16 != 1 {
            return Err(Error::Unsupported(Unsupported::Version(word)));
        }
        Ok(Self { minor: word as u16 })
    }
    /// Asynchronous notifications were added in version 1.8.
    pub const fn notifications(self) -> bool {
        self.minor >= 8
    }
}
pub(crate) const fn command(op: u32, arg: u32, value: u32) -> [u32; 8] {
    [0, arg, op, value, 0, 0, 0, 0]
}
/// Extract the physical partition and the 22-bit data value.
pub const fn split(value: u32) -> Result<(u8, u32)> {
    if value >> 22 >= 64 {
        return Err(Error::Device(Fault::Reply(value)));
    }
    Ok(((value >> 22) as u8, value & 0x003f_ffff))
}
pub(crate) async fn issue<B: Rpc<8> + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    cmd: [u32; 8],
) -> Result<[u32; 8]> {
    let reply = b.call(h, cmd).await.map_err(bus)?;
    let status = reply[1].cast_signed();
    if status < 0 {
        return Err(Error::Device(Fault::Status(status)));
    }
    Ok(reply)
}
