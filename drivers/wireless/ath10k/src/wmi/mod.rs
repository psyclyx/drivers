//! WCN3990 WMI-TLV control plane.
//!
//! `qca_fw::wmi` provides the TLV envelope and bounded writer. The
//! service bitmap, ABI, resources, command schemas and state transitions
//! here belong to the ath10k firmware generation.

mod boot;
pub mod channel;
pub mod diag;
pub mod event;
mod ids;
pub mod init;
pub mod mgmt;
pub mod nan;
pub mod ndp;
pub mod offload;
pub mod peer;
pub mod regulatory;
pub mod spectral;
pub mod stats;
pub use event::Event;
mod request;
pub mod roam;
pub mod scan;
pub mod setting;
pub mod vdev;
pub mod wake;
pub use request::Request;
mod manager;
pub use manager::{Bss, Management, Port, Sleep, Station, WAKE_ENGINE, WakePolicy, WowFlags};

pub use boot::{Firmware, Startup};
pub use init::{Advertisement, Chunk, Feature, Ready, Services};

use crate::{Error, Fault, Invalid, Result, error::PROTOCOL, target::FRAME};
use eth::MacAddr;
use qca_fw::wmi::{self, Tlvs, WmiError};

const PARAM: Error = Error::Invalid(Invalid::Parameter);
fn malformed(e: WmiError) -> Error {
    Fault::Wmi(e).into()
}

// Keep errors on the command path distinct from malformed firmware events.
struct Command<'a>(wmi::Writer<'a>);
impl<'a> Command<'a> {
    fn new(out: &'a mut [u8], id: u32) -> Result<Self> {
        Ok(Self(wmi::Writer::command(out, id).map_err(Invalid::Wmi)?))
    }
    fn words(&mut self, tag: u16, values: &[u32]) -> Result<()> {
        Ok(self.0.words(tag, values).map_err(Invalid::Wmi)?)
    }
    /// The length of a list of bytes also covers its padding, as Linux has
    /// it. After one that is no multiple of four the firmware takes no more
    /// commands.
    fn bytes(&mut self, tag: u16, bytes: &[u8]) -> Result<()> {
        let out = self.reserve(tag, bytes.len().next_multiple_of(4))?;
        out.fill(0);
        out[..bytes.len()].copy_from_slice(bytes);
        Ok(())
    }
    fn reserve(&mut self, tag: u16, len: usize) -> Result<&mut [u8]> {
        Ok(self.0.reserve(tag, len).map_err(Invalid::Wmi)?)
    }
    fn array(&mut self, bytes: usize) -> Result<Command<'_>> {
        let out = self.reserve(wmi::tag::ARRAY_STRUCT, bytes)?;
        Ok(Command(wmi::Writer::array(out)))
    }
    const fn finish(self) -> usize {
        self.0.finish()
    }
}

/// The WMI identifier and validated outer TLVs. A message excludes
/// the enclosing HTC header and trailer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message<'a> {
    /// Event or command number, including the group.
    pub id: u32,
    /// Entire sequence of TLVs.
    pub body: &'a [u8],
}
impl<'a> Message<'a> {
    /// Validate the complete enclosing list, including any unknown tail.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (id, body) = wmi::split(bytes).map_err(malformed)?;
        for entry in Tlvs::new(body) {
            entry.map_err(malformed)?;
        }
        Ok(Self { id, body })
    }
    /// Return the first matching TLV, checking the minimum schema size.
    pub fn value(self, tag: u16, min: usize) -> Result<&'a [u8]> {
        let v = Tlvs::find(self.body, tag).map_err(malformed)?;
        if v.len() < min {
            return Err(PROTOCOL);
        }
        Ok(v)
    }
}

fn checked_vdev(id: u8) -> Result<u32> {
    let id = u32::from(id);
    if id < init::INTERFACES {
        Ok(id)
    } else {
        Err(PARAM)
    }
}

fn address(mac: MacAddr) -> [u32; 2] {
    use hw::ByteSource;
    [mac.0.u32_at(0), u32::from(mac.0.u16_at(4))]
}

fn single(out: &mut [u8], id: u32, tag: u16, values: &[u32]) -> Result<usize> {
    let mut w = Command::new(out, id)?;
    w.words(tag, values)?;
    Ok(w.finish())
}

fn mac(bytes: &[u8]) -> MacAddr {
    let mut a = [0; 6];
    a.copy_from_slice(&bytes[..6]);
    MacAddr(a)
}

fn status(id: u32, code: u32) -> Result<()> {
    if code == 0 {
        Ok(())
    } else {
        Err(Fault::Rejected(id, code).into())
    }
}

/// Storage shared by control operations. Keep it separate from any
/// frame submitted to the driver.
pub struct Workspace<'a> {
    /// Command construction.
    pub tx: &'a mut [u8],
    /// Incoming CE frame, at least [`crate::target::FRAME`] bytes.
    pub rx: &'a mut [u8],
}
impl Workspace<'_> {
    fn check(&self, tx: usize) -> Result<()> {
        if self.tx.len() < tx || self.rx.len() < FRAME {
            Err(Invalid::Space.into())
        } else {
            Ok(())
        }
    }
}
