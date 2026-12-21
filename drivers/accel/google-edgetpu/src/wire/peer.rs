//! linux: edgetpu-mailbox.c convert_runtime_queue_size_to_fw,
//! gxp-dma-iommu.c gxp_dma_map_tpu_buffer.
use super::region;
use crate::{
    Invalid, Result,
    error::{queue, resource},
};
use gcip::image::Region;
use gcip_mailbox::{Endpoint, Peer};
use gcip_runtime::{Access, Grant};
use hw::{BusAddr, Segment};

/// Peer queue shape. Page padding is separate from the firmware length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Queue {
    /// Usable unpadded length.
    pub bytes: u32,
    /// One element size, in bytes.
    pub stride: u32,
}
impl Queue {
    /// Number of host allocation bytes required for this queue.
    pub const fn allocation(self) -> Option<u32> {
        match self.bytes.checked_add(4095) {
            Some(n) if self.bytes != 0 => Some(n & !4095),
            _ => None,
        }
    }
    fn bind(self, r: Region) -> Result<Endpoint> {
        if !r.paged() || self.allocation() != Some(r.bytes()) {
            return Err(Invalid::Peer.into());
        }
        Endpoint::new(Segment::new(BusAddr(r.start()), self.bytes), self.stride).map_err(queue)
    }
}
/// Firmware attributes shared by the external mailboxes of one client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PeerProfile {
    /// DSP to TPU.
    pub command: Queue,
    /// TPU to DSP.
    pub response: Queue,
    /// Firmware priority.
    pub priority: u32,
    /// Ring the command doorbell automatically on publication.
    pub automatic: bool,
}
impl PeerProfile {
    /// Bind a pair of distinct allocations in the TPU remap.
    pub fn bind(self, command: Region, response: Region) -> Result<Peer> {
        if command.overlaps(response) {
            return Err(Invalid::Peer.into());
        }
        Ok(Peer {
            command: self.command.bind(command)?,
            response: self.response.bind(response)?,
            priority: self.priority,
            automatic: self.automatic,
        })
    }
}

/// Layout for one external context, shared with a DSP mapping authority.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Attachment {
    pub(crate) command: Region,
    pub(crate) response: Region,
}
impl Attachment {
    /// Physical command and response pages, in that order.
    pub const fn physical(self) -> [Region; 2] {
        [self.command, self.response]
    }
    /// Construct adjacent 32-bit DSP grants using the caller's address.
    /// The response queue is always read-only on the DSP.
    pub fn grants(self, device: u64) -> Result<[Grant; 2]> {
        let cmd = region(device, self.command.bytes())?;
        let rsp = region(cmd.end(), self.response.bytes())?;
        if rsp.end() > 1 << 32 {
            return Err(Invalid::Memory.into());
        }
        let grant = |d: Region, p: Region, a| {
            Grant::new(d.start(), p.start(), d.bytes(), a).map_err(resource)
        };
        Ok([
            grant(cmd, self.command, Access::ReadWrite)?,
            grant(rsp, self.response, Access::Read)?,
        ])
    }
}
