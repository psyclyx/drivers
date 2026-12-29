//! # halos-gunyah-rm
//!
//! Messages of the resource manager of the Gunyah hypervisor, in which
//! virtual machines lend each other memory and interrupts, and of the
//! mem-buf service between machines. No I/O and no state.
//!
//! ## Layers
//!
//! [`rpc`] has the header and splits long calls into queue messages.
//! [`mem`], [`vm`] and [`irq`] write requests with a [`Writer`] and read
//! replies. [`event`] decodes notifications. [`membuf`] is its own protocol
//! in another queue.
//!
//! linux: drivers/virt/gunyah/gh_rm_drv_private.h, gh_rm_iface.c and
//! include/linux/gunyah/gh_rm_drv.h.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "gunyah-rm";
pub mod event;
pub mod irq;
pub mod mem;
pub mod membuf;
#[cfg(kani)]
mod proofs;
pub mod rpc;
pub mod vm;

/// Number of a virtual machine.
pub type Vmid = u16;

/// Appends little-endian fields to a buffer.
#[derive(Debug)]
pub struct Writer<'a> {
    buf: &'a mut [u8],
    len: usize,
    full: bool,
}
impl<'a> Writer<'a> {
    /// Start at the front of `buf`.
    pub const fn new(buf: &'a mut [u8]) -> Self {
        Self {
            buf,
            len: 0,
            full: false,
        }
    }
    /// Append bytes. When they do not fit, [`Writer::finish`] fails.
    pub fn bytes(&mut self, v: &[u8]) -> &mut Self {
        match self
            .buf
            .get_mut(self.len..)
            .and_then(|b| b.get_mut(..v.len()))
        {
            Some(to) if !self.full => {
                to.copy_from_slice(v);
                self.len += v.len();
            }
            _ => self.full = true,
        }
        self
    }
    /// Append a 16-bit field.
    pub fn half(&mut self, v: u16) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    /// Append a 32-bit field.
    pub fn word(&mut self, v: u32) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    /// Append a 64-bit field.
    pub fn long(&mut self, v: u64) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    /// Length of the message, or `None` if the buffer was too small.
    pub const fn finish(&self) -> Option<usize> {
        if self.full { None } else { Some(self.len) }
    }
}
pub(crate) fn half(b: &[u8], at: usize) -> Option<u16> {
    let v = b.get(at..)?.first_chunk()?;
    Some(u16::from_le_bytes(*v))
}
pub(crate) fn word(b: &[u8], at: usize) -> Option<u32> {
    let v = b.get(at..)?.first_chunk()?;
    Some(u32::from_le_bytes(*v))
}
pub(crate) fn long(b: &[u8], at: usize) -> Option<u64> {
    let v = b.get(at..)?.first_chunk()?;
    Some(u64::from_le_bytes(*v))
}
