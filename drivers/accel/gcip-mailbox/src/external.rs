//! Rio mailbox context for a peer processor.
//!
//! linux: edgetpu_mailbox_init_external_mailbox,
//! convert_runtime_queue_size_to_fw. The host only programs the
//! context. Queue payloads and doorbells belong to the two processors.
use crate::{
    Error, Invalid, Result, State,
    ctrl::{self, read},
    regs::rio as t,
};
use gcip::ring::Ring;
use hw::{Barrier, Diag, Fence, Mmio, Segment, lifecycle::enter};

/// A peer-owned ring, in device-visible memory. The extent is the
/// desired usable length, excluding any allocation padding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Endpoint {
    segment: Segment,
    entries: u32,
}
impl Endpoint {
    /// Derive complete entries from bytes and stride, ignoring any
    /// sub-entry remainder as required by the firmware ABI.
    pub fn new(segment: Segment, stride: u32) -> Result<Self> {
        if segment.addr.0 == 0
            || !segment.addr.is_aligned(64)
            || segment.addr.0 > (1 << 36) - u64::from(segment.len)
        {
            return Err(Invalid::Mapping.into());
        }
        let entries = segment.len.checked_div(stride).ok_or(Invalid::Capacity)?;
        Ring::new(entries, Ring::TPU).map_err(|_| Invalid::Capacity)?;
        Ok(Self { segment, entries })
    }
    /// Full usable reservation.
    pub const fn segment(self) -> Segment {
        self.segment
    }
    /// Queue capacity assigned to firmware.
    pub const fn entries(self) -> u32 {
        self.entries
    }
    const fn raw(self) -> (u64, u32) {
        (self.segment.addr.0, self.entries)
    }
}

/// DMA context granted by the embedding for direct processor-to-processor IPC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Peer {
    /// Remote submissions.
    pub command: Endpoint,
    /// TPU completions.
    pub response: Endpoint,
    /// Context priority.
    pub priority: u32,
    /// Automatically ring the doorbell on command-tail writes.
    pub automatic: bool,
}

/// Controller for one external Rio mailbox window.
pub struct External<M> {
    regs: M,
    peer: Peer,
    state: State,
}
impl<M: Mmio> External<M> {
    /// Bind two disjoint mappings. The caller must retain both across
    /// context activation, link setup, operation and shutdown.
    pub fn new(regs: M, peer: Peer) -> Result<Self> {
        let a = peer.command.segment;
        let b = peer.response.segment;
        if a.addr.0 < b.end() && b.addr.0 < a.end() {
            return Err(Invalid::Mapping.into());
        }
        Ok(Self {
            regs,
            peer,
            state: State::Attached,
        })
    }
    /// Queue configuration for the peer mapping authority.
    pub const fn peer(&self) -> Peer {
        self.peer
    }
    /// Hardware state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Configure a quiescent context before activating its KCI mask.
    pub fn start<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        ctrl::can_start(self.state)?;
        enter(h, &mut self.state, State::Starting);
        h.fence(Fence::DmaWrite);
        ctrl::rio_configure(
            h,
            &self.regs,
            self.peer.command.raw(),
            self.peer.response.raw(),
            0,
            self.peer.priority,
            self.peer.automatic,
        )
        .map_err(|e| ctrl::failed(h, &mut self.state, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Snapshot the two queue error registers for diagnostics.
    pub fn errors(&self) -> Result<(u32, u32)> {
        ctrl::available(self.state)?;
        Ok((
            read(&self.regs, t::COMMAND_ERROR)?,
            read(&self.regs, t::RESPONSE_ERROR)?,
        ))
    }
    /// Disable after both processors have stopped using this context.
    pub fn stop<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => return Ok(()),
            _ => {}
        }
        ctrl::rio_disable(&self.regs).map_err(|e| ctrl::failed(h, &mut self.state, e))?;
        h.fence(Fence::Full);
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
