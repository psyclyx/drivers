//! External DSP queues and virtual offload identities.
//!
//! linux: edgetpu-mailbox.c edgetpu_mailbox_activate_external_mailbox,
//! edgetpu-external.c edgetpu_external_start_offload.
use crate::{
    Client, Controller, Error, Fault, Invalid, Queues, Result, State,
    error::queue,
    memory::span,
    regs::{EXT_MAILBOX_START, NUM_EXT_MAILBOXES},
    wire::Attachment,
};
use gcip::kci::{Open, Request};
use gcip_mailbox::External as Mailbox;
use gcip_runtime::Provider;
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, lifecycle::enter};

/// Ownership of a set of external mailboxes. Masks use bit zero for
/// the first DSP core, independent of hardware context numbering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    /// No peer references.
    Idle,
    /// Hardware may be starting.
    Opening(u8),
    /// Both local activation and firmware acknowledgement completed.
    Active(u8),
    /// Firmware or local deactivation may still be in progress.
    Closing(u8),
}
impl Link {
    /// External contexts whose memory must remain pinned.
    pub const fn mask(self) -> u8 {
        match self {
            Self::Idle => 0,
            Self::Opening(m) | Self::Active(m) | Self::Closing(m) => m,
        }
    }
}
/// Active offload target, valid until the client disconnects or resets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Offload {
    client: Client,
    pages: [Option<Attachment>; NUM_EXT_MAILBOXES],
}
impl Offload {
    /// Host identity to pass to the DSP link command.
    pub const fn id(self) -> u32 {
        self.client.pasid() as u32
    }
    /// Generation which holds the external mailbox reservation.
    pub const fn client(self) -> Client {
        self.client
    }
    /// DSP-visible command and response pages for one participating core.
    pub fn queue(self, index: usize) -> Option<Attachment> {
        self.pages.get(index).copied().flatten()
    }
}
/// Translate a core subset to Rio's hardware mailbox mask.
pub(crate) const fn hardware_mask(mask: u8) -> Option<u32> {
    if mask > 0 && mask < 1 << NUM_EXT_MAILBOXES {
        Some((mask as u32) << EXT_MAILBOX_START)
    } else {
        None
    }
}

pub(crate) struct External<M, D> {
    pub(crate) queues: Queues<D>,
    mailbox: Mailbox<M>,
}
impl<M: Mmio, D: DmaBuffer> External<M, D> {
    pub(crate) fn new(regs: Option<M>, buffers: Option<Queues<D>>) -> Result<Option<Self>> {
        match (regs, buffers) {
            (None, None) => Ok(None),
            (Some(m), Some(queues)) => {
                let peer = queues
                    .profile
                    .bind(span(&queues.command)?, span(&queues.response)?)?;
                Ok(Some(Self {
                    queues,
                    mailbox: Mailbox::new(m, peer).map_err(queue)?,
                }))
            }
            _ => Err(Invalid::Peer.into()),
        }
    }
    fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.queues.initialize();
        self.mailbox.start(h).map_err(queue)
    }
    pub(crate) fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        self.mailbox.stop(h).map_err(queue)
    }
}
impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize, const F: usize>
    Controller<M, D, J, C, F>
{
    /// Inspect live or interrupted external mailbox ownership.
    pub fn link_state(&self, c: Client) -> Result<Link> {
        Ok(self.slot(c)?.link)
    }
    pub(crate) fn links(&self) -> u8 {
        self.clients
            .iter()
            .flatten()
            .fold(0, |mask, s| mask | s.link.mask())
    }
    fn plan(&self, c: Client, mask: u8) -> Result<Offload> {
        let mut pages = [None; NUM_EXT_MAILBOXES];
        let mut profile = None;
        let layout = self.layout().ok_or(Invalid::State)?;
        for (i, request) in pages.iter_mut().enumerate() {
            if mask & (1 << i) != 0 {
                let ext = self.external[i].as_ref().ok_or(Invalid::Peer)?;
                if profile.is_some_and(|p| p != ext.queues.profile) {
                    return Err(Invalid::Peer.into());
                }
                profile = Some(ext.queues.profile);
                *request = Some(self.arenas.attachment(layout, i)?);
            }
        }
        Ok(Offload { client: c, pages })
    }
    /// Activate one or more external mailboxes as a unit. Map the
    /// returned pages only for the intended DSP. Keep both clients and
    /// all mappings pinned through unlink and disconnect.
    pub async fn connect<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        c: Client,
        mask: u8,
    ) -> Result<Offload> {
        self.available(c)?;
        let bits = hardware_mask(mask).ok_or(Invalid::Peer)?;
        if self.link_state(c)? != Link::Idle || self.links() & mask != 0 || self.in_flight(c) != 0 {
            return Err(Invalid::Busy.into());
        }
        let peer = self.plan(c, mask)?;
        self.slot_mut(c)?.link = Link::Opening(mask);
        enter(h, &mut self.state, State::Updating);
        let result = self
            .activate_external(h, p, c, mask, bits)
            .await
            .map(|()| peer);
        self.updated(h, result)
    }
    async fn activate_external<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        c: Client,
        mask: u8,
        bits: u32,
    ) -> Result<()> {
        for (i, e) in self.external.iter_mut().enumerate() {
            if mask & (1 << i) != 0 {
                e.as_mut().ok_or(Invalid::Peer)?.start(h)?;
            }
        }
        let detail = Open {
            privilege: c.privilege(),
            context: u16::from(c.vcid()),
            first: false,
        };
        match self.command(h, p, Request::Open(bits, Some(detail))).await {
            Ok(_) => {
                self.slot_mut(c)?.link = Link::Active(mask);
                Ok(())
            }
            Err(e @ Error::Device(Fault::Status(_))) => {
                self.withdraw(h, c, mask)?;
                Err(e)
            }
            Err(e) => Err(e),
        }
    }
    fn withdraw<H: Barrier + Diag + ?Sized>(&mut self, h: &H, c: Client, mask: u8) -> Result<()> {
        for (i, e) in self.external.iter_mut().enumerate().rev() {
            if mask & (1 << i) != 0 {
                e.as_mut().ok_or(Invalid::Peer)?.stop(h)?;
            }
        }
        self.slot_mut(c)?.link = Link::Idle;
        Ok(())
    }
    /// Read a connected mailbox's command and response error registers.
    pub fn peer_errors(
        &mut self,
        h: &(impl Diag + ?Sized),
        c: Client,
        index: usize,
    ) -> Result<(u32, u32)> {
        self.running()?;
        if index >= NUM_EXT_MAILBOXES
            || !matches!(self.link_state(c)?,Link::Active(m) if m&(1<<index)!=0)
        {
            return Err(Invalid::Peer.into());
        }
        self.external[index]
            .as_ref()
            .ok_or(Invalid::Peer)?
            .mailbox
            .errors()
            .map_err(|e| self.fail(h, queue(e)))
    }
    /// Close after the peer has confirmed unlink, drained work and
    /// detached all of its queue mappings.
    pub async fn disconnect<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        c: Client,
    ) -> Result<()> {
        self.running()?;
        let Link::Active(mask) = self.link_state(c)? else {
            return Err(Invalid::Peer.into());
        };
        if self.in_flight(c) != 0 {
            return Err(Invalid::Busy.into());
        }
        let bits = hardware_mask(mask).ok_or(Invalid::Peer)?;
        self.slot_mut(c)?.link = Link::Closing(mask);
        enter(h, &mut self.state, State::Updating);
        let result = match self.command(h, p, Request::Close(bits)).await {
            Ok(_) => self.withdraw(h, c, mask),
            Err(e @ Error::Device(Fault::Status(_))) => {
                self.slot_mut(c)?.link = Link::Active(mask);
                Err(e)
            }
            Err(e) => Err(e),
        };
        self.updated(h, result)
    }
    /// Acknowledge an external processor's confirmed reset or unlink
    /// during fault recovery. Local CPU reset alone cannot stop a DSP.
    pub fn peer_halted(&mut self, h: &(impl Barrier + ?Sized), c: Client) -> Result<()> {
        self.halted()?;
        if self.link_state(c)? == Link::Idle {
            return Err(Invalid::Peer.into());
        }
        h.fence(Fence::Full);
        self.slot_mut(c)?.link = Link::Idle;
        Ok(())
    }
}
