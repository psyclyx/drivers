//! Detachable virtual mailboxes and per-client DMA translations.
//! linux: edgetpu-device-group.c edgetpu_group_activate/deactivate,
//! edgetpu-ikv.c edgetpu_ikv_activate_client.
use crate::{
    Controller, Error, Fault, Invalid, Link, Result, State,
    error::{resource, route},
};
use gcip::{
    image::Target,
    kci::{Assignment, Request},
};
use gcip_runtime::{Domain, Grant, Lease, Provider};
use hw::{DmaBuffer, Hal, Mmio, lifecycle::enter};

/// Request for a dedicated host-domain mailbox.
#[derive(Debug, Clone, Copy)]
pub struct Context<'a> {
    /// Platform-assigned nonzero address space ID.
    pub pasid: u8,
    /// Separate firmware virtual context, from zero to fifteen.
    pub vcid: u8,
    /// Platform-authorized client class. Nonzero denotes first-party access.
    pub privilege: u16,
    /// Non-register client mappings. Keep them reserved while detached.
    pub payload: &'a [Grant],
}

/// Opaque generation-checked client handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Client {
    index: u8,
    pasid: u8,
    vcid: u8,
    privilege: u16,
    generation: u64,
}
impl Client {
    /// Address-space identifier for host-context commands and DSP linkage.
    pub const fn pasid(self) -> u8 {
        self.pasid
    }
    /// Firmware virtual context ID.
    pub const fn vcid(self) -> u8 {
        self.vcid
    }
    /// Externally authorized privilege class.
    pub const fn privilege(self) -> u16 {
        self.privilege
    }
}

pub(crate) struct Slot {
    pub(crate) client: Client,
    pub(crate) active: bool,
    pub(crate) link: Link,
    pub(crate) lease: Lease<32>,
}

pub(crate) fn allowed(
    id: u8,
    vcid: u8,
    privilege: u16,
    clients: u16,
    contexts: u16,
    first_party: u16,
) -> bool {
    id > 0
        && id < 16
        && vcid < 16
        && clients & (1 << id) != 0
        && contexts & (1 << vcid) != 0
        && (privilege == 0 || first_party & (1 << id) != 0)
}

impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize, const F: usize>
    Controller<M, D, J, C, F>
{
    /// All retained clients, including paused and interrupted activations.
    pub fn clients(&self) -> impl Iterator<Item = Client> + '_ {
        self.clients.iter().flatten().map(|s| s.client)
    }
    pub(crate) fn slot(&self, c: Client) -> Result<&Slot> {
        self.clients
            .get(usize::from(c.index))
            .and_then(Option::as_ref)
            .filter(|s| s.client == c)
            .ok_or_else(|| Invalid::Client.into())
    }
    pub(crate) fn slot_mut(&mut self, c: Client) -> Result<&mut Slot> {
        self.clients
            .get_mut(usize::from(c.index))
            .and_then(Option::as_mut)
            .filter(|s| s.client == c)
            .ok_or_else(|| Invalid::Client.into())
    }
    /// Last confirmed activation. New work additionally requires Running
    /// state and a client free of fatal faults.
    pub fn active(&self, c: Client) -> Result<bool> {
        Ok(self.slot(c)?.active)
    }
    /// Fatal client notification or a lockup on its virtual context.
    pub fn faulted(&self, c: Client) -> Result<bool> {
        self.slot(c)?;
        Ok(self.signals.fatal() & (1 << c.pasid) != 0 || self.locked & (1 << c.vcid) != 0)
    }
    pub(crate) fn available(&self, c: Client) -> Result<()> {
        self.running()?;
        if !self.active(c)? || self.faulted(c)? {
            return Err(Invalid::Client.into());
        }
        Ok(())
    }
    fn reserve(&mut self, ctx: Context<'_>) -> Result<Client> {
        let cfg = &self.cfg;
        if !allowed(
            ctx.pasid,
            ctx.vcid,
            ctx.privilege,
            cfg.clients,
            cfg.contexts,
            cfg.privileged,
        ) || self
            .clients()
            .any(|c| c.pasid == ctx.pasid || c.vcid == ctx.vcid)
        {
            return Err(Invalid::Client.into());
        }
        let index = self
            .clients
            .iter()
            .position(Option::is_none)
            .ok_or(Invalid::Capacity)?;
        let image = self.image.as_ref().ok_or(Invalid::State)?;
        let mut lease = Lease::new(Target::Tpu, Domain::Client(u16::from(ctx.pasid)));
        for &g in image.shared.iter().flatten() {
            lease.add(g).map_err(resource)?;
        }
        if ctx.payload.len() > 32 {
            return Err(Invalid::Capacity.into());
        }
        for &g in ctx.payload {
            if image.layout.reserved(g)
                || image.firmware.grants().iter().any(|&m| g.aliases(m))
                || self
                    .clients
                    .iter()
                    .flatten()
                    .any(|s| s.lease.grants().iter().any(|&m| g.aliases(m)))
            {
                return Err(Invalid::Memory.into());
            }
        }
        lease.payload(ctx.payload).map_err(resource)?;
        let generation = self.generation.checked_add(1).ok_or(Invalid::Capacity)?;
        let client = Client {
            index: index as u8,
            pasid: ctx.pasid,
            vcid: ctx.vcid,
            privilege: ctx.privilege,
            generation,
        };
        self.clients[index] = Some(Slot {
            client,
            active: false,
            link: Link::Idle,
            lease,
        });
        self.generation = generation;
        self.clear_faults(client);
        Ok(client)
    }
    fn clear_faults(&mut self, c: Client) {
        self.signals.retired(u32::from(c.pasid));
        self.locked &= !(1 << c.vcid);
    }
    /// Install a new isolated address space and allocate its mailbox.
    /// A firmware refusal rolls back both SSMTs and all mappings.
    pub async fn open<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        ctx: Context<'_>,
    ) -> Result<Client> {
        self.running()?;
        let c = self.reserve(ctx)?;
        enter(h, &mut self.state, State::Updating);
        let result = self.activate(h, p, c, true).await.map(|()| c);
        if matches!(result, Err(Error::Device(Fault::Status(_)))) {
            self.clients[usize::from(c.index)] = None;
            self.clear_faults(c);
        }
        self.updated(h, result)
    }
    async fn activate<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        c: Client,
        first: bool,
    ) -> Result<()> {
        self.slot_mut(c)?.lease.bind(h, p).await.map_err(resource)?;
        for bank in &mut self.routes {
            bank.context(h, c.pasid, true).map_err(route)?;
        }
        let request = Request::Allocate {
            client: u32::from(c.pasid),
            slice: c.vcid,
            first,
            assignment: Assignment::Tpu {
                first_party: c.privilege != 0,
            },
        };
        match self.command(h, p, request).await {
            Ok(_) => {
                let first_active = !self.clients.iter().flatten().any(|s| s.active);
                self.slot_mut(c)?.active = true;
                if first_active {
                    self.arm(h);
                }
                Ok(())
            }
            Err(e @ Error::Device(Fault::Status(_))) => {
                self.detach(h, p, c).await?;
                Err(e)
            }
            Err(e) => Err(e),
        }
    }
    async fn detach<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        c: Client,
    ) -> Result<()> {
        for bank in self.routes.iter_mut().rev() {
            bank.context(h, c.pasid, false).map_err(route)?;
        }
        let slot = self.slot_mut(c)?;
        slot.lease.release(h, p).await.map_err(resource)?;
        let active = core::mem::replace(&mut slot.active, false);
        if active && !self.clients.iter().flatten().any(|s| s.active) {
            self.arm(h);
        }
        Ok(())
    }
    /// Release the mailbox and detach translations, retaining the client
    /// identity and reservation across runtime power loss.
    pub async fn pause<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        c: Client,
    ) -> Result<()> {
        self.running()?;
        if !self.active(c)? {
            return Ok(());
        }
        if self.slot(c)?.link != Link::Idle || self.in_flight(c) != 0 {
            return Err(Invalid::Busy.into());
        }
        enter(h, &mut self.state, State::Updating);
        let result = match self
            .command(h, p, Request::Release(u32::from(c.pasid)))
            .await
        {
            Ok(_) => self.detach(h, p, c).await,
            Err(e) => Err(e),
        };
        self.updated(h, result)
    }
    /// Reattach and allocate with the firmware's first-open bit clear.
    pub async fn resume<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        c: Client,
    ) -> Result<()> {
        self.running()?;
        if self.active(c)? || self.faulted(c)? {
            return Err(Invalid::Client.into());
        }
        enter(h, &mut self.state, State::Updating);
        let result = self.activate(h, p, c, false).await;
        self.updated(h, result)
    }
    /// Release an active or paused client and invalidate its generation.
    pub async fn close<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        c: Client,
    ) -> Result<()> {
        self.pause(h, p, c).await?;
        self.clients[usize::from(c.index)] = None;
        self.clear_faults(c);
        Ok(())
    }
}
