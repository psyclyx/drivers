//! Per-context mappings, SSMT isolation and virtual mailbox ownership.
//! linux: gxp-vd.c, gxp-gsx01-ssmt.c and gxp-mcu-platform.c.
use crate::{
    CORES, Controller, Error, Fault, Invalid, Result, State,
    error::{resource, route},
    wire::SLICE,
};
use gcip::{
    image::Target,
    kci::{Assignment, Request},
};
use gcip_runtime::{Access, Domain, Grant, Import, Lease, Provider};
use hw::{DmaBuffer, Hal, Mmio, lifecycle::enter};

/// Host authorization for one ordinary client of the protected MCU.
/// The platform grants a distinct PASID and per-context physical pages.
#[derive(Debug, Clone, Copy)]
pub struct Context<'a> {
    /// Nonzero PASID, used as both client ID and SSMT index.
    pub id: u8,
    /// Number of DSP cores requested, from one through three.
    pub cores: u8,
    /// Independent pages for all scratch declarations in wire order.
    pub scratch: &'a [Grant],
    /// Exclusive data grants for this runtime and its peer queues.
    pub payload: &'a [Grant],
}

/// A generational handle. Keep it with the issuing controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Client {
    id: u8,
    slice: u8,
    cores: u8,
    generation: u64,
}
impl Client {
    /// Processor-visible client ID.
    pub const fn id(self) -> u8 {
        self.id
    }
    /// Shared memory slice assigned by the driver.
    pub const fn slice(self) -> u8 {
        self.slice
    }
    /// Number of cores available to this context.
    pub const fn cores(self) -> u8 {
        self.cores
    }
}
/// Offload queue ownership. All non-idle states require the peer to
/// preserve its grants until confirmed unlink or processor quiescence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    /// No peer binding.
    Idle,
    /// Transfer submitted, confirmation outstanding.
    Linking(u32),
    /// Both firmware instances may use the peer queues.
    Active(u32),
    /// Unlink has not yet been confirmed.
    Unlinking(u32),
}
impl Link {
    /// Current or tentatively retained peer identity.
    pub const fn peer(self) -> Option<u32> {
        match self {
            Self::Idle => None,
            Self::Linking(id) | Self::Active(id) | Self::Unlinking(id) => Some(id),
        }
    }
}
pub(crate) struct Slot {
    pub(crate) client: Client,
    pub(crate) link: Link,
    pub(crate) lease: Lease<32>,
}

impl<M: Mmio, D: DmaBuffer, const J: usize, const C: usize> Controller<M, D, J, C> {
    /// All retained clients, including those interrupted during allocation.
    pub fn clients(&self) -> impl Iterator<Item = Client> + '_ {
        self.clients.iter().flatten().map(|slot| slot.client)
    }
    pub(crate) fn slot(&self, c: Client) -> Result<&Slot> {
        self.clients
            .get(usize::from(c.slice))
            .and_then(Option::as_ref)
            .filter(|s| s.client == c)
            .ok_or_else(|| Invalid::Client.into())
    }
    fn slot_mut(&mut self, c: Client) -> Result<&mut Slot> {
        self.clients
            .get_mut(usize::from(c.slice))
            .and_then(Option::as_mut)
            .filter(|s| s.client == c)
            .ok_or_else(|| Invalid::Client.into())
    }
    /// Current offload transition state.
    pub fn link_state(&self, c: Client) -> Result<Link> {
        Ok(self.slot(c)?.link)
    }
    fn reserve(&mut self, request: Context<'_>) -> Result<Client> {
        let id = request.id;
        if self.cfg.clients & gs_ssmt::stream(id) == 0
            || !(1..=CORES as u8).contains(&request.cores)
            || self.clients().any(|c| c.id == id)
        {
            return Err(Invalid::Client.into());
        }
        let installed = self.image.as_ref().ok_or(Invalid::State)?;
        let index = self
            .clients
            .iter()
            .position(Option::is_none)
            .ok_or(Invalid::Capacity)?;
        let mut lease = Lease::new(Target::Dsp, Domain::Client(u16::from(id)));
        for core in &self.memory.cores {
            lease
                .add(core.grant(Access::Read).map_err(resource)?)
                .map_err(resource)?;
        }
        installed
            .layout
            .map(&mut lease, self.memory.shared.physical(), index as u8)?;
        let diagnostics = installed.diagnostics;
        for g in diagnostics
            .logs
            .into_iter()
            .chain([diagnostics.core_dump])
            .flatten()
        {
            lease.add(g).map_err(resource)?;
        }
        if request.scratch.len() > gcip::image::DYNAMIC || request.payload.len() > 32 {
            return Err(Invalid::Capacity.into());
        }
        for &g in request.scratch.iter().chain(request.payload) {
            if self.memory.reserved(g)?
                || self.lease.grants().iter().any(|m| g.aliases(*m))
                || self
                    .clients
                    .iter()
                    .flatten()
                    .any(|s| s.lease.grants().iter().any(|m| g.aliases(*m)))
            {
                return Err(Invalid::Memory.into());
            }
        }
        lease
            .import(&installed.core, Import::Scratch, request.scratch)
            .map_err(resource)?;
        lease.payload(request.payload).map_err(resource)?;
        let generation = self.generation.checked_add(1).ok_or(Invalid::Capacity)?;
        let client = Client {
            id,
            slice: index as u8,
            cores: request.cores,
            generation,
        };
        self.generation = generation;
        self.clients[index] = Some(Slot {
            client,
            link: Link::Idle,
            lease,
        });
        Ok(client)
    }
    /// Bind an ordinary virtual device. The MCU schedules its cores.
    /// A definite firmware rejection rolls back only this context.
    pub async fn open<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        request: Context<'_>,
    ) -> Result<Client> {
        self.running()?;
        let client = self.reserve(request)?;
        enter(h, &mut self.state, State::Updating);
        let result = self.allocate(h, p, client).await;
        self.updated(h, result)
    }
    async fn allocate<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        client: Client,
    ) -> Result<Client> {
        self.memory
            .shared
            .stage(
                h,
                usize::from(client.slice) * SLICE as usize,
                &[],
                SLICE as usize,
            )
            .map_err(resource)?;
        self.slot_mut(client)?
            .lease
            .bind(h, p)
            .await
            .map_err(resource)?;
        for bank in &mut self.routes {
            bank.context(h, client.id, true).map_err(route)?;
        }
        let req = Request::Allocate {
            client: u32::from(client.id),
            slice: client.slice,
            first: true,
            assignment: Assignment::Dsp {
                cores: client.cores,
            },
        };
        match self.command(h, p, req).await {
            Ok(_) => Ok(client),
            Err(e @ Error::Device(Fault::Status(_))) => {
                self.withdraw(h, p, client).await?;
                Err(e)
            }
            Err(e) => Err(e),
        }
    }
    async fn withdraw<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        client: Client,
    ) -> Result<()> {
        for bank in self.routes.iter_mut().rev() {
            bank.context(h, client.id, false).map_err(route)?;
        }
        self.slot_mut(client)?
            .lease
            .release(h, p)
            .await
            .map_err(resource)?;
        self.signals.retired(u32::from(client.id));
        self.clients[usize::from(client.slice)] = None;
        Ok(())
    }
    /// Release the virtual mailbox before dropping stream translations.
    pub async fn close<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        client: Client,
    ) -> Result<()> {
        self.running()?;
        if self.slot(client)?.link != Link::Idle || self.in_flight(client) != 0 {
            return Err(Invalid::Busy.into());
        }
        enter(h, &mut self.state, State::Updating);
        let result = match self
            .command(h, p, Request::Release(u32::from(client.id)))
            .await
        {
            Ok(_) => self.withdraw(h, p, client).await,
            Err(e) => Err(e),
        };
        self.updated(h, result)
    }
    /// Link a prepared TPU client. Both processors must already have
    /// stable mappings for the peer queues. Serialize peer teardown.
    pub async fn link<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        client: Client,
        peer: u32,
    ) -> Result<()> {
        self.running()?;
        if peer == u32::MAX
            || self.slot(client)?.link != Link::Idle
            || self
                .clients
                .iter()
                .flatten()
                .any(|s| s.link.peer() == Some(peer))
            || self.signals.fatal() & gs_ssmt::stream(client.id) != 0
        {
            return Err(Invalid::Client.into());
        }
        self.change_link(h, p, client, peer, true).await
    }
    /// Complete the DSP half of peer teardown before revoking grants.
    pub async fn unlink<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        client: Client,
    ) -> Result<()> {
        self.running()?;
        let Link::Active(peer) = self.slot(client)?.link else {
            return Err(Invalid::Client.into());
        };
        self.change_link(h, p, client, peer, false).await
    }
    async fn change_link<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        p: &mut impl Provider,
        c: Client,
        peer: u32,
        link: bool,
    ) -> Result<()> {
        if self.in_flight(c) != 0 {
            return Err(Invalid::Busy.into());
        }
        let old = self.slot(c)?.link;
        self.slot_mut(c)?.link = if link {
            Link::Linking(peer)
        } else {
            Link::Unlinking(peer)
        };
        enter(h, &mut self.state, State::Updating);
        let result = self
            .command(
                h,
                p,
                Request::Offload {
                    client: u32::from(c.id),
                    peer,
                    link,
                },
            )
            .await;
        self.slot_mut(c)?.link = match result {
            Ok(_) => {
                if link {
                    Link::Active(peer)
                } else {
                    Link::Idle
                }
            }
            Err(Error::Device(Fault::Status(_))) => old,
            Err(e) => return Err(self.fail(h, e)),
        };
        self.updated(h, result.map(|_| ()))
    }
}
