//! WCN3990 Wi-Fi Data Interface v2 for Qualcomm IPA.
//!
//! ## Ownership
//!
//! [`Offload`] owns the CE5 source and all accelerator buffers apart
//! from the HTT RX pool, which remains with [`htt::Data`]. GSI owns
//! the producer register while linked. Firmware and IPA share the
//! packet slots directly. Host HTT IDs and offload IDs are disjoint.
//!
//! ## Bring-up and teardown
//!
//! Allocate the six buffers according to [`Config::layout`], then
//! [`Offload::prepare_for`]. Use [`Offload::ipa_plan`] to translate
//! shared WLAN pages into IPA and [`Resources::peers`] to create both
//! external endpoints. [`DoorbellPlan`] maps the two GSI transfer
//! words back into WLAN. Activate both [`iommu::lease::Lease`]s
//! before DMA. [`Offload::bind`]
//! reserves CE5 and publishes the resource command once HTT is up.
//! Start GSI and the endpoints before [`Offload::enable`]. Use
//! [`crate::wmi::Request::Ipa`] for vdev RX steering.
//!
//! Quiesce users and request [`Offload::pause`] before pausing GSI
//! and entering target sleep. Resume GSI before re-enabling firmware.
//! Reset or isolate both DMA masters before releasing any mapping,
//! including the shared HTT pool, its pointers and all doorbells.
//! The configuration persists until remote reset.
//!
//! ## Concurrency
//!
//! Serialize with HTT and WMI. Pass side traffic from asynchronous
//! waits to [`crate::wmi::Management::observe`] and other consumers.
//! Alternatively [`Offload::submit`] and [`Offload::observe`] integrate
//! with normal polling. [`Response::Reached`] is unsolicited.
//!
//! linux: qcacld-3.0/core/dp/txrx/ol_txrx_ipa.c,
//! components/ipa/core/src/wlan_ipa_core.c and htt/htt_h2t.c.

mod mapping;
mod resources;
pub use mapping::{DoorbellPlan, IpaMapping};
pub mod wire;
pub use resources::{
    Aliases, Buffers, CE_DOORBELL, Config, Doorbells, ENGINE, INDICES, Layout, Peers, Resources,
    SLOT,
};
pub use wire::{Count, Request, Response, Sharing, Stats};

use crate::{
    Controller, Fault, Invalid, Result, Rx, Service, Unsupported, Wait, ce,
    error::{PROTOCOL, STATE},
    htt, regs as r,
};
use hw::{Barrier, BusAddr, Diag, DmaBuffer, Hal, Mmio, lifecycle::enter};

/// Last confirmed state. An outstanding request is recorded separately.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Buffers have been validated.
    Attached,
    /// DMA templates ready, no registers programmed.
    Prepared,
    /// CE5 has been programmed. HTT resources have yet to be published.
    Binding,
    /// Both firmware paths are suspended.
    Configured,
    /// Only TX is active, on the way up or down.
    Transmit,
    /// Both paths are active.
    Running,
    /// CE5 programming failed, reset or isolation is required.
    Failed,
    /// Firmware and GSI were stopped or isolated.
    Stopped,
}
hw::staged! {State{
    Attached=>Attached,Prepared=>Configured,Binding=>Handoff,Configured=>Configured,
    Transmit=>Handoff,Running=>Running,Failed=>Failed,Stopped=>Stopped,
}}

/// The controller holds this reservation even across target sleep.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Lease {
    ce: BusAddr,
    state: State,
    pending: bool,
}
impl Lease {
    pub(crate) fn busy(self) -> bool {
        self.pending || self.state != State::Configured
    }
    pub(crate) fn running(self) -> bool {
        !self.pending && self.state == State::Running
    }
}

fn program(m: &impl Mmio, ring: hw::Segment) -> Result<()> {
    // linux: ce_assignment.h, CE5 polled source. The prefilled
    // completion ring starts at zero, so a stale cursor needs reset.
    if ce::read(m, r::CURRENT_SRRI.at(ENGINE, r::STRIDE))? != 0
        || ce::read(m, r::SR_WR_INDEX.at(ENGINE, r::STRIDE))? != 0
    {
        return Err(Fault::Pending(ENGINE as u8).into());
    }
    m.write(r::HOST_IE.at(ENGINE, r::STRIDE), 0);
    m.write(r::MISC_IE.at(ENGINE, r::STRIDE), 0);
    ce::program(m, ENGINE, ring.addr.0, ring.len / 16, Some(512))?;
    if ce::read(m, r::SR_SIZE.at(ENGINE, r::STRIDE))? != ring.len / 16 {
        return Err(PROTOCOL);
    }
    Ok(())
}

/// Optional acceleration owner. Use one per firmware epoch.
pub struct Offload<D> {
    session: Option<crate::ctrl::Session>,
    buffers: Buffers<D>,
    cfg: Config,
    areas: Resources,
    state: State,
    bells: Option<Doorbells>,
    pending: Option<Request>,
    minor: u8,
}
impl<D: DmaBuffer> Offload<D> {
    /// Check all sizes and mappings without memory traffic.
    pub fn new<const N: usize>(
        buffers: Buffers<D>,
        cfg: Config,
        data: &htt::Data<D, N>,
    ) -> Result<Self> {
        let areas = buffers.validate(cfg, data)?;
        Ok(Self {
            buffers,
            session: None,
            cfg,
            areas,
            state: State::Attached,
            bells: None,
            pending: None,
            minor: 0,
        })
    }
    /// Current lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Request sent and awaiting acknowledgement, including after
    /// cancellation or a wait timeout.
    pub const fn pending(&self) -> Option<Request> {
        self.pending
    }
    /// Regions to pin in the accelerator's address space.
    pub const fn resources(&self) -> Resources {
        self.areas
    }
    /// Check all device-owned WLAN mappings before writing any template.
    /// Requires the active HTT session used during construction.
    pub fn prepare_for<M: Mmio, const N: usize>(
        &mut self,
        c: &Controller<M, D>,
        data: &htt::Data<D, N>,
        h: &(impl Barrier + Diag + ?Sized),
    ) -> Result<()> {
        if c.state() != crate::State::Running
            || c.wdi.is_some()
            || self.areas.receive != data.receive_slots()
        {
            return Err(STATE);
        }
        c.check_data(data)?;
        for segment in self.areas.exclusive() {
            c.check_payload(segment)?;
        }
        self.prepare(h)
    }
    /// Initialize the ring and buffer headers while both devices
    /// are idle. This does not publish any addresses to hardware.
    /// The caller guarantees disjoint storage from CE and WMI when
    /// preparing before startup. For a live session use [`Self::prepare_for`].
    pub fn prepare(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.buffers.prepare(self.cfg, self.areas, h);
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    fn lease(&self) -> Lease {
        Lease {
            ce: self.areas.ce.addr,
            state: self.state,
            pending: self.pending.is_some(),
        }
    }
    fn bound<M: Mmio>(&self, c: &Controller<M, D>) -> Result<()> {
        c.check_owner(self.session.ok_or(STATE)?)?;
        if c.state() != crate::State::Running || c.wdi.is_none_or(|l| l.ce != self.areas.ce.addr) {
            return Err(STATE);
        }
        Ok(())
    }
    /// Program CE5 and register the shared resources with the target.
    /// HTT 3.17 introduced the second receive ring. If submission was
    /// interrupted, retry with the same doorbells. Configuration has
    /// no acknowledgement. HTT preserves order with subsequent requests.
    pub async fn bind<M: Mmio, const N: usize>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        data: &htt::Data<D, N>,
        bells: Doorbells,
        scratch: &mut [u8],
        deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        if c.state() != crate::State::Running
            || !data.active()
            || self.buffers.validate(self.cfg, data)? != self.areas
        {
            return Err(STATE);
        }
        c.check_data(data)?;
        let v = data.version().ok_or(STATE)?;
        if v.major != 3 || v.minor < 17 {
            return Err(Unsupported::Version.into());
        }
        if scratch.len() < crate::target::FRAME {
            return Err(Invalid::Space.into());
        }
        self.areas.check_bells(bells)?;
        match self.state {
            State::Prepared if c.wdi.is_none() => {
                c.reserve_offload(self.areas.mappings(bells))?;
                self.session = Some(c.session());
                self.minor = v.minor;
                self.bells = Some(bells);
                if let Err(e) = program(&c.mmio, self.areas.ce) {
                    enter(h, &mut self.state, State::Failed);
                    c.wdi = Some(self.lease());
                    return Err(e);
                }
                enter(h, &mut self.state, State::Binding);
                c.wdi = Some(self.lease());
            }
            State::Binding if self.bells == Some(bells) => self.bound(c)?,
            _ => return Err(STATE),
        }
        let cfg = wire::configure(self.areas, bells);
        c.send_wait(h, Service::Htt, &cfg, scratch, deliver).await?;
        enter(h, &mut self.state, State::Configured);
        c.wdi = Some(self.lease());
        Ok(())
    }

    fn check<M: Mmio>(&self, c: &Controller<M, D>, request: Request) -> Result<()> {
        self.bound(c)?;
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        match (self.state, request) {
            (State::Running, Request::Sharing(_) | Request::Quota(_)) if self.minor < 32 => {
                Err(Unsupported::Version.into())
            }
            (State::Configured, Request::ResumeTx)
            | (State::Transmit, Request::SuspendTx | Request::ResumeRx)
            | (State::Running, Request::SuspendRx | Request::Sharing(_) | Request::Quota(_))
            | (State::Running | State::Configured | State::Transmit, Request::Stats) => Ok(()),
            _ => Err(STATE),
        }
    }

    fn published<M: Mmio>(&mut self, c: &mut Controller<M, D>, request: Request) {
        self.pending = Some(request);
        c.wdi = Some(self.lease());
    }

    /// Nonblocking command submission. Firmware consumes commands in
    /// order. An outstanding command bars target suspend and resubmission.
    pub fn submit<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Barrier + ?Sized),
        request: Request,
    ) -> Result<()> {
        self.check(c, request)?;
        let mut b = [0; 16];
        let n = request.encode(&mut b);
        c.send(h, Service::Htt, &b[..n])?;
        self.published(c, request);
        Ok(())
    }

    /// Apply a parsed HTT response. Return `false` for an unsolicited
    /// quota report. Mismatched acknowledgements leave ownership intact.
    pub fn observe<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Diag + ?Sized),
        response: Response,
    ) -> Result<bool> {
        self.bound(c)?;
        if matches!(response, Response::Reached(_)) {
            return Ok(false);
        }
        let req = self.pending.ok_or(PROTOCOL)?;
        let state = match (req, response) {
            (Request::SuspendTx, Response::Ack(Request::SuspendTx)) => State::Configured,
            (Request::ResumeTx, Response::Ack(Request::ResumeTx))
            | (Request::SuspendRx, Response::Ack(Request::SuspendRx)) => State::Transmit,
            (Request::ResumeRx, Response::Ack(Request::ResumeRx)) => State::Running,
            (Request::Stats, Response::Stats(_))
            | (Request::Sharing(_), Response::Sharing(_))
            | (Request::Quota(_), Response::Quota(..)) => self.state,
            _ => return Err(PROTOCOL),
        };
        if self.state != state {
            enter(h, &mut self.state, state);
        }
        self.pending = None;
        c.wdi = Some(self.lease());
        Ok(true)
    }

    /// Wait for the one outstanding request. An unsolicited threshold
    /// report and all unrelated traffic go to the caller.
    pub async fn finish<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        scratch: &mut [u8],
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<Response> {
        self.bound(c)?;
        let req = self.pending.ok_or(STATE)?;
        let response = c
            .wait_for(
                h,
                scratch,
                Wait::Offload(req.opcode()),
                c.cfg.timeouts.operation,
                |msg| {
                    if let Rx::Htt(b) = msg
                        && b.first() == Some(&0x14)
                    {
                        let response = Response::parse(b)?;
                        if !matches!(response, Response::Reached(_)) {
                            return Ok(Some(response));
                        }
                    }
                    deliver(msg)?;
                    Ok(None)
                },
            )
            .await?;
        self.observe(c, h, response)?;
        Ok(response)
    }

    /// Send and wait. After interruption, check [`Self::pending`]
    /// and continue published work with [`Self::finish`].
    pub async fn issue<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        request: Request,
        scratch: &mut [u8],
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<Response> {
        self.check(c, request)?;
        let mut b = [0; 16];
        let n = request.encode(&mut b);
        c.send_wait(h, Service::Htt, &b[..n], scratch, &mut deliver)
            .await?;
        self.published(c, request);
        self.finish(c, h, scratch, deliver).await
    }

    async fn transition<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        start: bool,
        scratch: &mut [u8],
        mut deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        self.bound(c)?;
        // linux: ol_txrx_ipa.c enables TX before RX. Suspend in reverse
        // order, waiting for each direction before changing the next.
        for _ in 0..2 {
            let next = match (start, self.state) {
                (true, State::Configured) => Request::ResumeTx,
                (true, State::Transmit) => Request::ResumeRx,
                (false, State::Running) => Request::SuspendRx,
                (false, State::Transmit) => Request::SuspendTx,
                (true, State::Running) | (false, State::Configured) if self.pending.is_none() => {
                    return Ok(());
                }
                _ => return Err(STATE),
            };
            if self.pending == Some(next) {
                self.finish(c, h, scratch, &mut deliver).await?;
            } else {
                self.issue(c, h, next, scratch, &mut deliver).await?;
            }
        }
        Ok(())
    }

    /// Enable TX then RX once both GSI channels and IPA endpoints are
    /// ready. Repeat the call after cancellation to resume.
    pub async fn enable<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        scratch: &mut [u8],
        deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        self.transition(c, h, true, scratch, deliver).await
    }

    /// Stop new RX indications then TX, before pausing GSI. This
    /// handshake preserves the lease. Repeat after cancellation.
    pub async fn pause<M: Mmio>(
        &mut self,
        c: &mut Controller<M, D>,
        h: &(impl Hal + ?Sized),
        scratch: &mut [u8],
        deliver: impl FnMut(Rx<'_>) -> Result<()>,
    ) -> Result<()> {
        self.transition(c, h, false, scratch, deliver).await
    }

    /// Reclaim the shared storage after **both** DMA masters have
    /// stopped or been isolated. Pair with [`Controller::after_reset`].
    pub fn after_reset(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        if !matches!(self.state, State::Stopped | State::Attached) {
            self.buffers.reclaim(self.areas, h);
        }
        self.session = None;
        self.bells = None;
        self.pending = None;
        self.minor = 0;
        enter(h, &mut self.state, State::Stopped);
    }

    /// Return the original DMA buffers. Keep them and all alias
    /// mappings pinned until both masters are stopped.
    pub fn into_buffers(self) -> Buffers<D> {
        self.buffers
    }
}
