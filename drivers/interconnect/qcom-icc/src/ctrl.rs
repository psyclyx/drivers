//! Hardware transition order and committed path ownership.
use crate::{
    Bandwidth, Config, Edit, Error, Fabric, Invalid, Path, Plan, Request, Result,
    error::{bus, clock},
    holi::RESOURCES,
    qos,
    vote::{BW, KEEPALIVE},
};
use clock::{Demand, Provider};
use hw::{Diag, Mmio, Sleep, lifecycle::enter};
use rpm::{Rpm, Set, Vote};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No requests.
    Attached,
    /// Establishing arbitration policy.
    Starting,
    /// Accepting clients.
    Running,
    /// Applying a set of new votes.
    Changing,
    /// Withdrawing all requests.
    Stopping,
    /// No remaining requests.
    Stopped,
    /// Recovery required.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Changing => Configured,
        Stopping => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// One interconnect provider spanning the six fabrics. M and S are the
/// memory and system QoS windows. N bounds the number of independent paths.
pub struct Controller<M, S, const N: usize> {
    memory: M,
    system: S,
    cfg: Config,
    state: State,
    boot: bool,
    clients: [Option<Request>; N],
    // The acknowledged state can be ahead of the committed client table
    // when a later clock or RPC fails.
    sent: Plan,
}
impl<M: Mmio, S: Mmio, const N: usize> Controller<M, S, N> {
    /// Validate the policy without touching either aperture.
    pub fn new(memory: M, system: S, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            memory,
            system,
            cfg,
            state: State::Attached,
            boot: true,
            clients: [None; N],
            sent: Plan::OFF,
        })
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last acknowledged values, including partial transitions.
    pub const fn sent(&self) -> &Plan {
        &self.sent
    }
    /// Committed path requests.
    pub const fn clients(&self) -> &[Option<Request>] {
        &self.clients
    }
    async fn clocks<
        B: Rpm + ?Sized,
        C: Provider<B, Id = u16> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
        plan: &Plan,
        phase: Phase,
    ) -> Result<()> {
        for fabric in Fabric::ALL {
            let i = fabric as usize;
            for set in [Set::Sleep, Set::Active] {
                let rate = &mut self.sent.hz[i][set as usize];
                let mut target = plan.rate(fabric, set);
                if phase.prepare()
                    && set == Set::Active
                    && matches!(fabric, Fabric::Bimc | Fabric::System)
                {
                    target = target.max(KEEPALIVE);
                }
                if phase != Phase::Finish {
                    target = target.max(*rate);
                }
                if phase != Phase::Restore && *rate == target {
                    continue;
                }
                let demand = if target == 0 {
                    Demand::Off
                } else {
                    Demand::Rate(u64::from(target))
                };
                c.request(b, h, self.cfg.0[i].clock(set), demand)
                    .await
                    .map_err(clock)?;
                *rate = target;
            }
        }
        Ok(())
    }
    async fn bandwidth<B: Rpm + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        plan: &Plan,
        force: bool,
    ) -> Result<()> {
        for (i, resource) in RESOURCES.into_iter().enumerate() {
            let old = &mut self.sent.average[i];
            let next = plan.average[i];
            let first_active = old[Set::Active as usize] == 0 && next[Set::Active as usize] > 0;
            for set in [Set::Sleep, Set::Active] {
                let slot = set as usize;
                if !force && old[slot] == next[slot] && !(set == Set::Sleep && first_active) {
                    continue;
                }
                b.vote(h, set, resource, &[Vote::wide(BW, next[slot])])
                    .await
                    .map_err(bus)?;
                old[slot] = next[slot];
            }
        }
        Ok(())
    }
    async fn drive<B: Rpm + ?Sized, C: Provider<B, Id = u16> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
        plan: &Plan,
        phase: Phase,
    ) -> Result<()> {
        // Raise before increasing bandwidth. Drop excess clocks only after all
        // reductions have been accepted. Reversing the order can starve DMA.
        self.clocks(b, c, h, plan, phase).await?;
        if phase.prepare() {
            qos::bimc(&self.memory)?;
            qos::system(&self.system)?;
        }
        self.bandwidth(b, h, plan, phase == Phase::Restore).await?;
        self.clocks(b, c, h, plan, Phase::Finish).await
    }
    fn finish<H: Diag + ?Sized>(&mut self, h: &H, r: Result<()>, ok: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { ok } else { State::Failed },
        );
        r
    }
    async fn initialize<
        B: Rpm + ?Sized,
        C: Provider<B, Id = u16> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
        phase: Phase,
    ) -> Result<()> {
        let plan = Plan::calculate(&self.cfg, &self.clients, &[], self.boot)?;
        enter(h, &mut self.state, State::Starting);
        let result = self.drive(b, c, h, &plan, phase).await;
        self.finish(h, result, State::Running)
    }
    /// Establish the boot rates and program all local QoS ports.
    pub async fn start<
        B: Rpm + ?Sized,
        C: Provider<B, Id = u16> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.boot = true;
        self.initialize(b, c, h, Phase::Start).await
    }
    /// Replay the committed clients after a lost or interrupted firmware
    /// update. The clock provider must be ready to receive requests.
    pub async fn restore<
        B: Rpm + ?Sized,
        C: Provider<B, Id = u16> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
    ) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.initialize(b, c, h, Phase::Restore).await
    }
    async fn change<
        B: Rpm + ?Sized,
        C: Provider<B, Id = u16> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
        edits: &[Edit],
        boot: bool,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let plan = Plan::calculate(&self.cfg, &self.clients, edits, boot)?;
        enter(h, &mut self.state, State::Changing);
        let result = self.drive(b, c, h, &plan, Phase::Raise).await;
        if result.is_ok() {
            self.boot = boot;
            for e in edits {
                self.clients[e.client] = e.request;
            }
        }
        self.finish(h, result, State::Running)
    }
    /// Drop temporary maximums once all producers are accounted for.
    pub async fn sync<
        B: Rpm + ?Sized,
        C: Provider<B, Id = u16> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
    ) -> Result<()> {
        self.change(b, c, h, &[], false).await
    }
    /// Replace a batch of slots. No edit is committed until all succeed.
    pub async fn apply<
        B: Rpm + ?Sized,
        C: Provider<B, Id = u16> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
        edits: &[Edit],
    ) -> Result<()> {
        self.change(b, c, h, edits, self.boot).await
    }
    /// Lend one independent client slot to a bandwidth consumer.
    /// Keep the binding fixed until the consumer releases its request.
    pub fn port<'a, C: ?Sized>(
        &'a mut self,
        clocks: &'a mut C,
        client: usize,
        path: Path,
        active_only: bool,
    ) -> Result<Port<'a, M, S, C, N>> {
        if client >= N {
            return Err(Invalid::Client.into());
        }
        Ok(Port {
            fabric: self,
            clocks,
            binding: crate::Binding {
                client,
                path,
                active_only,
            },
        })
    }
    /// Replace one slot, or withdraw it with None.
    pub async fn set<
        B: Rpm + ?Sized,
        C: Provider<B, Id = u16> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
        client: usize,
        request: Option<Request>,
    ) -> Result<()> {
        self.apply(b, c, h, &[Edit { client, request }]).await
    }
    /// Withdraw bandwidth and disable all bus clock requests, including
    /// keepalives. Call only after quiescing clients.
    pub async fn stop<
        B: Rpm + ?Sized,
        C: Provider<B, Id = u16> + ?Sized,
        H: Sleep + Diag + ?Sized,
    >(
        &mut self,
        b: &mut B,
        c: &mut C,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Stopping);
        let result = self.drive(b, c, h, &Plan::OFF, Phase::Raise).await;
        if result.is_ok() {
            self.clients.fill(None);
        }
        self.finish(h, result, State::Stopped)
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Start,
    Restore,
    Raise,
    Finish,
}
impl Phase {
    fn prepare(self) -> bool {
        matches!(self, Self::Start | Self::Restore)
    }
}

/// An independent traffic source bound to a route and power context.
pub struct Port<'a, M, S, C: ?Sized, const N: usize> {
    fabric: &'a mut Controller<M, S, N>,
    clocks: &'a mut C,
    binding: crate::Binding,
}
impl<M: Mmio, S: Mmio, B: Rpm + ?Sized, C: Provider<B, Id = u16> + ?Sized, const N: usize>
    interconnect::Path<B> for Port<'_, M, S, C, N>
{
    type Error = Error;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        bandwidth: Bandwidth,
    ) -> Result<()> {
        let edit = self.binding.edit(bandwidth);
        self.fabric
            .set(bus, self.clocks, h, edit.client, edit.request)
            .await
    }
}
