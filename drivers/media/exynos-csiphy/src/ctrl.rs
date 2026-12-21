//! Shared PMU isolation and per-port lifecycle. Linux
//! `__set_phy_state`, `__set_phy_share` and `__set_phy_cfg`.
use crate::{
    Error, Fault, Invalid, Plan, Profile, Result, Settle, Trim, lanes, regs as r, wire::Bias,
};
/// Staged C-PHY ports with a shared isolation vote.
pub mod trio;
use core::time::Duration;
use csi2::Link;
use hw::{Diag, Mmio, Sleep, Window, lifecycle::enter, time::us, wait};

/// Fixed delays surrounding modern receiver calibration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Time with lanes disabled before changing bias or analog settings.
    pub discharge: Duration,
    /// Time after the final slice enable before releasing reset.
    pub stabilize: Duration,
}
impl Timeouts {
    /// Lower bounds from `usleep_range` in Linux receiver setup.
    pub const LINUX: Self = Self {
        discharge: us(200),
        stabilize: us(200),
    };
}
impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Options for a complete isolation domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Config {
    /// Another owner programs shared bias and checks mode compatibility.
    /// Leave false for one exclusively owned analog domain.
    pub external_bias: bool,
    /// Delay bounds.
    pub timeouts: Timeouts,
}

/// Stage of one receiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Mapped, no vote.
    Attached,
    /// Holding an isolation bypass vote, including after a failed release.
    Powered,
    /// Calibrating. If interrupted, call [`Controller::stop`].
    Configuring,
    /// Ready to receive a link.
    Running,
    /// Stopped and no vote.
    Stopped,
    /// A register failed verification. Call [`Controller::stop`].
    Failed,
    /// Read from an absent mapping. [`Controller::stop`] now only releases power.
    Gone,
}
hw::staged! {State{
    Attached=>Attached,Powered=>Handoff,Configuring=>Reset,Running=>Running,
    Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
}}

/// One receiver with a clock mapping, a mapping starting at data zero
/// and an optional active-low reset bit in a shared register.
pub struct Channel<M> {
    profile: Profile,
    clock: M,
    data: M,
    reset: Option<u8>,
}
impl<M> Channel<M> {
    /// Supply two windows separately, including on split layouts.
    pub const fn new(profile: Profile, clock: M, data: M, reset: Option<u8>) -> Self {
        Self {
            profile,
            clock,
            data,
            reset,
        }
    }
    /// Selected hardware revision.
    #[must_use]
    pub const fn profile(&self) -> Profile {
        self.profile
    }
    /// Selected reset bit.
    #[must_use]
    pub const fn reset_bit(&self) -> Option<u8> {
        self.reset
    }
    /// Return both mappings.
    pub fn into_inner(self) -> (M, M) {
        (self.clock, self.data)
    }
}
impl<M: Mmio + Clone> Channel<Window<M>> {
    /// Derive both windows from one receiver mapping using [`Profile::origins`].
    pub fn contiguous(profile: Profile, regs: M, reset: Option<u8>) -> Self {
        let (c, d) = profile.origins();
        Self::new(
            profile,
            Window::new(regs.clone(), c),
            Window::new(regs, d),
            reset,
        )
    }
}

/// A single owner for the channels sharing isolation, reset and bias.
/// Supply a callback taking `true` to acquire a bypass vote and `false`
/// to release one. An error must leave the previous vote in effect.
pub struct Controller<M, B, R, F, const N: usize> {
    channels: [Channel<M>; N],
    bias: B,
    sysreg: R,
    gate: F,
    cfg: Config,
    active: u32,
    states: [State; N],
    plans: [Option<Plan>; N],
}

impl<M: Mmio, B: Mmio, R: Mmio, F: FnMut(bool) -> core::result::Result<(), i32>, const N: usize>
    Controller<M, B, R, F, N>
{
    /// Validate channels without accessing the gate or registers.
    pub fn new(
        channels: [Channel<M>; N],
        bias: B,
        sysreg: R,
        gate: F,
        cfg: Config,
    ) -> Result<Self> {
        if !(1..=32).contains(&N) {
            return Err(Invalid::Count.into());
        }
        let mut taken = 0u32;
        for ch in &channels {
            ch.profile.validate()?;
            if let Some(bit) = ch.reset {
                if bit >= 32 || taken & (1 << bit) != 0 {
                    return Err(Invalid::Reset(bit).into());
                }
                taken |= 1 << bit;
            }
        }
        Ok(Self {
            channels,
            bias,
            sysreg,
            gate,
            cfg,
            active: 0,
            states: [State::Attached; N],
            plans: [None; N],
        })
    }
    /// Configuration in effect.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Mask of ports with outstanding votes, indexed by array position.
    #[must_use]
    pub const fn active(&self) -> u32 {
        self.active
    }
    /// Per-port lifecycle.
    pub fn state(&self, id: usize) -> Result<State> {
        self.states
            .get(id)
            .copied()
            .ok_or_else(|| Invalid::Port(id).into())
    }
    /// Configuration owned until shutdown, even after cancellation.
    pub fn plan(&self, id: usize) -> Result<Option<Plan>> {
        self.plans
            .get(id)
            .copied()
            .ok_or_else(|| Invalid::Port(id).into())
    }
    /// Return channels, bias and reset mappings, and the vote callback.
    /// Stop active ports before doing this.
    pub fn into_inner(self) -> ([Channel<M>; N], B, R, F) {
        (self.channels, self.bias, self.sysreg, self.gate)
    }

    /// Acquire a port vote without touching the receiver. This also
    /// implements the isolation-only path exposed by GS `phy_ops`.
    pub fn power_on<H: Diag + ?Sized>(&mut self, h: &H, id: usize) -> Result<()> {
        match self.state(id)? {
            State::Attached | State::Stopped => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        if self.active == 0 {
            (self.gate)(true).map_err(Fault::Power)?;
        }
        self.active |= 1 << id;
        enter(h, &mut self.states[id], State::Powered);
        Ok(())
    }

    fn reset(&self, id: usize, release: bool) -> Result<()> {
        let Some(bit) = self.channels[id].reset else {
            return Ok(());
        };
        let mask = 1 << bit;
        let want = if release { mask } else { 0 };
        lanes::update(&self.sysreg, r::RESET_N, mask, want)?;
        let v = lanes::read(&self.sysreg, r::RESET_N)?;
        if v & mask != want {
            return Err(Fault::Reset(v).into());
        }
        Ok(())
    }

    /// Check shared settings before any port changes. Avoid reprogramming
    /// common words while a sibling is receiving. On 5.4 a new trio
    /// may require one additional write to the C-PHY bias control.
    fn bias_for(&self, p: Plan) -> Result<Option<(Bias, bool)>> {
        let Some(mode) = p.bias() else {
            return Ok(None);
        };
        if self.cfg.external_bias {
            return Ok(None);
        }
        let mut common = true;
        let mut need = true;
        for (state, plan) in self.states.iter().zip(&self.plans) {
            let Some(other) = plan.and_then(Plan::bias) else {
                continue;
            };
            if *state != State::Running || !mode.compatible(other) {
                return Err(Invalid::Busy.into());
            }
            common = false;
            if other == mode || mode == Bias::V54 {
                need = false;
            }
        }
        Ok(need.then_some((mode, common)))
    }

    fn fail<H: Diag + ?Sized>(&mut self, h: &H, id: usize, e: Error) -> Error {
        enter(
            h,
            &mut self.states[id],
            if e == Error::Gone {
                State::Gone
            } else {
                State::Failed
            },
        );
        e
    }

    async fn calibrate<H: Sleep + ?Sized>(
        &self,
        h: &H,
        id: usize,
        p: Plan,
        trims: &[Trim],
        bias: Option<(Bias, bool)>,
    ) -> Result<()> {
        let ch = &self.channels[id];
        self.reset(id, false)?;
        if p.profile.delayed() {
            lanes::disable(&ch.clock, &ch.data, p)?;
            wait::delay(h, self.cfg.timeouts.discharge).await;
        }
        if let Some((mode, common)) = bias {
            lanes::bias(&self.bias, mode, common)?;
        }
        lanes::configure(&ch.clock, &ch.data, p, trims)?;
        if p.profile.delayed() {
            wait::delay(h, self.cfg.timeouts.stabilize).await;
        }
        self.reset(id, true)
    }

    /// Acquire power if needed and bring up a receiver.
    pub async fn start<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: usize,
        link: Link,
        settle: Settle,
    ) -> Result<()> {
        self.start_with(h, id, link, settle, &[]).await
    }

    /// Validate every trim and mode before acquiring power. Once programming
    /// begins, errors and cancellation retain a vote until [`Self::stop`].
    pub async fn start_with<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        id: usize,
        link: Link,
        settle: Settle,
        trims: &[Trim],
    ) -> Result<()> {
        let state = self.state(id)?;
        match state {
            State::Attached | State::Stopped | State::Powered => {}
            State::Gone => return Err(Error::Gone),
            _ => return Err(Invalid::State.into()),
        }
        let p = Plan::new(self.channels[id].profile, link, settle)?;
        for t in trims {
            t.validate(p)?;
        }
        let bias = self.bias_for(p)?;
        if state != State::Powered {
            self.power_on(h, id)?;
        }
        self.plans[id] = Some(p);
        enter(h, &mut self.states[id], State::Configuring);
        self.calibrate(h, id, p, trims, bias)
            .await
            .map_err(|e| self.fail(h, id, e))?;
        enter(h, &mut self.states[id], State::Running);
        Ok(())
    }

    /// Assert reset, disable owned lanes and release the isolation vote.
    /// Safe to retry after a verification or service failure. After removal,
    /// call only once the caller has revoked the data path. No further MMIO
    /// to the removed receiver occurs. Its state remains [`State::Gone`].
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H, id: usize) -> Result<()> {
        let state = self.state(id)?;
        let bit = 1 << id;
        if self.active & bit == 0 {
            return Ok(());
        }
        if state != State::Gone
            && let Some(p) = self.plans[id]
        {
            let ch = &self.channels[id];
            self.reset(id, false)
                .and_then(|()| lanes::disable(&ch.clock, &ch.data, p))
                .map_err(|e| self.fail(h, id, e))?;
            enter(h, &mut self.states[id], State::Powered);
        }
        self.plans[id] = None;
        if self.active == bit {
            (self.gate)(false).map_err(Fault::Power)?;
        }
        self.active &= !bit;
        if state != State::Gone {
            enter(h, &mut self.states[id], State::Stopped);
        }
        Ok(())
    }
}
