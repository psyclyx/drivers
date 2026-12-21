//! Staged GS three-trio camera PHY. Linux `zumapro-ispfe.c`,
//! ispfe_hw_get, ispfe_slice_cfg, ispfe_phy_up, ispfe_combo_up,
//! ispfe_link_up and ispfe_phy_down.
//!
//! The two receiver ports may share analog circuitry. Both stay
//! reserved for the whole stream. The caller owns both CSIS links,
//! front-end setup, tuning, clocks and any sensor routing.
use super::{Channel, Config, Controller, State};
use crate::{Error, Fault, Invalid, Profile, Result, lanes, regs as r};
use core::time::Duration;
use csi2::{Link, Phy};
use hw::{Diag, Mmio, Reg, Sleep, Window, lifecycle::enter, wait::Delay};

/// Common fields programmed into all three data slices on one port.
/// Use only tuning qualified for the specific receiver and symbol rate.
/// Each value is the low half of the corresponding control word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrioTuning {
    /// GNR_CON1.
    pub general: u16,
    /// ANA_CON0 through ANA_CON7.
    pub analog: [u16; 8],
    /// TIME_CON0 and TIME_CON1.
    pub timing: [u16; 2],
    /// CRC_DLY_CON0, CRC_CON1 and CRC_CON2.
    pub framing: [u16; 3],
    /// CRC_DLY_CON3.
    pub recovery: u16,
}

/// Paired port that can deliver a different link geometry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Companion {
    /// Index in this isolation domain. Both ports must be idle.
    pub port: usize,
    /// Tuning for this port's three data slices.
    pub tuning: TrioTuning,
    /// Minimum lock time after enabling the companion CSIS receiver.
    /// The published Linux sequence uses 50 ms.
    pub settle: Duration,
}

/// Per-route setup. Contains no fixed routing or calibration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrioSetup {
    /// General control of the primary port's clock slot. Keep the
    /// clock enable bit clear for C-PHY.
    pub clock: u16,
    /// Tuning for the primary port.
    pub tuning: TrioTuning,
    /// Optional shared analog port with a distinct reset and receiver.
    pub companion: Option<Companion>,
}

/// A reservation belongs to the primary port from preparation to stop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrioPhase {
    /// Isolation held, configuring analog controls.
    Preparing,
    /// Ready for front-end setup with both lane groups off.
    Prepared,
    /// Companion enabled. Configure the paired CSIS link.
    Paired,
    /// Waiting for companion lock. Resume the same wait or stop.
    Settling,
    /// Companion settled. Configure the primary CSIS link.
    Locked,
    /// All three primary trios active.
    Running,
    /// Draining a lock wait, holding reset or releasing power. Retry stop.
    Stopping,
    /// Hardware error. Stop before reuse.
    Failed,
    /// Registers unavailable. Revoke data paths before stopping.
    Gone,
}
hw::staged! {TrioPhase {
    Preparing=>Reset, Prepared=>Configured,Paired=>Configured, Settling=>Configured,
    Locked=>Configured, Running=>Running, Stopping=>Handoff,Failed=>Failed,Gone=>Failed,
}}

struct Route {
    phase: TrioPhase,
    companion: Option<usize>,
    settle: Duration,
    wait: Delay,
    lock_needed: bool,
    // Armed before the first primary reset change. Failed bias writes
    // have not touched any port and require isolation release alone.
    touched: bool,
}
impl Route {
    async fn finish<H: Sleep + ?Sized>(&mut self, h: &H) {
        if self.lock_needed {
            if !self.wait.pending() {
                self.wait.arm(h.now(), self.settle);
            }
            self.wait.finish(h).await;
            self.lock_needed = false;
        }
    }
}

/// Owner for calibrated GS three-trio receivers. One instance covers
/// every port sharing a bias window and an isolation vote. Serialize
/// all SYSREG writes, including those by other users.
pub struct Trios<M, B, R, F, const N: usize> {
    core: Controller<Window<M>, B, R, F, N>,
    shared: [u16; 6],
    routes: [Option<Route>; N],
}

pub(crate) fn claim(count: usize, active: u32, id: usize, companion: Option<usize>) -> Result<u32> {
    let bit = |i: usize| {
        if i < count && i < 32 {
            Ok(1u32 << i)
        } else {
            Err(Invalid::Port(i))
        }
    };
    let mut mask = bit(id)?;
    if let Some(peer) = companion {
        if id == peer {
            return Err(Invalid::Busy.into());
        }
        mask |= bit(peer)?;
    }
    if mask & active != 0 {
        return Err(Invalid::Busy.into());
    }
    Ok(mask)
}

fn set(m: &impl Mmio, reg: Reg<u32>, value: u16) -> Result<()> {
    m.write(reg, u32::from(value));
    lanes::verify(m, reg, 0xffff, u32::from(value))
}

fn configure(data: &impl Mmio, tuning: TrioTuning) -> Result<()> {
    for i in 0..3 {
        let m = &Window::new(data, i * 0x100);
        set(m, r::GNR0, 0)?;
        set(m, r::GNR1, tuning.general)?;
        for (j, word) in tuning.analog.into_iter().enumerate() {
            set(m, r::ANA.at(j, 4), word)?;
        }
        set(m, r::TIME0, tuning.timing[0])?;
        set(m, r::TIME1, tuning.timing[1])?;
        set(m, r::DESKEW0, 0)?;
        set(m, r::DESKEW4, 0)?;
        for (reg, word) in [r::CRC0, r::CRC1, r::CRC2].into_iter().zip(tuning.framing) {
            set(m, reg, word)?;
        }
        set(m, r::CDR, tuning.recovery)?;
    }
    Ok(())
}

fn gates(data: &impl Mmio, value: u16) -> Result<()> {
    for i in 0..3 {
        set(data, r::GNR0.at(i, 0x100), value)?;
    }
    Ok(())
}

impl<M: Mmio, B: Mmio, R: Mmio, F: FnMut(bool) -> core::result::Result<(), i32>, const N: usize>
    Trios<M, B, R, F, N>
{
    /// Attach consecutive slice windows and their active-low reset
    /// bit numbers. Each port starts with its clock slot, followed by
    /// three 0x100-byte data slices. Provide six shared bias words
    /// and a callback with the same isolation contract as [Controller].
    /// All ports must be idle with their resets asserted on entry.
    pub fn new(ports: [(M, u8); N], bias: B, sysreg: R, gate: F, shared: [u16; 6]) -> Result<Self>
    where
        M: Clone,
    {
        let channels = ports.map(|(m, bit)| {
            Channel::new(
                Profile::External,
                Window::new(m.clone(), 0),
                Window::new(m, 0x100),
                Some(bit),
            )
        });
        let core = Controller::new(channels, bias, sysreg, gate, Config::default())?;
        Ok(Self {
            core,
            shared,
            routes: [const { None }; N],
        })
    }

    /// Mask of physical ports with outstanding isolation votes.
    #[must_use]
    pub const fn active(&self) -> u32 {
        self.core.active()
    }

    /// Phase by primary port. A companion is managed only through
    /// its primary. Free ports and companions return `None`.
    pub fn phase(&self, id: usize) -> Result<Option<TrioPhase>> {
        Ok(self
            .routes
            .get(id)
            .ok_or(Invalid::Port(id))?
            .as_ref()
            .map(|r| r.phase))
    }

    fn route(&mut self, id: usize) -> Result<&mut Route> {
        self.routes
            .get_mut(id)
            .ok_or(Invalid::Port(id))?
            .as_mut()
            .ok_or_else(|| Invalid::State.into())
    }

    fn failed<H: Diag + ?Sized>(&mut self, h: &H, id: usize, e: Error) -> Error {
        let Some(r) = self.routes[id].as_mut() else {
            return e;
        };
        let gone = e == Error::Gone;
        if gone {
            self.core.fail(h, id, e);
            if let Some(peer) = r.companion {
                self.core.fail(h, peer, e);
            }
        }
        enter(
            h,
            &mut r.phase,
            if gone {
                TrioPhase::Gone
            } else {
                TrioPhase::Failed
            },
        );
        e
    }

    /// Acquire both ports together, program shared bias on the first
    /// vote, release the primary reset and stage all trios disabled.
    /// Independent ports can be prepared together before configuring
    /// the front end. A programming failure retains
    /// both reservations for [Self::stop].
    pub fn prepare<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        id: usize,
        link: Link,
        setup: &TrioSetup,
    ) -> Result<()> {
        let lanes = link.lanes();
        if lanes.phy() != Phy::Cphy || lanes.count() != 3 || !lanes.is_identity() {
            return Err(Invalid::Lanes.into());
        }
        if setup.clock & 1 != 0 {
            return Err(Invalid::Trim.into());
        }
        if setup
            .companion
            .is_some_and(|p| p.settle.is_zero() || p.settle.as_nanos() > u128::from(u64::MAX))
        {
            return Err(Invalid::Interval.into());
        }
        let peer = setup.companion.map(|p| p.port);
        let first = self.active() == 0;
        let mask = claim(N, self.active(), id, peer)?;
        if self
            .routes
            .iter()
            .flatten()
            .any(|r| !matches!(r.phase, TrioPhase::Prepared | TrioPhase::Running))
        {
            return Err(Invalid::Busy.into());
        }
        for (i, s) in self.core.states.iter().enumerate() {
            if mask & (1 << i) != 0 && *s == State::Gone {
                return Err(Error::Gone);
            }
        }
        self.core.power_on(h, id)?;
        if let Some(peer) = peer {
            // Both slots were checked before acquiring the shared gate.
            self.core.power_on(h, peer)?;
        }
        self.routes[id] = Some(Route {
            phase: TrioPhase::Preparing,
            companion: peer,
            settle: setup.companion.map_or(Duration::ZERO, |p| p.settle),
            wait: Delay::new(),
            lock_needed: false,
            touched: false,
        });
        self.stage(id, first, setup)
            .map_err(|e| self.failed(h, id, e))?;
        enter(h, &mut self.route(id)?.phase, TrioPhase::Prepared);
        Ok(())
    }
    fn stage(&mut self, id: usize, first: bool, setup: &TrioSetup) -> Result<()> {
        // Keep a live sibling untouched. A companion has to remain in
        // reset while the primary's shared analog path is configured.
        let reset = lanes::read(&self.core.sysreg, r::RESET_N)?;
        for i in [Some(id), setup.companion.map(|p| p.port)]
            .into_iter()
            .flatten()
        {
            if self.core.channels[i]
                .reset_bit()
                .is_some_and(|bit| reset & (1 << bit) != 0)
            {
                return Err(Fault::Reset(reset).into());
            }
        }
        if first {
            for (i, v) in self.shared.into_iter().enumerate() {
                lanes::set_bias(&self.core.bias, r::TRIO_CTRL.at(i, 4), v.into())?;
            }
        }
        self.route(id)?.touched = true;
        self.core.reset(id, true)?;
        let ch = &self.core.channels[id];
        set(&ch.clock, r::GNR0, setup.clock)?;
        configure(&ch.data, setup.tuning)?;
        if let Some(p) = setup.companion {
            configure(&self.core.channels[p.port].data, p.tuning)?;
        }
        Ok(())
    }

    /// Release the reserved companion reset and enable its lanes.
    /// Start the paired receiver before calling [Self::lock].
    pub fn enable_pair<H: Diag + ?Sized>(&mut self, h: &H, id: usize) -> Result<()> {
        let slot = self.route(id)?;
        let peer = slot.companion.ok_or(Invalid::State)?;
        if slot.phase != TrioPhase::Prepared {
            return Err(Invalid::State.into());
        }
        self.core
            .reset(peer, true)
            .map_err(|e| self.failed(h, id, e))?;
        self.route(id)?.lock_needed = true;
        gates(&self.core.channels[peer].data, 1).map_err(|e| self.failed(h, id, e))?;
        enter(h, &mut self.route(id)?.phase, TrioPhase::Paired);
        Ok(())
    }

    /// Wait for the lock interval from the paired receiver's startup.
    /// A dropped wait retains the absolute deadline, including on stop.
    pub async fn lock<H: Sleep + Diag + ?Sized>(&mut self, h: &H, id: usize) -> Result<()> {
        let r = self.route(id)?;
        if !matches!(r.phase, TrioPhase::Paired | TrioPhase::Settling) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut r.phase, TrioPhase::Settling);
        r.finish(h).await;
        enter(h, &mut r.phase, TrioPhase::Locked);
        Ok(())
    }

    /// Enable primary data lanes after configuring the primary CSIS
    /// receiver. Only a paired port requires [Self::lock].
    pub fn enable<H: Diag + ?Sized>(&mut self, h: &H, id: usize) -> Result<()> {
        let r = self.route(id)?;
        let expected = if r.companion.is_some() {
            TrioPhase::Locked
        } else {
            TrioPhase::Prepared
        };
        if r.phase != expected {
            return Err(Invalid::State.into());
        }
        gates(&self.core.channels[id].data, 3).map_err(|e| self.failed(h, id, e))?;
        enter(h, &mut self.route(id)?.phase, TrioPhase::Running);
        Ok(())
    }

    fn shutdown(&self, id: usize, peer: Option<usize>) -> Result<()> {
        let ch = &self.core.channels[id];
        gates(&ch.data, 0)?;
        set(&ch.clock, r::GNR0, 0)?;
        self.core.reset(id, false)?;
        if let Some(peer) = peer {
            gates(&self.core.channels[peer].data, 0)?;
            self.core.reset(peer, false)?;
        }
        Ok(())
    }

    /// Quiesce sources and both CSIS links first. Finish any outstanding
    /// lock wait, gate the primary before the companion and return their
    /// votes. Retry stop on interrupted waits, gate readback or power
    /// service failure. After removal, revoke both paths externally
    /// before releasing the votes. No more receiver MMIO then occurs.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H, id: usize) -> Result<()> {
        if self.phase(id)?.is_none() {
            return if self.active() & (1 << id) == 0 {
                Ok(())
            } else {
                Err(Invalid::State.into())
            };
        }
        let r = self.route(id)?;
        let peer = r.companion;
        let gone = r.phase == TrioPhase::Gone;
        if !gone {
            enter(h, &mut r.phase, TrioPhase::Stopping);
        }
        r.finish(h).await;
        if !gone && r.touched {
            self.shutdown(id, peer).map_err(|e| self.failed(h, id, e))?;
            self.route(id)?.touched = false;
        }
        if let Some(peer) = peer {
            self.core.stop(h, peer)?;
        }
        self.core.stop(h, id)?;
        self.routes[id] = None;
        Ok(())
    }
}
