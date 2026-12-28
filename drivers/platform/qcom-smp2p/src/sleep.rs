//! AP sleep-state notification and remote wake requests.
//! Linux: drivers/soc/qcom/smp2p_sleepstate.c. Suspend clears the
//! processor-awake bit. Probe and post-suspend restore it. A rising
//! interrupt extends a timed wake hold independently of the output.
//!
//! Use this handshake once per system suspend, outside the per-CPU
//! low-power votes. Keep the selected wake route enabled across suspend.
//! The caller serializes IPCC dispatch, final pending-IRQ checks, the
//! suspend call and wake replay. A racing wake remains latched even
//! after its timed hold expires, until [`SleepState::resume`].

use crate::{Controller, Edges, Error, Invalid, Result, wire::MAX};
use core::time::Duration;
use hw::{Barrier, Clock, DmaBuffer, Instant, Mmio, time::ms};

/// Linux `PROC_AWAKE_ID`, expressed as a single-bit output mask.
pub const AWAKE: u32 = 1 << 12;

/// The sleep notifier's signal masks and wake timeout. Input and output
/// may be different words and use unrelated bit numbers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// AP-to-remote processor-awake bit.
    pub awake: u32,
    /// Remote-to-AP wake request, rising edge.
    pub wake: u32,
    /// Wake on the falling edge as well.
    pub both: bool,
    /// Minimum time to remain awake after the latest wake interrupt.
    pub hold: Duration,
}

impl Config {
    /// Linux's processor bit and 200 ms wakeup event with a caller-selected
    /// incoming signal mask.
    pub const fn linux(wake: u32) -> Self {
        Self {
            awake: AWAKE,
            wake,
            both: false,
            hold: ms(200),
        }
    }
    /// The same with both edges, as the 6.12 kernel of SM8850 asks for.
    pub const fn canoe(wake: u32) -> Self {
        let mut cfg = Self::linux(wake);
        cfg.both = true;
        cfg
    }
    /// Add the wake subscription, retaining other clients' masks.
    pub const fn edges(self, other: Edges) -> Edges {
        Edges {
            rising: other.rising | self.wake,
            falling: if self.both {
                other.falling | self.wake
            } else {
                other.falling & !self.wake
            },
            enabled: other.enabled | self.wake,
        }
    }
}

/// State of the suspend notifier, independent of peer startup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// No output owned.
    Detached,
    /// The processor-awake bit is set.
    Awake,
    /// Preparation cleared the bit.
    Prepared,
    /// A wake request arrived during suspend or preparation.
    Interrupted,
}

const STATE: Error = Error::Invalid(Invalid::State);
const CONFIG: Error = Error::Invalid(Invalid::Config);

/// One suspend notifier. Use the same processor pair and subscription
/// indices for all accesses. Stop before withdrawing the underlying SMEM
/// entry. A remote reset leaves the AP's local output unchanged.
pub struct SleepState {
    config: Config,
    input: u8,
    output: u8,
    phase: Phase,
    until: Instant,
}
impl SleepState {
    /// Bind subscription and local output indices. Publish nothing yet.
    pub const fn new(input: u8, output: u8, config: Config) -> Result<Self> {
        if input as usize >= MAX || output as usize >= MAX {
            return Err(Error::Invalid(Invalid::Index));
        }
        if !config.awake.is_power_of_two()
            || !config.wake.is_power_of_two()
            || config.hold.is_zero()
        {
            return Err(CONFIG);
        }
        Ok(Self {
            input,
            output,
            config,
            phase: Phase::Detached,
            until: Instant::ZERO,
        })
    }

    /// Suspend and ownership status.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Time left on the latest wakeup event. An expired hold is zero.
    pub const fn remaining(&self, now: Instant) -> Duration {
        self.until.since(now)
    }
    /// An active hold blocks fresh suspend. An interrupted suspend must
    /// be unwound even if the interrupt's hold has expired.
    pub const fn pending(&self, now: Instant) -> bool {
        matches!(self.phase, Phase::Interrupted) || !self.remaining(now).is_zero()
    }

    fn check<M: Mmio>(&self, c: &Controller<M>) -> Result<()> {
        let edges = c.edges(self.input)?;
        if edges != self.config.edges(edges) {
            return Err(CONFIG);
        }
        Ok(())
    }
    fn publish<M: Mmio>(
        &self,
        c: &Controller<M>,
        h: &(impl Barrier + ?Sized),
        mem: &mut impl DmaBuffer,
        awake: bool,
    ) -> Result<()> {
        let mask = self.config.awake;
        c.update(h, mem, self.output, mask, if awake { mask } else { 0 })?;
        Ok(())
    }
    /// Publish the awake state at attach. The controller's output table
    /// must be active. Configure the input with [`Config::edges`] first.
    pub fn start<M: Mmio>(
        &mut self,
        c: &Controller<M>,
        h: &(impl Barrier + ?Sized),
        mem: &mut impl DmaBuffer,
    ) -> Result<()> {
        if self.phase != Phase::Detached {
            return Err(STATE);
        }
        self.check(c)?;
        self.publish(c, h, mem, true)?;
        self.phase = Phase::Awake;
        Ok(())
    }

    fn hold(&mut self, now: Instant) {
        self.until = self.until.max(now.saturating_add(self.config.hold));
        if self.phase == Phase::Prepared {
            self.phase = Phase::Interrupted;
        }
    }
    /// After [`Controller::on_irq`] or [`Controller::poll`], consume only
    /// the configured edge. Return true if the host must signal a
    /// wakeup event. Other clients can still take their pending pins.
    pub fn on_irq<M: Mmio>(
        &mut self,
        c: &mut Controller<M>,
        h: &(impl Clock + ?Sized),
    ) -> Result<bool> {
        if self.phase == Phase::Detached {
            return Err(STATE);
        }
        self.check(c)?;
        if c.take_masked(self.input, self.config.wake)?.is_none() {
            return Ok(false);
        }
        self.hold(h.now());
        Ok(true)
    }
    /// Try to begin system suspend. A latched or recent wake leaves the
    /// output asserted and returns false. If true, call [`Self::resume`]
    /// on every exit, including failed or abandoned sleep attempts.
    pub fn prepare<M: Mmio>(
        &mut self,
        c: &mut Controller<M>,
        h: &(impl Clock + Barrier + ?Sized),
        mem: &mut impl DmaBuffer,
    ) -> Result<bool> {
        if self.phase != Phase::Awake {
            return Err(STATE);
        }
        self.on_irq(c, h)?;
        if self.pending(h.now()) {
            return Ok(false);
        }
        self.publish(c, h, mem, false)?;
        self.phase = Phase::Prepared;
        Ok(true)
    }
    /// Restore the awake bit. Report whether a remote wake was observed
    /// since preparation. Wake holds continue across this transition.
    pub fn resume<M: Mmio>(
        &mut self,
        c: &mut Controller<M>,
        h: &(impl Clock + Barrier + ?Sized),
        mem: &mut impl DmaBuffer,
    ) -> Result<bool> {
        if !matches!(self.phase, Phase::Prepared | Phase::Interrupted) {
            return Err(STATE);
        }
        self.on_irq(c, h)?;
        self.publish(c, h, mem, true)?;
        let wake = self.phase == Phase::Interrupted;
        self.phase = Phase::Awake;
        Ok(wake)
    }
    /// Withdraw the awake signal after quiescing the host wake route.
    pub fn stop<M: Mmio>(
        &mut self,
        c: &Controller<M>,
        h: &(impl Barrier + ?Sized),
        mem: &mut impl DmaBuffer,
    ) -> Result<()> {
        if self.phase != Phase::Awake {
            return Err(STATE);
        }
        self.publish(c, h, mem, false)?;
        self.phase = Phase::Detached;
        self.until = Instant::ZERO;
        Ok(())
    }
}

#[cfg(kani)]
mod proofs {
    use super::{Config, Edges, Instant, Phase, SleepState};
    #[kani::proof]
    fn wake_edge() {
        let mask = 1u32 << (kani::any::<u8>() & 31);
        let before = Edges {
            rising: kani::any(),
            falling: kani::any(),
            enabled: kani::any(),
        };
        let edges = Config::linux(mask).edges(before);
        let old = kani::any::<u32>();
        let now = kani::any::<u32>();
        let pins = edges.active(old, now, 0);
        assert_eq!(pins & mask, !old & now & mask);
        assert_eq!(pins & !mask, before.active(old, now, 0) & !mask);
    }
    #[kani::proof]
    fn interrupt_is_sticky() {
        let time: u64 = kani::any();
        let next: u64 = kani::any();
        let mut sleep = SleepState::new(0, 0, Config::linux(1)).unwrap();
        sleep.phase = Phase::Prepared;
        sleep.hold(Instant::from_nanos(time));
        let now = Instant::from_nanos(next);
        assert!(sleep.pending(now));
        assert_eq!(sleep.until.as_nanos(), time.saturating_add(200_000_000));
        sleep.phase = Phase::Awake;
        assert_eq!(sleep.pending(now), next < sleep.until.as_nanos());
    }
}
