//! PCU watchdog restart after the signed image is stopped and unloaded.
//! Linux aoc_v1.c aoc_watchdog_restart, acpm_aoc_reset_callback,
//! and aoc.c reset_sensor_power.
//!
//! The platform first stops client DMA and invalidates endpoint leases
//! with [Controller::watchdog](crate::Controller::watchdog). Use
//! [begin_restart](crate::Controller::begin_restart) with a fresh manager
//! channel, then call [restart](crate::Controller::restart) with PCU
//! registers, the dedicated ACPM service and sensor rail controls.
//! A cancelled restart keeps its last phase, outstanding acknowledgment
//! and minimum waits. Always resume it with the same clock and bindings.
//! After success the caller restores the IOMMU and reloads a signed image.
use crate::{
    Error, Fault, Invalid, Result, Wait,
    regs::{WATCHDOG_CONTROL, WATCHDOG_KEY, WATCHDOG_VALUE},
};
use core::time::Duration;
use hw::{
    Bound, Fence, Hal, Instant, Kind, Mmio,
    time::ms,
    wait::{self, Delay},
};

const KEY: u32 = 0xa55a_a55a;
const ENABLED: u32 = 4;
const TRIGGER: u32 = 0x3f;
/// PCU watchdog and rail timing policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Watchdog count. The peripheral owns the tick rate.
    pub ticks: u32,
    /// Per-attempt reset notification timeout and drain bound.
    pub reset: Bound,
    /// Maximum power and watchdog reset attempts, including the first.
    pub attempts: u8,
    /// Number of ordered sensor supplies, zero skips power cycling.
    pub sensors: u8,
    /// Maximum checks per rail per call.
    pub rail_tries: u8,
    /// Minimum all-off dwell before enabling the first supply.
    pub off: Duration,
    /// Settle time before restoring the IOMMU.
    pub settle: Duration,
}
impl Config {
    /// Linux defaults. Populate `sensors` from the caller's supply list.
    pub const LINUX: Self = Self {
        ticks: 4100 * 100,
        reset: Bound::new(ms(1000), ms(1)),
        attempts: 3,
        sensors: 0,
        rail_tries: 5,
        off: ms(150),
        settle: ms(20),
    };
}
/// Last durable step in the watchdog reset.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Phase {
    /// Assert AOC_REQ and wait for STATUS.
    Power,
    /// Flush stale ACPM callbacks before arming.
    Drain,
    /// PCU armed, waiting for an untagged reset callback.
    Acknowledge,
    /// Disable a supply in reverse order.
    Disable(u8),
    /// All sensor supplies off.
    Off,
    /// Enable a supply in forward order.
    Enable(u8),
    /// IOMMU readiness dwell.
    Settle,
}

pub(crate) struct Progress {
    cfg: Config,
    pub(crate) phase: Phase,
    attempt: u8,
    armed: bool,
    stamp: Instant,
    delay: Delay,
}

type Platform<T> = core::result::Result<T, Kind>;
fn platform(error: Kind) -> Error {
    if error == Kind::Gone {
        Error::Gone
    } else {
        Error::Device(Fault::Bus(error))
    }
}
fn control(pcu: &impl Mmio) -> Result<u32> {
    match pcu.read(WATCHDOG_CONTROL) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
impl Progress {
    pub(crate) fn new(cfg: Config) -> Result<Self> {
        if cfg.ticks == 0
            || cfg.attempts == 0
            || !cfg.reset.is_paced()
            || cfg.reset.limit.is_zero()
            || (cfg.sensors != 0 && cfg.rail_tries == 0)
        {
            return Err(Error::Invalid(Invalid::Timing));
        }
        Ok(Self {
            cfg,
            phase: Phase::Power,
            attempt: 1,
            armed: false,
            stamp: Instant::ZERO,
            delay: Delay::new(),
        })
    }
    fn arm(&mut self, h: &(impl Hal + ?Sized), pcu: &impl Mmio) -> Result<()> {
        control(pcu)?;
        pcu.write(WATCHDOG_KEY, KEY);
        if control(pcu)? & ENABLED == 0 {
            return Err(Error::Device(Fault::Watchdog));
        }
        pcu.write(WATCHDOG_VALUE, self.cfg.ticks);
        h.fence(Fence::Full);
        pcu.write(WATCHDOG_CONTROL, TRIGGER);
        self.stamp = h.now();
        self.armed = true;
        self.phase = Phase::Acknowledge;
        // Drain the posted trigger. Control bits can change during reset.
        control(pcu)?;
        Ok(())
    }
    fn retry(&mut self, e: Error) -> Result<()> {
        if self.attempt >= self.cfg.attempts || !matches!(e, Error::Timeout { .. }) {
            return Err(e);
        }
        self.attempt += 1;
        self.phase = Phase::Power;
        Ok(())
    }
    fn acknowledged(&mut self, now: Instant) {
        if self.cfg.sensors == 0 {
            self.settle(now);
        } else {
            self.phase = Phase::Disable(self.cfg.sensors - 1);
        }
    }
    fn settle(&mut self, now: Instant) {
        self.delay.arm(now, self.cfg.settle);
        self.phase = Phase::Settle;
    }
    fn confirmed(&mut self, now: Instant, i: u8, on: bool) {
        match (on, i) {
            (false, 0) => {
                self.delay.arm(now, self.cfg.off);
                self.phase = Phase::Off;
            }
            (false, _) => self.phase = Phase::Disable(i - 1),
            (true, _) if i + 1 < self.cfg.sensors => self.phase = Phase::Enable(i + 1),
            (true, _) => self.settle(now),
        }
    }
    async fn sensor(
        &mut self,
        h: &(impl Hal + ?Sized),
        i: u8,
        on: bool,
        set: &mut impl AsyncFnMut(u8, bool) -> Platform<bool>,
    ) -> Result<()> {
        for _ in 0..self.cfg.rail_tries {
            if !set(i, on).await.map_err(platform)? {
                continue;
            }
            self.confirmed(h.now(), i, on);
            return Ok(());
        }
        Err(Error::Device(Fault::Sensor(i)))
    }
    pub(crate) async fn finish<F: core::future::Future<Output = Result<()>>>(
        &mut self,
        h: &(impl Hal + ?Sized),
        pcu: &impl Mmio,
        mut power: impl FnMut() -> F,
        mut take: impl FnMut() -> Platform<bool>,
        mut set: impl AsyncFnMut(u8, bool) -> Platform<bool>,
    ) -> Result<()> {
        loop {
            match self.phase {
                Phase::Power => match power().await {
                    Ok(()) => self.phase = Phase::Drain,
                    Err(e) => self.retry(e)?,
                },
                Phase::Drain => {
                    if self.armed {
                        // No ID is present in this callback. A late notification
                        // for a previous try completes the same reset.
                        if take().map_err(platform)? {
                            self.acknowledged(h.now());
                            continue;
                        }
                    } else {
                        wait::until(h, Wait::Drain, self.cfg.reset, || match take() {
                            Ok(true) => None,
                            r => Some(r.map_err(platform)),
                        })
                        .await??;
                    }
                    self.arm(h, pcu)?;
                }
                Phase::Acknowledge => {
                    let left = self
                        .cfg
                        .reset
                        .limit
                        .saturating_sub(h.now().since(self.stamp));
                    let b = Bound::new(left, self.cfg.reset.poll);
                    let result = wait::until(h, Wait::Reset, b, || match take() {
                        Ok(false) => None,
                        r => Some(r.map_err(platform)),
                    })
                    .await;
                    match result {
                        Ok(v) => {
                            v?;
                            self.acknowledged(h.now());
                        }
                        Err(e) => self.retry(e.into())?,
                    }
                }
                Phase::Disable(i) => self.sensor(h, i, false, &mut set).await?,
                Phase::Enable(i) => self.sensor(h, i, true, &mut set).await?,
                Phase::Off => {
                    self.delay.finish(h).await;
                    self.phase = Phase::Enable(0);
                }
                Phase::Settle => {
                    self.delay.finish(h).await;
                    return Ok(());
                }
            }
        }
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;
    #[kani::proof]
    fn sensor_rail_order() {
        let sensors: u8 = kani::any();
        let i: u8 = kani::any();
        let on: bool = kani::any();
        kani::assume(i < sensors);
        let mut p = Progress::new(Config {
            sensors,
            ..Config::LINUX
        })
        .unwrap();
        let now = Instant::ZERO;
        p.confirmed(now, i, on);
        match p.phase {
            Phase::Enable(j) => assert!(on && j > i && j < sensors && j == i + 1),
            Phase::Disable(j) => assert!(!on && j < i && j + 1 == i),
            Phase::Off => assert!(!on && i == 0 && p.delay.remaining(now) == p.cfg.off),
            Phase::Settle => {
                assert!(on && i + 1 == sensors && p.delay.remaining(now) == p.cfg.settle)
            }
            _ => panic!("invalid successor"),
        }
    }
}
