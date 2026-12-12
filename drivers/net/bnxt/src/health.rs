//! Firmware health (Linux `bnxt.c`: `bnxt_try_map_fw_health_reg()`,
//! `bnxt_map_fw_health_regs()`, `bnxt_fw_health_readl()`,
//! `bnxt_fw_health_check()`, the `ERROR_RECOVERY` and `RESET_NOTIFY`
//! cases of `bnxt_async_event_process()`).
//!
//! The firmware publishes a status word, a heartbeat that advances while
//! it runs and a counter of the resets it has been through, at locations
//! ERROR_RECOVERY_QCFG names (or, for the status alone, the hcomm status
//! structure). [`HealthRegs`] is where they are; [`HealthMonitor::poll`]
//! is the body of Linux's timer as a sync function over BAR0: a stopped
//! heartbeat or a moved reset counter is an [`Escalation`] the caller
//! answers with [`Controller::recover`](crate::ctrl::Controller::recover).
//! It needs no `hal`, so it runs wherever the caller's timer fires.

use core::time::Duration;

use hw::{Instant, Mmio};

use crate::error::Unsupported;
use crate::regs::{FW_HEALTH_WIN_MAP_OFF, GRCPF_REG_WINDOW_BASE_OUT, RegLoc, RegSpace, fw_status};
use crate::wire::cmd::RecoveryCfg;

/// Where the firmware's health words are, reachable through BAR0.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HealthRegs {
    /// The status word (`BNXT_FW_HEALTH_REG`).
    pub status: Option<RegLoc>,
    /// The heartbeat (`BNXT_FW_HEARTBEAT_REG`).
    pub heartbeat: Option<RegLoc>,
    /// The reset counter (`BNXT_FW_RESET_CNT_REG`).
    pub reset_cnt: Option<RegLoc>,
    /// The GRC base window 3 must map, if any location is in GRC space.
    pub grc_base: Option<u32>,
}

impl HealthRegs {
    /// Only a status word (`bnxt_try_map_fw_health_reg()`), mapped through
    /// window 3 when it is in GRC space.
    pub fn status_only(loc: RegLoc) -> Result<Self, Unsupported> {
        let mut r = Self::default();
        r.add(loc)?;
        r.status = Some(loc);
        Ok(r)
    }

    /// The three words ERROR_RECOVERY_QCFG names (`bnxt_map_fw_health_regs()`):
    /// every GRC location must share one window base (Linux `-ERANGE`).
    /// Locations in configuration space or BAR1 are refused (Linux reads
    /// them; this driver's health monitor holds only BAR0).
    pub fn from_recovery(cfg: &RecoveryCfg) -> Result<Self, Unsupported> {
        let mut r = Self::default();
        let s = RegLoc(cfg.health_reg);
        let h = RegLoc(cfg.heartbeat_reg);
        let c = RegLoc(cfg.reset_cnt_reg);
        for l in [s, h, c] {
            r.add(l)?;
        }
        r.status = Some(s);
        r.heartbeat = Some(h);
        r.reset_cnt = Some(c);
        Ok(r)
    }

    fn add(&mut self, l: RegLoc) -> Result<(), Unsupported> {
        match l.space() {
            RegSpace::Bar0 => Ok(()),
            RegSpace::Grc => match self.grc_base {
                None => {
                    self.grc_base = Some(l.grc_base());
                    Ok(())
                }
                Some(b) if b == l.grc_base() => Ok(()),
                Some(_) => Err(Unsupported::GrcWindows),
            },
            RegSpace::Cfg | RegSpace::Bar1 => Err(Unsupported::RegSpace { loc: l.0 }),
        }
    }

    /// Point window 3 at the GRC base (`__bnxt_map_fw_health_reg()`).
    pub fn map<M: Mmio>(&self, bar0: &M) {
        if let Some(base) = self.grc_base {
            bar0.write32(
                GRCPF_REG_WINDOW_BASE_OUT.offset + FW_HEALTH_WIN_MAP_OFF,
                base,
            );
        }
    }

    /// Read a location (`bnxt_fw_health_readl()`, BAR0 and GRC cases).
    #[must_use]
    pub fn read<M: Mmio>(bar0: &M, l: RegLoc) -> u32 {
        match l.space() {
            RegSpace::Grc => bar0.read32(l.health_win_off()),
            _ => bar0.read32(l.offset() as usize),
        }
    }

    /// The status word, if known.
    #[must_use]
    pub fn status<M: Mmio>(&self, bar0: &M) -> Option<u32> {
        self.status.map(|l| Self::read(bar0, l))
    }
}

/// Why the firmware needs recovering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cause {
    /// The heartbeat did not move between two polls ("arrests").
    HeartbeatStopped {
        /// The value it stuck at.
        value: u32,
    },
    /// The reset counter moved: the firmware reset itself ("discoveries").
    ResetCounted {
        /// Before.
        from: u32,
        /// Now.
        to: u32,
    },
    /// The firmware announced a reset (`RESET_NOTIFY`).
    ResetNotify {
        /// `FW_EXCEPTION_FATAL`.
        fatal: bool,
    },
    /// A command wait saw an unhealthy status (`hwrm_wait_must_abort()`).
    Unhealthy {
        /// The status word.
        status: u32,
    },
}

/// What the caller should do after a health poll or an event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing.
    None,
    /// BAR0 reads all ones: the device is gone, not the firmware
    /// (Linux checks `pci_device_is_present()` before blaming it).
    Gone,
    /// Stop the data path and run
    /// [`Controller::recover`](crate::ctrl::Controller::recover), then
    /// bring the function up again (Linux `bnxt_fw_exception()` /
    /// `bnxt_fw_reset()`).
    Recover {
        /// What tripped.
        cause: Cause,
        /// Minimum wait before the firmware is back.
        min_wait: Duration,
        /// Most it may take.
        max_wait: Duration,
    },
}

/// A health poll's verdict and when to poll next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HealthPoll {
    /// What to do.
    pub escalation: Escalation,
    /// When to call [`HealthMonitor::poll`] again.
    pub next: Instant,
}

/// The state `bnxt_fw_health_check()` keeps between polls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HealthMonitor {
    regs: HealthRegs,
    interval: Duration,
    reset_wait: (Duration, Duration),
    enabled: bool,
    primary: bool,
    last_heartbeat: u32,
    last_reset_cnt: u32,
    tripped: bool,
}

impl HealthMonitor {
    /// A monitor over `regs`, polling every `interval` once enabled
    /// (Linux: `driver_polling_freq` deciseconds), escalating with the
    /// post-reset waits ERROR_RECOVERY_QCFG gave.
    #[must_use]
    pub const fn new(
        regs: HealthRegs,
        interval: Duration,
        min_wait: Duration,
        max_wait: Duration,
    ) -> Self {
        Self {
            regs,
            interval,
            reset_wait: (min_wait, max_wait),
            enabled: false,
            primary: false,
            last_heartbeat: 0,
            last_reset_cnt: 0,
            tripped: false,
        }
    }

    /// Is the watchdog running?
    #[must_use]
    pub const fn is_enabled(&self) -> bool {
        self.enabled
    }
    /// Does this function perform the reset (`MASTER_FUNC`)?
    #[must_use]
    pub const fn is_primary(&self) -> bool {
        self.primary
    }
    /// Has a poll escalated (the monitor stays quiet until re-armed)?
    #[must_use]
    pub const fn tripped(&self) -> bool {
        self.tripped
    }

    /// The firmware turned the watchdog on (`ERROR_RECOVERY` with
    /// `RECOVERY_ENABLED`): take the heartbeat and reset counter as the
    /// baseline. Returns the status word Linux logs.
    pub fn arm<M: Mmio>(&mut self, bar0: &M, primary: bool) -> Option<u32> {
        self.regs.map(bar0);
        if !self.enabled {
            self.last_heartbeat = self.regs.heartbeat.map_or(0, |l| HealthRegs::read(bar0, l));
        }
        self.last_reset_cnt = self.regs.reset_cnt.map_or(0, |l| HealthRegs::read(bar0, l));
        self.primary = primary;
        self.enabled = true;
        self.tripped = false;
        self.regs.status(bar0)
    }

    /// The firmware turned the watchdog off.
    pub fn disarm(&mut self) {
        self.enabled = false;
    }

    /// One poll at `now` (`bnxt_fw_health_check()`).
    pub fn poll<M: Mmio>(&mut self, bar0: &M, now: Instant) -> HealthPoll {
        let next = now.saturating_add(self.interval);
        if !self.enabled || self.tripped {
            return HealthPoll {
                escalation: Escalation::None,
                next,
            };
        }
        let escalation = self.check(bar0);
        if !matches!(escalation, Escalation::None) {
            self.tripped = true;
        }
        HealthPoll { escalation, next }
    }

    fn check<M: Mmio>(&mut self, bar0: &M) -> Escalation {
        let (min_wait, max_wait) = self.reset_wait;
        let recover = |cause| Escalation::Recover {
            cause,
            min_wait,
            max_wait,
        };
        if let Some(l) = self.regs.heartbeat {
            let v = HealthRegs::read(bar0, l);
            if v == u32::MAX {
                return Escalation::Gone;
            }
            if v == self.last_heartbeat {
                return recover(Cause::HeartbeatStopped { value: v });
            }
            self.last_heartbeat = v;
        }
        if let Some(l) = self.regs.reset_cnt {
            let v = HealthRegs::read(bar0, l);
            if v == u32::MAX {
                return Escalation::Gone;
            }
            if v != self.last_reset_cnt {
                return recover(Cause::ResetCounted {
                    from: self.last_reset_cnt,
                    to: v,
                });
            }
        }
        Escalation::None
    }
}

/// The status-word check a command wait makes (`hwrm_wait_must_abort()`):
/// `Some(status)` when it ends the wait.
#[must_use]
pub fn must_abort<M: Mmio>(regs: &HealthRegs, bar0: &M) -> Option<u32> {
    let s = regs.status(bar0)?;
    (s != u32::MAX && fw_status::must_abort(s)).then_some(s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;
    use hw::time::{ms, s};

    fn regs() -> HealthRegs {
        HealthRegs::from_recovery(&RecoveryCfg {
            health_reg: 0x0310_0001,
            heartbeat_reg: 0x0310_0005,
            reset_cnt_reg: 0x0000_0042,
            ..RecoveryCfg::default()
        })
        .unwrap()
    }

    #[test]
    fn grc_locations_share_window_3() {
        let r = regs();
        assert_eq!(r.grc_base, Some(0x0310_0000));
        let m = ArrayMmio::<0x4000>::new();
        r.map(&m);
        assert_eq!(m.read32(0x408), 0x0310_0000);
        assert_eq!(
            HealthRegs::from_recovery(&RecoveryCfg {
                health_reg: 0x0310_0001,
                heartbeat_reg: 0x0320_0005,
                reset_cnt_reg: 0x2,
                ..RecoveryCfg::default()
            }),
            Err(Unsupported::GrcWindows)
        );
        assert!(HealthRegs::status_only(RegLoc(0x100)).is_err());
    }

    #[test]
    fn a_stopped_heartbeat_and_a_moved_counter_escalate_once() {
        let m = ArrayMmio::<0x4000>::new();
        let mut h = HealthMonitor::new(regs(), s(1), s(2), s(6));
        assert_eq!(h.poll(&m, Instant::ZERO).escalation, Escalation::None);
        m.write32(0x3004, 1);
        h.arm(&m, true);
        m.write32(0x3004, 2);
        let p = h.poll(&m, Instant::ZERO);
        assert_eq!(p.escalation, Escalation::None);
        assert_eq!(p.next, Instant::ZERO + s(1));
        let p = h.poll(&m, Instant::ZERO + s(1));
        assert!(matches!(
            p.escalation,
            Escalation::Recover {
                cause: Cause::HeartbeatStopped { value: 2 },
                ..
            }
        ));
        assert_eq!(
            h.poll(&m, Instant::ZERO + s(2)).escalation,
            Escalation::None
        );
        // re-armed after recovery; the reset counter moves
        h.arm(&m, false);
        m.write32(0x3004, 3);
        m.write32(0x40, 1);
        assert!(matches!(
            h.poll(&m, Instant::ZERO).escalation,
            Escalation::Recover {
                cause: Cause::ResetCounted { from: 0, to: 1 },
                ..
            }
        ));
        let _ = ms(1);
    }

    #[test]
    fn all_ones_is_gone_and_status_aborts_waits() {
        let m = ArrayMmio::<0x4000>::new();
        let mut h = HealthMonitor::new(regs(), s(1), s(2), s(6));
        h.arm(&m, true);
        m.write32(0x3004, u32::MAX);
        assert_eq!(h.poll(&m, Instant::ZERO).escalation, Escalation::Gone);
        m.write32(0x3000, 0x8000);
        assert_eq!(must_abort(&regs(), &m), None);
        m.write32(0x3000, 0x8001);
        assert_eq!(must_abort(&regs(), &m), Some(0x8001));
    }
}
