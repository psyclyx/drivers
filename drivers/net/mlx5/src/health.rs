//! Firmware health (Linux `health.c`: `poll_health()`,
//! `mlx5_health_check_fatal_sensors()`, `print_health_info()`).
//!
//! Linux polls the health buffer from a timer every two seconds: a fatal
//! sensor puts the device in error and schedules recovery; a health
//! counter that stops for three polls, or a new syndrome, files a report.
//! [`HealthMonitor::poll`] is that timer's body as a sync function over
//! the register block: it reads, decides and returns an [`Escalation`]
//! and the deadline for the next poll. It needs no `hal`, so it runs in
//! whatever context the caller's timer fires in; the recovery itself is
//! [`Controller::recover`](crate::ctrl::Controller::recover).

use core::time::Duration;

use hw::{Instant, Mmio};

use crate::regs::{
    CMDQ_ADDR_L_SZ, CmdqAddrLSz, HEALTH_ASSERT_CALLRA, HEALTH_ASSERT_EXIT_PTR, HEALTH_ASSERT_VAR,
    HEALTH_COUNTER, HEALTH_FW_VER, HEALTH_HW_ID, HEALTH_RFR, HEALTH_SYND, HEALTH_TIME, HealthRfr,
    HealthSynd, nic_interface,
};

/// Health polls with an unchanged counter before a report (`MAX_MISSES`).
pub const MAX_MISSES: u8 = 3;

/// What `mlx5_health_check_fatal_sensors()` found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sensor {
    /// `MLX5_SENSOR_NO_ERR`.
    NoErr,
    /// `MLX5_SENSOR_PCI_COMM_ERR`: the health buffer reads all ones.
    PciCommErr,
    /// `MLX5_SENSOR_NIC_DISABLED`: `nic_interface` is DISABLED.
    NicDisabled,
    /// `MLX5_SENSOR_NIC_SW_RESET`: `nic_interface` is SW_RESET.
    NicSwReset,
    /// `MLX5_SENSOR_FW_SYND_RFR`: a syndrome with reset-for-recovery.
    FwSyndRfr,
}

impl Sensor {
    /// Linux `mlx5_health_check_fatal_sensors()`, minus
    /// `pci_channel_offline()` (the caller's PCI core knows that).
    pub fn check<M: Mmio>(regs: &M) -> Self {
        let fw: crate::regs::Be<u32> = regs.read(HEALTH_FW_VER);
        if fw.0 == u32::MAX {
            return Self::PciCommErr;
        }
        let l: crate::regs::Be<CmdqAddrLSz> = regs.read(CMDQ_ADDR_L_SZ);
        match l.0.get(CmdqAddrLSz::NIC_INTERFACE) {
            nic_interface::DISABLED => return Self::NicDisabled,
            nic_interface::SW_RESET => return Self::NicSwReset,
            _ => {}
        }
        let rfr: crate::regs::Be<HealthRfr> = regs.read(HEALTH_RFR);
        let synd: crate::regs::Be<HealthSynd> = regs.read(HEALTH_SYND);
        if rfr.0.is_set(HealthRfr::RFR) && synd.0.get(HealthSynd::SYND) != 0 {
            return Self::FwSyndRfr;
        }
        Self::NoErr
    }

    /// Is it fatal?
    #[must_use]
    pub const fn is_fatal(self) -> bool {
        !matches!(self, Self::NoErr)
    }
}

/// What the caller should do after a health poll.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Escalation {
    /// Nothing.
    None,
    /// The firmware reported a syndrome, or its health counter stopped
    /// for [`MAX_MISSES`] polls: report it (Linux's devlink "fw"
    /// reporter, which dumps and does not reset). [`HealthInfo::read`]
    /// has the details.
    Report {
        /// The syndrome (zero when only the counter stopped).
        synd: u8,
        /// The counter stopped.
        missed: bool,
    },
    /// A fatal sensor tripped: stop the data path and run
    /// [`Controller::recover`](crate::ctrl::Controller::recover), then
    /// bring the device up again (Linux's "fw_fatal" reporter:
    /// `mlx5_health_try_recover()`).
    Recover {
        /// What tripped.
        sensor: Sensor,
    },
}

/// A health poll's verdict and when to poll next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HealthPoll {
    /// What to do.
    pub escalation: Escalation,
    /// When to call [`HealthMonitor::poll`] again (Linux adds up to one
    /// second of random jitter; a caller that wants it adds it).
    pub next: Instant,
}

/// The state `poll_health()` keeps between polls.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HealthMonitor {
    prev: u32,
    misses: u8,
    synd: u8,
    fatal: Sensor,
    interval: Duration,
}

impl HealthMonitor {
    /// Start monitoring (`mlx5_start_health_poll()`), polling every
    /// `interval` (Linux `MLX5_TO_HEALTH_POLL_INTERVAL_MS`, 2 s).
    #[must_use]
    pub const fn new(interval: Duration) -> Self {
        Self {
            prev: 0,
            misses: 0,
            synd: 0,
            fatal: Sensor::NoErr,
            interval,
        }
    }

    /// The fatal sensor this monitor latched, if any.
    #[must_use]
    pub const fn fatal(&self) -> Sensor {
        self.fatal
    }

    /// One poll at `now` (`poll_health()`). Once a fatal sensor has been
    /// reported the monitor stays quiet ("dev->state ==
    /// MLX5_DEVICE_STATE_INTERNAL_ERROR") until it is replaced.
    pub fn poll<M: Mmio>(&mut self, regs: &M, now: Instant) -> HealthPoll {
        let next = now.saturating_add(self.interval);
        if self.fatal.is_fatal() {
            return HealthPoll {
                escalation: Escalation::None,
                next,
            };
        }
        let sensor = Sensor::check(regs);
        if sensor.is_fatal() {
            self.fatal = sensor;
            return HealthPoll {
                escalation: Escalation::Recover { sensor },
                next,
            };
        }
        let count: crate::regs::Be<u32> = regs.read(HEALTH_COUNTER);
        let (misses, report_missed) = miss_step(self.misses, self.prev, count.0);
        self.misses = misses;
        self.prev = count.0;
        let s: crate::regs::Be<HealthSynd> = regs.read(HEALTH_SYND);
        let synd = s.0.get(HealthSynd::SYND) as u8;
        let new_synd = synd != 0 && synd != self.synd;
        self.synd = synd;
        let escalation = if report_missed || new_synd {
            Escalation::Report {
                synd,
                missed: report_missed,
            }
        } else {
            Escalation::None
        };
        HealthPoll { escalation, next }
    }
}

/// One step of the miss counter: `(misses', report)`. The counter
/// counts consecutive polls with an unchanged health counter and
/// reports exactly when it reaches [`MAX_MISSES`].
#[inline]
#[must_use]
pub const fn miss_step(misses: u8, prev: u32, count: u32) -> (u8, bool) {
    let m = if count == prev {
        misses.saturating_add(1)
    } else {
        0
    };
    (m, m == MAX_MISSES)
}

/// The health buffer, for a report (`print_health_info()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HealthInfo {
    /// `assert_var[6]`.
    pub assert_var: [u32; 6],
    /// `assert_exit_ptr`.
    pub assert_exit_ptr: u32,
    /// `assert_callra`.
    pub assert_callra: u32,
    /// `time`.
    pub time: u32,
    /// `fw_ver`.
    pub fw_ver: u32,
    /// `hw_id`.
    pub hw_id: u32,
    /// `rfr`.
    pub rfr: bool,
    /// The severity, a log level (`mlx5_health_get_severity()`: 3, an
    /// error, when not valid).
    pub severity: u8,
    /// `irisc_index`.
    pub irisc_index: u8,
    /// `synd`.
    pub synd: u8,
    /// `ext_synd`.
    pub ext_synd: u16,
}

impl HealthInfo {
    /// Read the health buffer.
    pub fn read<M: Mmio>(regs: &M) -> Self {
        let r = |reg: hw::Reg<crate::regs::Be<u32>>| -> u32 { regs.read(reg).0 };
        let mut assert_var = [0; 6];
        for (i, v) in assert_var.iter_mut().enumerate() {
            *v = r(HEALTH_ASSERT_VAR.at(i, 4));
        }
        let rfr: crate::regs::Be<HealthRfr> = regs.read(HEALTH_RFR);
        let s: crate::regs::Be<HealthSynd> = regs.read(HEALTH_SYND);
        Self {
            assert_var,
            assert_exit_ptr: r(HEALTH_ASSERT_EXIT_PTR),
            assert_callra: r(HEALTH_ASSERT_CALLRA),
            time: r(HEALTH_TIME),
            fw_ver: r(HEALTH_FW_VER),
            hw_id: r(HEALTH_HW_ID),
            rfr: rfr.0.is_set(HealthRfr::RFR),
            severity: if rfr.0.is_set(HealthRfr::VALID) {
                rfr.0.get(HealthRfr::SEVERITY) as u8
            } else {
                3
            },
            irisc_index: s.0.get(HealthSynd::IRISC_INDEX) as u8,
            synd: s.0.get(HealthSynd::SYND) as u8,
            ext_synd: s.0.get(HealthSynd::EXT_SYND) as u16,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;
    use hw::time::s;

    fn put(m: &ArrayMmio<0x500>, off: usize, v: u32) {
        m.write32(off, v.swap_bytes());
    }

    #[test]
    fn a_stopped_counter_is_reported_once() {
        let m = ArrayMmio::<0x500>::new();
        let mut h = HealthMonitor::new(s(2));
        let mut t = Instant::ZERO;
        let mut reports = 0;
        for _ in 0..8 {
            let p = h.poll(&m, t);
            if matches!(p.escalation, Escalation::Report { missed: true, .. }) {
                reports += 1;
            }
            t = p.next;
        }
        assert_eq!(reports, 1);
        assert_eq!(t, Instant::ZERO + s(16));
    }

    #[test]
    fn rfr_with_a_syndrome_is_fatal_and_latches() {
        let m = ArrayMmio::<0x500>::new();
        let mut h = HealthMonitor::new(s(2));
        put(&m, 0x238, 1 << 31);
        assert_eq!(h.poll(&m, Instant::ZERO).escalation, Escalation::None);
        put(&m, 0x23c, 0x0008_0000);
        assert_eq!(
            h.poll(&m, Instant::ZERO).escalation,
            Escalation::Recover {
                sensor: Sensor::FwSyndRfr
            }
        );
        assert_eq!(h.poll(&m, Instant::ZERO).escalation, Escalation::None);
        assert_eq!(HealthInfo::read(&m).synd, 8);
    }

    #[test]
    fn all_ones_is_a_pci_error_and_nic_states_are_sensors() {
        let m = ArrayMmio::<0x500>::new();
        put(&m, 0x14, 1 << 8);
        assert_eq!(Sensor::check(&m), Sensor::NicDisabled);
        put(&m, 0x14, 7 << 8);
        assert_eq!(Sensor::check(&m), Sensor::NicSwReset);
        put(&m, 0x230, u32::MAX);
        assert_eq!(Sensor::check(&m), Sensor::PciCommErr);
    }
}
