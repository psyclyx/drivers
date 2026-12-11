//! One comparator (`struct hpet_channel`): routing, one-shot and periodic
//! programming, the clockevent operations.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Timer::set_route`] | `hpet_msi_write()`, the `HPET_TN_ROUTE` field of `hpet_setup_irq`'s configuration |
//! | [`Timer::set_state_oneshot`] | `hpet_clkevt_set_state_oneshot()` |
//! | [`Timer::set_next_event`] | `hpet_clkevt_set_next_event()` |
//! | [`Timer::set_state_periodic`] | `hpet_clkevt_set_state_periodic()` |
//! | [`Timer::shutdown`] | `hpet_clkevt_set_state_shutdown()` |
//! | [`Timer::mask`], [`Timer::unmask`] | `hpet_msi_mask()`, `hpet_msi_unmask()` |

use core::time::Duration;

use hw::{Mmio, Sleep};

use crate::error::{Elapsed, Invalid, Result, Unsupported};
use crate::regs::{
    Cfg, HPET_CFG, HPET_COUNTER, HPET_STATUS, TnCfg, hpet_tn_cfg, hpet_tn_cmp, hpet_tn_cmp_hi,
    hpet_tn_route, hpet_tn_route_addr,
};
use crate::wire::{FsbRoute, TimerCaps, next_event_ok, periodic_delta};

/// Where a timer's interrupt goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// An I/O APIC input (`Tn_INT_ROUTE_CNF`); must be in `Tn_INT_ROUTE_CAP`.
    IoApic(u8),
    /// An FSB (MSI) message (`Tn_FSB_EN_CNF` + the route register).
    Fsb(FsbRoute),
}

/// Interrupt trigger mode (`Tn_INT_TYPE_CNF`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Trigger {
    /// Edge-triggered: `HPET_STATUS` is not used.
    Edge,
    /// Level-triggered: the `HPET_STATUS` bit is set until acknowledged.
    Level,
}

/// One timer. Owns a handle to the register block and its index; every
/// method is a handful of register accesses and no method waits except
/// [`set_state_periodic`](Self::set_state_periodic) (one `udelay(1)`).
#[derive(Debug)]
pub struct Timer<M> {
    regs: M,
    n: u8,
    caps: TimerCaps,
    freq_hz: u64,
    force_32bit: bool,
    assume_periodic: bool,
    setval_delay: Duration,
}

impl<M: Mmio> Timer<M> {
    pub(crate) const fn new(
        regs: M,
        n: u8,
        caps: TimerCaps,
        freq_hz: u64,
        force_32bit: bool,
        assume_periodic: bool,
        setval_delay: Duration,
    ) -> Self {
        Self {
            regs,
            n,
            caps,
            freq_hz,
            force_32bit,
            assume_periodic,
            setval_delay,
        }
    }

    /// Timer index.
    #[inline]
    #[must_use]
    pub const fn index(&self) -> u8 {
        self.n
    }
    /// What the timer can do.
    #[inline]
    pub const fn caps(&self) -> &TimerCaps {
        &self.caps
    }
    /// The timer's configuration register.
    #[inline]
    #[must_use]
    pub fn cfg(&self) -> TnCfg {
        self.regs.read(hpet_tn_cfg(self.n))
    }
    /// The comparator's low dword.
    #[inline]
    #[must_use]
    pub fn comparator(&self) -> u32 {
        self.regs.read(hpet_tn_cmp(self.n))
    }
    /// The full 64-bit comparator (meaningful for a 64-bit timer not in
    /// 32-bit mode).
    #[inline]
    #[must_use]
    pub fn comparator64(&self) -> u64 {
        u64::from(self.regs.read(hpet_tn_cmp_hi(self.n))) << 32
            | u64::from(self.regs.read(hpet_tn_cmp(self.n)))
    }
    /// The main counter's low dword, what every clockevent decision uses.
    #[inline(always)]
    #[must_use]
    pub fn read_counter(&self) -> u32 {
        self.regs.read(HPET_COUNTER)
    }
    /// Is this timer's `HPET_STATUS` bit set (level mode only)? Not
    /// acknowledged.
    #[inline]
    #[must_use]
    pub fn irq_status(&self) -> bool {
        self.regs.read(HPET_STATUS) & (1 << self.n) != 0
    }
    /// The interrupt entry for this timer's line: read its `HPET_STATUS`
    /// bit and, if set, acknowledge it (write one to clear). Returns
    /// whether it was set. Sync, no environment: the timer is its own
    /// interrupt handle, a separate value from the controller, so it can
    /// live with the CPU it interrupts.
    #[inline]
    pub fn take_irq(&self) -> bool {
        let pending = self.irq_status();
        if pending {
            self.regs.write(HPET_STATUS, 1 << self.n);
        }
        pending
    }

    #[inline]
    fn modify_cfg(&self, f: impl FnOnce(TnCfg) -> TnCfg) {
        self.regs.modify(hpet_tn_cfg(self.n), f);
    }

    /// Program the interrupt route. For an I/O APIC input the timer's
    /// `Tn_INT_ROUTE_CAP` must list it; for FSB delivery the timer must
    /// have `FSB_CAP` (`hpet_msi_write()`: data at `HPET_Tn_ROUTE`,
    /// address at `+4`; the `FSB` enable bit is set here, the interrupt
    /// enable by [`unmask`](Self::unmask) / the state setters).
    pub fn set_route(&mut self, route: Route) -> Result<()> {
        match route {
            Route::IoApic(pin) => {
                if !self.caps.can_route(pin) {
                    return Err(Invalid::Route(pin).into());
                }
                self.modify_cfg(|c| c.without(TnCfg::FSB).with(TnCfg::ROUTE, u32::from(pin)));
            }
            Route::Fsb(r) => {
                if !self.caps.fsb {
                    return Err(Unsupported::NoFsb(self.n).into());
                }
                let (data, address) = r.dwords();
                self.regs.write(hpet_tn_route(self.n), data);
                self.regs.write(hpet_tn_route_addr(self.n), address);
                self.modify_cfg(|c| c.with(TnCfg::FSB, 1));
            }
        }
        Ok(())
    }

    /// The route as programmed.
    #[must_use]
    pub fn route(&self) -> Route {
        let cfg = self.cfg();
        if cfg.is_set(TnCfg::FSB) {
            Route::Fsb(FsbRoute {
                data: self.regs.read(hpet_tn_route(self.n)),
                address: self.regs.read(hpet_tn_route_addr(self.n)),
            })
        } else {
            Route::IoApic(cfg.get(TnCfg::ROUTE) as u8)
        }
    }

    /// Edge or level triggering (`Tn_INT_TYPE_CNF`). Linux clears `LEVEL`
    /// at enable and never sets it; level mode is what a poller wants.
    pub fn set_trigger(&mut self, t: Trigger) {
        self.modify_cfg(|c| c.with(TnCfg::LEVEL, u32::from(t == Trigger::Level)));
    }

    /// `hpet_clkevt_set_state_oneshot()`: clear `PERIODIC`, set `ENABLE`
    /// (and `32BIT` under `force_32bit`).
    pub fn set_state_oneshot(&mut self) {
        let force = self.force_32bit;
        self.modify_cfg(|c| {
            c.without(TnCfg::PERIODIC)
                .with(TnCfg::ENABLE, 1)
                .with(TnCfg::BIT32, u32::from(force))
        });
    }

    /// `hpet_clkevt_set_next_event(delta)`: comparator = counter + delta,
    /// then the `-ETIME` decision: read the counter back and report
    /// [`Elapsed`] unless the event is still at least
    /// `HPET_MIN_CYCLES` ahead. Sync, no waiting.
    #[inline]
    pub fn set_next_event(&mut self, delta: u32) -> core::result::Result<(), Elapsed> {
        let cnt = self.read_counter().wrapping_add(delta);
        self.regs.write(hpet_tn_cmp(self.n), cnt);
        // linux: "Return ETIME if the counter value after the write is
        // less than HPET_MIN_CYCLES away from the event or if the counter
        // is already ahead of the event."
        if next_event_ok(cnt, self.read_counter()) {
            Ok(())
        } else {
            Err(Elapsed)
        }
    }

    /// `hpet_clkevt_set_state_periodic()` for a period of `period_ns`:
    /// stop the main counter, compute the delta, set `ENABLE | PERIODIC |
    /// SETVAL | 32BIT`, write `counter + delta` to the comparator, wait
    /// `udelay(1)`, write `delta` again, restart the counter. Returns the
    /// delta in ticks.
    ///
    /// The two writes are the spec's accumulator protocol (HPET 1.0a
    /// §2.3.9.2.2): with `Tn_VAL_SET_CNF` set the first comparator write
    /// loads the accumulator (the next match) and self-clears the bit;
    /// the second sets the period. Linux's comment: "HPET on AMD 81xx
    /// needs a second write (with HPET_TN_SETVAL cleared) to T0_CMP to set
    /// the period. The HPET_TN_SETVAL bit is automatically cleared after
    /// the first write. (See AMD-8111 HyperTransport I/O Hub Data Sheet,
    /// Publication # 24674)".
    ///
    /// Errors: `Unsupported::NoPeriodic` unless the timer has
    /// `PERIODIC_CAP` (or is timer 0 under `legacy_assume_periodic`),
    /// `Invalid::Period` for a delta outside the clockevent bounds.
    pub async fn set_state_periodic<H: Sleep>(&mut self, hal: &H, period_ns: u64) -> Result<u32> {
        if !(self.caps.periodic || self.assume_periodic) {
            return Err(Unsupported::NoPeriodic(self.n).into());
        }
        let delta = periodic_delta(period_ns, self.freq_hz)?;
        // linux: hpet_stop_counter()
        self.regs.modify(HPET_CFG, |c: Cfg| c.without(Cfg::ENABLE));
        let now = self.read_counter();
        let cmp = now.wrapping_add(delta);
        let force = self.force_32bit;
        self.modify_cfg(|c| {
            c.with(TnCfg::ENABLE, 1)
                .with(TnCfg::PERIODIC, 1)
                .with(TnCfg::SETVAL, 1)
                .with(TnCfg::BIT32, u32::from(force))
        });
        self.regs.write(hpet_tn_cmp(self.n), cmp);
        hal.sleep(self.setval_delay).await;
        self.regs.write(hpet_tn_cmp(self.n), delta);
        // linux: hpet_start_counter()
        self.regs.modify(HPET_CFG, |c: Cfg| c.with(Cfg::ENABLE, 1));
        Ok(delta)
    }

    /// `hpet_clkevt_set_state_shutdown()`: clear `ENABLE`.
    pub fn shutdown(&mut self) {
        self.modify_cfg(|c| c.without(TnCfg::ENABLE));
    }

    /// `hpet_msi_mask()`: clear `ENABLE | FSB`.
    pub fn mask(&mut self) {
        self.modify_cfg(|c| c.without(TnCfg::ENABLE).without(TnCfg::FSB));
    }

    /// `hpet_msi_unmask()`: set `ENABLE | FSB`. Requires `FSB_CAP`.
    pub fn unmask(&mut self) -> Result<()> {
        if !self.caps.fsb {
            return Err(Unsupported::NoFsb(self.n).into());
        }
        self.modify_cfg(|c| c.with(TnCfg::ENABLE, 1).with(TnCfg::FSB, 1));
        Ok(())
    }

    /// The register handle.
    #[inline]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
}
