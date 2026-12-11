//! The local APIC timer as Linux's `lapic` / `lapic-deadline` clockevent.
//!
//! | Here | Linux (`apic.c`) |
//! |------|-------|
//! | [`Timer::calibrate`] | `calibrate_APIC_clock` (the polled TSC/clock variant) |
//! | [`Timer::set_state_oneshot`] | `lapic_timer_set_oneshot` → `__setup_APIC_LVTT(.., 1, 1)` |
//! | [`Timer::set_state_periodic`] | `lapic_timer_set_periodic` → `__setup_APIC_LVTT(.., 0, 1)` |
//! | [`Timer::set_next_event`] | `lapic_next_event` |
//! | [`Timer::set_next_deadline`], [`arm_deadline`](Timer::arm_deadline) | `lapic_next_deadline` |
//! | [`Timer::shutdown`] | `lapic_timer_shutdown` |
//!
//! The timer counts the bus (or core crystal) clock divided by
//! [`APIC_DIVISOR`] in one-shot and periodic mode; in TSC-deadline mode it
//! fires when the TSC passes `MSR_IA32_TSC_DEADLINE`, which needs the
//! caller's [`Msr`].

use core::time::Duration;

use hw::{Barrier, Diag, Fence, Sleep, lifecycle, log};

use crate::ctrl::Config;
use crate::error::{Error, Invalid, Result, Unsupported};
use crate::msr::Msr;
use crate::regs::{
    APIC_LVTT, APIC_TDCR, APIC_TMCCT, APIC_TMICT, I82489DX_BASE_DIVIDER, LVT_TIMER_ONESHOT,
    LVT_TIMER_PERIODIC, LVT_TIMER_TSCDEADLINE, Lvt, MSR_IA32_TSC_DEADLINE,
};
use crate::transport::Transport;
use crate::wire::timer::{APIC_DIVISOR, Divide, MIN_TIMER_HZ, bus_hz, ns_to_counts, tsc_deadline};
use crate::wire::vector::ir_position;

/// The mode the timer was last set to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimerMode {
    /// Shut down (masked, count zero).
    Off,
    /// Counts `TMICT` down once ([`Timer::set_next_event`] arms it).
    OneShot,
    /// Reloads `TMICT` at zero.
    Periodic,
    /// Fires at `MSR_IA32_TSC_DEADLINE`.
    TscDeadline,
}

hw::staged! {
    TimerMode {
        Off => Stopped,
        OneShot => Running,
        Periodic => Running,
        TscDeadline => Running,
    }
}

/// One CPU's local APIC timer. Owned by that CPU's clockevent code; it
/// touches `APIC_LVTT`, `APIC_TDCR`, `APIC_TMICT`/`TMCCT` and (deadline
/// mode) `MSR_IA32_TSC_DEADLINE`, nothing else. Built from a register
/// handle the caller may share with the [`LocalApic`](crate::LocalApic)
/// (`&X` is a [`Transport`] too).
#[derive(Debug)]
pub struct Timer<X: Transport, R: Msr> {
    regs: X,
    msr: R,
    vector: u8,
    deadline: bool,
    integrated: bool,
    hz: Option<u64>,
    mode: TimerMode,
}

impl<X: Transport, R: Msr> Timer<X, R> {
    /// The timer of the APIC behind `regs`, delivering `cfg.timer_vector`,
    /// in TSC-deadline mode when `cfg.tsc_deadline`. `msr` reaches
    /// `MSR_IA32_TSC_DEADLINE` (pass [`NoMsr`](crate::NoMsr) without a
    /// deadline timer). `integrated` is
    /// [`LocalApic::is_integrated`](crate::LocalApic::is_integrated).
    /// Writes nothing.
    pub const fn new(regs: X, msr: R, cfg: &Config, integrated: bool) -> Self {
        Self {
            regs,
            msr,
            vector: cfg.timer_vector,
            deadline: cfg.tsc_deadline,
            integrated,
            hz: cfg.timer_hz,
            mode: TimerMode::Off,
        }
    }

    /// The input clock in Hz, known from the configuration or measured by
    /// [`calibrate`](Self::calibrate).
    pub const fn input_hz(&self) -> Option<u64> {
        self.hz
    }
    /// The counting rate in one-shot and periodic mode
    /// (input / [`APIC_DIVISOR`]): the clockevent frequency.
    pub const fn count_hz(&self) -> Option<u64> {
        match self.hz {
            Some(h) => Some(h / APIC_DIVISOR as u64),
            None => None,
        }
    }
    /// The mode last set.
    pub const fn mode(&self) -> TimerMode {
        self.mode
    }
    /// TSC-deadline mode is in use.
    pub const fn uses_deadline(&self) -> bool {
        self.deadline
    }
    /// The vector.
    pub const fn vector(&self) -> u8 {
        self.vector
    }

    /// `__setup_APIC_LVTT(clocks, oneshot, irqen)`: the LVT value (TSC
    /// deadline instead of one-shot when available; the 82489DX base
    /// divider; masked unless `irqen`), then, outside deadline mode, the
    /// divide-by-16 read-modify-write and, periodic only, `TMICT =
    /// clocks / APIC_DIVISOR`. In deadline mode an `mfence`
    /// ([`Fence::Full`]) orders the LVT write before a following
    /// `TSC_DEADLINE` write ("writing to the APIC LVTT and TSC_DEADLINE
    /// MSR isn't serialized").
    fn setup_lvtt<H: Barrier + Diag>(&mut self, hal: &H, clocks: u32, oneshot: bool, irqen: bool) {
        let mode = if !oneshot {
            LVT_TIMER_PERIODIC
        } else if self.deadline {
            LVT_TIMER_TSCDEADLINE
        } else {
            LVT_TIMER_ONESHOT
        };
        let mut lvtt = Lvt(0)
            .with(Lvt::VECTOR, u32::from(self.vector))
            .with(Lvt::TIMER_MODE, mode);
        if !self.integrated {
            lvtt = Lvt(lvtt.0 | I82489DX_BASE_DIVIDER);
        }
        if !irqen {
            lvtt = lvtt.with(Lvt::MASKED, 1);
        }
        self.regs.set(APIC_LVTT, lvtt);
        let next = match mode {
            LVT_TIMER_PERIODIC => TimerMode::Periodic,
            LVT_TIMER_TSCDEADLINE => TimerMode::TscDeadline,
            _ => TimerMode::OneShot,
        };
        lifecycle::enter(hal, &mut self.mode, next);
        if mode == LVT_TIMER_TSCDEADLINE {
            hal.fence(Fence::Full);
            return;
        }
        let tdcr = self.regs.get(APIC_TDCR);
        self.regs.set(APIC_TDCR, Divide::By16.apply(tdcr));
        if !oneshot {
            self.regs.write32(APIC_TMICT.offset, clocks / APIC_DIVISOR);
        }
    }

    /// `calibrate_APIC_clock`, polled: run the timer masked and periodic
    /// from `0xffffffff` ("There is no way the lapic can underflow in the
    /// 100ms detection time frame"), read `TMCCT` across
    /// `Timeouts::calibration` measured on [`Clock::now`](hw::Clock::now), derive the input
    /// clock, shut the timer down. A `TMCCT` reading all ones is `Error::Gone`. Below 1 MHz is
    /// `Unsupported::TimerTooSlow` ("APIC frequency too slow"). Linux
    /// skips calibration with a TSC-deadline timer; this works in either
    /// mode.
    pub async fn calibrate<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        window: Duration,
    ) -> Result<u64> {
        let deadline = self.deadline;
        self.deadline = false;
        self.setup_lvtt(hal, u32::MAX, false, false);
        self.deadline = deadline;
        let t0 = hal.now();
        let c0 = self.regs.read32(APIC_TMCCT.offset);
        hal.sleep(window).await;
        let c1 = self.regs.read32(APIC_TMCCT.offset);
        let t1 = hal.now();
        self.shutdown(hal);
        // TMICT is 0x0fffffff, so a live TMCCT never reads all ones: the
        // page left, and the difference would be a nonsense frequency.
        if c0 == u32::MAX || c1 == u32::MAX {
            return Err(Error::Gone);
        }
        let elapsed = t1.since(t0).as_nanos() as u64;
        let hz = bus_hz(c0.wrapping_sub(c1), Divide::By16, elapsed);
        log!(
            hal,
            Debug,
            "timer delta {} over {elapsed} ns: {hz} Hz input clock",
            c0.wrapping_sub(c1)
        );
        if hz < MIN_TIMER_HZ {
            return Err(Unsupported::TimerTooSlow { hz }.into());
        }
        self.hz = Some(hz);
        Ok(hz)
    }

    /// `lapic_timer_set_oneshot`: unmasked one-shot (or TSC-deadline)
    /// mode; nothing fires until [`set_next_event`](Self::set_next_event)
    /// / [`set_next_deadline`](Self::set_next_deadline).
    pub fn set_state_oneshot<H: Barrier + Diag>(&mut self, hal: &H) {
        self.setup_lvtt(hal, 0, true, true);
    }

    /// `lapic_timer_set_periodic` with a period of `period_ns`: unmasked
    /// periodic mode, `TMICT` from the input clock. Needs the clock
    /// ([`calibrate`](Self::calibrate) or `Config::timer_hz`); a period
    /// that rounds to no count is `Invalid::ZeroCount`. Returns the
    /// programmed `TMICT`.
    pub fn set_state_periodic<H: Barrier + Diag>(
        &mut self,
        hal: &H,
        period_ns: u64,
    ) -> Result<u32> {
        let clocks = ns_to_counts(self.hz.unwrap_or(0), period_ns);
        if clocks / APIC_DIVISOR == 0 {
            return Err(Invalid::ZeroCount.into());
        }
        self.setup_lvtt(hal, clocks, false, true);
        Ok(clocks / APIC_DIVISOR)
    }

    /// `lapic_next_event`: arm the one-shot `delta` counts from now (one
    /// store; 0 stops it).
    #[inline(always)]
    pub fn set_next_event(&self, delta: u32) {
        self.regs.write32(APIC_TMICT.offset, delta);
    }

    /// `lapic_next_deadline`: fire `delta` × `TSC_DIVISOR` TSC cycles from
    /// now (one `rdtsc`, one `wrmsr`; "There is no weak_wrmsr_fence()
    /// required here as all of this is purely CPU local").
    #[inline(always)]
    pub fn set_next_deadline(&self, delta: u64) {
        let tsc = self.msr.rdtsc();
        self.msr
            .wrmsr(MSR_IA32_TSC_DEADLINE, tsc_deadline(tsc, delta));
    }

    /// Fire when the TSC reaches `tsc` (0 disarms).
    #[inline(always)]
    pub fn arm_deadline(&self, tsc: u64) {
        self.msr.wrmsr(MSR_IA32_TSC_DEADLINE, tsc);
    }

    /// One-shot counts for `ns` at the calibrated rate (`None` before
    /// calibration).
    #[must_use]
    pub fn ns_to_delta(&self, ns: u64) -> Option<u32> {
        self.count_hz().map(|hz| ns_to_counts(hz, ns))
    }

    /// `lapic_timer_shutdown`: mask (keeping the vector), then "belt and
    /// suspenders": zero `TSC_DEADLINE` in deadline mode, `TMICT`
    /// otherwise (AMD erratum 411).
    pub fn shutdown<H: Diag>(&mut self, hal: &H) {
        let v = self.regs.get(APIC_LVTT);
        let v = v
            .with(Lvt::MASKED, 1)
            .with(Lvt::VECTOR, v.get(Lvt::VECTOR) | u32::from(self.vector));
        self.regs.set(APIC_LVTT, v);
        if v.get(Lvt::TIMER_MODE) == LVT_TIMER_TSCDEADLINE {
            self.msr.wrmsr(MSR_IA32_TSC_DEADLINE, 0);
        } else {
            self.regs.write32(APIC_TMICT.offset, 0);
        }
        lifecycle::enter(hal, &mut self.mode, TimerMode::Off);
    }

    /// `APIC_TMCCT`.
    #[inline(always)]
    pub fn current_count(&self) -> u32 {
        self.regs.read32(APIC_TMCCT.offset)
    }
    /// `APIC_LVTT`.
    pub fn lvtt(&self) -> Lvt {
        self.regs.get(APIC_LVTT)
    }
    /// Is the timer's vector requested in IRR (fired, not yet taken)?
    #[inline]
    pub fn is_pending(&self) -> bool {
        let (off, mask) = ir_position(self.vector);
        self.regs.read32(crate::regs::APIC_IRR.offset + off) & mask != 0
    }

    /// The register handle.
    pub fn regs(&self) -> &X {
        &self.regs
    }
}
