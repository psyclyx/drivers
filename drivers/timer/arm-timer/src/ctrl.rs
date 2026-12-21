//! The timer as a clock-event device: configuration, PPI selection, setup,
//! one-shot programming and the interrupt handler.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Config::select_timer`] | `arch_timer_select_ppi` |
//! | [`ArchTimer::new`] | `arch_timer_of_init`: `arch_timer_get_cntfrq`, `arch_timer_of_configure_rate`, `validate_timer_rate`, `__arch_timer_check_delta` |
//! | [`ArchTimer::shutdown`] | `arch_timer_shutdown` |
//! | [`ArchTimer::set_next_event`] | `set_next_event` / `erratum_set_next_event_generic` |
//! | [`ArchTimer::take_irq`] | `timer_handler` |
//! | [`ArchTimer::set_user_access`] | `arch_counter_set_user_access` |
//! | [`ArchTimer::configure_evtstream`] | `arch_timer_configure_evtstream` |

use crate::clock::{check_delta, counter_width, ns_to_ticks, ticks_to_ns};
use crate::error::{Error, Invalid, Result, Unsupported};
use crate::evtstream::{cntkctl_for_evtstream, cntkctl_user_access, evtstream_divider};
use crate::quirks::{Erratum, has_broken_cval};
use crate::regs::Ctl;
use crate::sysreg::{SysReg, Timer};

/// Linux's PPI slots (`enum arch_timer_ppi_nr`), in the order a
/// device-tree `interrupts` property lists them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Ppi {
    /// `ARCH_TIMER_PHYS_SECURE_PPI` ("sec-phys").
    PhysSecure,
    /// `ARCH_TIMER_PHYS_NONSECURE_PPI` ("phys").
    PhysNonsecure,
    /// `ARCH_TIMER_VIRT_PPI` ("virt").
    Virt,
    /// `ARCH_TIMER_HYP_PPI` ("hyp-phys").
    HypPhys,
    /// `ARCH_TIMER_HYP_VIRT_PPI` ("hyp-virt").
    HypVirt,
}

impl Ppi {
    /// `arch_timer_ppi_names[]`.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Ppi::PhysSecure => "sec-phys",
            Ppi::PhysNonsecure => "phys",
            Ppi::Virt => "virt",
            Ppi::HypPhys => "hyp-phys",
            Ppi::HypVirt => "hyp-virt",
        }
    }
    /// Which timer registers the PPI belongs to (`arch_timer_register`'s
    /// handler choice).
    #[must_use]
    pub const fn timer(self) -> Timer {
        match self {
            Ppi::Virt | Ppi::HypVirt => Timer::Virt,
            Ppi::PhysSecure | Ppi::PhysNonsecure | Ppi::HypPhys => Timer::Phys,
        }
    }
}

/// The interrupt numbers firmware gave each PPI (`arch_timer_ppi[]`), as
/// GIC INTIDs; `None` where the description omits one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Ppis {
    /// Secure physical timer.
    pub sec_phys: Option<u32>,
    /// Non-secure physical timer.
    pub phys: Option<u32>,
    /// Virtual timer.
    pub virt: Option<u32>,
    /// EL2 physical timer.
    pub hyp_phys: Option<u32>,
    /// EL2 virtual timer.
    pub hyp_virt: Option<u32>,
}

impl Ppis {
    /// The PPIs the Arm ARM recommends and QEMU's `virt` machine wires:
    /// PPI 13, 14, 11, 10 (INTIDs 29, 30, 27, 26), no EL2 virtual timer.
    pub const ARM_RECOMMENDED: Self = Self {
        sec_phys: Some(29),
        phys: Some(30),
        virt: Some(27),
        hyp_phys: Some(26),
        hyp_virt: None,
    };

    /// The INTID of `ppi`.
    #[must_use]
    pub const fn get(&self, ppi: Ppi) -> Option<u32> {
        match ppi {
            Ppi::PhysSecure => self.sec_phys,
            Ppi::PhysNonsecure => self.phys,
            Ppi::Virt => self.virt,
            Ppi::HypPhys => self.hyp_phys,
            Ppi::HypVirt => self.hyp_virt,
        }
    }
}

/// Caller-supplied configuration: the decisions `arch_timer_of_init` takes
/// from the device tree and the CPU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The timer to drive.
    pub timer: Timer,
    /// A `clock-frequency` property overriding `CNTFRQ`
    /// (`arch_timer_of_configure_rate`); `None` reads the register.
    pub rate_override: Option<u32>,
    /// `MIDR_EL1`, for the broken-`CVAL` list; `None` assumes a sane CPU.
    pub midr: Option<u32>,
    /// A matched erratum workaround, if any.
    pub erratum: Option<&'static Erratum>,
    /// FEAT_ECV is implemented (`ARM64_HAS_ECV`), which changes the event
    /// stream encoding.
    pub has_ecv: bool,
}

impl Config {
    /// Drive `timer` on a CPU with `midr`, no overrides.
    #[must_use]
    pub const fn for_cpu(timer: Timer, midr: Option<u32>) -> Self {
        Self {
            timer,
            rate_override: None,
            midr,
            erratum: None,
            has_ecv: false,
        }
    }

    /// `arch_timer_select_ppi` for arm64: the EL2 virtual timer when the
    /// kernel runs at EL2 with VHE (falling back to the EL2 physical
    /// timer), the virtual timer at EL1 when no EL2 exists and firmware
    /// wired it, else the non-secure physical timer.
    #[must_use]
    pub const fn select_timer(in_hyp_mode: bool, hyp_mode_available: bool, ppis: &Ppis) -> Ppi {
        if in_hyp_mode {
            if ppis.hyp_virt.is_some() {
                return Ppi::HypVirt;
            }
            return Ppi::HypPhys;
        }
        if !hyp_mode_available && ppis.virt.is_some() {
            return Ppi::Virt;
        }
        Ppi::PhysNonsecure
    }

    /// The INTID for `ppi`, or `Unsupported::NoInterrupt`
    /// (`arch_timer_of_init`: "No interrupt available, giving up").
    pub const fn intid(ppi: Ppi, ppis: &Ppis) -> Result<u32> {
        match ppis.get(ppi) {
            Some(i) => Ok(i),
            None => Err(Error::Unsupported(Unsupported::NoInterrupt)),
        }
    }
}

/// A memory-mapped frame that has left the bus: `CTL` (bits 3..32 RES0)
/// or the 64-bit counter (2^64 ticks is millennia) reading all ones. A
/// system-register timer never matches. One compare on values the data
/// path read anyway.
#[inline(always)]
const fn gone(ctl: Ctl, count: u64) -> bool {
    ctl.is_all_ones() || count == u64::MAX
}

/// Rate below which Linux warns (`validate_timer_rate`: "Arch timer
/// frequency < 1MHz can cause trouble").
pub const MIN_SANE_RATE_HZ: u32 = 1_000_000;

/// One CPU's timer.
pub struct ArchTimer<S: SysReg> {
    regs: S,
    timer: Timer,
    rate: u32,
    width: u32,
    max_delta: u64,
    unstable_counter: bool,
    has_ecv: bool,
}

impl<S: SysReg> ArchTimer<S> {
    /// Attach: read the rate (or take the override), validate it, infer
    /// the counter width and maximum delta. Writes nothing.
    pub fn new(regs: S, cfg: Config) -> Result<Self> {
        let hw = regs.cntfrq();
        if hw == u32::MAX {
            return Err(Error::Gone);
        }
        let rate = cfg.rate_override.unwrap_or(hw);
        if rate == 0 {
            return Err(Unsupported::NoRate.into());
        }
        let broken = cfg.midr.is_some_and(has_broken_cval);
        Ok(Self {
            regs,
            timer: cfg.timer,
            rate,
            width: counter_width(rate),
            max_delta: check_delta(rate, broken),
            unstable_counter: cfg.erratum.is_some_and(|e| e.unstable_counter),
            has_ecv: cfg.has_ecv,
        })
    }

    /// The register handle.
    pub fn regs(&self) -> &S {
        &self.regs
    }
    /// The timer driven.
    #[must_use]
    pub const fn timer(&self) -> Timer {
        self.timer
    }
    /// Counter frequency in Hz (`arch_timer_get_rate`).
    #[must_use]
    pub const fn rate(&self) -> u32 {
        self.rate
    }
    /// Is the rate below the 1 MHz Linux warns about?
    #[must_use]
    pub const fn rate_is_low(&self) -> bool {
        self.rate < MIN_SANE_RATE_HZ
    }
    /// Inferred counter width in bits.
    #[must_use]
    pub const fn counter_width(&self) -> u32 {
        self.width
    }
    /// Largest one-shot delta accepted, in ticks.
    #[must_use]
    pub const fn max_delta(&self) -> u64 {
        self.max_delta
    }
    /// Does the matched erratum make the counter unstable?
    #[must_use]
    pub const fn has_unstable_counter(&self) -> bool {
        self.unstable_counter
    }

    /// The counter now (`arch_timer_read_counter`).
    #[inline]
    #[must_use]
    pub fn counter(&self) -> u64 {
        self.regs.counter(self.timer)
    }
    /// Nanoseconds since the counter's origin.
    #[inline]
    #[must_use]
    pub fn now_ns(&self) -> u64 {
        ticks_to_ns(self.counter(), self.rate)
    }
    /// Convert a duration to ticks, rounding up.
    #[inline]
    #[must_use]
    pub const fn ticks_for_ns(&self, ns: u64) -> u64 {
        ns_to_ticks(ns, self.rate)
    }
    /// Convert ticks to nanoseconds.
    #[inline]
    #[must_use]
    pub const fn ns_for_ticks(&self, ticks: u64) -> u64 {
        ticks_to_ns(ticks, self.rate)
    }

    /// `arch_timer_shutdown`: clear `ENABLE`, leaving the mask bit alone.
    #[inline]
    pub fn shutdown(&self) {
        let ctl = self.regs.ctl(self.timer).without(Ctl::ENABLE);
        self.regs.set_ctl(self.timer, ctl);
    }

    /// `set_next_event`: fire `delta` ticks from now. `CVAL` is written
    /// before `CTL` (enabled, unmasked), as Linux does, so the timer never
    /// runs against a stale compare value. A frame that reads all ones
    /// is [`Error::Gone`] and is not written.
    #[inline]
    pub fn set_next_event(&self, delta: u64) -> Result<()> {
        if delta > self.max_delta {
            return Err(Invalid::DeltaTooLarge {
                delta,
                max: self.max_delta,
            }
            .into());
        }
        let ctl = self.regs.ctl(self.timer);
        let cnt = self.regs.counter(self.timer);
        if gone(ctl, cnt) {
            return Err(Error::Gone);
        }
        self.regs.set_cval(self.timer, cnt.wrapping_add(delta));
        self.regs
            .set_ctl(self.timer, ctl.with(Ctl::ENABLE, 1).without(Ctl::IMASK));
        Ok(())
    }

    /// [`set_next_event`](Self::set_next_event) with the delta in
    /// nanoseconds, rounded up to whole ticks.
    #[inline]
    pub fn set_next_event_ns(&self, ns: u64) -> Result<()> {
        self.set_next_event(ns_to_ticks(ns, self.rate))
    }

    /// Fire at absolute counter value `cval` (what a tickless kernel with
    /// its own deadline arithmetic programs). The delta from now must fit.
    #[inline]
    pub fn set_deadline(&self, cval: u64) -> Result<()> {
        let now = self.regs.counter(self.timer);
        if now == u64::MAX {
            return Err(Error::Gone);
        }
        let delta = cval.wrapping_sub(now);
        if delta > self.max_delta {
            return Err(Invalid::DeltaTooLarge {
                delta,
                max: self.max_delta,
            }
            .into());
        }
        let ctl = self.regs.ctl(self.timer);
        if gone(ctl, now) {
            return Err(Error::Gone);
        }
        self.regs.set_cval(self.timer, cval);
        self.regs
            .set_ctl(self.timer, ctl.with(Ctl::ENABLE, 1).without(Ctl::IMASK));
        Ok(())
    }

    /// `timer_handler`: if the timer has fired (`ISTATUS`), mask it so the
    /// level-sensitive PPI drops, and report `true`; the caller then runs
    /// its event handler and re-arms with [`set_next_event`](Self::set_next_event).
    /// `false` means the interrupt was not this timer's (`IRQ_NONE`).
    ///
    /// This is the IRQ context's whole interface: it takes `&self` and no
    /// `hal`, touches one register and holds no state, so the timer is its
    /// own IRQ handle (one per CPU, like the registers it banks).
    ///
    /// A `CTL` of all ones (a memory-mapped frame that has left the bus;
    /// bits 3..32 are RES0) is not this timer's interrupt.
    #[inline]
    pub fn take_irq(&self) -> bool {
        let ctl = self.regs.ctl(self.timer);
        if ctl.is_set(Ctl::ISTATUS) && !ctl.is_all_ones() {
            self.regs.set_ctl(self.timer, ctl.with(Ctl::IMASK, 1));
            true
        } else {
            false
        }
    }

    /// Has the timer fired and not been masked (`ISTATUS` while enabled)?
    #[inline]
    #[must_use]
    pub fn is_pending(&self) -> bool {
        self.regs.ctl(self.timer).is_set(Ctl::ISTATUS)
    }
    /// Is the timer enabled?
    #[inline]
    #[must_use]
    pub fn is_enabled(&self) -> bool {
        self.regs.ctl(self.timer).is_set(Ctl::ENABLE)
    }

    /// `arch_counter_set_user_access`: EL0 may read the virtual counter
    /// (unless an erratum makes it unstable) and nothing else; event
    /// stream off.
    pub fn set_user_access(&self) {
        let k = cntkctl_user_access(self.regs.cntkctl(), !self.unstable_counter);
        self.regs.set_cntkctl(k);
    }

    /// `arch_timer_configure_evtstream`: enable the event stream at the
    /// divider closest to one event per 100 µs; returns the divider.
    pub fn configure_evtstream(&self) -> u32 {
        let d = evtstream_divider(self.rate);
        let k = cntkctl_for_evtstream(self.regs.cntkctl(), d, self.has_ecv);
        self.regs.set_cntkctl(k);
        d
    }

    /// Save the access and event-stream register before CPU power down.
    /// The caller withdraws event-stream availability on this CPU.
    /// Linux arch_timer_cpu_pm_notify, CPU_PM_ENTER.
    pub fn save_access(&self) -> Result<SavedAccess> {
        let value = self.regs.cntkctl();
        if value.0 == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(SavedAccess(value))
    }
    /// Restore the saved settings on the same CPU after resume or an
    /// aborted entry. Return whether the event stream was enabled.
    #[must_use]
    pub fn restore_access(&self, saved: SavedAccess) -> bool {
        self.regs.set_cntkctl(saved.0);
        saved.0.is_set(crate::Cntkctl::EVNTEN)
    }

    /// Give the register handle back.
    pub fn into_regs(self) -> S {
        self.regs
    }
}

/// Per-CPU access state across suspend. The timer deadline is separate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SavedAccess(crate::Cntkctl);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ppi_selection_follows_linux() {
        let p = Ppis::ARM_RECOMMENDED;
        assert_eq!(Config::select_timer(false, false, &p), Ppi::Virt);
        assert_eq!(Config::select_timer(false, true, &p), Ppi::PhysNonsecure);
        assert_eq!(Config::select_timer(true, true, &p), Ppi::HypPhys);
        let with_hv = Ppis {
            hyp_virt: Some(28),
            ..p
        };
        assert_eq!(Config::select_timer(true, true, &with_hv), Ppi::HypVirt);
        let no_virt = Ppis { virt: None, ..p };
        assert_eq!(
            Config::select_timer(false, false, &no_virt),
            Ppi::PhysNonsecure
        );
        assert_eq!(Config::intid(Ppi::Virt, &p), Ok(27));
        assert_eq!(
            Config::intid(Ppi::HypVirt, &p),
            Err(Error::Unsupported(Unsupported::NoInterrupt))
        );
        assert_eq!(Ppi::Virt.timer(), Timer::Virt);
        assert_eq!(Ppi::HypPhys.timer(), Timer::Phys);
        assert_eq!(Ppi::PhysSecure.name(), "sec-phys");
        assert_eq!(Ppi::HypVirt.name(), "hyp-virt");
        assert_eq!(p.get(Ppi::PhysSecure), Some(29));
    }
}
