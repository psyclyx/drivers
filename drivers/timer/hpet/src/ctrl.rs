//! The control path: attach, `hpet_enable()`'s validation and sanitising,
//! the main counter, legacy routing, handing out timers.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `hpet_enable()` up to the first write: period check, frequency, `HPET_ID`, boot configuration capture |
//! | [`Controller::enable`] | `hpet_cfg_working()`, the global and per-channel sanitising, `hpet_counting()`, `hpet_enable_legacy_int()` |
//! | [`Controller::disable`] | `hpet_disable()` |
//! | [`Controller::restart_counter`] and friends | `hpet_stop_counter()`, `hpet_reset_counter()`, `hpet_start_counter()`, `hpet_restart_counter()` |
//! | [`Controller::read_counter`] | `read_hpet()` / `hpet_readl(HPET_COUNTER)` |
//! | [`Controller::timer`] | `struct hpet_channel` |

use core::time::Duration;

use hw::lifecycle;
use hw::time::{ms, us};
use hw::{Bound, Diag, Mmio, Sleep, log, wait};

use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::quirks::{self, Policy};
use crate::regs::{
    Cfg, HPET_CFG, HPET_COUNTER, HPET_COUNTER_HI, HPET_ID, HPET_MAX_TIMERS, HPET_PERIOD,
    HPET_STATUS, TnCfg, hpet_tn_cfg, hpet_tn_route_cap,
};
use crate::timer::Timer;
use crate::wire::{Capabilities, TimerCaps, frequency_hz, ns_to_ticks, ticks_to_ns};

/// Every bounded wait and fixed delay the control path performs, with
/// Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `HPET_CFG` to stop reading all ones (`hpet_cfg_working()`: 1000
    /// reads, "the HPET access takes thousands of CPU cycles"; expressed
    /// as time here).
    pub cfg_working: Bound,
    /// The main counter to move after a restart (`hpet_counting()`: 200000
    /// TSC cycles, "4 GHz == 50us, 1 GHz == 200us"; the bound here is
    /// generous because `Clock::now` is the caller's clock, not the TSC).
    pub counting: Bound,
    /// The pause between the two comparator writes of
    /// `hpet_clkevt_set_state_periodic()` (`udelay(1)`).
    pub setval_delay: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        cfg_working: Bound::new(ms(1), us(1)),
        counting: Bound::new(ms(1), us(1)),
        setval_delay: us(1),
    };
}

/// Where the block is in its lifecycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Attached: capabilities read, nothing written.
    Attached,
    /// [`Controller::enable`] succeeded: sanitised, counting.
    Enabled,
    /// [`Controller::disable`] restored the boot configuration.
    Disabled,
    /// [`Controller::enable`] failed: the block never answered or does
    /// not count.
    Failed,
}

hw::staged! {
    State {
        Attached => Attached,
        Enabled => Running,
        Disabled => Stopped,
        Failed => Failed,
    }
}

/// Caller-supplied configuration: Linux's command-line policy and the
/// decisions `hpet_enable()` / `hpet_legacy_clockevent_register()` take.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// `hpet=` policy.
    pub policy: Policy,
    /// Program every timer in 32-bit mode (`HPET_TN_32BIT`), as Linux
    /// always does: the clockevent arithmetic is 32-bit.
    pub force_32bit: bool,
    /// Turn on legacy replacement routing in [`Controller::enable`] when
    /// `LEG_RT_CAP` is set (`hpet_legacy_clockevent_register()` →
    /// `hpet_enable_legacy_int()`).
    pub legacy_routing: bool,
    /// `CONFIG_HPET_EMULATE_RTC`: legacy routing needs timer 1 for the
    /// RTC emulation, so a block with one timer is refused.
    pub emulate_rtc: bool,
    /// Allow periodic mode on timer 0 even without `PERIODIC_CAP`
    /// ("Legacy horrors and sins from the past ... Both Qemu and the
    /// failing hardware machine support periodic mode despite the fact
    /// that both don't advertise it").
    pub legacy_assume_periodic: bool,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults on x86. There is no PCI table: the block's address
    /// comes from ACPI or a chipset quirk, both the caller's.
    pub const LINUX: Self = Self {
        policy: Policy {
            disable: false,
            force: false,
            msi_disable: false,
        },
        force_32bit: true,
        legacy_routing: true,
        emulate_rtc: true,
        legacy_assume_periodic: true,
        timeouts: Timeouts::LINUX,
    };
}

/// One HPET block: the register handle, what its capabilities say, and
/// the configuration captured at attach so [`Controller::disable`] can
/// restore it.
///
/// Immutable after construction except for the enable state; the counter
/// operations take `&self` because they are idempotent register writes.
/// Timers are separate values ([`Timer`]) so each may live with its CPU.
#[derive(Debug)]
pub struct Controller<M: Mmio> {
    regs: M,
    caps: Capabilities,
    freq_hz: u64,
    cfg: Config,
    boot_cfg: Cfg,
    boot_timer_cfg: [u32; HPET_MAX_TIMERS],
    timer_caps: [TimerCaps; HPET_MAX_TIMERS],
    state: State,
}

impl<M: Mmio> Controller<M> {
    /// Attach: read the capabilities and every timer's configuration,
    /// validate the period (`hpet_enable()`: `HPET_MIN_PERIOD..=HPET_MAX_PERIOD`),
    /// derive the frequency. Writes nothing.
    ///
    /// Errors: `Gone` when `HPET_ID` reads all ones,
    /// `Unsupported::Period` for a period out of range,
    /// `Unsupported::NoLegacyRouting` when `emulate_rtc` needs two timers
    /// and the block has one, `Unsupported::Disabled` with
    /// `policy.disable` set (the caller asked for no HPET).
    pub fn new(regs: M, cfg: Config) -> Result<Self> {
        if cfg.policy.disable {
            return Err(Unsupported::Disabled.into());
        }
        let id = regs.read(HPET_ID);
        if id.is_all_ones() {
            return Err(Error::Gone);
        }
        let period_fs = regs.read(HPET_PERIOD);
        // A block that left between the two reads: all ones would
        // otherwise be an out-of-range period (`Unsupported`).
        if period_fs == u32::MAX {
            return Err(Error::Gone);
        }
        let freq_hz = frequency_hz(period_fs)?;
        let caps = Capabilities::decode(id, period_fs);
        if cfg.legacy_routing && quirks::legacy_needs_two_timers(caps.timers, cfg.emulate_rtc) {
            return Err(Unsupported::NoLegacyRouting.into());
        }
        let boot_cfg = regs.read(HPET_CFG);
        let mut boot_timer_cfg = [0u32; HPET_MAX_TIMERS];
        let mut timer_caps = [TimerCaps::default(); HPET_MAX_TIMERS];
        for n in 0..caps.timers {
            let tcfg = regs.read(hpet_tn_cfg(n));
            boot_timer_cfg[usize::from(n)] = tcfg.raw();
            timer_caps[usize::from(n)] = TimerCaps::decode(tcfg, regs.read(hpet_tn_route_cap(n)));
        }
        // The boot configuration and route capabilities may read all ones
        // legitimately; `HPET_ID` (bit 14 is reserved) may not. Read it again
        // so a block that left during the walk is `Gone`, not a set of
        // garbage capabilities.
        if regs.read(HPET_ID).is_all_ones() {
            return Err(Error::Gone);
        }
        Ok(Self {
            regs,
            caps,
            freq_hz,
            cfg,
            boot_cfg,
            boot_timer_cfg,
            timer_caps,
            state: State::Attached,
        })
    }

    /// The block's capabilities.
    #[inline]
    pub const fn caps(&self) -> &Capabilities {
        &self.caps
    }
    /// Main counter frequency in Hz (`hpet_freq`).
    #[inline]
    #[must_use]
    pub const fn frequency_hz(&self) -> u64 {
        self.freq_hz
    }
    /// The configuration.
    #[inline]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// `HPET_CFG` as found at attach (`hpet_base.boot_cfg`).
    #[inline]
    #[must_use]
    pub const fn boot_cfg(&self) -> Cfg {
        self.boot_cfg
    }
    /// Has [`enable`](Self::enable) succeeded?
    #[inline]
    #[must_use]
    pub const fn is_enabled(&self) -> bool {
        matches!(self.state, State::Enabled)
    }
    /// Where the block is in its lifecycle.
    #[inline]
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The register handle.
    #[inline]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// Timer `n`'s capabilities.
    pub fn timer_caps(&self, n: u8) -> Result<TimerCaps> {
        if n >= self.caps.timers {
            return Err(Invalid::Timer(n).into());
        }
        Ok(self.timer_caps[usize::from(n)])
    }
    /// Timer `n`'s configuration as found at attach (`hc->boot_cfg`).
    pub fn boot_timer_cfg(&self, n: u8) -> Result<TnCfg> {
        if n >= self.caps.timers {
            return Err(Invalid::Timer(n).into());
        }
        Ok(TnCfg(self.boot_timer_cfg[usize::from(n)]))
    }

    /// Counter ticks to nanoseconds at this block's period.
    #[inline]
    #[must_use]
    pub const fn ticks_to_ns(&self, ticks: u64) -> u64 {
        ticks_to_ns(ticks, self.caps.period_fs)
    }
    /// Nanoseconds to counter ticks at this block's frequency.
    #[inline]
    #[must_use]
    pub const fn ns_to_ticks(&self, ns: u64) -> u64 {
        ns_to_ticks(ns, self.freq_hz)
    }

    /// `read_hpet()`: the low dword of the main counter, which is all the
    /// Linux clocksource uses (`HPET_MASK = CLOCKSOURCE_MASK(32)`).
    #[inline(always)]
    #[must_use]
    pub fn read_counter(&self) -> u32 {
        self.regs.read(HPET_COUNTER)
    }

    /// The full 64-bit main counter through dword reads with the hi/lo/hi
    /// check a 32-bit bus needs (HPET 1.0a §2.4.7 "software should read
    /// the high 32 bits, then the low, then the high again"). When the high
    /// half moved, the low half wrapped between the reads, so one more
    /// low read pairs with the second high read: at most four reads, no
    /// retry loop (a second carry needs 2^32 ticks, minutes, between two
    /// adjacent reads).
    #[inline]
    #[must_use]
    pub fn read_counter64(&self) -> u64 {
        let hi = self.regs.read(HPET_COUNTER_HI);
        let lo = self.regs.read(HPET_COUNTER);
        let hi2 = self.regs.read(HPET_COUNTER_HI);
        let lo = if hi == hi2 {
            lo
        } else {
            self.regs.read(HPET_COUNTER)
        };
        u64::from(hi2) << 32 | u64::from(lo)
    }

    /// `hpet_stop_counter()`: clear `HPET_CFG.ENABLE`.
    #[inline]
    pub fn stop_counter(&self) {
        self.regs.modify(HPET_CFG, |c: Cfg| c.without(Cfg::ENABLE));
    }
    /// `hpet_start_counter()`: set `HPET_CFG.ENABLE`.
    #[inline]
    pub fn start_counter(&self) {
        self.regs.modify(HPET_CFG, |c: Cfg| c.with(Cfg::ENABLE, 1));
    }
    /// `hpet_reset_counter()`: zero both halves of the main counter
    /// (which the spec only allows while it is stopped).
    #[inline]
    pub fn reset_counter(&self) {
        self.regs.write(HPET_COUNTER, 0);
        self.regs.write(HPET_COUNTER_HI, 0);
    }
    /// `hpet_restart_counter()`: stop, reset, start.
    #[inline]
    pub fn restart_counter(&self) {
        self.stop_counter();
        self.reset_counter();
        self.start_counter();
    }

    /// `HPET_STATUS`, not acknowledged: one bit per level-triggered timer
    /// with an interrupt pending.
    #[inline]
    #[must_use]
    pub fn irq_status(&self) -> u32 {
        self.regs.read(HPET_STATUS)
    }
    /// Read `HPET_STATUS` and acknowledge (write-one-to-clear) every bit
    /// it held; returns them. For a caller with one interrupt for the
    /// block; a timer that owns its line uses [`Timer::take_irq`].
    #[inline]
    pub fn take_irq(&self) -> u32 {
        let pending = self.regs.read(HPET_STATUS);
        if pending != 0 {
            self.regs.write(HPET_STATUS, pending);
        }
        pending
    }

    /// `hpet_enable()` after the mapping: wait for the configuration
    /// register to answer (`hpet_cfg_working()`), sanitise the global and
    /// per-timer configuration, restart the counter and check it counts
    /// (`hpet_counting()`), then turn on legacy routing if configured and
    /// offered. On failure the block is [`State::Failed`]; the waits
    /// report themselves (`Event::Waited`), so the only log lines are
    /// Linux's "Unknown bits" warnings and the summary.
    pub async fn enable<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        let r = self.enable_inner(hal).await;
        let to = if r.is_ok() {
            State::Enabled
        } else {
            State::Failed
        };
        lifecycle::enter(hal, &mut self.state, to);
        r
    }

    async fn enable_inner<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        let t = self.cfg.timeouts;
        // linux: hpet_cfg_working() — the AMD SB700 SMM emulation answers
        // all ones until it has initialised; one that never does is gone.
        // The value that answered is the one `hpet_enable()` reads next.
        let regs = &self.regs;
        let mut cfg = wait::until(hal, Wait::CfgWorking, t.cfg_working, || {
            let c = regs.read(HPET_CFG);
            (!c.is_all_ones()).then_some(c)
        })
        .await
        .map_err(|_| Error::Gone)?;

        // linux: "Read, store and sanitize the global configuration"
        let boot_cfg = cfg;
        cfg = cfg.without(Cfg::ENABLE).without(Cfg::LEGACY);
        self.regs.write(HPET_CFG, cfg);
        if cfg.raw() != 0 {
            log!(hal, Warn, "Global config: Unknown bits {:#x}", cfg.raw());
        }

        // linux: "Read, store and sanitize the per channel configuration".
        // Kept aside until the block proves it counts, so a block that
        // leaves half-way does not overwrite what attach read.
        let mut boot_timer_cfg = self.boot_timer_cfg;
        let mut timer_caps = self.timer_caps;
        for n in 0..self.caps.timers {
            let mut tcfg = self.regs.read(hpet_tn_cfg(n));
            // Bits 0, 7 and 16..32 are reserved (HPET 1.0a §2.3.8).
            if tcfg.is_all_ones() {
                return Err(Error::Gone);
            }
            boot_timer_cfg[usize::from(n)] = tcfg.raw();
            timer_caps[usize::from(n)] =
                TimerCaps::decode(tcfg, self.regs.read(hpet_tn_route_cap(n)));
            tcfg = tcfg
                .without(TnCfg::ENABLE)
                .without(TnCfg::LEVEL)
                .without(TnCfg::FSB);
            self.regs.write(hpet_tn_cfg(n), tcfg);
            let unknown = tcfg.raw() & !TnCfg::KNOWN;
            if unknown != 0 {
                log!(hal, Warn, "Channel #{n} config: Unknown bits {unknown:#x}");
            }
        }

        // linux: hpet_counting() — "Validate that the counter is counting.
        // This needs to be done after sanitizing the config registers to
        // properly deal with force enabled HPETs."
        self.restart_counter();
        // A read of all ones is not progress: the low dword shows it for
        // one tick in 2^32, an absent block on every read, so two in a row
        // (polls are a tick or more apart) are `Gone` at once.
        let t1 = self.read_counter();
        let mut prev = t1;
        let regs = &self.regs;
        wait::until(hal, Wait::Counting, t.counting, || {
            let now = regs.read(HPET_COUNTER);
            let seen = core::mem::replace(&mut prev, now);
            if now == u32::MAX {
                (seen == u32::MAX).then_some(Err(Error::Gone))
            } else {
                (now != t1).then_some(Ok(()))
            }
        })
        .await
        .map_err(|e| {
            if prev == u32::MAX {
                Error::Gone
            } else {
                e.into()
            }
        })??;
        self.boot_cfg = boot_cfg;
        self.boot_timer_cfg = boot_timer_cfg;
        self.timer_caps = timer_caps;

        log!(
            hal,
            Info,
            "{} timers, {} Hz, 64-bit {}, legacy {}, vendor {:#06x}",
            self.caps.timers,
            self.freq_hz,
            self.caps.counter_64bit,
            self.caps.legacy_routing,
            self.caps.vendor
        );
        if self.cfg.legacy_routing && self.caps.legacy_routing {
            // linux: hpet_legacy_clockevent_register() -> hpet_enable_legacy_int()
            self.set_legacy_routing(true)?;
        }
        Ok(())
    }

    /// `hpet_enable_legacy_int()` and its inverse: `HPET_CFG.LEGACY`.
    /// Requires `LEG_RT_CAP`.
    pub fn set_legacy_routing(&self, on: bool) -> Result<()> {
        if !self.caps.legacy_routing {
            return Err(Unsupported::NoLegacyRouting.into());
        }
        self.regs
            .modify(HPET_CFG, |c: Cfg| c.with(Cfg::LEGACY, u32::from(on)));
        Ok(())
    }

    /// Is legacy replacement routing on?
    #[inline]
    #[must_use]
    pub fn legacy_routing(&self) -> bool {
        self.regs.read(HPET_CFG).is_set(Cfg::LEGACY)
    }

    /// `hpet_disable()`: restore the boot configuration with the enable
    /// bit cleared, restore every timer's boot configuration, and if the
    /// block was running at boot, start it again as it was.
    pub fn disable<H: Diag>(&mut self, hal: &H) {
        let cfg = self.boot_cfg.without(Cfg::ENABLE);
        self.regs.write(HPET_CFG, cfg);
        for n in 0..self.caps.timers {
            self.regs
                .write(hpet_tn_cfg(n), TnCfg(self.boot_timer_cfg[usize::from(n)]));
        }
        if self.boot_cfg.is_set(Cfg::ENABLE) {
            self.regs.write(HPET_CFG, self.boot_cfg);
        }
        lifecycle::enter(hal, &mut self.state, State::Disabled);
    }

    /// Timer `n` over a second handle to the same register block (one
    /// `struct hpet_channel`). The timer touches its own 0x20-byte block,
    /// the main counter, `HPET_CFG.ENABLE` (periodic programming stops
    /// the counter, as Linux's does) and its `HPET_STATUS` bit.
    pub fn timer(&self, n: u8, regs: M) -> Result<Timer<M>> {
        let caps = self.timer_caps(n)?;
        Ok(Timer::new(
            regs,
            n,
            caps,
            self.freq_hz,
            self.cfg.force_32bit,
            self.cfg.legacy_assume_periodic && n == 0,
            self.cfg.timeouts.setval_delay,
        ))
    }

    /// [`timer`](Self::timer) borrowing this controller's handle.
    pub fn timer_ref(&self, n: u8) -> Result<Timer<&M>> {
        let caps = self.timer_caps(n)?;
        Ok(Timer::new(
            &self.regs,
            n,
            caps,
            self.freq_hz,
            self.cfg.force_32bit,
            self.cfg.legacy_assume_periodic && n == 0,
            self.cfg.timeouts.setval_delay,
        ))
    }
}
