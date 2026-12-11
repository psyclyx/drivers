//! Everything that can go wrong, as data. `Error::Gone` is a register
//! reading all ones: nothing answers at the block's address
//! (`hpet_cfg_working()`: "Config register invalid").

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `HPET_CFG` to read something other than all ones
        /// (`hpet_cfg_working()`, the SB700 SMM emulation warm-up).
        CfgWorking => "HPET_CFG to read a valid value",
        /// The main counter to move after a restart (`hpet_counting()`:
        /// "Counter not counting").
        Counting => "the main counter to move",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A timer index at or beyond `NUM_TIM_CAP + 1`.
        Timer(u8) => "no timer {}",
        /// A periodic period (ns) that converts to a tick count outside
        /// `HPET_MIN_PROG_DELTA..=0x7fff_ffff` (the clockevents bounds
        /// Linux registers with).
        Period { period_ns: u64, ticks: u64 } => "period {period_ns} ns = {ticks} ticks is out of range",
        /// An I/O APIC input the timer's `Tn_INT_ROUTE_CAP` does not list,
        /// or above 31.
        Route(u8) => "I/O APIC input {} not routable",
    }
    /// What the device does not offer.
    pub enum Unsupported {
        /// `HPET_PERIOD` outside `HPET_MIN_PERIOD..=HPET_MAX_PERIOD`
        /// (`hpet_enable()` gives up on the block).
        Period(u32) => "counter period {} fs out of range",
        /// The timer has no `PERIODIC_CAP`.
        NoPeriodic(u8) => "timer {} has no periodic mode",
        /// The timer has no `FSB_CAP`.
        NoFsb(u8) => "timer {} has no FSB delivery",
        /// The block has no `LEGSUP`.
        NoLegacyRouting => "no legacy replacement routing",
        /// `hpet=disable`: the caller's policy refuses the block.
        Disabled => "disabled by policy (hpet=disable)",
    }
}

/// The event programmed with [`Timer::set_next_event`](crate::Timer::set_next_event)
/// is already in the past or too close (`hpet_clkevt_set_next_event()`
/// returns `-ETIME`): not a failure but the data path's answer, so it is
/// its own one-word type rather than an [`Error`]. The caller treats the
/// event as expired and re-arms further out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Elapsed;

impl core::fmt::Display for Elapsed {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("event already elapsed (-ETIME)")
    }
}

impl core::error::Error for Elapsed {}
