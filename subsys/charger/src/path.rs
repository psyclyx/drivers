//! Electrical limits and component interfaces. All values in micro-units.
use core::{future::Future, time::Duration};
use hw::{Diag, Sleep, error::BusError};

/// Path active at the input selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    /// Wired VBUS.
    Usb,
    /// Inductive receiver.
    Wireless,
}
/// A programmed supply voltage and current ceiling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Point {
    /// Voltage in microvolts.
    pub uv: u32,
    /// Current in microamps.
    pub ua: u32,
}
impl Point {
    /// Conservative power in microwatts, rounded up.
    pub const fn microwatts(self) -> u64 {
        (self.uv as u64 * self.ua as u64).div_ceil(1_000_000)
    }
}
/// Independent safety ceilings for a source and its cable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// Absolute maximum voltage.
    pub max_uv: u32,
    /// Absolute maximum current.
    pub max_ua: u32,
    /// Absolute maximum power.
    pub max_uw: u32,
}
impl Limits {
    /// Check a nonzero operating point without multiplying in 32 bits.
    pub const fn allows(self, p: Point) -> bool {
        p.uv != 0
            && p.ua != 0
            && p.uv <= self.max_uv
            && p.ua <= self.max_ua
            && p.uv as u64 * p.ua as u64 <= self.max_uw as u64 * 1_000_000
    }
    /// Maximum integer current at the requested voltage, or zero outside the limits.
    pub const fn current(self, uv: u32) -> u32 {
        if uv == 0 || uv > self.max_uv {
            return 0;
        }
        let ua = self.max_uw as u64 * 1_000_000 / uv as u64;
        if ua < self.max_ua as u64 {
            ua as u32
        } else {
            self.max_ua
        }
    }
    /// Combine thermal, cable, device and policy caps.
    #[must_use]
    pub fn intersect(self, other: Self) -> Self {
        Self {
            max_uv: self.max_uv.min(other.max_uv),
            max_ua: self.max_ua.min(other.max_ua),
            max_uw: self.max_uw.min(other.max_uw),
        }
    }
}
/// Usable programmable output window after applying all limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Envelope {
    /// Physical input.
    pub input: Input,
    /// Minimum voltage.
    pub min_uv: u32,
    /// Voltage increment measured from zero.
    pub step_uv: u32,
    /// Current increment measured from zero.
    pub step_ua: u32,
    /// Absolute ceilings, including negotiated power limits.
    pub limits: Limits,
}
impl Envelope {
    /// Include both the electrical limits and the exact programming grid.
    pub const fn allows(self, p: Point) -> bool {
        self.min_uv != 0
            && self.step_uv != 0
            && self.step_ua != 0
            && self.limits.allows(p)
            && p.uv >= self.min_uv
            && p.uv.is_multiple_of(self.step_uv)
            && p.ua.is_multiple_of(self.step_ua)
    }
    /// Round down an already acceptable voltage and clamp current to
    /// the available power. Return no point for a zero or empty grid.
    pub fn floor(self, p: Point) -> Option<Point> {
        if self.step_uv == 0 || self.step_ua == 0 || p.uv > self.limits.max_uv {
            return None;
        }
        let uv = p.uv / self.step_uv * self.step_uv;
        let ua = p.ua.min(self.limits.current(uv)) / self.step_ua * self.step_ua;
        let actual = Point { uv, ua };
        self.allows(actual).then_some(actual)
    }
}
/// Command to a variable input supply.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Return to a previously agreed fixed output.
    Fixed,
    /// Set output, including any required contract negotiation.
    Programmable(Point),
}
/// A source that can maintain an explicit variable supply agreement.
/// Errors may leave the output at either the old or requested setting.
pub trait Source<B: ?Sized> {
    /// Adapter-specific failure.
    type Error: BusError;
    /// Current negotiated capability for this adapter.
    fn envelope(&self) -> core::result::Result<Envelope, Self::Error>;
    /// Set and verify the source. A programmable request must be exact.
    fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> impl Future<Output = core::result::Result<Point, Self::Error>>;
    /// Check status and renew a contract when required.
    fn check<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> impl Future<Output = core::result::Result<Point, Self::Error>>;
}
/// Source measurements for evaluating a short discharge pulse. Use an
/// open-circuit estimate and series resistance for the current pack
/// with a fresh measurement of the load before requesting the pulse.
/// Positive current denotes discharge, opposite to [`Pack::current_ua`].
/// Linux `PSY_IIO_VOLTAGE_OCV`, `PSY_IIO_RESISTANCE` and
/// `PSY_IIO_CURRENT_NOW` on the QG provider.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Battery {
    /// Open-circuit voltage in µV.
    pub ocv_uv: u32,
    /// Cell resistance in µΩ.
    pub resistance_uohm: u32,
    /// Non-flash battery load in µA, positive during discharge.
    pub load_ua: i32,
}

/// Gauge observation normalized for charging decisions. Discard it on
/// expiry, loss of power, reset or a pack change. The host validates
/// the model, thermal source and age before submitting a sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pack {
    /// Measured cell voltage.
    pub voltage_uv: u32,
    /// Signed current, positive when charging.
    pub current_ua: i64,
    /// Pack temperature in millidegrees Celsius.
    pub temperature_mc: i32,
    soc: u16,
}
impl Pack {
    /// Construct from a nonzero cell voltage and a state of charge in
    /// basis points from zero through 10,000.
    pub const fn new(
        voltage_uv: u32,
        current_ua: i64,
        temperature_mc: i32,
        soc: u16,
    ) -> Option<Self> {
        if voltage_uv == 0 || soc > 10_000 {
            return None;
        }
        Some(Self {
            voltage_uv,
            current_ua,
            temperature_mc,
            soc,
        })
    }
    /// Remaining state of charge in basis points.
    pub const fn soc(self) -> u16 {
        self.soc
    }
    /// Whole percent rounded down.
    pub const fn percent(self) -> u8 {
        (self.soc / 100) as u8
    }
}

/// Pack limits supplied to the primary charger.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Load {
    /// Float voltage in microvolts.
    pub float_uv: u32,
    /// Fast-charge ceiling in microamps at the battery.
    pub charge_ua: u32,
    /// Input current ceiling in microamps.
    pub input_ua: u32,
}
/// Main charger and switch state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// Charging disabled and direct paths open.
    Off,
    /// Leave this source available during negotiation. Keep both
    /// charging paths off, including any switches to an external pump.
    /// A wireless receiver must retain power.
    Isolate(Input),
    /// Power the system from a selected input with the battery charge
    /// path and external converters disabled. Verify the retained
    /// input limit and inhibition before returning.
    System {
        /// Selected system supply.
        input: Input,
        /// Maximum current drawn from that supply.
        input_ua: u32,
        /// Battery voltage ceiling retained while charging is disabled.
        float_uv: u32,
    },
    /// Conventional buck charger.
    Charge(Input, Load),
    /// Protected path to an external converter with the buck disabled.
    Direct {
        /// Selected and negotiated supply.
        input: Input,
        /// Maximum converter input in microamps.
        input_ua: u32,
        /// Maximum charge current in microamps at the pack. The
        /// converter enforces this limit during direct charging.
        charge_ua: u32,
    },
}
/// A primary charger with an input selector. The implementation must
/// reject a route it cannot drive and avoid rounding any limit up.
pub trait Buck<B: ?Sized> {
    /// Provider failure.
    type Error: BusError;
    /// Apply this route, including the input protection switches.
    /// Repeat `Off` to recover a cancelled or uncertain operation.
    /// Quiesce any external converter before switching away from
    /// `Direct`. On an emergency cutoff isolate both input paths.
    fn route<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        r: Route,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Inspect protection status and service the watchdog.
    fn check<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}
/// Forward conversion ratio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Ratio {
    /// 2:1 converter.
    Two = 2,
    /// 4:1 converter.
    Four = 4,
}
/// Immutable protection and control targets for one direct charge cycle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cycle {
    /// Selected ratio.
    pub ratio: Ratio,
    /// Float voltage.
    pub float_uv: u32,
    /// Desired converter input current.
    pub input_ua: u32,
    /// Terminate at this input current in constant voltage mode.
    pub topoff_ua: u32,
    /// Pack voltage sampled before switching.
    pub pack_uv: u32,
}
/// Direct converter regulation phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Initial ramp.
    Ramp,
    /// Regulate charge current.
    Current,
    /// Hold float voltage.
    Voltage,
    /// End of charge.
    Done,
}
/// One software feedback sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Step {
    /// Current loop state.
    pub phase: Phase,
    /// Next supply request. Ignore on completion.
    pub point: Point,
    /// Minimum interval before sampling again.
    pub after: Duration,
}
/// A strictly lower setting for an orderly converter shutdown.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reduction {
    /// Next confirmed supply setting. Neither coordinate may rise.
    pub point: Point,
    /// Minimum settling time before another step.
    pub after: Duration,
}
/// Direct converter with its device-specific feedback law.
pub trait Pump<B: ?Sized> {
    /// Provider failure.
    type Error: BusError;
    /// Arm protection and compute the initial source setting with the load off.
    fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        source: Envelope,
        target: Cycle,
    ) -> impl Future<Output = core::result::Result<Point, Self::Error>>;
    /// Verify the confirmed preset and measured input, then enable conversion.
    fn enable<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        confirmed: Point,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// Confirm the last request, check protection, service the watchdog
    /// and run one feedback step.
    fn step<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        confirmed: Point,
    ) -> impl Future<Output = core::result::Result<Step, Self::Error>>;
    /// Reduce a live load one step during orderly shutdown, or return
    /// `None` to stop now. On protection, loss of power or lost
    /// communication skip the ramp and call [`Self::stop`] immediately.
    fn reduce<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        confirmed: Point,
    ) -> impl Future<Output = core::result::Result<Option<Reduction>, Self::Error>>;
    /// Turn off and verify idle. Repeat on uncertain completion.
    fn stop<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
}
/// Connector gating state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GateMode {
    /// Stop CC toggling and isolate power and data.
    Block,
    /// Observe the attached cable without drawing current.
    Detect,
    /// Re-enable normal attach and role handling.
    Open,
}
/// A Type-C connector under thermal or moisture control.
pub trait Gate<B: ?Sized> {
    /// Provider failure.
    type Error: BusError;
    /// Change connector gating. Repeated requests must be safe.
    fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: GateMode,
    ) -> impl Future<Output = core::result::Result<(), Self::Error>>;
    /// True if CC, VBUS or an external detect pin indicates attachment.
    fn plugged<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> impl Future<Output = core::result::Result<bool, Self::Error>>;
}
