//! MAX77779 charger, direct paths, reverse power and external switches.
//! linux: max77779_charger.c (get_usecase, set_insel, set_usecase)
//! and max77779_usecase.c (standby, OTG and wireless TX sequences).
//!
//! Supply GPIOs already configured as outputs. Every signal is optional
//! unless it is the sole actuator of a requested path. The platform
//! negotiates the source and sink limits, manages the external converter
//! and quiesces direct charging before withdrawing its path.
use crate::{
    Charger, Error, Fault, Input, Invalid, Limits, Result,
    charger::{BUCK, CHARGE, CHGIN, ChargeState, MODE, SELECT, WCIN, input},
    error::bus,
};
use core::time::Duration;
use gpio::{Line, Output};
use hw::{
    Diag, Sleep,
    error::BusError,
    lifecycle::enter,
    time::ms,
    wait::{Delay, delay},
};
use i2c::I2c;
const LIMITS: u8 = 0xc1;
const VBYP: u8 = 0xc7;
const CP_EN: u8 = 0x20;
const BAD: Error = Error::Invalid(Invalid::Route);
/// Logical controls with no assumed polarity or controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Switch {
    /// Upstream boost supply.
    Booster,
    /// External VBUS switch.
    External,
    /// Wireless controller enable.
    Wireless,
    /// Wireless thermal override.
    Hold,
    /// Reverse transfer ready.
    TxReady,
    /// Reverse transfer allowed.
    TxAvailable,
    /// Accessory output.
    Pogo,
    /// Wireless direct path.
    Direct,
}

impl Switch {
    const fn bit(self) -> u8 {
        1 << self as u8
    }
}
const EXTERNAL: u8 = Switch::Booster.bit() | Switch::External.bit();
const RECEIVE: u8 = Switch::Wireless.bit();
const AVAILABLE: u8 = Switch::TxAvailable.bit();

/// External switch timings.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Supply settling time on each side of external boost.
    pub boost: Duration,
    /// Delay before connecting an accessory to USB OTG.
    pub pogo: Duration,
}

impl Timeouts {
    /// linux: gs201_otg_enable and gs201_to_otg_usecase.
    pub const LINUX: Self = Self {
        boost: ms(5),
        pogo: ms(40),
    };
}
/// WCIN vote when wireless RX powers only the system.
/// linux: MAX77779_USECASE_WLC_CHARGE_DISABLE_INLIM_LIMIT.
pub const WIRELESS_DISABLED_UA: u32 = 200_000;

/// Caller-supplied switch connections and receiver signaling.
#[derive(Clone, Copy, Debug)]
pub struct Config<P> {
    lines: [Option<Line<P>>; 8],
    notify_charge_disable: bool,
    /// Hardware switching times.
    pub timeouts: Timeouts,
}
impl<P: Copy + Eq> Config<P> {
    /// Start with no external lines.
    pub const fn new(timeouts: Timeouts) -> Self {
        Self {
            lines: [None; 8],
            notify_charge_disable: false,
            timeouts,
        }
    }
    /// Opt into the charge-disable notification expected by some
    /// wireless receivers. The vote applies only to the wireless
    /// system buck. Charging and direct conversion release it.
    pub const fn with_charge_disable_notification(mut self) -> Self {
        self.notify_charge_disable = true;
        self
    }
    // linux: max77779_wcin_charge_disable_work, DC_ICL is a minimum vote.
    fn input_limit(&self, buck: Buck) -> u32 {
        let ua = buck.limits.input_ua;
        if self.notify_charge_disable && !buck.charge && buck.limits.input == Input::Wireless {
            ua.min(WIRELESS_DISABLED_UA)
        } else {
            ua
        }
    }
    /// Map a signal once. Reject shorts between independent logical outputs.
    pub fn bind(&mut self, signal: Switch, line: Line<P>) -> Result<()> {
        if self.lines[signal as usize].is_some()
            || self.lines.iter().flatten().any(|x| x.pin == line.pin)
        {
            return Err(BAD);
        }
        self.lines[signal as usize] = Some(line);
        Ok(())
    }
    /// Resolve a request without accessing the device.
    pub fn plan(&self, request: Route) -> Result<Plan> {
        self.resolve(request).map(|(_, plan)| plan)
    }
    pub(crate) fn resolve(&self, mut request: Route) -> Result<(Route, Plan)> {
        // Validate the unmodified contract before applying a lower vote.
        let mut plan = request.plan()?;
        if let Route::Buck(ref mut buck) = request {
            buck.limits.input_ua = self.input_limit(*buck);
            plan.buck = Some(*buck);
        }
        for name in [Switch::External, Switch::Pogo, Switch::Hold] {
            if plan.on(name) && self.lines[name as usize].is_none() {
                return Err(BAD);
            }
        }
        Ok((request, plan))
    }
}
#[cfg(kani)]
#[kani::proof]
fn notification_never_increases_input_current() {
    let ua = kani::any();
    let wireless: bool = kani::any();
    let charge = kani::any();
    let buck = Buck {
        limits: Limits {
            input: if wireless {
                Input::Wireless
            } else {
                Input::Wired
            },
            input_ua: ua,
            charge_ua: 400_000,
            voltage_uv: 4_100_000,
        },
        charge,
    };
    let plain = Config::<()>::new(Timeouts::LINUX);
    assert_eq!(plain.input_limit(buck), ua);
    let voted = plain.with_charge_disable_notification().input_limit(buck);
    assert!(voted <= ua);
    if wireless && !charge {
        assert!(voted <= 200_000);
    } else {
        assert_eq!(voted, ua);
    }
}

/// OTG input-current step in mA. Zero disables the limit field.
pub const fn otg_limit(ma: u16) -> Option<u8> {
    match ma {
        0 => Some(0),
        500..=1500 => Some(1 + ((ma - 500) / 100) as u8),
        _ => None,
    }
}
/// Bypass voltage code. The register saturates at 12 V.
pub const fn bypass(mv: u16) -> Option<u8> {
    match mv {
        0..5000 => None,
        5000..12000 => Some(((mv - 5000) / 50) as u8),
        _ => Some(0x8c),
    }
}
/// Input negotiation and requested battery charging.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Buck {
    /// Confirmed input and pack limits.
    pub limits: Limits,
    /// Enable charging only after checking live status.
    pub charge: bool,
}

impl Buck {
    fn mode(self) -> u8 {
        if self.charge { CHARGE } else { BUCK }
    }
}
/// USB power source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Boost {
    /// External boost converter.
    External,
    /// Integrated boost output.
    Internal {
        /// Current in mA.
        ma: u16,
        /// Bypass voltage in mV.
        mv: u16,
    },
    /// Fast role swap, never combined with a concurrent sink.
    FastSwap {
        /// Current in mA.
        ma: u16,
        /// Bypass voltage in mV.
        mv: u16,
    },
}
/// Each variant describes a legal power-flow combination.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// Both inputs available for detection, charger off.
    Standby,
    /// Both input FETs disabled.
    Suspend,
    /// Keep an external receiver awake while both inputs are isolated.
    Isolate(Input),
    /// One negotiated sink.
    Buck(Buck),
    /// External charge pump with CP_EN.
    Direct {
        /// CHGIN or WCIN.
        input: Input,
        /// Negotiated input current in µA.
        input_ua: u32,
        /// External reverse 1:2 path instead of internal bypass.
        reverse: bool,
    },
    /// USB source, optionally with a wireless input.
    Usb(Boost, Option<Buck>),
    /// 7 V reverse wireless power.
    WirelessTx,
    /// Thermally suspended wireless receiver with a bypass bias.
    WirelessHold(u16),
    /// Accessory output with optional wired sink.
    Pogo(Option<Buck>),
    /// Route accessory boost to USB.
    PogoUsb,
}
/// Register and switch plan. Construction checks mutually exclusive paths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// CNFG_00 mode plus CP_EN.
    pub mode: u8,
    /// CNFG_12 input FET bits.
    pub select: u8,
    /// CNFG_11 bypass voltage when overridden.
    pub bypass: Option<u8>,
    /// CNFG_05 OTG limit when overridden.
    pub otg: Option<u8>,
    switches: u8,
    buck: Option<Buck>,
    direct: Option<(Input, u8)>,
}
impl Plan {
    /// Required logical signal level.
    pub const fn on(self, s: Switch) -> bool {
        self.switches & s.bit() != 0
    }
    fn sink(&mut self, buck: Buck, input: Input) -> Result<()> {
        if buck.limits.input != input {
            return Err(BAD);
        }
        buck.limits
            .fields()
            .ok_or(Error::Invalid(Invalid::Limits))?;
        self.buck = Some(buck);
        self.select = input.select();
        self.mode = buck.mode();
        Ok(())
    }
}
impl Route {
    fn plan(self) -> Result<Plan> {
        let mut p = Plan {
            mode: 0,
            select: 0,
            bypass: None,
            otg: None,
            switches: 0,
            buck: None,
            direct: None,
        };
        match self {
            Self::Standby => {
                p.select = 0x60;
                p.switches = AVAILABLE;
            }
            Self::Suspend | Self::Isolate(Input::Wired) => (),
            Self::Isolate(Input::Wireless) => p.switches = RECEIVE,
            Self::Buck(b) => {
                p.sink(b, b.limits.input)?;
                if b.limits.input == Input::Wireless {
                    p.switches = RECEIVE;
                }
            }
            Self::Direct {
                input: src,
                input_ua,
                reverse,
            } => {
                p.direct = Some((src, input(input_ua).ok_or(Error::Invalid(Invalid::Limits))?));
                p.mode = CP_EN | u8::from(src == Input::Wired && !reverse);
                p.select = src.select();
                if src == Input::Wireless {
                    p.switches = RECEIVE | Switch::Direct.bit();
                }
            }
            Self::Usb(source, wireless) => {
                if let Some(sink) = wireless {
                    p.sink(sink, Input::Wireless)?;
                    p.switches = RECEIVE;
                }
                match source {
                    Boost::External => p.switches |= EXTERNAL,
                    Boost::Internal { ma, mv } | Boost::FastSwap { ma, mv } => {
                        if ma == 0 || matches!(source, Boost::FastSwap { .. }) && wireless.is_some()
                        {
                            return Err(BAD);
                        }
                        p.otg = Some(otg_limit(ma).ok_or(BAD)?);
                        p.bypass = Some(bypass(mv).ok_or(BAD)?);
                        p.mode = wireless.map_or(0x0a, |b| if b.charge { 0x0f } else { 0x0e });
                    }
                }
            }
            Self::WirelessTx => {
                p.mode = 8;
                p.bypass = Some(0x28);
                p.switches = RECEIVE | AVAILABLE | Switch::TxReady.bit();
            }
            Self::WirelessHold(mv) => {
                p.mode = 9;
                p.bypass = Some(bypass(mv).ok_or(BAD)?);
                p.switches = Switch::Hold.bit();
            }
            Self::Pogo(sink) => {
                if let Some(buck) = sink {
                    p.sink(buck, Input::Wired)?;
                }
                p.switches = Switch::Pogo.bit() | Switch::Booster.bit();
            }
            Self::PogoUsb => {
                p.mode = 8;
                p.switches = EXTERNAL;
            }
        }
        Ok(p)
    }
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No ownership assumed.
    Attached,
    /// Moving between power paths.
    Changing,
    /// Path active.
    Running,
    /// Withdrawing current and boost.
    Stopping,
    /// Idle, no external switch asserted.
    Stopped,
    /// Call stop again to restore idle.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Changing => Configured,
        Running => Running,
        Stopping => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
#[derive(Clone, Copy)]
struct Saved {
    limits: u8,
    bypass: u8,
    select: u8,
}
/// Own the charger while switching more than a single buck input.
/// Quiesce all external clients before an initial handoff. Recover
/// from cancellation with `stop`, retaining the bound GPIOs.
pub struct Router<P> {
    charger: Charger,
    pub(crate) cfg: Config<P>,
    state: State,
    active: Option<Route>,
    saved: Option<Saved>,
    driven: u8,
    disconnect: Delay,
}
impl<P: Copy + Eq> Router<P> {
    /// Take the charger with no I²C or GPIO activity.
    pub const fn new(charger: Charger, cfg: Config<P>) -> Self {
        Self {
            charger,
            cfg,
            state: State::Attached,
            active: None,
            saved: None,
            driven: 0,
            disconnect: Delay::new(),
        }
    }
    /// Lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last completed route including the effective WCIN vote.
    /// Absent during transitions and after faults.
    pub const fn route(&self) -> Option<Route> {
        self.active
    }
    /// Read status without changing the path.
    pub const fn charger(&self) -> &Charger {
        &self.charger
    }
    /// Borrow the underlying charger only between sessions.
    pub fn idle(&mut self) -> Result<&mut Charger> {
        if matches!(self.state, State::Attached | State::Stopped) {
            Ok(&mut self.charger)
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    /// Request a new charge cycle after DONE on a verified buck route.
    /// Preserve the selected input, effective limits and external gates.
    /// Returns `false` if there was no completion. After cancellation
    /// during a restart, stop and reestablish the contract.
    pub async fn recharge<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        completion: &mut crate::termination::Completion,
    ) -> Result<bool> {
        let Some(Route::Buck(buck)) = self.active else {
            return Err(Invalid::Route.into());
        };
        if !self.charger.restart_needed(b, h, completion).await? {
            return Ok(false);
        }
        self.verify(b, h).await?;
        self.active = None;
        enter(h, &mut self.state, State::Changing);
        if let Err(e) = self
            .charger
            .restart_buck(b, h, buck.mode(), buck.limits, completion)
            .await
        {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.active = Some(Route::Buck(buck));
        enter(h, &mut self.state, State::Running);
        Ok(true)
    }
    /// Update only WCIN_ILIM during a stable wireless buck session.
    /// Retain the selected input, voltage, charge and external gates.
    /// The caller owns the negotiation and may only lower a limit or
    /// restore it within the current contract.
    pub async fn wireless_current<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        ua: u32,
    ) -> Result<()> {
        let Some(Route::Buck(mut buck)) = self.active else {
            return Err(Invalid::State.into());
        };
        if buck.limits.input != Input::Wireless {
            return Err(Invalid::Route.into());
        }
        input(ua).ok_or(Invalid::Limits)?;
        buck.limits.input_ua = ua;
        buck.limits.input_ua = self.cfg.input_limit(buck);
        let code = input(buck.limits.input_ua).ok_or(Invalid::Limits)?;
        self.verify(b, h).await?;
        enter(h, &mut self.state, State::Changing);
        self.active = None;
        if let Err(e) = self.charger.checked(b, h, WCIN, 0x7f, code).await {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.active = Some(Route::Buck(buck));
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Change the primary charger's top-off threshold without disturbing
    /// a confirmed path. After an interruption, call [`Self::secure`]
    /// and repeat the update before relying on the new threshold.
    pub async fn topoff<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        ma: u16,
        seconds: u16,
    ) -> Result<()> {
        crate::protection::topoff(ma, seconds).ok_or(Invalid::Limits)?;
        self.verify(b, h).await?;
        self.charger.topoff(b, h, ma, seconds).await
    }
    /// Adjust battery detector limits during a stable power session.
    pub async fn droop_limits<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        limits: [crate::droop::Limit; 2],
    ) -> Result<()> {
        self.active.ok_or(Error::Invalid(Invalid::State))?;
        self.charger.droop_limits(b, h, limits).await
    }
    /// Re-enable the charger write lock after a cancelled limit update.
    pub async fn secure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.charger.secure(b, h).await
    }
    /// Service the watchdog while a mixed mode is active.
    pub async fn kick<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let r = self.active.ok_or(Error::Invalid(Invalid::State))?;
        let mode = r.plan()?.mode;
        if self.charger.c.read_reg8(b, h, MODE).await.map_err(bus)? & 0x3f != mode {
            return Err(Error::Device(Fault::Mismatch(MODE)));
        }
        self.charger
            .c
            .write_reg8(b, h, MODE, mode | 0x40)
            .await
            .map_err(bus)
    }
    /// Confirm the PMIC mode and selection against the requested path,
    /// including current and voltage fields. GPIO providers must report
    /// their own switch faults. Do not acknowledge any interrupts here.
    pub async fn verify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        let plan = self.active.ok_or(Error::Invalid(Invalid::State))?.plan()?;
        let c = &self.charger;
        for (reg, mask, value) in [(MODE, 0x3f, plan.mode), (SELECT, 0x60, plan.select)] {
            if c.c.read_reg8(b, h, reg).await.map_err(bus)? & mask != value {
                return Err(Error::Device(Fault::Mismatch(reg)));
            }
        }
        if let Some(buck) = plan.buck {
            c.verify(b, h, buck.limits.fields().ok_or(BAD)?).await?;
            if buck.charge {
                c.check_current(b, h, buck.limits.charge_ua).await?;
            }
            if !c.status(b, h).await?.ready(Some(buck.limits.input)) {
                return Err(Error::Device(Fault::Source));
            }
        }
        if let Some((src, code)) = plan.direct {
            let (reg, mask, value) = match src {
                Input::Wired => (CHGIN, 0xff, 0x80 | code),
                Input::Wireless => (WCIN, 0x7f, code),
            };
            if c.c.read_reg8(b, h, reg).await.map_err(bus)? & mask != value {
                return Err(Error::Device(Fault::Mismatch(reg)));
            }
            if !c.status(b, h).await?.ready(Some(src)) {
                return Err(Error::Device(Fault::Source));
            }
        }
        Ok(())
    }
    /// Acknowledge only the charger events that were handled.
    pub async fn ack<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mask: u16,
    ) -> Result<()> {
        self.charger.ack(b, h, mask).await
    }
    async fn snapshot<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Saved> {
        self.charger.mode(b, h).await?;
        let c = self.charger.c;
        Ok(Saved {
            limits: c.read_reg8(b, h, LIMITS).await.map_err(bus)?,
            bypass: c.read_reg8(b, h, VBYP).await.map_err(bus)?,
            select: c.read_reg8(b, h, SELECT).await.map_err(bus)? & 0x60,
        })
    }
    async fn drive<B: ?Sized, H: Sleep + Diag + ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        outputs: &mut G,
        b: &mut B,
        h: &H,
        s: Switch,
        on: bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if let Some(line) = self.cfg.lines[s as usize] {
            if on {
                self.driven |= s.bit();
            }
            line.drive(outputs, b, h, on)
                .await
                .map_err(|e| match e.bus_kind() {
                    hw::Kind::Gone => Error::Gone,
                    k => Error::Device(Fault::Output(k)),
                })?;
            if !on {
                self.driven &= !s.bit();
            }
        }
        Ok(())
    }
    // Disconnect external gates before removing their upstream supplies.
    async fn disable<B: ?Sized, H: Sleep + Diag + ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        outputs: &mut G,
        b: &mut B,
        h: &H,
        keep: u8,
        force: bool,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        // A previous attempt may already have opened the external
        // switch and cleared its driven bit. Preserve that edge's hold.
        self.disconnect.finish(h).await;
        let mut result = Ok(());
        for pin in [
            Switch::TxReady,
            Switch::External,
            Switch::Pogo,
            Switch::Direct,
            Switch::Hold,
            Switch::Wireless,
            Switch::Booster,
            Switch::TxAvailable,
        ] {
            if keep & pin.bit() != 0 || !force && self.driven & pin.bit() == 0 {
                continue;
            }
            let active = self.driven & pin.bit() != 0;
            if let Err(e) = self.drive(outputs, b, h, pin, false).await {
                if e == Error::Gone {
                    return Err(e);
                }
                result = result.and(Err(e));
            }
            if active && pin == Switch::External {
                self.disconnect.arm(h.now(), self.cfg.timeouts.boost);
                self.disconnect.finish(h).await;
            }
        }
        result
    }
    async fn enable<B: ?Sized, H: Sleep + Diag + ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        outputs: &mut G,
        b: &mut B,
        h: &H,
        plan: Plan,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        for pin in [
            Switch::Booster,
            Switch::External,
            Switch::Pogo,
            Switch::Hold,
            Switch::TxAvailable,
            Switch::TxReady,
        ] {
            if !plan.on(pin) || self.driven & pin.bit() != 0 {
                continue;
            }
            if pin == Switch::External {
                delay(h, self.cfg.timeouts.boost).await;
            }
            self.drive(outputs, b, h, pin, true).await?;
            if pin == Switch::External {
                delay(h, self.cfg.timeouts.boost).await;
            }
        }
        Ok(())
    }
    async fn limits<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        plan: Plan,
        saved: Saved,
    ) -> Result<()> {
        let chg = &self.charger;
        let mut ilim = saved.limits;
        if let Some(code) = plan.otg {
            ilim = ilim & 0xf0 | code;
        }
        if plan.on(Switch::TxReady) {
            ilim = ilim & 15 | 0xa0;
        }
        chg.checked(b, h, LIMITS, 0xff, ilim).await?;
        chg.checked(b, h, VBYP, 0xff, plan.bypass.unwrap_or(saved.bypass))
            .await?;
        if let Some(buck) = plan.buck {
            let limits = buck.limits;
            for (reg, mask, value) in limits.fields().ok_or(BAD)? {
                if reg != SELECT {
                    chg.checked(b, h, reg, mask, value).await?;
                }
            }
            if buck.charge {
                chg.check_current(b, h, limits.charge_ua).await?;
            }
        }
        if let Some((src, code)) = plan.direct {
            match src {
                Input::Wired => chg.checked(b, h, CHGIN, 0xff, 0x80 | code).await?,
                Input::Wireless => chg.checked(b, h, WCIN, 0x7f, code).await?,
            }
        }
        chg.checked(b, h, SELECT, 0x60, plan.select).await
    }
    async fn apply<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        outputs: &mut G,
        b: &mut B,
        h: &H,
        request: Route,
        plan: Plan,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        let previous = self.active.take();
        let first = self.saved.is_none();
        let saved = if let Some(s) = self.saved {
            s
        } else {
            let s = self.snapshot(b, h).await?;
            self.saved = Some(s);
            s
        };
        self.charger.limits = None;
        enter(h, &mut self.charger.state, ChargeState::Programming);
        let old = previous.map(Route::plan).transpose()?;
        let stay_buck =
            old.is_some_and(|o| o.buck.is_some() && plan.buck.is_some() && o.select == plan.select);
        // linux: gs201_wlc_en_with_defender_reason. Bias the presence
        // detector before dropping wireless RX. Do not change a live
        // boost setting during an unrelated power-source transition.
        if plan.on(Switch::Hold)
            && self.driven & RECEIVE != 0
            && !old.is_some_and(|p| p.on(Switch::TxReady) || p.otg.is_some())
        {
            self.charger
                .checked(b, h, VBYP, 0xff, plan.bypass.ok_or(BAD)?)
                .await?;
            self.drive(outputs, b, h, Switch::Hold, true).await?;
        }
        self.disable(outputs, b, h, plan.switches, first).await?;
        self.charger
            .checked(b, h, MODE, 0x3f, if stay_buck { BUCK } else { 0 })
            .await?;
        if plan.on(Switch::Wireless) {
            self.drive(outputs, b, h, Switch::Wireless, true).await?;
        }
        self.limits(b, h, plan, saved).await?;
        if !matches!(request, Route::Standby | Route::Suspend | Route::Isolate(_)) {
            let input = plan
                .buck
                .map(|buck| buck.limits.input)
                .or_else(|| plan.direct.map(|(src, _)| src));
            if !self.charger.status(b, h).await?.ready(input) {
                return Err(Error::Device(Fault::Source));
            }
        }
        if plan.on(Switch::Direct) {
            self.drive(outputs, b, h, Switch::Direct, true).await?;
        }
        self.charger.checked(b, h, MODE, 0x3f, plan.mode).await?;
        if request == Route::PogoUsb {
            delay(h, self.cfg.timeouts.pogo).await;
        }
        self.enable(outputs, b, h, plan).await?;
        self.active = Some(request);
        enter(h, &mut self.charger.state, ChargeState::Routed);
        Ok(())
    }
    /// Switch power paths. Preflight does not touch a working path on
    /// an invalid combination. Restore idle on a bus error if possible.
    pub async fn set<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        outputs: &mut G,
        b: &mut B,
        h: &H,
        request: Route,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        if !matches!(
            self.state,
            State::Running | State::Stopped | State::Attached
        ) {
            return Err(Error::Invalid(Invalid::State));
        }
        let (request, plan) = self.cfg.resolve(request)?;
        if matches!(
            (self.active, request),
            (
                Some(Route::Usb(Boost::FastSwap { .. }, _)),
                Route::Usb(_, Some(_))
            ) | (
                Some(Route::Usb(_, Some(_))),
                Route::Usb(Boost::FastSwap { .. }, _)
            )
        ) {
            return Err(BAD);
        }
        if self.active == Some(request) {
            return Ok(());
        }
        let prior = self.state;
        enter(h, &mut self.state, State::Changing);
        match self.apply(outputs, b, h, request, plan).await {
            Ok(()) => {
                enter(h, &mut self.state, State::Running);
                Ok(())
            }
            Err(e) => {
                if self.saved.is_none() {
                    enter(h, &mut self.state, prior);
                } else if e == Error::Gone {
                    enter(h, &mut self.state, State::Failed);
                } else {
                    self.stop(outputs, b, h).await?;
                }
                Err(e)
            }
        }
    }
    /// Restore inherited thresholds and input selection with the
    /// converter off. Safe to retry, including after cancellation.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Output<B, Pin = P> + ?Sized>(
        &mut self,
        outputs: &mut G,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        G::Error: BusError,
    {
        let Some(saved) = self.saved else {
            enter(h, &mut self.state, State::Stopped);
            return Ok(());
        };
        self.active = None;
        enter(h, &mut self.state, State::Stopping);
        // A failed gate must not prevent withdrawing the PMIC drive.
        let off = self.disable(outputs, b, h, 0, true).await;
        if off == Err(Error::Gone) {
            enter(h, &mut self.charger.state, ChargeState::Failed);
            enter(h, &mut self.state, State::Failed);
            return off;
        }
        let r = async {
            self.charger.checked(b, h, MODE, 0x3f, 0).await?;
            self.charger
                .checked(b, h, LIMITS, 0xff, saved.limits)
                .await?;
            self.charger.checked(b, h, VBYP, 0xff, saved.bypass).await?;
            self.charger
                .checked(b, h, SELECT, 0x60, saved.select)
                .await?;
            off
        }
        .await;
        if r.is_ok() {
            self.saved = None;
            enter(h, &mut self.charger.state, ChargeState::Stopped);
            enter(h, &mut self.state, State::Stopped);
        } else {
            enter(h, &mut self.charger.state, ChargeState::Failed);
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
}
