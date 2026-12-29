//! Order of supplies, enables and AOP requests for both radios.
//!
//! linux: cnss2/power.c cnss_power_on_device_host,
//! cnss_power_off_device_host, cnss_select_pinctrl_state;
//! btpower.c platform_regulators_pwr, bt_configure_gpios,
//! power_enable, power_disable, btpower_access_ctrl.
use crate::{
    Board, Error, Fault, Invalid, Line, Message, PmuPin, Rail, Regulators, Result, Side,
    Unsupported, Wait,
    aop::{self, Sequence},
    rails::Rails,
};
use core::time::Duration;
use hw::{Diag, Kind, Sleep, error::BusError, lifecycle::enter, time::ms, wait::delay};

/// Fixed intervals of the sequence. None is a poll bound.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// WLAN_EN high to PERST release.
    pub wlan: Duration,
    /// Step between power cycles, multiplied by the attempt.
    pub retry: Duration,
    /// BT_EN low before, and stable after, every Bluetooth start.
    pub bluetooth: Duration,
    /// Discharge of the shared always-on output while both enables are
    /// low, ahead of BT_EN.
    pub discharge: Duration,
    /// BT_EN low before the supplies go.
    pub bluetooth_off: Duration,
}
impl Timeouts {
    /// linux: WLAN_ENABLE_DELAY, POWER_ON_RETRY_DELAY_MS and the sleeps
    /// of bt_configure_gpios.
    pub const LINUX: Self = Self {
        wlan: Duration::from_micros(1000),
        retry: ms(500),
        bluetooth: ms(50),
        discharge: ms(100),
        bluetooth_off: ms(100),
    };
}
/// Attempts after the first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Power cycles for one link training. The last also resets
    /// Bluetooth.
    pub link: u8,
}
impl Retries {
    /// linux: POWER_ON_RETRY_MAX_TIMES.
    pub const LINUX: Self = Self { link: 4 };
}

/// Board description.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// WLAN supplies in start order, at most sixteen.
    pub wlan: &'a [Rail],
    /// Bluetooth supplies in start order, at most sixteen.
    pub bluetooth: &'a [Rail],
    /// AOP requests before the first start.
    pub setup: &'a [&'a str],
    /// AOP requests ahead of every WLAN power-off.
    pub shutdown: &'a [&'a str],
    /// PMU wiring for [`Controller::trim`].
    pub regulators: Regulators<'a>,
    /// Interconnect votes by path, then level. Level zero is idle.
    pub bandwidth: &'a [&'a [(u32, u32)]],
    /// The host gates a WLAN reference clock.
    pub clock: bool,
    /// Both sign-of-life lines are wired.
    pub sol: bool,
    /// Intervals.
    pub timeouts: Timeouts,
    /// Attempts.
    pub retries: Retries,
}

/// Power stage of one radio.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No vote held.
    Off,
    /// Supplies and enable coming up.
    Starting,
    /// Enabled with full constraints.
    On,
    /// Constraints changing. Repeat the change or power off.
    Changing,
    /// Enabled with the droppable constraints released.
    Relaxed,
    /// Enable lowered by the other radio's recovery. Supplies still held.
    Reset,
    /// Shutting down.
    Stopping,
    /// Votes may be held. Power off again.
    Failed,
}
hw::staged! {
    State {
        Off => Stopped,
        Starting => Handoff,
        On => Running,
        Changing => Running,
        Relaxed => Running,
        Reset => Reset,
        Stopping => Handoff,
        Failed => Failed,
    }
}
impl State {
    /// The enable line was raised and nothing has lowered it.
    #[must_use]
    pub const fn enabled(self) -> bool {
        matches!(self, Self::On | Self::Changing | Self::Relaxed)
    }
}

/// Subsystem that runs behind BT_EN on the shared half of the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Client {
    /// Bluetooth over UART.
    Bluetooth,
    /// Ultra-wideband. Not present on every board.
    Uwb,
}
impl Client {
    const fn other(self) -> Self {
        match self {
            Self::Bluetooth => Self::Uwb,
            Self::Uwb => Self::Bluetooth,
        }
    }
}
/// What one subsystem asks of the shared half.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Need {
    /// Nothing.
    Off,
    /// Full supplies.
    On,
    /// Its firmware sleeps, retention is enough.
    Retained,
}

/// Outcome of a host sign-of-life request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sol {
    /// Raised now. Wait for the chip to dump or to answer.
    Raised,
    /// Was already high. Keep waiting.
    Pending,
    /// The chip has signalled first. Handle its request.
    Device,
}

/// Single owner of the chip's power.
#[must_use]
pub struct Controller<'a> {
    config: Config<'a>,
    wlan: State,
    bluetooth: State,
    wlan_rails: Rails<'a>,
    bluetooth_rails: Rails<'a>,
    clock: bool,
    level: Option<u8>,
    attempts: u8,
    trimmed: bool,
    signs: u32,
    needs: [Need; 2],
    access: Option<Client>,
    waiting: bool,
    crashed: Option<Client>,
}

fn fault(e: impl BusError, wrap: impl FnOnce(Kind) -> Fault) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        kind => wrap(kind).into(),
    }
}

impl<'a> Controller<'a> {
    /// Check the plan. No I/O. Both radios must be off or [adopted
    /// through a full off sequence](Self::reclaim).
    pub fn new(config: Config<'a>) -> Result<Self> {
        let wlan_rails = Rails::new(Side::Wlan, config.wlan);
        let bluetooth_rails = Rails::new(Side::Bluetooth, config.bluetooth);
        let levels = config.bandwidth.first().map_or(0, |p| p.len());
        if !wlan_rails.valid()
            || !bluetooth_rails.valid()
            || levels > 255
            || config.bandwidth.iter().any(|p| p.len() != levels)
        {
            return Err(Invalid::Plan.into());
        }
        let mut texts = config.setup.iter().chain(config.shutdown);
        if texts.any(|t| t.len() > aop::TEXT) {
            return Err(Invalid::Message.into());
        }
        Ok(Self {
            config,
            wlan: State::Off,
            bluetooth: State::Off,
            wlan_rails,
            bluetooth_rails,
            clock: false,
            level: None,
            attempts: 0,
            trimmed: false,
            signs: 0,
            needs: [Need::Off; 2],
            access: None,
            waiting: false,
            crashed: None,
        })
    }
    /// Stage of one radio.
    #[must_use]
    pub const fn state(&self, side: Side) -> State {
        match side {
            Side::Wlan => self.wlan,
            Side::Bluetooth => self.bluetooth,
        }
    }
    /// Supplies that may be voted, one bit per plan index.
    #[must_use]
    pub const fn held(&self, side: Side) -> u16 {
        match side {
            Side::Wlan => self.wlan_rails.held(),
            Side::Bluetooth => self.bluetooth_rails.held(),
        }
    }
    /// Falling edges accepted from the device sign-of-life line.
    #[must_use]
    pub const fn signs(&self) -> u32 {
        self.signs
    }

    async fn drive<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        line: Line,
        high: bool,
    ) -> Result<()> {
        let r = b.drive(h, line, high).await;
        r.map_err(|e| fault(e, |k| Fault::Line(line, k)))
    }
    async fn sample<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        line: Line,
    ) -> Result<bool> {
        let r = b.sample(h, line).await;
        r.map_err(|e| fault(e, |k| Fault::Line(line, k)))
    }
    async fn send<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        texts: &[&str],
    ) -> Result<()> {
        for text in texts {
            let r = b.message(h, text).await;
            r.map_err(|e| fault(e, Fault::Aop))?;
        }
        Ok(())
    }

    /// Send the AOP defaults. Once per boot, before either radio starts.
    /// linux: cnss_aop_pdc_reconfig, bt_aop_pdc_reconfig.
    pub async fn configure<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.wlan != State::Off || self.bluetooth != State::Off {
            return Err(Invalid::State.into());
        }
        Self::send(b, h, self.config.setup).await
    }
    /// Firmware left a radio enabled. Record all of its votes as held, so
    /// that the matching `off` withdraws them. No I/O.
    pub fn reclaim(&mut self, h: &(impl Diag + ?Sized), side: Side) {
        match side {
            Side::Wlan => {
                self.wlan_rails.adopt();
                self.clock = self.config.clock;
                enter(h, &mut self.wlan, State::Failed);
            }
            Side::Bluetooth => {
                self.bluetooth_rails.adopt();
                enter(h, &mut self.bluetooth, State::Failed);
            }
        }
    }

    async fn wlan_up<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.wlan_rails.on(b, h).await?;
        if self.config.clock {
            self.clock = true;
            let r = b.clock(h, true).await;
            r.map_err(|e| fault(e, Fault::Clock))?;
        }
        Self::drive(b, h, Line::WlanEnable, true).await?;
        delay(h, self.config.timeouts.wlan).await;
        if self.config.sol {
            // linux: cnss_power_on_device, host SOL starts low.
            Self::drive(b, h, Line::HostSol, false).await?;
        }
        Ok(())
    }
    // Every step runs whatever the others returned. The first failure is
    // reported and unreleased votes stay on record.
    async fn wlan_down<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut result = Self::drive(b, h, Line::WlanEnable, false).await;
        if self.clock {
            let r = b.clock(h, false).await;
            let r = r.map_err(|e| fault(e, Fault::Clock));
            self.clock = r.is_err();
            result = result.and(r);
        }
        result = result.and(self.wlan_rails.off(b, h).await);
        if self.level.is_some() {
            let r = self.vote(b, h, 0).await;
            if r.is_ok() {
                self.level = None;
            }
            result = result.and(r);
        }
        result
    }
    /// Supplies, clock, then WLAN_EN. On return PERST may be released.
    /// A failure withdraws every vote. If that fails too the state is
    /// [`State::Failed`], otherwise [`State::Off`].
    pub async fn wlan_on<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.wlan != State::Off {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.wlan, State::Starting);
        let result = self.wlan_up(b, h).await;
        let next = if result.is_ok() {
            State::On
        } else {
            // linux: cnss_power_on_device_host, clk_off and vreg_off.
            let unwound = self.wlan_down(b, h).await;
            let next = if unwound.is_ok() {
                State::Off
            } else {
                State::Failed
            };
            hw::ignore(h, Wait::Unwind, unwound);
            next
        };
        enter(h, &mut self.wlan, next);
        result
    }
    /// The WLAN firmware is ready and controls its own regulator votes.
    /// Release the host's floors and loads and forget training attempts.
    /// linux: cnss_vreg_unvote_type.
    pub async fn wlan_ready<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !self.wlan.enabled() {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.wlan, State::Changing);
        self.wlan_rails.relax(b, h, true).await?;
        self.attempts = 0;
        enter(h, &mut self.wlan, State::Relaxed);
        Ok(())
    }
    /// Remove WLAN power. Quiesce the link and assert PERST first. No
    /// effect while off. Repeat after a failure.
    pub async fn wlan_off<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.wlan == State::Off {
            return Ok(());
        }
        let was_on = self.wlan.enabled();
        enter(h, &mut self.wlan, State::Stopping);
        if was_on {
            // linux: cnss_power_off_device_host ignores
            // cnss_aop_update_mode.
            let sent = Self::send(b, h, self.config.shutdown).await;
            hw::ignore(h, Wait::Mode, sent);
        }
        let result = self.wlan_down(b, h).await;
        let next = if result.is_ok() {
            State::Off
        } else {
            State::Failed
        };
        enter(h, &mut self.wlan, next);
        result
    }
    /// Power cycle WLAN after the link failed to train. Each attempt
    /// waits longer. The last one also lowers BT_EN, leaving a running
    /// Bluetooth radio in [`State::Reset`]. Afterwards WLAN is off and
    /// the result is [`Fault::Link`].
    /// linux: cnss2/pci.c cnss_qca6290_powerup.
    pub async fn retrain<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.wlan != State::On {
            return Err(Invalid::State.into());
        }
        let last = self.config.retries.link;
        if self.attempts >= last {
            self.wlan_off(b, h).await?;
            self.attempts = 0;
            return Err(Fault::Link.into());
        }
        self.attempts += 1;
        self.wlan_off(b, h).await?;
        if self.attempts == last {
            if self.bluetooth != State::Off {
                enter(h, &mut self.bluetooth, State::Reset);
            }
            Self::drive(b, h, Line::BluetoothEnable, false).await?;
        }
        delay(
            h,
            self.config
                .timeouts
                .retry
                .saturating_mul(u32::from(self.attempts)),
        )
        .await;
        self.wlan_on(b, h).await
    }

    /// Program the regulators with the voltages the running firmware
    /// asked for. Repeated calls after a success do nothing, since the
    /// AOP keeps the values. Returns the number of requests sent.
    /// linux: cnss_aop_ol_cpr_cfg_setup.
    pub async fn trim<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        pins: &[PmuPin<'_>],
    ) -> Result<usize> {
        if !self.wlan.enabled() {
            return Err(Invalid::State.into());
        }
        if self.trimmed {
            return Ok(0);
        }
        let regulators = self.config.regulators;
        let mut sent = 0;
        for target in regulators.plan(pins)?.into_iter().flatten() {
            let domain = regulators.domain(target.regulator);
            for (seq, mv) in [(Sequence::Up, target.wake), (Sequence::Down, target.sleep)] {
                if let Some(mv) = mv {
                    let m = Message::voltage(domain, target.regulator, seq, mv)?;
                    Self::send(b, h, &[m.as_str()]).await?;
                    sent += 1;
                }
            }
        }
        self.trimmed = true;
        Ok(sent)
    }
    async fn vote<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u8,
    ) -> Result<()> {
        for (i, path) in self.config.bandwidth.iter().enumerate() {
            let r = b.bandwidth(h, i, path[usize::from(level)]).await;
            r.map_err(|e| fault(e, Fault::Bandwidth))?;
        }
        Ok(())
    }
    /// Vote one interconnect level on every path. Power-off returns to
    /// level zero. linux: cnss_setup_bus_bandwidth.
    pub async fn bandwidth<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        level: u8,
    ) -> Result<()> {
        let levels = self.config.bandwidth.first().map_or(0, |p| p.len());
        if usize::from(level) >= levels {
            return Err(Invalid::Level.into());
        }
        if !self.wlan.enabled() {
            return Err(Invalid::State.into());
        }
        self.level = Some(level);
        self.vote(b, h, level).await
    }

    /// Handle a falling edge of the device sign-of-life line. True means
    /// the chip has failed and wants attention, so treat it as an MHI
    /// system error. Edges outside operation and glitches are ignored.
    /// linux: cnss_dev_sol_handler.
    pub async fn device_sol<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        if !self.config.sol {
            return Err(Unsupported::Sol.into());
        }
        if !self.wlan.enabled() || Self::sample(b, h, Line::DeviceSol).await? {
            return Ok(false);
        }
        self.signs = self.signs.wrapping_add(1);
        Ok(true)
    }
    /// Ask a chip whose link is down to dump and reset itself.
    /// linux: cnss_pci_assert_host_sol.
    pub async fn host_sol<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sol> {
        if !self.config.sol {
            return Err(Unsupported::Sol.into());
        }
        if !self.wlan.enabled() {
            return Err(Invalid::State.into());
        }
        if Self::sample(b, h, Line::HostSol).await? {
            return Ok(Sol::Pending);
        }
        if !Self::sample(b, h, Line::DeviceSol).await? {
            return Ok(Sol::Device);
        }
        Self::drive(b, h, Line::HostSol, true).await?;
        Ok(Sol::Raised)
    }

    async fn bluetooth_up<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let t = self.config.timeouts;
        self.bluetooth_rails.on(b, h).await?;
        Self::drive(b, h, Line::BluetoothEnable, false).await?;
        delay(h, t.bluetooth).await;
        // The enables share an always-on output. With WLAN_EN low it has
        // to discharge before BT_EN rises. This borrow excludes a WLAN
        // start in between, so one sample decides.
        if !Self::sample(b, h, Line::WlanEnable).await? {
            delay(h, t.discharge).await;
        }
        Self::drive(b, h, Line::BluetoothEnable, true).await?;
        delay(h, t.bluetooth).await;
        Ok(())
    }
    async fn bluetooth_down<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let line = Self::drive(b, h, Line::BluetoothEnable, false).await;
        delay(h, self.config.timeouts.bluetooth_off).await;
        line.and(self.bluetooth_rails.off(b, h).await)
    }
    /// Need of one subsystem behind BT_EN.
    #[must_use]
    pub const fn need(&self, client: Client) -> Need {
        self.needs[client as usize]
    }
    /// Supplies, then a clean BT_EN edge. Afterwards open the UART and
    /// download firmware. Failure handling matches [`Self::wlan_on`].
    /// Next to a running UWB this only joins its votes, see
    /// [`Self::client_on`].
    pub async fn bluetooth_on<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.client_on(b, h, Client::Bluetooth).await
    }
    /// Power one subsystem of the shared half. The first one brings up
    /// supplies and BT_EN. The second ends a retention and joins, without
    /// an edge on BT_EN, so its firmware does not start afresh. Refused
    /// from a reported crash until both are off.
    /// linux: btpower.c btpower_on, power_enable.
    pub async fn client_on<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        client: Client,
    ) -> Result<()> {
        if self.need(client) != Need::Off || self.crashed.is_some() {
            return Err(Invalid::State.into());
        }
        if self.need(client.other()) == Need::Off {
            self.shared_on(b, h).await?;
        } else if !self.bluetooth.enabled() {
            return Err(Invalid::State.into());
        } else if self.bluetooth != State::On {
            self.shared_retain(b, h, false).await?;
        }
        self.needs[client as usize] = Need::On;
        Ok(())
    }
    async fn shared_on<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.bluetooth != State::Off {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.bluetooth, State::Starting);
        let result = self.bluetooth_up(b, h).await;
        let next = if result.is_ok() {
            State::On
        } else {
            let unwound = self.bluetooth_down(b, h).await;
            let next = if unwound.is_ok() {
                State::Off
            } else {
                State::Failed
            };
            hw::ignore(h, Wait::Unwind, unwound);
            next
        };
        enter(h, &mut self.bluetooth, next);
        result
    }
    /// Release or restore the retention supplies' floors and loads. Enter
    /// only while the Bluetooth firmware sleeps, leave before waking it.
    /// A UWB that is on keeps them up.
    /// linux: vreg_enable_retention, vreg_disable_retention.
    pub async fn bluetooth_retain<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        retain: bool,
    ) -> Result<()> {
        self.client_retain(b, h, Client::Bluetooth, retain).await
    }
    /// The same for either subsystem. Supplies relax once no subsystem
    /// needs them in full. linux: btpower.c btpower_retenion.
    pub async fn client_retain<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        client: Client,
        retain: bool,
    ) -> Result<()> {
        if self.need(client) == Need::Off || !self.bluetooth.enabled() {
            return Err(Invalid::State.into());
        }
        let relax = retain && self.need(client.other()) != Need::On;
        self.shared_retain(b, h, relax).await?;
        self.needs[client as usize] = if retain { Need::Retained } else { Need::On };
        Ok(())
    }
    async fn shared_retain<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        retain: bool,
    ) -> Result<()> {
        enter(h, &mut self.bluetooth, State::Changing);
        self.bluetooth_rails.relax(b, h, retain).await?;
        let next = if retain { State::Relaxed } else { State::On };
        enter(h, &mut self.bluetooth, next);
        Ok(())
    }
    /// Remove Bluetooth power. No effect while off. Repeat after a
    /// failure. A UWB still in use keeps supplies and BT_EN.
    pub async fn bluetooth_off<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.client_off(b, h, Client::Bluetooth).await
    }
    /// The same for either subsystem. The last one removes the power.
    /// An access grant passes to the other subsystem if that waits for
    /// it, see [`Self::access`]. linux: btpower.c power_disable.
    pub async fn client_off<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        client: Client,
    ) -> Result<()> {
        self.needs[client as usize] = Need::Off;
        let rest = self.need(client.other());
        if rest == Need::Off {
            self.shared_off(b, h).await?;
            self.access = None;
            self.waiting = false;
            self.crashed = None;
            return Ok(());
        }
        if self.access == Some(client) {
            self.access = self.waiting.then_some(client.other());
        }
        self.waiting = false;
        if rest == Need::Retained && self.bluetooth.enabled() && self.bluetooth != State::Relaxed {
            self.shared_retain(b, h, true).await?;
        }
        Ok(())
    }
    /// Ask for sole use of the part of the chip both subsystems share.
    /// False means the other one has it. The request then stays queued
    /// and [`Self::release`] or [`Self::client_off`] of the holder hands
    /// it over. The vendor's user space brackets its use of the chip with
    /// this, the kernel only arbitrates. No I/O.
    /// linux: btpower.c btpower_access_ctrl.
    pub fn request(&mut self, client: Client) -> Result<bool> {
        let idle = self.need(client) == Need::Off || self.crashed.is_some();
        if idle || self.access == Some(client) {
            return Err(Invalid::State.into());
        }
        if self.access.is_some() {
            self.waiting = true;
            return Ok(false);
        }
        self.access = Some(client);
        Ok(true)
    }
    /// End sole use. Returns the subsystem that has it now, to be told.
    pub fn release(&mut self, client: Client) -> Result<Option<Client>> {
        if self.access != Some(client) {
            return Err(Invalid::State.into());
        }
        self.access = self.waiting.then_some(client.other());
        self.waiting = false;
        Ok(self.access)
    }
    /// Holder of the sole use.
    #[must_use]
    pub const fn access(&self) -> Option<Client> {
        self.access
    }
    /// One subsystem's firmware failed. Power-on and access requests are
    /// refused until both subsystems are off. Returns the other one if it
    /// runs, since it has to be told and stopped.
    /// linux: btpower.c client_state_notified.
    pub fn crashed(&mut self, client: Client) -> Result<Option<Client>> {
        if self.need(client) == Need::Off || self.crashed.is_some() {
            return Err(Invalid::State.into());
        }
        self.crashed = Some(client);
        let other = client.other();
        Ok((self.need(other) != Need::Off).then_some(other))
    }
    async fn shared_off<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.bluetooth == State::Off {
            return Ok(());
        }
        enter(h, &mut self.bluetooth, State::Stopping);
        let result = self.bluetooth_down(b, h).await;
        let next = if result.is_ok() {
            State::Off
        } else {
            State::Failed
        };
        enter(h, &mut self.bluetooth, next);
        result
    }
    /// Sample SW_CTRL. The kernel only reports it: low after a Bluetooth
    /// start hints at a chip that did not come up.
    pub async fn software_control<B: Board + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        Self::sample(b, h, Line::SwControl).await
    }
}
