//! Power, profile and status sequences.
use crate::{
    Detected, Error, Invalid, Result, Unsupported, Variant, Wait,
    bus::Port,
    container::{Device, File, Item, Profile},
    error::gpio,
    regs::{
        self, AMPE, AUDFS, DUALCELL, FSSYNCEN, Field, HIDE, I2CR, KEY1, KEY1_SEED, KEY2, KEY2_OPEN,
        LNM, LPMS, MANSCONF, PWDN, REVEAL, REVISION, VERSION,
    },
    revision::{LOCKED, NARROW, TRIMMED, Trim, product, settings},
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{
    Diag, Sleep,
    lifecycle::enter,
    time::ms,
    wait::{Bound, Paced, delay},
};
use i2c::{Addr, Client, I2c};

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware access, or reset.
    Attached,
    /// Identified.
    Ready,
    /// A start or a profile change is under way.
    Configuring,
    /// Amplifying.
    Running,
    /// Powered down with its settings.
    Stopped,
    /// `start` begins again from the reset values.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Ready => Handoff,
        Configuring => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// Time limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Hold and settling time of the reset line.
    pub reset: Duration,
    /// Delay between identification attempts.
    pub retry: Duration,
    /// Identification attempts.
    pub attempts: u8,
    /// Leaving power-down, and entering it before the clocks run.
    pub manager: Bound,
    /// A stable bit clock.
    pub clocks: Bound,
    /// Power-down with the clocks running.
    pub power_down: Bound,
    /// One row of the calibration memory.
    pub memory: Bound,
}
impl Timeouts {
    /// linux: tfa98xx_ext_reset, tfa98xx_i2c_probe, tfa_wait4manstate,
    /// tfa_cf_powerup_v6, tfa_dev_stop, tfa2_manual_mtp_cpy.
    pub const LINUX: Self = Self {
        reset: ms(5),
        retry: ms(2),
        attempts: 5,
        // Linux counts 50 reads.
        manager: Bound::new(ms(20), ms(1)),
        clocks: Bound::new(ms(100), ms(1)),
        power_down: Bound::new(ms(100), ms(5)),
        memory: Bound::new(ms(1000), ms(10)),
    };
}

/// Bus client and timing.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// I²C address.
    pub addr: Addr,
    /// Time limits.
    pub timeouts: Timeouts,
}
impl Config {
    /// Linux timing.
    pub const fn new(addr: Addr) -> Self {
        Self {
            addr,
            timeouts: Timeouts::LINUX,
        }
    }
}

hw::flags! {
    /// Conditions that stop or limit the amplifier.
    pub struct Alarms(u16) {
        /// Over the temperature limit.
        TEMPERATURE = 0, "over temperature";
        /// Supply too low.
        UNDERVOLTAGE = 1, "undervoltage";
        /// Supply too high.
        OVERVOLTAGE = 2, "overvoltage";
        /// Output current limited.
        OVERCURRENT = 3, "overcurrent";
        /// Bit clock lost.
        NO_CLOCK = 4, "no clock";
        /// Serial port framing error.
        FRAMING = 5, "framing";
        /// Supply dropped out.
        BROWNOUT = 6, "brownout";
    }
}
/// Live state and alarms since the last `status`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Clocks are stable.
    pub clocks: bool,
    /// PLL is locked.
    pub pll: bool,
    /// The output switches.
    pub amplifier: bool,
    /// Alarms.
    pub alarms: Alarms,
}
impl Status {
    /// From registers 0x10, 0x11 and 0x13.
    /// linux: tfa986x_tfa_status, check_err_tfa9873, check_err_tfa9874.
    pub fn decode(variant: Variant, registers: [u16; 3]) -> Self {
        let m = variant.map();
        let on = |f: Field| {
            let r = match f.address() {
                0x10 => registers[0],
                0x11 => registers[1],
                _ => registers[2],
            };
            f.get(r) != 0
        };
        let mut alarms = Alarms::NONE;
        for (flag, raised) in [
            (Alarms::TEMPERATURE, !on(m.temperature)),
            (Alarms::UNDERVOLTAGE, !on(m.undervoltage)),
            (Alarms::OVERVOLTAGE, !on(m.overvoltage)),
            (Alarms::OVERCURRENT, on(m.overcurrent)),
            (Alarms::NO_CLOCK, on(m.no_clock)),
            (Alarms::FRAMING, on(m.tdm)),
            (Alarms::BROWNOUT, m.brownout.is_some_and(on)),
        ] {
            if raised {
                alarms |= flag;
            }
        }
        Self {
            clocks: on(m.clocks),
            pll: on(m.pll),
            amplifier: on(m.amp),
            alarms,
        }
    }
}

/// State of one amplifier.
pub struct Controller {
    cfg: Config,
    state: State,
    detected: Option<Detected>,
    muted: bool,
    standby: bool,
}
impl Controller {
    /// Validate parameters without I/O.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.addr.is_ten_bit() || cfg.timeouts.attempts == 0 {
            return Err(Error::Invalid(Invalid::Config));
        }
        Ok(Self {
            cfg,
            state: State::Attached,
            detected: None,
            muted: false,
            standby: false,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// What `probe` found.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    pub(crate) const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    pub(crate) fn port<'a, B: ?Sized, H: ?Sized>(
        &self,
        bus: &'a mut B,
        hal: &'a H,
    ) -> Port<'a, B, H> {
        Port {
            bus,
            hal,
            client: Client::new(self.cfg.addr),
        }
    }
    /// Pulse the reset line. The registers lose their settings.
    /// linux: tfa98xx_ext_reset.
    pub async fn reset<G: Gpio<Error: hw::error::BusError> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        g: &mut G,
        hal: &H,
        line: Line<G::Pin>,
    ) -> Result<()> {
        self.detach(hal);
        line.write(g, true).map_err(gpio)?;
        delay(hal, self.cfg.timeouts.reset).await;
        line.write(g, false).map_err(gpio)?;
        delay(hal, self.cfg.timeouts.reset).await;
        Ok(())
    }
    /// Record a reset or a loss of power that another driver caused.
    pub fn detach(&mut self, hal: &(impl Diag + ?Sized)) {
        self.detected = None;
        enter(hal, &mut self.state, State::Attached);
    }
    /// Identify the amplifier. No writes.
    /// linux: tfa98xx_i2c_probe, tfa_dev_probe.
    pub async fn probe<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<Detected> {
        if self.state != State::Attached {
            return Err(Error::Invalid(Invalid::State));
        }
        let t = self.cfg.timeouts;
        let mut port = self.port(bus, hal);
        let mut attempt = 1;
        let detected = loop {
            let e = match port.read(REVISION).await {
                Ok(u16::MAX) => return Err(Error::Gone),
                Ok(r) => {
                    let version = if r >> 8 == 0x98 && Variant::new(r).is_some() {
                        port.read(VERSION).await?
                    } else {
                        0
                    };
                    match Detected::decode(r, version) {
                        Some(d) => break d,
                        None => Error::Unsupported(Unsupported::Revision(r)),
                    }
                }
                Err(e) => e,
            };
            if e == Error::Gone || attempt == t.attempts {
                return Err(e);
            }
            attempt += 1;
            delay(hal, t.retry).await;
        };
        self.detected = Some(detected);
        enter(hal, &mut self.state, State::Ready);
        Ok(detected)
    }
    /// Power up with a profile. Run the serial clocks first. After `stop`
    /// this keeps the settings. Otherwise it resets the registers and
    /// writes the recommended values, the device's and the profile's.
    /// A [`Profile::standby`] profile ends powered down.
    ///
    /// The DSP needs [`Device::messages`] for the same profile. An error
    /// leaves the amplifier powered down if the bus still works.
    ///
    /// Linux ignores a bit clock that is missing here. This returns the
    /// timeout. linux: tfa_dev_start, tfaRunSpeakerStartup_v6.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        device: &Device<'_>,
        profile: u8,
    ) -> Result<()> {
        let warm = self.state == State::Stopped;
        let Some(d) = self
            .detected
            .filter(|_| warm || matches!(self.state, State::Ready | State::Failed))
        else {
            return Err(Error::Invalid(Invalid::State));
        };
        let next = self.pick(device, profile)?;
        enter(hal, &mut self.state, State::Configuring);
        let mut a = self.amp(bus, hal, d);
        let r = a.start(device, &next, profile, warm).await;
        self.standby = next.standby();
        self.settle(bus, hal, d, r).await
    }
    /// Change the profile or the volume step while running. The output
    /// pauses unless both profiles are in one group.
    ///
    /// The DSP needs the messages of the new profile and step, and the
    /// ones in the defaults section of the old profile.
    /// linux: tfaContWriteProfile_v6, tfaContWriteFilesVstep_v6.
    pub async fn select<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        device: &Device<'_>,
        profile: u8,
        step: u8,
    ) -> Result<()> {
        let Some(d) = self.detected.filter(|_| self.state == State::Running) else {
            return Err(Error::Invalid(Invalid::State));
        };
        let next = self.pick(device, profile)?;
        if step != 0 && step >= next.steps() {
            return Err(Error::Invalid(Invalid::Step(step)));
        }
        enter(hal, &mut self.state, State::Configuring);
        let muted = self.muted;
        let mut a = self.amp(bus, hal, d);
        let r = a.select(device, &next, profile, step, muted).await;
        self.standby = next.standby();
        self.settle(bus, hal, d, r).await
    }
    fn pick<'c>(&self, device: &Device<'c>, profile: u8) -> Result<Profile<'c>> {
        if self.cfg.addr.seven_bit() != Some(device.address) {
            return Err(Error::Invalid(Invalid::Device));
        }
        device.profile(profile)
    }
    async fn settle<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        d: Detected,
        r: Result<()>,
    ) -> Result<()> {
        if let Err(e) = r {
            if e != Error::Gone {
                // The first error is the one to report.
                let off = self.amp(bus, hal, d).off().await;
                hw::ignore(hal, Wait::PowerDown, off);
            }
            enter(hal, &mut self.state, State::Failed);
            return Err(e);
        }
        if self.state == State::Configuring {
            enter(hal, &mut self.state, State::Running);
        }
        Ok(())
    }
    fn amp<'a, B: ?Sized, H: ?Sized>(
        &self,
        bus: &'a mut B,
        hal: &'a H,
        detected: Detected,
    ) -> Amp<'a, B, H> {
        Amp {
            port: self.port(bus, hal),
            detected,
            times: self.cfg.timeouts,
        }
    }
    /// Stop or resume the output with the clocks running. A standby profile
    /// has none to resume.
    /// linux: tfa98xx_set_mute_v6_tfa2.
    pub async fn mute<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        on: bool,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        if on || !self.standby {
            self.port(bus, hal).set(AMPE, u16::from(!on)).await?;
        }
        self.muted = on;
        Ok(())
    }
    /// Power down. Call this before the serial clocks stop, and from any
    /// state after a cancelled call. linux: tfa_dev_stop.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<()> {
        let Some(d) = self.detected else {
            return Err(Error::Invalid(Invalid::State));
        };
        let running = matches!(self.state, State::Running | State::Stopped);
        enter(hal, &mut self.state, State::Configuring);
        let mut a = self.amp(bus, hal, d);
        let r = async {
            a.off().await?;
            a.wait_down().await
        }
        .await;
        self.muted = false;
        let end = if r.is_ok() && running {
            State::Stopped
        } else {
            State::Failed
        };
        enter(hal, &mut self.state, end);
        r
    }
    /// Read and acknowledge the alarms. linux: tfa986x_tfa_status.
    pub async fn status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<Status> {
        let Some(d) = self.detected else {
            return Err(Error::Invalid(Invalid::State));
        };
        self.amp(bus, hal, d).status().await
    }
}

/// Close or open key 2. linux: tfa98xx_key2_v6.
pub(crate) async fn unlock<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
    port: &mut Port<'_, B, H>,
    variant: Variant,
    open: bool,
) -> Result<()> {
    port.write(HIDE, REVEAL).await?;
    port.write(KEY2, if open { KEY2_OPEN } else { 0 }).await?;
    if !variant.stays_revealed() {
        port.write(HIDE, 0).await?;
    }
    Ok(())
}

/// What to write of a list.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Pass {
    Registers,
    Volume,
    All,
}
struct Amp<'a, B: ?Sized, H: ?Sized> {
    port: Port<'a, B, H>,
    detected: Detected,
    times: Timeouts,
}
/// linux: tfa_dev_start, for a supply of two cells.
const TWO_CELL_TRIM: [u16; 16] = [6, 7, 7, 7, 7, 7, 7, 7, 0, 1, 1, 1, 2, 3, 4, 5];
/// linux: tfa_dev_start, unnamed fields 0xf3f0 and 0xf053.
const TWO_CELL_DONE: Field = Field(0xf3f0);
const TWO_CELL: Field = Field(0xf053);
/// The first manager state with the clocks running.
const CLOCKED: u16 = 6;

impl<B: I2c + ?Sized, H: Sleep + Diag + ?Sized> Amp<'_, B, H> {
    const fn map(&self) -> &'static regs::Map {
        self.detected.variant.map()
    }
    async fn wait(
        &mut self,
        what: Wait,
        bound: Bound,
        field: Field,
        done: impl Fn(u16) -> bool,
    ) -> Result<()> {
        let mut w = Paced::start(self.port.hal, what, bound);
        loop {
            let v = self.port.get(field).await?;
            if done(v) {
                w.ready(());
                return Ok(());
            }
            w.not_yet(v).await?;
        }
    }
    async fn start(
        &mut self,
        device: &Device<'_>,
        next: &Profile<'_>,
        index: u8,
        warm: bool,
    ) -> Result<()> {
        // MANSCONF tells whether the settings survived.
        // linux: tfa_is_cold.
        let warm = warm && self.port.get(MANSCONF).await? == 1;
        let previous = if warm {
            self.active(device).await?
        } else {
            None
        };
        match previous {
            Some((i, _)) if i == index => {}
            Some((_, p)) => {
                self.switch(&p, next, 0, true).await?;
                self.record(index, 0).await?;
            }
            None => {
                self.cold(device, next).await?;
                self.record(index, 0).await?;
            }
        }
        if next.standby() {
            self.park().await
        } else {
            self.run().await
        }
    }
    /// The profile in the scratch register.
    async fn active<'c>(&mut self, device: &Device<'c>) -> Result<Option<(u8, Profile<'c>)>> {
        let n = self.port.get(self.map().profile).await?;
        Ok(n.checked_sub(1)
            .and_then(|n| u8::try_from(n).ok())
            .and_then(|i| Some((i, device.profile(i).ok()?))))
    }
    /// linux: tfa_dev_set_swprof, tfa_dev_set_swvstep.
    async fn record(&mut self, profile: u8, step: u8) -> Result<()> {
        let m = self.map();
        self.port.force(m.profile, u16::from(profile) + 1).await?;
        self.port.force(m.step, u16::from(step) + 1).await
    }
    /// linux: tfaRunStartup_v6, tfaRunSpeakerStartup_v6.
    async fn cold(&mut self, device: &Device<'_>, next: &Profile<'_>) -> Result<()> {
        let m = self.map();
        if self.port.get(m.state).await? != 0 {
            // linux: tfa_reset_v6.
            self.off().await?;
        }
        if !device.items().any(|i| i == Item::NoInit) {
            let rate = self.port.get(AUDFS).await?;
            let shift = self.port.get(m.delay).await?;
            self.port.write(I2CR.address(), I2CR.mask()).await?;
            self.recommended().await?;
            self.port.set(AUDFS, rate).await?;
            self.port.set(m.delay, shift).await?;
        }
        for i in device.settings() {
            self.apply(&i, 0, Pass::Registers).await?;
        }
        for i in next.settings() {
            self.apply(&i, 0, Pass::Registers).await?;
        }
        // linux: tfa_dev_set_state, TFA_STATE_INIT_CF.
        self.port.set(MANSCONF, 1).await?;
        self.port.set(PWDN, 0).await?;
        self.wait(Wait::Clocks, self.times.clocks, m.clocks, |v| v != 0)
            .await?;
        for i in device.items() {
            self.apply(&i, 0, Pass::Volume).await?;
        }
        for i in next.items() {
            self.apply(&i, 0, Pass::Volume).await?;
        }
        Ok(())
    }
    /// linux: tfa986x_specific, tfa9873_specific, tfa9874_specific.
    async fn recommended(&mut self) -> Result<()> {
        let m = self.map();
        let mut id = u32::from(self.detected.revision);
        let trimmed = self.detected.variant == Variant::Tfa986x;
        if trimmed {
            // The trim registers answer with the oscillator running.
            self.port.set(PWDN, 0).await?;
            self.port.set(m.oscillator, 0).await?;
            self.wait(Wait::Awake, self.times.manager, m.state, |v| v >= 1)
                .await?;
            let trim = Trim {
                trimmed: self.port.get(TRIMMED).await? != 0,
                narrow: self.port.get(NARROW).await? != 0,
                locked: self.port.get(LOCKED).await? != 0,
                kind: (self.port.read(VERSION).await? >> 8 & 3) as u8,
            };
            id = product(self.detected.revision, trim);
        }
        self.port.write(HIDE, REVEAL).await?;
        let seed = self.port.read(KEY1_SEED).await?;
        self.port.write(KEY1, seed ^ 0x5a).await?;
        unlock(&mut self.port, self.detected.variant, true).await?;
        for (address, value) in settings(id) {
            self.port.write(address, value).await?;
        }
        if trimmed {
            self.port.set(PWDN, 1).await?;
            self.wait(Wait::PowerDown, self.times.manager, m.state, |v| v == 0)
                .await?;
            self.port.set(m.oscillator, 1).await?;
        }
        if self.detected.variant == Variant::Tfa9873 {
            self.port.force(FSSYNCEN, 0).await?;
        }
        Ok(())
    }
    /// linux: tfaRunWriteBitfield_v6, tfaRunWriteRegister,
    /// tfaContWriteVstepMax2.
    async fn apply(&mut self, item: &Item<'_>, step: u8, pass: Pass) -> Result<()> {
        match *item {
            Item::Field(f, v) if pass != Pass::Volume => self.port.set(f, v).await,
            Item::Register {
                address,
                value,
                mask,
            } if pass != Pass::Volume => {
                let old = self.port.read(address).await?;
                self.port
                    .write(address, (old & !mask) | (value & mask))
                    .await
            }
            Item::File(File::Volume(v)) if pass != Pass::Registers => {
                for (f, v) in v.get(step)?.fields() {
                    self.port.set(f, v).await?;
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }
    async fn select(
        &mut self,
        device: &Device<'_>,
        next: &Profile<'_>,
        index: u8,
        step: u8,
        muted: bool,
    ) -> Result<()> {
        let old = self.active(device).await?;
        match old {
            Some((i, _)) if i == index => {
                for i in next.items() {
                    self.apply(&i, step, Pass::Volume).await?;
                }
            }
            Some((_, p)) => self.switch(&p, next, step, false).await?,
            // The part lost its settings.
            None => return Err(Error::Invalid(Invalid::State)),
        }
        self.record(index, step).await?;
        if next.standby() {
            self.park().await?;
        } else if !muted {
            self.port.set(AMPE, 1).await?;
        }
        Ok(())
    }
    /// Undo one profile and establish another. `down` tells that the part
    /// is powered down already. The amplifier stays off if it was cycled.
    /// linux: tfaContWriteProfile_v6.
    async fn switch(
        &mut self,
        old: &Profile<'_>,
        new: &Profile<'_>,
        step: u8,
        down: bool,
    ) -> Result<()> {
        let cycle = down || old.group == 0 || old.group != new.group || old.standby();
        if cycle && !down && self.port.get(self.map().state).await? >= CLOCKED {
            self.off().await?;
            self.wait_down().await?;
        }
        for i in old.defaults() {
            self.apply(&i, step, Pass::Registers).await?;
        }
        // Registers up to the first DSP item go in while powered down.
        let mut up = false;
        for i in new.settings() {
            if !up && matches!(i, Item::File(_) | Item::Message(_) | Item::Filter) {
                self.resume(old, step, cycle).await?;
                up = true;
            }
            self.apply(&i, step, Pass::All).await?;
        }
        if !up {
            self.resume(old, step, cycle).await?;
        }
        Ok(())
    }
    async fn resume(&mut self, old: &Profile<'_>, step: u8, cycle: bool) -> Result<()> {
        if cycle {
            self.port.force(MANSCONF, 1).await?;
            self.port.force(PWDN, 0).await?;
            self.wait(Wait::Clocks, self.times.clocks, self.map().clocks, |v| {
                v != 0
            })
            .await?;
        }
        for i in old.defaults() {
            self.apply(&i, step, Pass::Volume).await?;
        }
        Ok(())
    }
    /// linux: tfa_dev_set_state, TFA_STATE_OPERATING.
    async fn run(&mut self) -> Result<()> {
        self.port.set(PWDN, 0).await?;
        self.port.set(MANSCONF, 1).await?;
        self.wait(Wait::Clocks, self.times.clocks, self.map().clocks, |v| {
            v != 0
        })
        .await?;
        self.port.set(AMPE, 1).await?;
        if self.detected.variant == Variant::Tfa986x
            && self.port.get(DUALCELL).await? != 0
            && self.port.get(TWO_CELL_DONE).await? == 0
        {
            let code = self.port.get(TWO_CELL).await?;
            let new = TWO_CELL_TRIM[usize::from(code & 15)];
            self.port.set(TWO_CELL, new).await?;
        }
        // Drop the lost-clock flag of the time before the clocks ran.
        // linux: tfa_get_noclk.
        self.status().await?;
        Ok(())
    }
    /// Power down with the settings, for a standby profile.
    async fn park(&mut self) -> Result<()> {
        self.off().await?;
        self.wait_down().await
    }
    /// linux: tfa98xx_powerdown_v6.
    async fn off(&mut self) -> Result<()> {
        // The lowest gain avoids a pop in the low-power mode.
        let quiet = if self.detected.variant == Variant::Tfa986x
            && self.port.get(DUALCELL).await? != 0
            && self.port.get(LPMS).await? != 0
        {
            let gain = self.port.get(LNM).await?;
            self.port.set(LNM, 3).await?;
            Some(gain)
        } else {
            None
        };
        self.port.set(PWDN, 1).await?;
        self.port.force(AMPE, 0).await?;
        if let Some(gain) = quiet {
            self.port.set(LNM, gain).await?;
        }
        Ok(())
    }
    /// Without a clock the manager is stopped and there is nothing to
    /// wait for. linux: tfa_dev_stop.
    async fn wait_down(&mut self) -> Result<()> {
        let m = self.map();
        let mut w = Paced::start(self.port.hal, Wait::PowerDown, self.times.power_down);
        loop {
            let state = self.port.get(m.state).await?;
            if state == 0 || self.port.get(m.clocks).await? == 0 {
                w.ready(());
                return Ok(());
            }
            w.not_yet(state).await?;
        }
    }
    async fn status(&mut self) -> Result<Status> {
        let r = [
            self.port.read(0x10).await?,
            self.port.read(0x11).await?,
            self.port.read(0x13).await?,
        ];
        let s = Status::decode(self.detected.variant, r);
        // The other parts clear the flags on a read.
        if self.detected.variant == Variant::Tfa986x {
            let m = self.map();
            let mut clear = 0;
            for (alarm, f) in [
                (Alarms::TEMPERATURE, m.temperature),
                (Alarms::UNDERVOLTAGE, m.undervoltage),
                (Alarms::OVERVOLTAGE, m.overvoltage),
                (Alarms::OVERCURRENT, m.overcurrent),
                (Alarms::NO_CLOCK, m.no_clock),
            ] {
                if s.alarms.contains(alarm) {
                    clear |= f.mask();
                }
            }
            if clear != 0 {
                self.port.write(0x10, clear).await?;
            }
            if let Some(f) = m.brownout.filter(|_| s.alarms.contains(Alarms::BROWNOUT)) {
                self.port.write(f.address(), f.mask()).await?;
            }
        }
        Ok(s)
    }
}
