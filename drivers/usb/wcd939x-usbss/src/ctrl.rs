//! Register shadow, routing, modes and surge recovery.
use crate::{
    Cable, Error, Fault, Invalid, Mode, Power, Result, Threshold, Wait,
    regs::{self as r, Reg},
    wire::{self, Step, set},
};
use core::time::Duration;
use hw::{Diag, Sleep, lifecycle::enter, time::ms, wait};
use i2c::{Addr, BusError, Client, ErrorKind, I2c};

/// Settling times and limits.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// From leaving standby to the first use of a switch.
    pub wake: Duration,
    /// After restarting the oscillator for a headset.
    pub settle: Duration,
    /// Further attempts per transfer.
    pub retries: u8,
    /// Reads of the oscillator status before a set bit means a reset.
    pub polls: u8,
}
impl Timeouts {
    /// linux: `wcd_usbss_standby_control_locked`, `wcd_usbss_switch_update`,
    /// `NUM_RCO_MISC2_READ`.
    pub const LINUX: Self = Self {
        wake: ms(10),
        settle: ms(10),
        retries: 1,
        polls: 10,
    };
}

/// Board settings.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Seven-bit I²C address.
    pub addr: Addr,
    /// D+/D- protection.
    pub threshold: Threshold,
    /// Use the SBU pulldowns. False on boards with
    /// `wcd-usb-sbu-compliance`, which protect the pins externally.
    pub sbu_pulldowns: bool,
    /// Enter standby when a headset leaves. The vendor does so when the
    /// node has a mode cell.
    pub standby: bool,
    /// Timing.
    pub timeouts: Timeouts,
}
impl Config {
    /// The OnePlus 15 node: a mode cell and no board property.
    #[must_use]
    pub const fn new(addr: Addr) -> Self {
        Self {
            addr,
            threshold: Threshold::Recommended,
            sbu_pulldowns: true,
            standby: true,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Progress of the switch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Nothing written yet.
    New,
    /// An operation is running or was dropped.
    Configuring,
    /// Registers match the attached cables.
    Running,
    /// Pins are back on USB.
    Stopped,
    /// An operation failed part way.
    Failed,
}
hw::staged! {
    State{
        New=>Attached, Configuring=>Configured, Running=>Running, Stopped=>Stopped, Failed=>Failed,
    }
}

/// What a recovery asks of the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub struct Recovered {
    /// A headset is attached, so the codec must be set up again.
    pub codec: bool,
}

/// Headset on the connector and whether ground and microphone are swapped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Audio {
    jack: bool,
    swapped: bool,
}

/// One switch.
pub struct Controller {
    client: Client,
    cfg: Config,
    state: State,
    shadow: [u8; r::COUNT],
    /// Shadow entries that hold the register's value or the one it should have.
    known: u64,
    /// Entries whose write has not been confirmed.
    dirty: u64,
    page: Option<u8>,
    second: bool,
    standby: bool,
    mode: Option<Mode>,
    usb: bool,
    charger: bool,
    aux: Option<crate::Orientation>,
    audio: Option<Audio>,
}
impl Controller {
    /// Check the address. No I/O.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.addr.is_ten_bit() || !cfg.addr.is_valid_strict() {
            return Err(Invalid::Address.into());
        }
        Ok(Self {
            client: Client::new(cfg.addr),
            cfg,
            state: State::New,
            shadow: [0; r::COUNT],
            known: 0,
            dirty: 0,
            page: None,
            second: false,
            standby: false,
            mode: None,
            usb: false,
            charger: false,
            aux: None,
            audio: None,
        })
    }
    /// Progress.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last mode reached. `None` before the first request and while a
    /// headset is attached.
    #[must_use]
    pub const fn mode(&self) -> Option<Mode> {
        self.mode
    }
    /// The switch is in standby.
    #[must_use]
    pub const fn in_standby(&self) -> bool {
        self.standby
    }
    /// The cable is attached. A different AUX orientation does not count.
    #[must_use]
    pub fn attached(&self, cable: Cable) -> bool {
        match cable {
            Cable::Usb => self.usb,
            Cable::Charger => self.charger,
            Cable::Aux(o) => self.aux == Some(o),
            Cable::Headset => self.audio.is_some_and(|a| !a.jack),
            Cable::Jack => self.audio.is_some_and(|a| a.jack),
        }
    }
    const fn any(&self) -> bool {
        self.usb || self.charger || self.aux.is_some() || self.audio.is_some()
    }

    // linux: wcd_usbss_i2c_write_device(), wcd_usbss_i2c_read_device().
    async fn transfer<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        offset: u8,
        value: Option<u8>,
    ) -> Result<u8> {
        let mut remaining = self.cfg.timeouts.retries;
        loop {
            let result = match value {
                Some(v) => self.client.write_reg8(b, h, offset, v).await.map(|()| v),
                None => self.client.read_reg8(b, h, offset).await,
            };
            match result {
                Ok(byte) => return Ok(byte),
                Err(e) => match e.bus_kind() {
                    ErrorKind::Gone => return Err(Error::Gone),
                    _ if remaining > 0 => remaining -= 1,
                    k => return Err(Fault::Bus(k).into()),
                },
            }
        }
    }
    // linux: wcd_usbss_page_write(). The page is unknown until confirmed.
    async fn access<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        address: u16,
        value: Option<u8>,
    ) -> Result<u8> {
        let [page, offset] = address.to_be_bytes();
        if self.page != Some(page) {
            self.page = None;
            self.transfer(b, h, r::PAGE, Some(page)).await?;
            self.page = Some(page);
        }
        let result = self.transfer(b, h, offset, value).await;
        if result.is_err() {
            self.page = None;
        }
        result
    }
    async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        reg: Reg,
    ) -> Result<()> {
        let bit = 1 << reg as u8;
        self.dirty |= bit;
        let value = self.shadow[reg as usize];
        self.access(b, h, reg.address(), Some(value)).await?;
        self.dirty &= !bit;
        Ok(())
    }
    async fn step<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        step: Step,
    ) -> Result<()> {
        let (at, bit) = (step.reg as usize, 1 << step.reg as u8);
        if self.known & bit == 0 {
            if step.mask == 0xff {
                // A whole write needs no old value.
                self.dirty |= bit;
            } else {
                self.shadow[at] = self.access(b, h, step.reg.address(), None).await?;
            }
            self.known |= bit;
        }
        let old = self.shadow[at];
        self.shadow[at] = step.apply(old);
        if step.force || self.dirty & bit != 0 || self.shadow[at] != old {
            self.write(b, h, step.reg).await?;
        }
        Ok(())
    }
    async fn run<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        steps: &[Step],
    ) -> Result<()> {
        for &s in steps {
            self.step(b, h, s).await?;
        }
        Ok(())
    }

    // linux: wcd_usbss_standby_control_locked().
    async fn sleep<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        if self.standby == on {
            return Ok(());
        }
        // Until the wake time has passed the switch still counts as asleep.
        self.standby = true;
        let value = if on { r::STANDBY } else { 0 };
        self.step(b, h, set(Reg::SsCntl, r::STANDBY, value)).await?;
        if !on {
            wait::delay(h, self.cfg.timeouts.wake).await;
            self.standby = false;
        }
        Ok(())
    }
    fn begin<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        Ok(())
    }
    fn finish<H: Diag + ?Sized, T>(&mut self, h: &H, result: Result<T>, ok: State) -> Result<T> {
        let state = if result.is_ok() { ok } else { State::Failed };
        enter(h, &mut self.state, state);
        result
    }

    /// Leave standby, put the pins on USB and program the protection.
    /// Forgets attached cables, so it also restarts after a failure or a
    /// dropped operation. linux: `wcd_usbss_probe`.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Configuring);
        self.known = 0;
        self.dirty = 0;
        self.page = None;
        self.forget();
        let result = self.configure(b, h).await;
        self.finish(h, result, State::Running)
    }
    fn forget(&mut self) {
        self.mode = None;
        self.usb = false;
        self.charger = false;
        self.aux = None;
        self.audio = None;
    }
    async fn configure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        // Something before us may have left the switch in standby.
        let cntl = self.access(b, h, Reg::SsCntl.address(), None).await?;
        self.standby = cntl & r::STANDBY != 0;
        self.sleep(b, h, false).await?;
        // A dropped restart may have left the oscillator off.
        self.step(b, h, set(Reg::SsCntl, r::RCO_EN, r::RCO_EN))
            .await?;
        self.second = self.access(b, h, r::CHIP_ID1, None).await? == 1;
        self.run(b, h, wire::AUX_OFF).await?;
        self.release_audio(b, h).await?;
        self.run(b, h, &wire::threshold(self.cfg.threshold)).await?;
        self.run(b, h, wire::SETUP).await?;
        if self.second {
            self.run(b, h, &[set(Reg::Mg1En, 2, 0), set(Reg::Mg2En, 2, 0)])
                .await?;
        }
        if !self.cfg.sbu_pulldowns {
            self.run(b, h, &wire::pulldowns(false, true, false)).await?;
        }
        self.run(b, h, &wire::data(true, false)).await
    }
    async fn release_audio<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        // D+/D- still carry left and right: open them before moving back.
        self.run(b, h, &[set(Reg::SwitchEnable, r::EN_DATA, 0)])
            .await?;
        self.run(b, h, wire::DEFAULTS).await?;
        if self.second {
            self.step(b, h, set(Reg::PmpOut1, 0x40, 0)).await?;
        }
        Ok(())
    }

    /// Return the pins to USB with the equalizer off and forget the
    /// cables. Valid in any state after [`start`](Self::start) began.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if matches!(self.state, State::New | State::Stopped) {
            return Ok(());
        }
        self.start(b, h).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }

    /// Route the pins to a cable. Attaching it again is harmless; an AUX
    /// cable may be attached again with the other orientation.
    /// linux: `wcd_usbss_switch_update`, connected.
    ///
    /// # Errors
    /// [`Invalid::Conflict`] when a headset and anything else would share
    /// the pins. Detach the other cable first.
    pub async fn attach<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cable: Cable,
    ) -> Result<()> {
        let audio = matches!(cable, Cable::Headset | Cable::Jack);
        let other = matches!(self.audio, Some(a) if a.jack != (cable == Cable::Jack));
        let digital = self.usb || self.charger || self.aux.is_some();
        if self.state == State::Running
            && (other || (audio && digital) || (!audio && self.audio.is_some()))
        {
            return Err(Invalid::Conflict.into());
        }
        self.begin(h)?;
        let result = self.connect(b, h, cable).await;
        self.finish(h, result, State::Running)
    }
    async fn connect<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cable: Cable,
    ) -> Result<()> {
        // linux: wcd_usbss_pd_pu_enable().
        self.run(b, h, &wire::pulldowns(false, true, self.cfg.sbu_pulldowns))
            .await?;
        self.sleep(b, h, false).await?;
        match cable {
            Cable::Usb => {
                self.usb = true;
                self.run(b, h, &wire::data(true, true)).await
            }
            Cable::Charger => {
                self.charger = true;
                self.run(b, h, &wire::data_route(r::SEL_CHARGER)).await
            }
            Cable::Aux(o) => {
                self.aux = Some(o);
                self.run(b, h, &wire::aux_route(o)).await?;
                let got = self.access(b, h, r::SWITCH_STATUS1, None).await? & r::STATUS_AUX;
                if got == o.status() {
                    return Ok(());
                }
                self.aux = None;
                let cleanup = self.run(b, h, wire::AUX_OFF).await;
                hw::ignore(h, Wait::Aux, cleanup);
                Err(Fault::Aux { got }.into())
            }
            Cable::Headset | Cable::Jack => {
                let jack = cable == Cable::Jack;
                self.mode = None;
                self.audio = Some(Audio {
                    jack,
                    swapped: false,
                });
                self.power_audio(b, h, wire::AUDIO_POWER).await?;
                if jack {
                    return self.run(b, h, wire::JACK).await;
                }
                self.run(b, h, wire::HEADSET).await?;
                self.run(b, h, wire::RESTART).await?;
                wait::delay(h, self.cfg.timeouts.settle).await;
                Ok(())
            }
        }
    }
    async fn power_audio<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        steps: &[Step],
    ) -> Result<()> {
        self.run(b, h, steps).await?;
        if self.second {
            self.step(b, h, set(Reg::PmpOut1, 0x40, 0x40)).await?;
        }
        Ok(())
    }

    /// Exchange ground and microphone, or put them back.
    /// linux: `WCD_USBSS_GND_MIC_SWAP_AATC`, `WCD_USBSS_GND_MIC_SWAP_HSJ`.
    pub async fn swap_ground<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        swapped: bool,
    ) -> Result<()> {
        let Some(audio) = self.audio else {
            return Err(Invalid::State.into());
        };
        self.begin(h)?;
        let result = self.swap(b, h, audio, swapped).await;
        self.finish(h, result, State::Running)
    }
    async fn swap<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        audio: Audio,
        swapped: bool,
    ) -> Result<()> {
        if audio.swapped == swapped {
            return Ok(());
        }
        if !swapped && audio.jack {
            self.audio = Some(Audio { swapped, ..audio });
            self.run(b, h, &[set(Reg::SwitchEnable, r::EN_HEADSET, 0)])
                .await?;
            return self.run(b, h, wire::JACK).await;
        }
        if !swapped {
            // The full sequence also restores the boost of the straight wiring.
            self.release_audio(b, h).await?;
            return self.connect(b, h, Cable::Headset).await;
        }
        self.audio = Some(Audio { swapped, ..audio });
        if audio.jack {
            self.run(b, h, wire::JACK_SWAP).await
        } else {
            self.power_audio(b, h, &wire::HEADSET_SWAP[..2]).await?;
            self.run(b, h, &wire::HEADSET_SWAP[2..]).await
        }
    }

    /// Change the linearizer's power for detection or playback.
    /// linux: `wcd_usbss_audio_config`.
    pub async fn audio_power<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        power: Power,
    ) -> Result<()> {
        if self.audio.is_none() {
            return Err(Invalid::State.into());
        }
        self.begin(h)?;
        let steps = match power {
            Power::Detect => wire::DETECT,
            Power::Playback => wire::PLAYBACK,
        };
        let result = self.run(b, h, steps).await;
        self.finish(h, result, State::Running)
    }

    /// A cable left. Detaching one that is not attached does nothing.
    /// linux: `wcd_usbss_switch_update`, disconnected.
    pub async fn detach<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cable: Cable,
    ) -> Result<()> {
        let present = match cable {
            Cable::Aux(_) => self.aux.is_some(),
            _ => self.attached(cable),
        };
        if self.state == State::Running && !present {
            return Ok(());
        }
        self.begin(h)?;
        let result = self.disconnect(b, h, cable).await;
        self.finish(h, result, State::Running)
    }
    async fn disconnect<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cable: Cable,
    ) -> Result<()> {
        match cable {
            Cable::Usb => {
                self.usb = false;
                self.run(b, h, &wire::data(!self.standby, false)).await
            }
            Cable::Charger => {
                self.charger = false;
                self.run(b, h, &wire::data_route(r::SEL_USB)).await?;
                if self.standby {
                    self.run(b, h, &wire::data(false, false)).await?;
                }
                Ok(())
            }
            Cable::Aux(_) => {
                self.aux = None;
                self.run(b, h, wire::AUX_OFF).await
            }
            Cable::Headset | Cable::Jack => {
                self.audio = None;
                self.release_audio(b, h).await?;
                if self.cfg.standby {
                    self.sleep(b, h, true).await?;
                    self.mode = Some(Mode::Standby);
                } else {
                    self.run(b, h, &[set(Reg::SwitchEnable, r::EN_DATA, r::EN_DATA)])
                        .await?;
                    self.mode = Some(Mode::Usb);
                }
                Ok(())
            }
        }
    }

    /// Follow a mode request. Repeating the current mode does nothing.
    /// linux: `wcd_usbss_sdam_handle_events_update`.
    ///
    /// # Errors
    /// [`Invalid::Conflict`] while a headset is attached. Read the cell
    /// again after detaching it.
    pub async fn request<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> Result<()> {
        if self.audio.is_some() {
            return Err(Invalid::Conflict.into());
        }
        if self.state == State::Running && self.mode == Some(mode) {
            return Ok(());
        }
        self.begin(h)?;
        let result = self.change(b, h, mode).await;
        self.finish(h, result, State::Running)
    }
    // linux: wcd_usbss_sdam_handle_events_locked().
    async fn change<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> Result<()> {
        let sbu = self.cfg.sbu_pulldowns;
        let [detect, top, dp, dn, mg1, mg2] = match mode {
            Mode::Standby | Mode::Usb => wire::pulldowns(false, true, sbu),
            Mode::Lpd | Mode::LpdUsb => wire::pulldowns(true, false, false),
            Mode::LpdContinuous => wire::pulldowns(true, true, false),
        };
        self.run(b, h, &[detect]).await?;
        if mode != Mode::LpdContinuous {
            // Continuous detection leaves the D+/D- pulldowns as they are.
            self.run(b, h, &[top, dp, dn]).await?;
        }
        self.run(b, h, &[mg1, mg2]).await?;
        if mode == Mode::Standby {
            self.run(b, h, &wire::data(false, false)).await?;
            self.sleep(b, h, true).await?;
        } else {
            self.run(b, h, &wire::data(true, self.usb)[..1]).await?;
            self.sleep(b, h, false).await?;
        }
        self.mode = Some(mode);
        Ok(())
    }

    /// Did a surge reset the switch? True means [`recover`](Self::recover).
    /// linux: `wcd_usbss_is_in_reset_state`.
    ///
    /// # Errors
    /// [`Invalid::State`] without a cable or in standby, where the
    /// oscillator is off.
    pub async fn check<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        if self.state != State::Running || self.standby || !self.any() {
            return Err(Invalid::State.into());
        }
        // A reset cleared the page register too.
        self.page = None;
        if self.access(b, h, Reg::CpldoCtl2.address(), None).await? != r::SENTINEL {
            return Ok(true);
        }
        let mut stuck = true;
        for _ in 0..self.cfg.timeouts.polls {
            if self.access(b, h, r::RCO_MISC2, None).await? & r::RCO_STUCK == 0 {
                stuck = false;
                break;
            }
        }
        if stuck {
            return Ok(true);
        }
        self.write(b, h, Reg::Mg1Bias).await?;
        self.write(b, h, Reg::Mg2Bias).await?;
        Ok(false)
    }

    /// Write every register back after a reset and restart the
    /// oscillator. linux: `wcd_usbss_reset_routine`.
    pub async fn recover<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Recovered> {
        self.begin(h)?;
        self.page = None;
        let result = self.replay(b, h).await;
        self.finish(h, result, State::Running)
    }
    async fn replay<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Recovered> {
        // Reset closes D+/D- onto the PHY. Open everything first.
        let closed = self.shadow[Reg::SwitchEnable as usize];
        self.shadow[Reg::SwitchEnable as usize] = closed & !r::EN_ALL;
        let opened = self.write(b, h, Reg::SwitchEnable).await;
        self.shadow[Reg::SwitchEnable as usize] = closed;
        opened?;
        self.dirty |= self.known;
        for &reg in Reg::ALL {
            if self.known & (1 << reg as u8) != 0 {
                self.write(b, h, reg).await?;
            }
        }
        self.run(b, h, wire::RESTART).await?;
        Ok(Recovered {
            codec: self.audio.is_some(),
        })
    }
}
