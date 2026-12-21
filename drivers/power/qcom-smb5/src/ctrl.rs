//! PMIC SMB5 charge control, monitoring and watchdog.
use crate::{
    Cap, Charge, Error, Fault, Frequency, Invalid, Phase, Recharge, Result, Watchdog,
    error::bus,
    io::{Hold, checked, store},
    regs::{
        ADC_ITERM, ADC_RECHARGE, ADC_TERM_CFG, CHG_ENABLE, CHG_PAUSE, CHG_STATUS, CHG_TEMP,
        CHGR_CFG2, ENG_CHARGING, FCC, FLOAT_VOLTAGE, FSW_SEL, ICL_MAX_STATUS, INHIBIT, JEITA_COLD,
        JEITA_EN, JEITA_HOT, OTG, PET, RECHARGE_SAMPLES, RECHARGE_SOC, RT_STS, SAFETY_TIMER,
        TEMP_RANGE, TYPE_C_MISC, TYPE_C_MODE, USB_LIMIT, VCONN, WD_CFG, WD_TIMING,
    },
    wire,
};
use core::time::Duration;
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms};
use spmi::{Peripheral, Spmi};

/// PMIC variant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chip {
    /// PM7250B.
    Pm7250b,
    /// PM8150B.
    Pm8150b,
}

/// SPMI functions in one SMB5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pages {
    /// Charger core.
    pub charger: Peripheral,
    /// Buck and boost converter.
    pub dcdc: Peripheral,
    /// Battery interface.
    pub battery: Peripheral,
    /// USB input.
    pub usb: Peripheral,
    /// DC input.
    pub dc: Peripheral,
    /// CC and VCONN.
    pub typec: Peripheral,
    /// Watchdog and thermal.
    pub misc: Peripheral,
}

impl Pages {
    /// Standard seven consecutive functions starting at the charger.
    pub const fn consecutive(first: Peripheral) -> Option<Self> {
        if first.page() > 249 {
            return None;
        }
        Some(Self {
            charger: first,
            dcdc: Peripheral::new(first.sid(), first.page() + 1).unwrap(),
            battery: Peripheral::new(first.sid(), first.page() + 2).unwrap(),
            usb: Peripheral::new(first.sid(), first.page() + 3).unwrap(),
            dc: Peripheral::new(first.sid(), first.page() + 4).unwrap(),
            typec: Peripheral::new(first.sid(), first.page() + 5).unwrap(),
            misc: Peripheral::new(first.sid(), first.page() + 6).unwrap(),
        })
    }
    /// In hardware order for interrupt routing.
    pub const fn all(self) -> [Peripheral; 7] {
        [
            self.charger,
            self.dcdc,
            self.battery,
            self.usb,
            self.dc,
            self.typec,
            self.misc,
        ]
    }
    fn unique(self) -> bool {
        let list = self.all();
        list.iter().enumerate().all(|(i, p)| !list[..i].contains(p))
    }
}
/// Detection deadlines and PD timing.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Automatic power source detection.
    pub apsd: Bound,
    /// Dynamic input current limit.
    pub aicl: Bound,
    /// Recharge toggle dwell requested by the gauge.
    pub recharge: Duration,
    /// High duty cycle interrupt suppression interval.
    pub high_duty: Duration,
    /// Minimum low pulse before selecting a charge pump.
    pub smb_enable: Duration,
    /// Wait before restricting the adapter to 5 V.
    pub safe5v: Duration,
}

impl Timeouts {
    /// Worker polling budgets and linux: VSAFE5V_SETTLE_US.
    pub const LINUX: Self = Self {
        apsd: Bound::new(ms(2000), ms(20)),
        aicl: Bound::new(ms(1500), ms(20)),
        safe5v: ms(40),
        recharge: ms(50),
        high_duty: ms(60),
        smb_enable: hw::time::us(20),
    };
}
/// Static SMB5 selection and electrical caps.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Peripheral locations.
    pub pages: Pages,
    /// PMIC family member.
    pub chip: Chip,
    /// Validated pack and board limits.
    pub cap: Cap,
    /// Deadlines and settling.
    pub timeouts: Timeouts,
}

/// Firmware state before any writes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Handoff {
    /// Charge command asserted.
    pub charging: bool,
    /// Charge pause asserted.
    pub paused: bool,
    /// Programmed fast current.
    pub current_ma: u16,
    /// Programmed float voltage.
    pub float_mv: u16,
    /// Programmed high-current limit.
    pub usb_ma: u16,
    /// OTG command asserted.
    pub boost: bool,
    /// Type-C mode register.
    pub role: u8,
}

/// Current INT_RT_STS on all pages, distinct from the arbiter latches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Events {
    /// State changes and errors.
    pub charger: u8,
    /// OTG and current limit status.
    pub dcdc: u8,
    /// Pack and terminal status.
    pub battery: u8,
    /// USB input interrupts.
    pub usb: u8,
    /// DC input interrupts.
    pub dc: u8,
    /// Type-C state changes.
    pub typec: u8,
    /// Temperature and watchdog.
    pub misc: u8,
}

impl Events {
    /// Pack missing or ID contact open.
    pub const fn absent(self) -> bool {
        self.battery & 0x30 != 0
    }
    /// USB cable detection.
    pub const fn usb_present(self) -> bool {
        self.usb & 0x10 != 0
    }
    /// DC input detection.
    pub const fn dc_present(self) -> bool {
        self.dc & 0x10 != 0
    }
    /// OTG failure or overcurrent.
    pub const fn boost_fault(self) -> bool {
        self.dcdc & 7 != 0
    }
}
/// Charging and power path snapshot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Charger state.
    pub phase: Phase,
    /// BATTERY_CHARGER_STATUS_2.
    pub errors: u8,
    /// BATTERY_CHARGER_STATUS_7.
    pub temperature: u8,
    /// Battery interface live status.
    pub battery: u8,
    /// DCDC power path.
    pub path: u8,
    /// Maximum input current.
    pub max_ma: u16,
    /// Input current limit in force.
    pub actual_ma: u16,
    /// AICL result.
    pub aicl_ma: u16,
    /// Limiter status.
    pub aicl: u8,
    /// Thermal regulator, die, skin, connector and charger flags.
    pub thermal: [u8; 5],
}

impl Status {
    /// Validated input currently accepted by the hardware.
    pub const fn valid_input(self) -> bool {
        self.path & 1 != 0
    }
    /// USB power active.
    pub const fn usb(self) -> bool {
        self.path & 0x10 != 0
    }
    /// DC power active.
    pub const fn dc(self) -> bool {
        self.path & 8 != 0
    }
    /// USB input suspended.
    pub const fn suspended(self) -> bool {
        self.path & 0x40 != 0
    }
    /// Reject charging with a missing pack, OV, overcurrent or a hard
    /// temperature limit. External policy must also permit charging.
    pub fn check(self) -> Result<()> {
        if self.battery & 0xf4 != 0 {
            return Err(Error::Device(Fault::Battery(self.battery)));
        }
        if self.errors & 2 != 0 {
            return Err(Error::Device(Fault::Fault(self.errors)));
        }
        if self.temperature & 15 != 0 {
            return Err(Error::Device(Fault::Temperature(self.temperature)));
        }
        if let Some(v) = self.thermal[1..].iter().find(|&&v| v & 8 != 0) {
            return Err(Error::Device(Fault::Temperature(*v)));
        }
        if !self.valid_input() || self.usb() == self.dc() || (self.usb() && self.suspended()) {
            return Err(Error::Device(Fault::Input(self.path)));
        }
        Ok(())
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Unprobed.
    Attached,
    /// Taking firmware snapshot.
    Probing,
    /// Worker ready.
    Running,
    /// Programming with charging disabled.
    Configuring,
    /// Charger and output paths off.
    Stopped,
    /// Recover before enabling.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Probing => Handoff,
        Running => Running,
        Configuring => Configured,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Shared state of one PMIC charger.
pub struct Controller {
    pub(crate) cfg: Config,
    state: State,
    // A dropped qualification future may leave automatic limiting disabled.
    saved_aicl: Option<u8>,
    pub(crate) profile: Option<Charge>,
    pub(crate) cooling: crate::regulation::Vote,
    pub(crate) high_duty: Option<hw::Instant>,
    pub(crate) restart: Hold,
    pub(crate) termination: crate::feedback::termination::Monitor,
    pub(crate) legacy: Hold,
    pub(crate) zone: Option<crate::regulation::Zone>,
    pub(crate) lease: crate::secondary::Lease,
    pub(crate) qc: crate::qc::Session,
    pub(crate) protection: crate::connector::Protection,
}
impl Controller {
    /// Attach without transfers.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            saved_aicl: None,
            profile: None,
            cooling: crate::regulation::Vote::NONE,
            high_duty: None,
            restart: Hold::new(cfg.pages.charger, CHG_ENABLE, 1, 0, cfg.timeouts.recharge),
            termination: crate::feedback::termination::Monitor::OFF,
            legacy: Hold::new(
                cfg.pages.typec,
                TYPE_C_MODE,
                31,
                crate::Role::Disabled.bits(),
                ms(50),
            ),
            zone: None,
            lease: crate::secondary::Lease::EMPTY,
            qc: crate::qc::Session::EMPTY,
            protection: crate::connector::Protection::CLEAR,
        }
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Effective settings installed by this owner, including the
    /// current cooling vote. An off vote withholds the profile.
    pub const fn profile(&self) -> Option<Charge> {
        match self.profile {
            Some(profile) => self.cooling.apply(profile),
            None => None,
        }
    }
    pub(crate) fn unleased(&self) -> Result<()> {
        if self.secondary_state() != crate::secondary::State::Idle {
            return Err(Invalid::Conflict.into());
        }
        Ok(())
    }
    pub(crate) fn exclusive(&self) -> Result<Pages> {
        self.unleased()?;
        self.permission()?;
        self.active()
    }
    pub(crate) fn permission(&self) -> Result<()> {
        self.protection.clear()?;
        self.qc.stable()
    }
    pub(crate) fn independent(&self) -> Result<Pages> {
        self.qc.unowned()?;
        self.exclusive()
    }
    pub(crate) fn active(&self) -> Result<Pages> {
        if self.state != State::Running {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(self.cfg.pages)
    }
    /// Inspect the charger and take a read-only handoff. Caller must
    /// identify the PMIC subtype and battery before applying settings.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Handoff> {
        self.unleased()?;
        self.qc.unowned()?;
        if self.saved_aicl.is_some() {
            return Err(Invalid::Conflict.into());
        }
        let p = self.cfg.pages;
        if !p.unique() {
            return Err(Error::Invalid(Invalid::Pages));
        }
        if !self.cfg.cap.valid() {
            return Err(Error::Invalid(Invalid::Limit));
        }
        self.profile = None;
        self.zone = None;
        self.high_duty = None;
        enter(h, &mut self.state, State::Probing);
        let result = async {
            Ok(Handoff {
                charging: p.charger.byte(b, h, CHG_ENABLE).await.map_err(bus)? & 1 != 0,
                paused: p.charger.byte(b, h, CHG_PAUSE).await.map_err(bus)? & 1 != 0,
                current_ma: u16::from(p.charger.byte(b, h, FCC).await.map_err(bus)?) * 50,
                float_mv: 3600
                    + u16::from(p.charger.byte(b, h, FLOAT_VOLTAGE).await.map_err(bus)?) * 10,
                usb_ma: u16::from(p.usb.byte(b, h, USB_LIMIT).await.map_err(bus)?) * 50,
                boost: p.dcdc.byte(b, h, OTG).await.map_err(bus)? & 1 != 0,
                role: p.typec.byte(b, h, TYPE_C_MODE).await.map_err(bus)?,
            })
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Snapshot live line state. Parent interrupts are acknowledged by
    /// the SPMI arbiter, independently of these reads.
    pub async fn events<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Events> {
        let p = self.active()?;
        Ok(Events {
            charger: p.charger.byte(b, h, RT_STS).await.map_err(bus)?,
            dcdc: p.dcdc.byte(b, h, RT_STS).await.map_err(bus)?,
            battery: p.battery.byte(b, h, RT_STS).await.map_err(bus)?,
            usb: p.usb.byte(b, h, RT_STS).await.map_err(bus)?,
            dc: p.dc.byte(b, h, RT_STS).await.map_err(bus)?,
            typec: p.typec.byte(b, h, RT_STS).await.map_err(bus)?,
            misc: p.misc.byte(b, h, RT_STS).await.map_err(bus)?,
        })
    }
    /// Read charge, temperature and input states without changing limits.
    pub async fn status<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        self.active()?;
        self.read_status(b, h).await
    }
    pub(crate) async fn read_status<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        let p = self.cfg.pages;
        let mut phase = [0; 2];
        let mut dcdc = [0; 6];
        let mut thermal = [0; 5];
        p.charger
            .read(b, h, CHG_STATUS, &mut phase)
            .await
            .map_err(bus)?;
        p.dcdc
            .read(b, h, ICL_MAX_STATUS, &mut dcdc)
            .await
            .map_err(bus)?;
        p.misc
            .read(b, h, TEMP_RANGE, &mut thermal)
            .await
            .map_err(bus)?;
        Ok(Status {
            phase: Phase::decode(phase[0]),
            errors: phase[1],
            temperature: p.charger.byte(b, h, CHG_TEMP).await.map_err(bus)?,
            battery: p.battery.byte(b, h, RT_STS).await.map_err(bus)?,
            max_ma: u16::from(dcdc[0]) * 50,
            actual_ma: u16::from(dcdc[1]) * 50,
            aicl_ma: u16::from(dcdc[2]) * 50,
            aicl: dcdc[4],
            path: dcdc[5],
            thermal,
        })
    }
    pub(crate) async fn begin<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.exclusive()?;
        enter(h, &mut self.state, State::Configuring);
        self.profile = None;
        self.zone = None;
        let off = self.inhibit(b, h).await;
        let charge = checked(b, h, self.cfg.pages.charger, CHG_ENABLE, 1, 0).await;
        let result = crate::secondary::combine(off, charge);
        if result.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    pub(crate) fn finish<T>(
        &mut self,
        h: &(impl Diag + ?Sized),
        result: Result<T>,
        profile: Option<Charge>,
    ) -> Result<T> {
        if result.is_ok() {
            self.profile = profile;
            enter(h, &mut self.state, State::Running);
        } else {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    pub(crate) async fn program<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        charge: Charge,
        codes: (u8, u8),
    ) -> Result<()> {
        let page = self.cfg.pages.charger;
        checked(b, h, page, FCC, 255, codes.0).await?;
        checked(b, h, page, FLOAT_VOLTAGE, 255, codes.1).await?;
        checked(b, h, page, SAFETY_TIMER, 3, charge.safety as u8).await?;
        if let Some(t) = charge.termination {
            if self.cfg.chip == Chip::Pm8150b {
                checked(b, h, page, ADC_TERM_CFG, 1, 1).await?;
            }
            store(b, h, page, ADC_ITERM, t.bytes()?).await?;
            checked(b, h, page, ENG_CHARGING, 8, 0).await?;
        }
        let raw = charge.recharge.code()?;
        let (mode, samples) = match charge.recharge {
            Recharge::Voltage(_) => {
                store(b, h, page, ADC_RECHARGE, raw.to_be_bytes()).await?;
                (4, 8)
            }
            Recharge::Percent(_) => {
                checked(b, h, page, RECHARGE_SOC, 255, raw as u8).await?;
                (6, 0)
            }
        };
        checked(b, h, page, RECHARGE_SAMPLES, 0x0c, samples).await?;
        if let Some(v) = charge.inhibit()? {
            checked(b, h, page, INHIBIT, 3, v).await?;
        }
        checked(
            b,
            h,
            page,
            CHGR_CFG2,
            7,
            mode | u8::from(charge.inhibit_mv.is_some()),
        )
        .await
    }
    /// Validate all fields before the first write. Disable charging,
    /// program and check both limits. Leave charging off until enabled.
    /// linux: smb5_configure_iterm_thresholds_adc, smb5_configure_recharging.
    pub async fn configure<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        charge: Charge,
    ) -> Result<()> {
        self.exclusive()?;
        charge.codes(self.cfg.cap)?;
        let effective = self.cooling.apply(charge).ok_or(Invalid::Conflict)?;
        let codes = effective.codes(self.cfg.cap)?;
        self.begin(b, h).await?;
        let result = self.program(b, h, effective, codes).await;
        self.finish(h, result, Some(charge))
    }
    /// Apply or withdraw charge permission. Enabling checks for a
    /// programmed pack, valid input and active faults.
    pub async fn enable<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        let p = self.exclusive()?;
        if on {
            self.termination.available()?;
            let profile = self.profile().ok_or(Error::Invalid(Invalid::Profile))?;
            let (fcc, fv) = profile.codes(self.cfg.cap)?;
            self.restart.finish(b, h).await?;
            for (r, v) in [(FCC, fcc), (FLOAT_VOLTAGE, fv)] {
                if p.charger.byte(b, h, r).await.map_err(bus)? != v {
                    return Err(Error::Device(Fault::Readback(r)));
                }
            }
            if p.dcdc.byte(b, h, OTG).await.map_err(bus)? & 1 != 0 {
                return Err(Error::Invalid(Invalid::Conflict));
            }
            let status = self.status(b, h).await?;
            status.check()?;
            if let Some(zone) = self.zone
                && crate::regulation::Zone::decode(status.temperature)? != zone
            {
                return Err(Fault::Temperature(status.temperature).into());
            }
            if status.usb() && p.typec.byte(b, h, TYPE_C_MISC).await.map_err(bus)? & 0x80 != 0 {
                return Err(Error::Device(Fault::Water));
            }
        }
        checked(b, h, p.charger, CHG_ENABLE, 1, u8::from(on)).await
    }
    /// Temporary pause, independent of charge permission.
    pub async fn pause<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        paused: bool,
    ) -> Result<()> {
        let page = self.exclusive()?.charger;
        if !paused && page.byte(b, h, CHG_ENABLE).await.map_err(bus)? & 1 != 0 {
            self.enable(b, h, true).await?;
        }
        checked(b, h, page, CHG_PAUSE, 1, u8::from(paused)).await
    }
    /// Set current reductions without disabling the hardware hard limits.
    /// The caller selects the sensor input and programs pack thresholds.
    pub async fn compensation<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        hot_ma: u16,
        cold_ma: u16,
    ) -> Result<()> {
        let page = self.exclusive()?.charger;
        let cap = self
            .profile()
            .ok_or(Error::Invalid(Invalid::Profile))?
            .current_ma;
        let hot = wire::encode(hot_ma, 0, cap, 25)?;
        let cold = wire::encode(cold_ma, 0, cap, 25)?;
        if self.zone.is_some() {
            return Err(Invalid::Conflict.into());
        }
        crate::io::expect(b, h, page, CHG_ENABLE, 1, 0).await?;
        checked(b, h, page, JEITA_HOT, 255, hot).await?;
        checked(b, h, page, JEITA_COLD, 255, cold).await?;
        checked(
            b,
            h,
            page,
            JEITA_EN,
            3,
            u8::from(cold != 0) | u8::from(hot != 0) << 1,
        )
        .await
    }
    /// Select converter frequency according to negotiated input or OTG.
    pub async fn frequency<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        frequency: Frequency,
    ) -> Result<()> {
        checked(
            b,
            h,
            self.independent()?.dcdc,
            FSW_SEL,
            255,
            frequency.bits(),
        )
        .await
    }
    /// Enable the plugin watchdog and its bark interrupt. Keep servicing
    /// this across suspend, or return ownership to the power manager.
    pub async fn watchdog<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        watchdog: Watchdog,
    ) -> Result<()> {
        let page = self.exclusive()?.misc;
        checked(b, h, page, WD_TIMING, 255, watchdog.bits()?).await?;
        checked(b, h, page, WD_CFG, 0xc2, 0x42).await
    }
    /// Service the watchdog.
    pub async fn pet<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.active()?
            .misc
            .write(b, h, PET, &[1])
            .await
            .map_err(bus)
    }
    /// Disable active outputs. Preserve the input and system battery
    /// path. Coordinate watchdog ownership separately.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.unleased()?;
        self.qc.unowned()?;
        let p = self.cfg.pages;
        if !p.unique() {
            return Err(Error::Invalid(Invalid::Pages));
        }
        self.profile = None;
        self.zone = None;
        enter(h, &mut self.state, State::Configuring);
        let mut result = self.inhibit(b, h).await;
        for (page, register, mask) in [
            (p.charger, CHG_ENABLE, 1),
            (p.dcdc, OTG, 1),
            (p.typec, VCONN, 2),
        ] {
            let off = checked(b, h, page, register, mask, 0).await;
            result = crate::secondary::combine(result, off);
        }
        if self.saved_aicl.is_some() && result != Err(Error::Gone) {
            let suspend = checked(b, h, p.usb, crate::regs::CMD_IL, 1, 1).await;
            result = crate::secondary::combine(result, suspend);
            if result.is_ok() {
                result = self.restore_aicl(b, h).await;
            }
        }
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
}

impl Controller {
    pub(crate) fn begin_sweep(&mut self, h: &(impl Diag + ?Sized), options: u8) {
        self.saved_aicl = Some(options & 4);
        enter(h, &mut self.state, State::Configuring);
    }

    pub(crate) async fn restore_aicl<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let options = self.saved_aicl.ok_or(Invalid::State)?;
        checked(
            b,
            h,
            self.cfg.pages.usb,
            crate::regs::AICL_OPTIONS,
            4,
            options,
        )
        .await?;
        self.saved_aicl = None;
        Ok(())
    }

    pub(crate) fn end_sweep(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Running);
    }

    /// An input or secondary monitor failed. Enter recovery before the first
    /// transfer and attempt each cutoff even if another page is lost.
    pub(crate) async fn halt_input<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        dc: bool,
    ) -> Result<()> {
        use crate::{regs::CMD_IL, secondary::combine};
        self.profile = None;
        self.zone = None;
        self.qc.interrupt(h);
        enter(h, &mut self.state, State::Failed);
        let p = self.cfg.pages;
        let gate = self.inhibit(b, h).await;
        let charging = checked(b, h, p.charger, CHG_ENABLE, 1, 0).await;
        let input = checked(b, h, if dc { p.dc } else { p.usb }, CMD_IL, 1, 1).await;
        combine(combine(gate, charging), input)
    }
}
