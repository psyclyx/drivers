//! TCPCI, Maxim power controls, CC terminations and BC1.2.
use crate::{
    Alarm, Bc, DataPath, Error, Invalid, Mode, Orientation, Result, Sbu, Status, Unsupported, Vbus,
    Wait,
    error::bus,
    regs::{
        ALARMS, ALERT, ALERT_EXTENDED, ALERT_EXTENDED_MASK, ALERT_MASK, CC_STATUS, COMMAND,
        EXTENDED_STATUS, EXTENDED_STATUS_MASK, FAULT_STATUS, FAULT_STATUS_MASK, MASK, MSG_HDR_INFO,
        POWER_CTRL, POWER_STATUS, POWER_STATUS_MASK, ROLE_CTRL, RX_DETECT, SRC_HI_VOLT, TCPC_CTRL,
        VBUS_SINK_DISCONNECT_THRESH, VBUS_VOLTAGE, VBUS_VOLTAGE_ALARM_HI_CFG,
        VBUS_VOLTAGE_ALARM_LO_CFG, VENDOR_ALERT, VENDOR_ALERT_MASK, VENDOR_BC_CTRL1,
        VENDOR_BC_STATUS1, VENDOR_EXTBST_CTRL, VENDOR_ID, VENDOR_SBUSW_CTRL, VENDOR_USBSW_CTRL,
        VENDOR_VCON_CTRL,
    },
    wire,
};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::Paced,
};
use i2c::{Addr, Client, I2c};
use usb_pd::Roles;

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No hardware access.
    Attached,
    /// Probing and initializing.
    Starting,
    /// Measuring resistance with terminations open.
    Measuring,
    /// Manual CDP data contact pulse in progress.
    Pulsing,
    /// Port enabled.
    Running,
    /// Alerts masked and CC open.
    Stopped,
    /// Initialization or transmission lost.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Measuring => Configured,
        Pulsing => Configured,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// TCPCI time limits.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Wait for POWER_STATUS.UNINIT to clear.
    pub ready: Bound,
    /// Poll for a terminal alert.
    pub transmit: Bound,
    /// Initial CC and SBU sample time.
    pub first: core::time::Duration,
    /// Subsequent samples and comparator settling.
    pub settle: core::time::Duration,
}
impl Timeouts {
    /// linux: google_tcpci_shim_init, PD_T_TCPC_TX_TIMEOUT.
    pub const LINUX: Self = Self {
        ready: Bound::new(ms(2000), ms(10)),
        transmit: Bound::new(ms(100), us(500)),
        first: ms(10),
        settle: ms(5),
    };
}
/// Port configuration.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// TCPC target address.
    pub addr: Addr,
    /// Enabled Maxim alert bits, including BC1.2.
    pub vendor_mask: u16,
    /// Initialization and send deadlines.
    pub timeouts: Timeouts,
}
/// Read-only identity from the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// Vendor identifier.
    pub vendor: u16,
    /// Product identifier. The low byte selects the Maxim part.
    pub product: u16,
    /// Device revision.
    pub device: u16,
}
impl Detected {
    /// MAX77779 silicon.
    pub const fn max77779(self) -> bool {
        self.product as u8 == 0x79
    }
    /// MAX77779 or MAX77759 A1 and newer. linux: max77759_probe.
    pub const fn extended_power(self) -> bool {
        self.max77779() || self.device as u8 >= 2
    }
}
/// Owner of one port and its hidden PD buffers.
pub struct Controller {
    pub(crate) c: Client,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) pending: bool,
    pub(crate) mask: u16,
    detected: Option<Detected>,
    pub(crate) pulse: bool,
    pub(crate) protection: Option<crate::boost::Protection>,
    pub(crate) saved: Option<crate::connector::Saved>,
}
impl Controller {
    /// Create a detached controller.
    pub const fn new(cfg: Config) -> Self {
        Self {
            c: Client::new(cfg.addr),
            cfg,
            state: State::Attached,
            pending: false,
            mask: MASK,
            detected: None,
            saved: None,
            pulse: false,
            protection: None,
        }
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Identity from the most recent successful probe.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    /// True while a transmit completion is outstanding.
    pub const fn busy(&self) -> bool {
        self.pending
    }
    pub(crate) fn active(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    pub(crate) fn idle(&self) -> Result<()> {
        self.active()?;
        if self.busy() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        Ok(())
    }
    pub(crate) async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
    ) -> Result<u8> {
        self.c.read_reg8(b, h, r).await.map_err(bus)
    }
    pub(crate) async fn word<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
    ) -> Result<u16> {
        self.c.read_reg16_le(b, h, r).await.map_err(bus)
    }
    pub(crate) async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        v: u8,
    ) -> Result<()> {
        self.c.write_reg8(b, h, r, v).await.map_err(bus)
    }
    pub(crate) async fn write_word<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        v: u16,
    ) -> Result<()> {
        self.c.write_reg16_le(b, h, r, v).await.map_err(bus)
    }
    pub(crate) async fn update<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        mask: u8,
        v: u8,
    ) -> Result<()> {
        self.c.update_reg8(b, h, r, mask, v).await.map_err(bus)?;
        Ok(())
    }
    /// Restore masks and controls after a transmit or receive hard reset.
    /// linux: max77759_init_regs.
    pub(crate) async fn init<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        initial: bool,
    ) -> Result<()> {
        let high = if self.protection.is_some() {
            SRC_HI_VOLT
        } else {
            0
        };
        self.write(b, h, POWER_STATUS_MASK, 0x9f | high).await?;
        self.write(b, h, FAULT_STATUS_MASK, 0xff).await?;
        self.write(b, h, EXTENDED_STATUS_MASK, 1).await?;
        self.write(b, h, ALERT_EXTENDED_MASK, 1).await?;
        self.write_word(b, h, VENDOR_ALERT_MASK, self.cfg.vendor_mask)
            .await?;
        self.update(b, h, POWER_CTRL, if initial { 0x78 } else { 0x68 }, 8)
            .await?;
        self.update(b, h, VENDOR_VCON_CTRL, 7, 2).await?;
        self.write_word(b, h, ALERT_MASK, self.mask).await
    }
    async fn probe<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        let mut wait = Paced::start(h, Wait::Ready, self.cfg.timeouts.ready);
        loop {
            let power = self.read(b, h, POWER_STATUS).await?;
            if power & 0x40 == 0 {
                wait.ready(());
                break;
            }
            wait.not_yet(power).await?;
        }
        let mut raw = [0; 6];
        self.c
            .write_read(b, h, &[VENDOR_ID], &mut raw)
            .await
            .map_err(bus)?;
        if !matches!(raw[2], 0x59 | 0x79) {
            return Err(Error::Unsupported(Unsupported::Product(raw[2])));
        }
        let id = Detected {
            vendor: u16::from_le_bytes([raw[0], raw[1]]),
            product: u16::from_le_bytes([raw[2], raw[3]]),
            device: u16::from_le_bytes([raw[4], raw[5]]),
        };
        self.restore(b, h).await?;
        self.release_pulse(b, h).await?;
        self.write_word(b, h, ALERT_MASK, 0).await?;
        self.write(b, h, RX_DETECT, 0).await?;
        self.write_word(b, h, VENDOR_ALERT, u16::MAX).await?;
        self.write(b, h, ALERT_EXTENDED, 0xff).await?;
        self.write(b, h, FAULT_STATUS, 0xff).await?;
        self.write_word(b, h, ALERT, u16::MAX).await?;
        self.write(b, h, COMMAND, 0x33).await?;
        self.init(b, h, true).await?;
        self.monitor_boost(b, h, true).await?;
        Ok(id)
    }
    /// Wait for internal initialization, identify silicon, clear stale
    /// status and enable voltage detection. Retain firmware terminations
    /// until policy explicitly selects a role.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        enter(h, &mut self.state, State::Starting);
        self.pending = false;
        self.mask = MASK;
        self.detected = None;
        let result = self.probe(b, h).await;
        self.detected = result.ok();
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
    pub(crate) async fn vbus_mv<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        Ok((self.word(b, h, VBUS_VOLTAGE).await? & 0x3ff) * 25)
    }
    /// Snapshot both pins, local power, VSafe0V and VBUS ADC. Physical
    /// levels remain visible even on a [blocked source](crate::boost::State::blocked).
    pub async fn status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        self.active()?;
        let role = self.read(b, h, ROLE_CTRL).await?;
        let cc = self.read(b, h, CC_STATUS).await?;
        let power = self.read(b, h, POWER_STATUS).await?;
        let safe0v = self.read(b, h, EXTENDED_STATUS).await? & 1 != 0;
        let mv = self.vbus_mv(b, h).await?;
        Ok(Status {
            cc1: wire::cc(role, cc, Orientation::Cc1),
            cc2: wire::cc(role, cc, Orientation::Cc2),
            power,
            mv,
            safe0v,
            toggling: cc & 0x20 != 0,
        })
    }
    /// Program terminations. DRP search starts only after the complete
    /// role has been written. linux: google_tcpci_shim_start_toggling.
    pub async fn role<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> Result<()> {
        self.idle()?;
        if self.read(b, h, POWER_CTRL).await? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Vconn));
        }
        self.write(b, h, ROLE_CTRL, mode.bits()).await?;
        if matches!(mode, Mode::Dual { .. }) {
            self.write(b, h, COMMAND, 0x99).await?;
        }
        Ok(())
    }
    /// Select the attached CC contact. Reject orientation changes
    /// until VCONN is off.
    pub async fn orient<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        line: Orientation,
    ) -> Result<()> {
        self.idle()?;
        if self.read(b, h, POWER_CTRL).await? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Vconn));
        }
        let role = self.read(b, h, ROLE_CTRL).await?;
        let status = self.read(b, h, CC_STATUS).await?;
        let adjusted = wire::oriented(role, status, line)?;
        self.write(b, h, ROLE_CTRL, adjusted).await?;
        self.update(b, h, TCPC_CTRL, 1, u8::from(line == Orientation::Cc2))
            .await
    }
    /// Switch VCONN on the inactive open pin only after orientation.
    pub async fn vconn<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        self.active()?;
        if on {
            let role = self.read(b, h, ROLE_CTRL).await?;
            let cc2 = self.read(b, h, TCPC_CTRL).await? & 1 != 0;
            if !matches!((role & 0x4f, cc2), (13 | 14, false) | (7 | 11, true)) {
                return Err(Error::Invalid(Invalid::Orientation));
            }
        }
        self.update(b, h, POWER_CTRL, 1, u8::from(on)).await
    }
    /// Standard TCPCI switches only. Control any external regulator and
    /// verify path limits separately. linux: google_tcpci_shim_set_vbus.
    pub async fn vbus<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        path: Vbus,
    ) -> Result<()> {
        self.active()?;
        if path == Vbus::Source {
            self.can_source()?;
            if self.read(b, h, POWER_CTRL).await? & 4 != 0 {
                return Err(Error::Invalid(Invalid::Sourcing));
            }
        }
        if path != Vbus::Source {
            self.write(b, h, COMMAND, 0x66).await?;
        }
        if path != Vbus::Sink {
            self.write(b, h, COMMAND, 0x44).await?;
        }
        match path {
            Vbus::Sink => self.write(b, h, COMMAND, 0x55).await,
            Vbus::Source => self.write(b, h, COMMAND, 0x77).await,
            Vbus::Off => Ok(()),
        }
    }
    /// Set external boost control when wired to the Maxim switch.
    pub async fn boost<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        self.active()?;
        if on {
            self.can_source()?;
            if self.read(b, h, POWER_CTRL).await? & 4 != 0
                || self.protection.is_some()
                    && self.read(b, h, POWER_STATUS).await? & (SRC_HI_VOLT | 1) != 0
            {
                return Err(Error::Invalid(Invalid::Sourcing));
            }
        }
        self.update(b, h, VENDOR_EXTBST_CTRL, 1, u8::from(on))
            .await?;
        if self.protection.is_some() {
            self.check_boost(b, h, on).await?;
            if !on {
                self.boost_off();
            }
        }
        Ok(())
    }
    /// Set the sink disconnect point in millivolts and enable or disable
    /// automatic discharge. Use [`wire::disconnect`] for negotiated limits.
    pub async fn discharge<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        threshold_mv: u16,
        auto: bool,
    ) -> Result<()> {
        self.active()?;
        let raw = wire::threshold(threshold_mv)?;
        self.check_extended(auto)?;
        self.write_word(b, h, VBUS_SINK_DISCONNECT_THRESH, raw)
            .await?;
        self.update(b, h, POWER_CTRL, 16, u8::from(auto) << 4).await
    }
    /// Activate force discharge only after disabling all source paths.
    pub async fn force_discharge<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        self.active()?;
        if on
            && (self.read(b, h, POWER_STATUS).await? & 0x10 != 0
                || self.read(b, h, VENDOR_EXTBST_CTRL).await? & 1 != 0)
        {
            return Err(Error::Invalid(Invalid::Sourcing));
        }
        self.update(b, h, POWER_CTRL, 4, u8::from(on) << 2).await
    }
    pub(crate) fn check_extended(&self, on: bool) -> Result<()> {
        if on && !self.detected.is_some_and(Detected::extended_power) {
            return Err(Error::Unsupported(Unsupported::Power));
        }
        Ok(())
    }
    /// Enable a prepared fast role swap path or disable it.
    pub async fn fast_swap<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        self.active()?;
        self.check_extended(on)?;
        if on {
            self.can_source()?;
        }
        self.update(b, h, POWER_CTRL, 0x80, u8::from(on) << 7).await
    }
    /// Arm one VBUS alarm. Mask old crossings while updating thresholds.
    pub async fn alarm<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        alarm: Option<Alarm>,
    ) -> Result<()> {
        self.active()?;
        let (lo, hi, bit) = match alarm {
            Some(Alarm::High(v)) => (0, wire::threshold(v)?, 0x80),
            Some(Alarm::Low(v)) => (wire::threshold(v)?, 0x3ff, 0x100),
            None => (0, 0x3ff, 0),
        };
        let disabled = self.mask & !ALARMS;
        self.write_word(b, h, ALERT_MASK, disabled).await?;
        self.write_word(b, h, VBUS_VOLTAGE_ALARM_HI_CFG, hi).await?;
        self.write_word(b, h, VBUS_VOLTAGE_ALARM_LO_CFG, lo).await?;
        self.write_word(b, h, ALERT, ALARMS).await?;
        self.write_word(b, h, ALERT_MASK, disabled | bit).await?;
        self.mask = disabled | bit;
        Ok(())
    }
    /// Enable the data switches or charger detection, never both.
    /// linux: bc12_enable and max77759_set_partner_usb_comm_capable.
    pub async fn data_path<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        path: DataPath,
    ) -> Result<()> {
        self.active()?;
        if path != DataPath::Usb {
            self.write(b, h, VENDOR_USBSW_CTRL, 0).await?;
        }
        self.update(b, h, VENDOR_BC_CTRL1, 1, u8::from(path == DataPath::Detect))
            .await?;
        if path == DataPath::Usb {
            self.write(b, h, VENDOR_USBSW_CTRL, 9).await?;
        }
        Ok(())
    }
    /// Retrigger contact detection on an enabled detector.
    pub async fn retry_bc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.active()?;
        let old = self.read(b, h, VENDOR_BC_CTRL1).await?;
        if old & 1 == 0 {
            return Err(Error::Invalid(Invalid::Detection));
        }
        self.write(b, h, VENDOR_BC_CTRL1, old | 2).await
    }
    /// Current charger detection status.
    pub async fn bc<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Bc> {
        self.active()?;
        Ok(Bc(self.word(b, h, VENDOR_BC_STATUS1).await?))
    }
    /// Route the sidebands. MAX77779 has a crossbar, MAX77759
    /// connects the fixed path. linux: max77759_usb_set_orientation.
    pub async fn sbu<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        path: Sbu,
    ) -> Result<()> {
        self.active()?;
        let crossbar = self.detected.is_some_and(Detected::max77779);
        self.write(b, h, VENDOR_SBUSW_CTRL, path.bits(crossbar))
            .await
    }
    /// Automatic GoodCRC and receive mask. Bit 5 accepts hard resets.
    /// Use [`usb_pd::Sop::bit`] for the other bits. Zero stops reception.
    pub async fn configure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        roles: Roles,
        detect: u8,
    ) -> Result<()> {
        self.idle()?;
        if detect & !0x3f != 0 {
            return Err(Error::Invalid(Invalid::Detection));
        }
        self.write(b, h, MSG_HDR_INFO, wire::header(roles)).await?;
        self.write(b, h, RX_DETECT, detect).await
    }
    /// Enter or leave TCPCI BIST test data mode.
    pub async fn bist<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        self.idle()?;
        self.update(b, h, TCPC_CTRL, 2, u8::from(on) << 1).await
    }
    /// Disable the port after removing externally supplied VBUS and
    /// isolating the external mux.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.pending = false;
        let result = async {
            self.restore(b, h).await?;
            self.release_pulse(b, h).await?;
            self.write_word(b, h, ALERT_MASK, 0).await?;
            self.write(b, h, RX_DETECT, 0).await?;
            self.update(b, h, TCPC_CTRL, 2, 0).await?;
            self.update(b, h, POWER_CTRL, 0x85, 0).await?;
            self.write(b, h, COMMAND, 0x66).await?;
            self.write(b, h, COMMAND, 0x44).await?;
            self.update(b, h, VENDOR_BC_CTRL1, 1, 0).await?;
            self.write(b, h, VENDOR_USBSW_CTRL, 0).await?;
            self.write(b, h, VENDOR_SBUSW_CTRL, 0).await?;
            self.write(b, h, VENDOR_EXTBST_CTRL, 0).await?;
            if self.protection.is_some() {
                self.check_boost(b, h, false).await?;
                self.boost_off();
            }
            self.write(b, h, ROLE_CTRL, Mode::Open.bits()).await
        }
        .await;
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

/// The only GPIO exported by this controller drives the external booster.
impl<B: I2c + ?Sized> gpio::Output<B> for Controller {
    type Pin = ();
    type Error = Error;
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        (): (),
        high: bool,
    ) -> Result<()> {
        self.boost(b, h, high).await
    }
}
