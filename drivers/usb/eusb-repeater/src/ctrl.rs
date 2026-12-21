//! Power handoff, I²C transactions and tuning for a single-port repeater.
use crate::{Error, Fault, Invalid, Result, Tune, Wait, regs as r};
use core::time::Duration;
use hw::{Diag, Instant, Sleep, lifecycle::enter, time::ms, wait};
use i2c::{Addr, BusError, Client, ErrorKind, I2c};

/// Delay and retry limits.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Minimum time from VDD33 valid to a RAP or I²C request.
    pub ready: Duration,
    /// Pause after a transient adapter failure.
    pub spacing: Duration,
    /// Additional attempts per transaction.
    pub retries: u8,
}
impl Timeouts {
    /// eUSB2 Repeater 7.7 and Linux TUSB_I2C_RETRY_CNT.
    pub const LINUX: Self = Self {
        ready: ms(3),
        spacing: ms(1),
        retries: 2,
    };
}

/// Bus identification and port-specific analogue settings.
#[derive(Debug, Clone, Copy)]
pub struct Config<'a> {
    /// Seven-bit I²C slave address.
    pub addr: Addr,
    /// Ordered updates reapplied at each start.
    pub tunes: &'a [Tune],
    /// Timing parameters.
    pub timeouts: Timeouts,
}
impl<'a> Config<'a> {
    /// Construct with Linux timings.
    #[must_use]
    pub const fn new(addr: Addr, tunes: &'a [Tune]) -> Self {
        Self {
            addr,
            tunes,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Port state. System sleep separately inhibits I²C operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Supply state unknown.
    New,
    /// VDD33 valid, awaiting an explicit mode selection.
    Powered,
    /// Updating the mode or tuning. An interrupted update should be stopped.
    Configuring,
    /// Port is in Disabled mode.
    Disabled,
    /// Data path and analogue settings verified.
    Running,
    /// Supply removed.
    Off,
    /// Disabled mode could not be confirmed.
    Failed,
}
hw::staged! {
    State{
        New=>Attached, Powered=>Handoff, Configuring=>Configured, Disabled=>Stopped,
        Running=>Running, Off=>Reset, Failed=>Failed,
    }
}

/// Power and detector monitor registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Monitor {
    /// Device revision.
    pub revision: u8,
    /// Global control including REG_DISABLE_P1.
    pub global: u8,
    /// UART and mode selection.
    pub mode: u8,
    /// Port configuration.
    pub port: u8,
    /// Battery charging detector report.
    pub charging: u8,
}

/// One logical port. External VDD33 can remain enabled during bus suspend.
pub struct Controller<'a> {
    client: Client,
    cfg: Config<'a>,
    state: State,
    ready_at: Instant,
    suspended: bool,
    data: bool,
}
impl<'a> Controller<'a> {
    /// Validate the entire tuning sequence without any I²C traffic.
    pub fn new(cfg: Config<'a>) -> Result<Self> {
        if cfg.addr.is_ten_bit() || !cfg.addr.is_valid_strict() {
            return Err(Invalid::Address.into());
        }
        for t in cfg.tunes {
            if t.field().is_none() {
                return Err(Invalid::Tune(t.reg).into());
            }
        }
        Ok(Self {
            client: Client::new(cfg.addr),
            cfg,
            state: State::New,
            ready_at: Instant::ZERO,
            suspended: false,
            data: false,
        })
    }
    /// Last verified state, or an incomplete transition.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// System sleep has inhibited I²C requests.
    #[must_use]
    pub const fn suspended(&self) -> bool {
        self.suspended
    }
    /// Earliest allowed RAP or I²C request if powered.
    #[must_use]
    pub const fn ready_at(&self) -> Option<Instant> {
        match self.state {
            State::New | State::Off => None,
            _ => Some(self.ready_at),
        }
    }
    /// Await only the remainder of the readiness period. Use this before
    /// starting an external register access protocol (RAP) operation.
    /// linux: `ensure_eusb_repeater_ready`.
    pub async fn ready(&self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        if self.suspended {
            return Err(Invalid::State.into());
        }
        let at = self.ready_at().ok_or(Invalid::State)?;
        wait::delay(h, at.since(h.now())).await;
        Ok(())
    }

    // linux: eusb_repeater_i2c_read(), eusb_repeater_i2c_write(). Retry
    // whole messages. The adapter owns its own bounded transaction.
    async fn transfer<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        value: Option<u8>,
    ) -> Result<u8> {
        let mut remaining = self.cfg.timeouts.retries;
        loop {
            let result = match value {
                Some(v) => self.client.write_reg8(b, h, reg, v).await.map(|()| v),
                None => self.client.read_reg8(b, h, reg).await,
            };
            match result {
                Ok(byte) => return Ok(byte),
                Err(e) => match e.bus_kind() {
                    ErrorKind::Gone => return Err(Error::Gone),
                    ErrorKind::NoAck
                    | ErrorKind::DataNak
                    | ErrorKind::Busy
                    | ErrorKind::Timeout
                    | ErrorKind::Io
                    | ErrorKind::ArbitrationLost
                        if remaining > 0 =>
                    {
                        remaining -= 1;
                        wait::delay(h, self.cfg.timeouts.spacing).await;
                    }
                    k => return Err(Fault::Bus(k).into()),
                },
            }
        }
    }
    async fn update<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        mask: u8,
        bits: u8,
    ) -> Result<()> {
        let old = self.transfer(b, h, reg, None).await?;
        let wanted = (old & !mask) | (bits & mask);
        self.transfer(b, h, reg, Some(wanted)).await?;
        let got = self.transfer(b, h, reg, None).await?;
        if (wanted ^ got) & mask != 0 {
            return Err(Fault::Readback { reg, wanted, got }.into());
        }
        Ok(())
    }

    // linux: eusb_repeater_ctrl().
    async fn disabled<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        disable: bool,
    ) -> Result<()> {
        self.update(
            b,
            h,
            r::I2C_GLOBAL_CONFIG,
            r::REG_DISABLE_P1,
            if disable { r::REG_DISABLE_P1 } else { 0 },
        )
        .await
    }

    /// Notify a new power epoch. With no data cable, force Disabled mode
    /// as soon as requests are permitted. A live data request waits for
    /// [`Self::start`] to select the final PHY mode.
    /// linux: `eusb_repeater_update_usb_state`.
    pub async fn supply<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
        data: bool,
    ) -> Result<()> {
        self.data = on && data;
        if !on {
            enter(h, &mut self.state, State::Off);
            return Ok(());
        }
        self.ready_at = h.now() + self.cfg.timeouts.ready;
        enter(h, &mut self.state, State::Powered);
        if !self.suspended && !data {
            self.stop(b, h).await?;
        }
        Ok(())
    }

    async fn program<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.disabled(b, h, false).await?;
        self.transfer(b, h, r::UART_PORT1, None).await?;
        for t in self.cfg.tunes {
            let (mask, bits) = t.field().ok_or(Invalid::Tune(t.reg))?;
            self.update(b, h, t.reg, mask, bits).await?;
        }
        Ok(())
    }

    /// Select active mode and apply the ordered calibration program.
    /// On failure attempt to disable the partially tuned port.
    /// linux: `eusb_repeater_power_on`.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.ready(h).await?;
        enter(h, &mut self.state, State::Configuring);
        if let Err(e) = self.program(b, h).await {
            self.data = false;
            enter(h, &mut self.state, State::Failed);
            if !matches!(e, Error::Gone) {
                let cleanup = self.stop(b, h).await;
                // linux: eusb_repeater_power_off(). Preserve the original tuning error.
                hw::ignore(h, Wait::Disable, cleanup);
            }
            return Err(e);
        }
        self.data = true;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }

    /// Enter Disabled mode without disturbing the external supply.
    /// linux: `eusb_repeater_power_off`.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.data = false;
        if matches!(self.state, State::New | State::Off | State::Disabled) {
            return Ok(());
        }
        self.ready(h).await?;
        enter(h, &mut self.state, State::Configuring);
        let r = self.disabled(b, h, true).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Disabled
            } else {
                State::Failed
            },
        );
        r
    }

    /// Inhibit I²C operations. Supply changes still advance the power epoch.
    /// linux: `eusb_repeater_suspend`.
    pub fn suspend(&mut self) {
        self.suspended = true;
    }

    /// Reconcile the current data request when adapter access returns.
    /// linux: `eusb_repeater_resume`.
    pub async fn resume<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.suspended = false;
        if self.ready_at().is_none() {
            return Ok(());
        }
        if !self.data {
            return self.stop(b, h).await;
        }
        if self.state != State::Running {
            self.start(b, h).await?;
        }
        Ok(())
    }

    /// Read the stable identification, mode and detector registers.
    /// linux: `eusb_repeater_all_registers_show`.
    pub async fn monitor<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Monitor> {
        self.ready(h).await?;
        Ok(Monitor {
            revision: self.transfer(b, h, r::REV_ID, None).await?,
            global: self.transfer(b, h, r::I2C_GLOBAL_CONFIG, None).await?,
            mode: self.transfer(b, h, r::UART_PORT1, None).await?,
            port: self.transfer(b, h, r::CONFIG_PORT1, None).await?,
            charging: self.transfer(b, h, r::BC_STATUS_1, None).await?,
        })
    }
}
