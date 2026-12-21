//! RA9530 power paths, event handling and command-port serialization.
use crate::error::bus;
use crate::{
    Capabilities, Capacitors, Detected, Error, Events, Fault, Invalid, Mode, Reason, Result,
    Sample, Unsupported, Wait,
    regs::{
        CHIP, CHIP_ID, CHIP_REVISION, CMD_TXMODE_EXIT, CMFET, COM, COM_CLEAR_INT, COM_RENEGOTIATE,
        COM_SEND_EOP, EPP_CAL_STATE, EPP_CUR_NEGOTIATED_POWER, EPP_Q_FACTOR, EPP_RENEGOTIATION,
        EPP_REQ_MAXIMUM_POWER, EPP_REQ_NEGOTIATED_POWER, EPP_RF, EPP_TX_CAPABILITY_FLAGS,
        EPP_TX_GUARANTEED_POWER, EPP_TX_MFG_CODE, EPP_TX_POTENTIAL_POWER, EPT, FB_MIN_FREQ, FOD,
        HB_MIN_FREQ, HB_PING_FREQ, I_API_HYS, ILIM, INT, INT_CLEAR, INT_ENABLE, OP_DUTY,
        OTP_FW_MAJOR_REV, OTP_FW_MINOR_REV, OVSET, PLIM, PROP_CURR_PWR, PROP_MODE_EN_CMD,
        PROP_MODE_ERR_STS, PROP_MODE_PWR_STEP, PROP_MODE_STAT, PROP_REQ_PWR, PROP_REQ_PWR_CMD,
        PROP_TX_ID, PROP_TX_POTEN_PWR, PROTECTION, RX_CUR_PWR, RX_INTERRUPTS, SRAM_FW_MAJOR_REV,
        SRAM_FW_MINOR_REV, STATUS, SYSTEM_MODE, TX_CMD, TX_CONFLICT, TX_CUR_PWR, TX_FB_HB,
        TX_FOD_THRSH, TX_I_API_LIM, TX_INTERRUPTS, TX_PING_OCP, TX_PINGFREQ, TXOCP, VOUT_ON,
        VOUT_SET, VRECT, WPC_SPEC_REV,
    },
    wire,
};
use core::time::Duration;
use hw::{
    Bound,
    lifecycle::enter,
    time::ms,
    wait::{Paced, delay},
};
use hw::{Diag, Sleep};
use i2c::I2c;
use i2c::{Addr, Client};
/// Hardware waits and settling delays.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Command port.
    pub command: Bound,
    /// TX mode transitions.
    pub mode: Bound,
    /// EPP renegotiation.
    pub renegotiate: Bound,
    /// Proprietary mode event or power response.
    pub proprietary: Bound,
    /// Bidirectional channel send.
    pub channel: Bound,
    /// Channel reset.
    pub reset: Bound,
    /// FOD write retry delay.
    pub fod: Duration,
    /// Delay before reading available proprietary power.
    pub prop_settle: Duration,
    /// Interval between end-of-power packets.
    pub ept: Duration,
}

impl Timeouts {
    /// linux: p9221_chip.c command, mode, EPP and proprietary wait loops.
    pub const LINUX: Self = Self {
        command: Bound::new(ms(125), ms(25)),
        mode: Bound::new(ms(1000), ms(50)),
        renegotiate: Bound::new(ms(250), ms(50)),
        proprietary: Bound::new(ms(3000), ms(50)),
        channel: Bound::new(ms(20_000), ms(25)),
        reset: Bound::new(ms(500), ms(25)),
        fod: ms(100),
        prop_settle: ms(2000),
        ept: ms(500),
    };
}
/// Maximum attempts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Retries {
    /// Write and verify foreign object detection coefficients.
    pub fod: u8,
    /// Repetition count for EPT other than a BPP fallback.
    pub ept: u8,
}

impl Retries {
    /// linux: p9221_write_fod and p9412_send_3eop.
    pub const LINUX: Self = Self { fod: 3, ept: 3 };
}
/// Client address and platform limits.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Selected I²C target.
    pub addr: Addr,
    /// Maximum allowed receiver voltage in millivolts.
    pub max_output_mv: u16,
    /// Receiver current ceiling in milliamps.
    pub max_input_ma: u16,
    /// Negotiated receiver power ceiling in milliwatts.
    pub max_power_mw: u32,
    /// Timing parameters.
    pub timeouts: Timeouts,
    /// Attempt limits.
    pub retries: Retries,
}

/// Receiver settings for the selected profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Receiver<'a> {
    /// Required system mode.
    pub profile: Mode,
    /// Requested output voltage in millivolts.
    pub output_mv: u16,
    /// Current limit in milliamps.
    pub current_ma: u16,
    /// Communication capacitors.
    pub capacitors: Capacitors,
    /// Optional Q factor.
    pub q: Option<u8>,
    /// Optional frequency calibration byte.
    pub resonance: Option<u8>,
    /// One to sixteen coil-specific foreign-object coefficients.
    pub fod: &'a [u8],
}

/// WattShare transmit settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transmitter {
    /// PLIM in milliamps.
    pub initial_ma: u16,
    /// API limit in milliamps.
    pub current_ma: u16,
    /// Overcurrent trip in milliamps.
    pub ocp_ma: u16,
    /// FOD threshold in milliwatts.
    pub foreign_object_mw: u16,
    /// Full-bridge minimum frequency in kHz.
    pub full_min_khz: u16,
    /// Half-bridge minimum frequency in kHz.
    pub half_min_khz: u16,
    /// Half-bridge ping frequency in kHz.
    pub ping_khz: u16,
}

impl Transmitter {
    fn validate(self) -> Result<[u16; 3]> {
        let invalid = Error::Invalid(Invalid::Limits);
        if self.initial_ma == 0
            || self.initial_ma > self.current_ma
            || self.current_ma > 1350
            || self.current_ma >= self.ocp_ma
            || self.ocp_ma > 1400
            || self.foreign_object_mw == 0
            || self.ping_khz < self.half_min_khz
        {
            return Err(invalid);
        }
        Ok([
            wire::period(self.full_min_khz).ok_or(invalid)?,
            wire::period(self.half_min_khz).ok_or(invalid)?,
            wire::period(self.ping_khz).ok_or(invalid)?,
        ])
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Address selected.
    Attached,
    /// Reading identity.
    Probing,
    /// Receiver monitoring and packet interface available.
    Ready,
    /// Applying settings, restart after cancellation.
    Changing,
    /// Receiver parameters committed.
    Receiving,
    /// Reverse transmitter started.
    Transmitting,
    /// Interrupts masked and transmitter off.
    Stopped,
    /// Reestablish power before restart.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Probing => Handoff,
        Ready => Configured,
        Changing => Handoff,
        Receiving => Running,
        Transmitting => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Owner of one power converter and its single command port.
pub struct Controller {
    pub(crate) cfg: Config,
    c: Client,
    pub(crate) state: State,
    detected: Option<Detected>,
    pub(crate) profile: Option<Mode>,
    tx: bool,
}
impl Controller {
    /// Validate platform ceilings and retry counts before touching hardware.
    pub fn new(cfg: Config) -> Result<Self> {
        if !(3520..=20_000).contains(&cfg.max_output_mv)
            || !(1..=2600).contains(&cfg.max_input_ma)
            || cfg.max_power_mw == 0
            || cfg.max_power_mw > 50_000
        {
            return Err(Error::Invalid(Invalid::Limits));
        }
        if cfg.retries.fod == 0 || cfg.retries.ept == 0 {
            return Err(Error::Invalid(Invalid::Retries));
        }
        Ok(Self {
            cfg,
            c: Client::new(cfg.addr),
            state: State::Attached,
            detected: None,
            profile: None,
            tx: false,
        })
    }
    /// Lifecycle stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Identified firmware and revision.
    pub const fn detected(&self) -> Option<Detected> {
        self.detected
    }
    pub(crate) fn active(&self) -> Result<()> {
        if matches!(
            self.state,
            State::Ready | State::Receiving | State::Transmitting
        ) {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    pub(crate) fn rx(&self) -> Result<()> {
        self.active()?;
        if self.tx {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(())
    }
    pub(crate) fn finish<T, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        result: Result<T>,
        success: State,
    ) -> Result<T> {
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                success
            } else {
                State::Failed
            },
        );
        result
    }
    pub(crate) async fn bytes<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u16,
        out: &mut [u8],
    ) -> Result<()> {
        self.c
            .write_read(b, h, &reg.to_be_bytes(), out)
            .await
            .map_err(bus)
    }
    pub(crate) async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u16,
        input: &[u8],
    ) -> Result<()> {
        let mut data = [0; 34];
        if input.is_empty() || input.len() > data.len() - 2 {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        data[..2].copy_from_slice(&reg.to_be_bytes());
        data[2..input.len() + 2].copy_from_slice(input);
        self.c
            .send(b, h, &data[..input.len() + 2])
            .await
            .map_err(bus)
    }
    pub(crate) async fn byte<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u16,
    ) -> Result<u8> {
        let mut data = [0];
        self.bytes(b, h, reg, &mut data).await?;
        Ok(data[0])
    }
    pub(crate) async fn word<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u16,
    ) -> Result<u16> {
        let mut data = [0; 2];
        self.bytes(b, h, reg, &mut data).await?;
        Ok(u16::from_le_bytes(data))
    }
    pub(crate) async fn set<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u16,
        val: u16,
    ) -> Result<()> {
        self.write(b, h, reg, &val.to_le_bytes()).await
    }
    async fn set_checked<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u16,
        val: u16,
    ) -> Result<()> {
        self.set(b, h, reg, val).await?;
        if self.word(b, h, reg).await? != val {
            return Err(Error::Device(Fault::Readback(reg)));
        }
        Ok(())
    }
    async fn idle<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut poll = Paced::start(h, Wait::Command, self.cfg.timeouts.command);
        loop {
            let cmd = self.word(b, h, COM).await?;
            if cmd == 0 {
                return poll.ready(Ok(()));
            }
            poll.not_yet(cmd).await?;
        }
    }
    pub(crate) async fn command<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        cmd: u16,
    ) -> Result<()> {
        self.idle(b, h).await?;
        self.set(b, h, COM, cmd).await?;
        self.idle(b, h).await
    }
    pub(crate) async fn clear<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        bits: u16,
    ) -> Result<()> {
        if bits == 0 {
            return Ok(());
        }
        self.idle(b, h).await?;
        self.set(b, h, INT_CLEAR, bits).await?;
        self.set(b, h, COM, COM_CLEAR_INT).await?;
        self.idle(b, h).await
    }
    pub(crate) async fn read_mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Mode> {
        Mode::decode(self.byte(b, h, SYSTEM_MODE).await?)
    }
    /// Current hardware mode. May change independently of the host.
    pub async fn mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Mode> {
        self.active()?;
        self.read_mode(b, h).await
    }
    /// Identify the receiver and arm receive interrupts. Leave any
    /// transmitter inherited from firmware alone until explicitly stopped.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        if self.tx
            || !matches!(
                self.state,
                State::Attached | State::Stopped | State::Failed | State::Probing
            )
        {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Probing);
        self.detected = None;
        self.profile = None;
        let r = async {
            let id = self.word(b, h, CHIP_ID).await?;
            if id != CHIP {
                return Err(Error::Unsupported(Unsupported::Id(id)));
            }
            let info = Detected {
                revision: self.byte(b, h, CHIP_REVISION).await?,
                otp: (
                    self.word(b, h, OTP_FW_MAJOR_REV).await?,
                    self.word(b, h, OTP_FW_MINOR_REV).await?,
                ),
                sram: (
                    self.word(b, h, SRAM_FW_MAJOR_REV).await?,
                    self.word(b, h, SRAM_FW_MINOR_REV).await?,
                ),
            };
            self.detected = Some(info);
            let mode = self.read_mode(b, h).await?;
            if matches!(mode, Mode::Transmit | Mode::ForeignObject) {
                self.tx = true;
                return Err(Error::Device(Fault::Mode(if mode == Mode::Transmit {
                    8
                } else {
                    9
                })));
            }
            enter(h, &mut self.state, State::Changing);
            self.clear(b, h, u16::MAX).await?;
            self.set_checked(b, h, INT_ENABLE, RX_INTERRUPTS).await?;
            Ok(info)
        }
        .await;
        self.finish(h, r, State::Ready)
    }
    /// Inspect level-latched interrupts without acknowledging them.
    pub async fn pending<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Events> {
        self.active()?;
        Ok(Events {
            bits: self.word(b, h, INT).await?,
            transmitting: self.tx,
        })
    }
    /// Acknowledge handled events, preserving any other latched bits.
    pub async fn ack<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        events: Events,
    ) -> Result<()> {
        self.active()?;
        if self.tx != events.transmitting {
            return Err(Error::Invalid(Invalid::State));
        }
        self.clear(b, h, events.bits).await
    }
    /// Read live telemetry. Temperature and power are firmware measurements.
    pub async fn sample<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        self.active()?;
        let mode = self.read_mode(b, h).await?;
        let status = self.word(b, h, STATUS).await?;
        let mut raw = [0; 10];
        self.bytes(b, h, VRECT, &mut raw).await?;
        let value = |i: usize| u16::from_le_bytes([raw[i], raw[i + 1]]);
        Ok(Sample {
            mode,
            status,
            rectified_mv: value(0),
            output_mv: value(2),
            output_ma: value(4),
            die_c: i16::from_le_bytes([raw[6], raw[7]]),
            frequency_khz: value(8),
            ping_khz: self.word(b, h, TX_PINGFREQ).await?,
            duty_percent: (u16::from(self.byte(b, h, OP_DUTY).await?) * 50 / 255) as u8,
            bridge: self.byte(b, h, TX_FB_HB).await?,
            transmitted_mw: self.word(b, h, TX_CUR_PWR).await?,
            received_mw: self.word(b, h, RX_CUR_PWR).await?,
        })
    }
    pub(crate) async fn tx_id<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u32> {
        let mut id = [0; 4];
        self.bytes(b, h, PROP_TX_ID, &mut id).await?;
        Ok(u32::from_le_bytes(id))
    }

    /// Transmitter identity and extended protocol information.
    pub async fn capabilities<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Capabilities> {
        self.rx()?;
        let id = self.tx_id(b, h).await?;
        let negotiated = if self.read_mode(b, h).await? == Mode::Proprietary {
            PROP_CURR_PWR
        } else {
            EPP_CUR_NEGOTIATED_POWER
        };
        Ok(Capabilities {
            manufacturer: self.word(b, h, EPP_TX_MFG_CODE).await?,
            id,
            revision: self.byte(b, h, WPC_SPEC_REV).await?,
            flags: self.byte(b, h, EPP_TX_CAPABILITY_FLAGS).await?,
            guaranteed_mw: wire::power_mw(self.byte(b, h, EPP_TX_GUARANTEED_POWER).await?),
            potential_mw: wire::power_mw(
                self.byte(
                    b,
                    h,
                    if negotiated == PROP_CURR_PWR {
                        PROP_TX_POTEN_PWR
                    } else {
                        EPP_TX_POTENTIAL_POWER
                    },
                )
                .await?,
            ),
            negotiated_mw: wire::power_mw(self.byte(b, h, negotiated).await?),
        })
    }
    async fn check_mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        expected: Mode,
    ) -> Result<()> {
        let raw = self.byte(b, h, SYSTEM_MODE).await?;
        if Mode::decode(raw)? != expected {
            return Err(Error::Device(Fault::Mode(raw)));
        }
        let faults = self.word(b, h, INT).await? & PROTECTION;
        if faults != 0 {
            return Err(Error::Device(Fault::Protection(faults)));
        }
        Ok(())
    }
    pub(crate) async fn check_rx<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        profile: Mode,
    ) -> Result<()> {
        self.check_mode(b, h, profile).await?;
        let id = self.detected.ok_or(Error::Invalid(Invalid::State))?;
        let status = self.word(b, h, STATUS).await?;
        if status & PROTECTION != 0 {
            return Err(Fault::Protection(status & PROTECTION).into());
        }
        if !id.calibrated(profile, status, self.byte(b, h, EPP_CAL_STATE).await?) {
            return Err(Error::Device(Fault::Calibration));
        }
        Ok(())
    }
    // linux: ra9530_prop_mode_enable and p9221_notifier_check_neg_power.
    async fn verify_power<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mode: Mode,
        mv: u16,
        ma: u16,
    ) -> Result<()> {
        let reg = match mode {
            Mode::Extended => EPP_CUR_NEGOTIATED_POWER,
            Mode::Proprietary => PROP_CURR_PWR,
            Mode::Basic => return Ok(()),
            _ => return Err(Invalid::State.into()),
        };
        let grant = self.byte(b, h, reg).await?;
        if u32::from(mv) * u32::from(ma) > wire::power_mw(grant) * 1000 {
            return Err(Fault::Negotiation(grant).into());
        }
        Ok(())
    }
    /// Switch the RA9530 communication capacitors and check readback.
    /// linux: p9xxx_chip_set_cmfet_reg.
    pub async fn capacitors<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cap: Capacitors,
    ) -> Result<()> {
        self.rx()?;
        let success = self.state;
        enter(h, &mut self.state, State::Changing);
        let r = self.cmfet(b, h, cap).await;
        self.finish(h, r, success)
    }
    async fn cmfet<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        cap: Capacitors,
    ) -> Result<()> {
        self.write(b, h, CMFET, &[cap as u8]).await?;
        if self.byte(b, h, CMFET).await? & 0xf0 != cap as u8 {
            return Err(Fault::Readback(CMFET).into());
        }
        Ok(())
    }
    fn limits(&self, profile: Mode, mv: u16, ma: u16) -> Result<u8> {
        let invalid = Error::Invalid(Invalid::Limits);
        let (code, threshold) = profile.protection().ok_or(invalid)?;
        if !(3520..=self.cfg.max_output_mv).contains(&mv)
            || mv >= threshold
            || !mv.is_multiple_of(10)
            || ma == 0
            || ma > self.cfg.max_input_ma
            || u32::from(mv) * u32::from(ma) > self.cfg.max_power_mw * 1000
        {
            return Err(invalid);
        }
        Ok(code)
    }
    pub(crate) async fn program_fod<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        table: &[u8],
    ) -> Result<()> {
        let mut readback = [0; 16];
        for attempt in 0..self.cfg.retries.fod {
            if attempt != 0 {
                delay(h, self.cfg.timeouts.fod).await;
            }
            self.write(b, h, FOD, table).await?;
            self.bytes(b, h, FOD, &mut readback[..table.len()]).await?;
            if &readback[..table.len()] == table {
                return Ok(());
            }
        }
        Err(Error::Device(Fault::Fod))
    }
    /// Apply calibration data and protection before setting receiver output.
    /// Keep downstream loads isolated throughout this transition.
    pub async fn receive<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cfg: Receiver<'_>,
    ) -> Result<()> {
        self.rx()?;
        let ovp = self.limits(cfg.profile, cfg.output_mv, cfg.current_ma)?;
        if cfg.fod.is_empty() || cfg.fod.len() > 16 {
            return Err(Error::Invalid(Invalid::Fod));
        }
        self.check_rx(b, h, cfg.profile).await?;
        self.verify_power(b, h, cfg.profile, cfg.output_mv, cfg.current_ma)
            .await?;
        enter(h, &mut self.state, State::Changing);
        let r = async {
            self.write(b, h, OVSET, &[ovp]).await?;
            if self.byte(b, h, OVSET).await? & 7 != ovp {
                return Err(Error::Device(Fault::Readback(OVSET)));
            }
            if let Some(q) = cfg.q {
                self.write(b, h, EPP_Q_FACTOR, &[q]).await?;
            }
            if let Some(rf) = cfg.resonance {
                self.write(b, h, EPP_RF, &[rf]).await?;
            }
            self.program_fod(b, h, cfg.fod).await?;
            self.cmfet(b, h, cfg.capacitors).await?;
            self.set_checked(b, h, ILIM, cfg.current_ma).await?;
            self.set_checked(b, h, VOUT_SET, cfg.output_mv / 10).await?;
            self.check_mode(b, h, cfg.profile).await?;
            self.profile = Some(cfg.profile);
            Ok(())
        }
        .await;
        self.finish(h, r, State::Receiving)
    }
    /// Read the programmed voltage in millivolts and current in milliamps.
    pub async fn settings<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<(u16, u16)> {
        self.rx()?;
        let mv = self
            .word(b, h, VOUT_SET)
            .await?
            .checked_mul(10)
            .ok_or(Error::Device(Fault::Readback(VOUT_SET)))?;
        Ok((mv, self.word(b, h, ILIM).await?))
    }
    /// Adjust direct-charge output under the current profile. When increasing
    /// voltage lower the current limit first. Reverse the order on a decrease.
    pub async fn output<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mv: u16,
        ma: u16,
    ) -> Result<()> {
        if self.state != State::Receiving {
            return Err(Error::Invalid(Invalid::State));
        }
        let profile = self.profile.ok_or(Error::Invalid(Invalid::State))?;
        self.limits(profile, mv, ma)?;
        self.check_rx(b, h, profile).await?;
        self.verify_power(b, h, profile, mv, ma).await?;
        let (old, _) = self.settings(b, h).await?;
        enter(h, &mut self.state, State::Changing);
        let r = async {
            if old < mv {
                self.set_checked(b, h, ILIM, ma).await?;
            }
            self.set_checked(b, h, VOUT_SET, mv / 10).await?;
            if old >= mv {
                self.set_checked(b, h, ILIM, ma).await?;
            }
            self.check_mode(b, h, profile).await
        }
        .await;
        self.finish(h, r, State::Receiving)
    }
    /// Request more EPP power up to the transmitter guarantee. Returns the
    /// negotiated value. The caller sets the EPP operating voltage first.
    pub async fn negotiate<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mw: u32,
    ) -> Result<u32> {
        if self.state != State::Receiving || self.profile != Some(Mode::Extended) {
            return Err(Error::Invalid(Invalid::State));
        }
        let desired = self.power(mw)?;
        self.check_rx(b, h, Mode::Extended).await?;
        let goal = desired.min(self.byte(b, h, EPP_TX_GUARANTEED_POWER).await?);
        let now = self.byte(b, h, EPP_CUR_NEGOTIATED_POWER).await?;
        if goal == 0 {
            return Err(Error::Device(Fault::Negotiation(0)));
        }
        if now >= goal {
            return Ok(wire::power_mw(now));
        }
        enter(h, &mut self.state, State::Changing);
        let r = async {
            self.write(b, h, EPP_REQ_NEGOTIATED_POWER, &[goal]).await?;
            self.write(b, h, EPP_REQ_MAXIMUM_POWER, &[goal]).await?;
            self.command(b, h, COM_RENEGOTIATE).await?;
            let mut poll = Paced::start(h, Wait::Extended, self.cfg.timeouts.renegotiate);
            loop {
                let value = self.byte(b, h, EPP_RENEGOTIATION).await?;
                if value & 4 != 0 {
                    return Err(Error::Device(Fault::Negotiation(value)));
                }
                if value & 2 != 0 {
                    let actual = self.byte(b, h, EPP_CUR_NEGOTIATED_POWER).await?;
                    if actual < goal {
                        return Err(Error::Device(Fault::Negotiation(value)));
                    }
                    self.check_mode(b, h, Mode::Extended).await?;
                    return poll.ready(Ok(wire::power_mw(actual)));
                }
                poll.not_yet(value).await?;
            }
        }
        .await;
        self.finish(h, r, State::Receiving)
    }
    fn power(&self, mw: u32) -> Result<u8> {
        if mw > self.cfg.max_power_mw {
            return Err(Error::Invalid(Invalid::Limits));
        }
        wire::power_code(mw).ok_or(Error::Invalid(Invalid::Limits))
    }
    async fn prop_event<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        target: Option<u8>,
    ) -> Result<()> {
        let mut poll = Paced::start(
            h,
            if target.is_some() {
                Wait::Power
            } else {
                Wait::Proprietary
            },
            self.cfg.timeouts.proprietary,
        );
        loop {
            let flags = self.word(b, h, INT).await?;
            if flags & PROTECTION != 0 {
                return Err(Error::Device(Fault::Protection(flags & PROTECTION)));
            }
            let mode = self.read_mode(b, h).await?;
            if !mode.receiving() {
                return Err(Error::Device(Fault::Lost));
            }
            if flags & PROP_MODE_STAT != 0 && mode == Mode::Proprietary {
                if let Some(goal) = target {
                    let err = self.byte(b, h, PROP_MODE_ERR_STS).await?;
                    if err != 0 {
                        return Err(Error::Device(Fault::Negotiation(err)));
                    }
                    if self.byte(b, h, PROP_CURR_PWR).await? != goal {
                        poll.not_yet(flags).await?;
                        continue;
                    }
                }
                self.clear(b, h, PROP_MODE_STAT).await?;
                return poll.ready(Ok(()));
            }
            poll.not_yet(flags).await?;
        }
    }
    /// Enter proprietary power mode and wait for both firmware events.
    /// Caller authorizes the peer, isolates the DC load and supplies the
    /// correct communication capacitance. Reapply `receive` for this mode.
    pub async fn high_power<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mw: u32,
        cap: Capacitors,
    ) -> Result<()> {
        self.rx()?;
        let goal = self.power(mw)?;
        let mode = self.read_mode(b, h).await?;
        if !matches!(mode, Mode::Extended | Mode::Proprietary) {
            return Err(Error::Invalid(Invalid::State));
        }
        self.check_rx(b, h, mode).await?;
        enter(h, &mut self.state, State::Changing);
        let r = async {
            self.clear(b, h, PROP_MODE_STAT).await?;
            self.cmfet(b, h, cap).await?;
            if mode != Mode::Proprietary {
                self.command(b, h, PROP_MODE_EN_CMD).await?;
                self.prop_event(b, h, None).await?;
            }
            delay(h, self.cfg.timeouts.prop_settle).await;
            self.check_mode(b, h, Mode::Proprietary).await?;
            let potential = self.byte(b, h, PROP_TX_POTEN_PWR).await?;
            if potential < goal {
                return Err(Error::Device(Fault::Negotiation(potential)));
            }
            self.write(b, h, PROP_REQ_PWR, &[goal]).await?;
            self.write(b, h, PROP_MODE_PWR_STEP, &[6]).await?;
            self.command(b, h, PROP_REQ_PWR_CMD).await?;
            self.prop_event(b, h, Some(goal)).await?;
            self.profile = None;
            Ok(())
        }
        .await;
        self.finish(h, r, State::Ready)
    }
    async fn await_mode<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        goal: Mode,
    ) -> Result<()> {
        let mut poll = Paced::start(h, Wait::Mode, self.cfg.timeouts.mode);
        loop {
            let raw = self.byte(b, h, SYSTEM_MODE).await?;
            let actual = Mode::decode(raw)?;
            if actual == goal {
                return poll.ready(Ok(()));
            }
            if actual == Mode::ForeignObject && goal == Mode::Transmit {
                return Err(Error::Device(Fault::Mode(raw)));
            }
            poll.not_yet(raw).await?;
        }
    }
    async fn exit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mode = self.read_mode(b, h).await?;
        if matches!(mode, Mode::Transmit | Mode::ForeignObject) {
            self.command(b, h, CMD_TXMODE_EXIT).await?;
            self.await_mode(b, h, Mode::Idle).await?;
        }
        self.tx = false;
        Ok(())
    }
    /// Enable the transmitter with receiver input absent and platform
    /// boost already available. Unwind a partial transition on error.
    pub async fn transmit<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        cfg: Transmitter,
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(Error::Invalid(Invalid::State));
        }
        let [full, half, ping] = cfg.validate()?;
        self.check_mode(b, h, Mode::Idle).await?;
        enter(h, &mut self.state, State::Changing);
        let r = async {
            self.clear(b, h, u16::MAX).await?;
            self.set_checked(b, h, INT_ENABLE, TX_INTERRUPTS).await?;
            self.set_checked(b, h, PLIM, cfg.initial_ma).await?;
            self.tx = true;
            self.write(b, h, TX_CMD, &[128]).await?;
            self.await_mode(b, h, Mode::Transmit).await?;
            self.set_checked(b, h, TXOCP, cfg.ocp_ma).await?;
            self.set_checked(b, h, TX_I_API_LIM, cfg.current_ma).await?;
            self.write(b, h, I_API_HYS, &[0x6a]).await?;
            self.set_checked(b, h, FB_MIN_FREQ, full).await?;
            self.set_checked(b, h, HB_MIN_FREQ, half).await?;
            self.set_checked(b, h, HB_PING_FREQ, ping).await?;
            self.set_checked(b, h, TX_FOD_THRSH, cfg.foreign_object_mw)
                .await?;
            self.check_mode(b, h, Mode::Transmit).await?;
            let flags = self.word(b, h, INT).await? & (TX_CONFLICT | TX_PING_OCP);
            if flags != 0 {
                return Err(Error::Device(Fault::Protection(flags)));
            }
            Ok(())
        }
        .await;
        if r.is_err() && r != Err(Error::Gone) && self.tx {
            hw::ignore(h, Wait::Exit, self.exit(b, h).await);
        }
        self.finish(h, r, State::Transmitting)
    }
    /// Request end of transfer. Fallback to BPP uses a single request.
    /// The pad may remove power during a repeated EPT.
    pub async fn end_power<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        reason: Reason,
    ) -> Result<()> {
        self.rx()?;
        enter(h, &mut self.state, State::Changing);
        let r = async {
            let count = if reason == Reason::Baseline {
                1
            } else {
                self.cfg.retries.ept
            };
            for _ in 0..count {
                self.write(b, h, EPT, &[reason as u8]).await?;
                self.command(b, h, COM_SEND_EOP).await?;
                if reason != Reason::Baseline {
                    delay(h, self.cfg.timeouts.ept).await;
                    if self.word(b, h, STATUS).await? & VOUT_ON == 0 {
                        break;
                    }
                }
            }
            self.profile = None;
            Ok(())
        }
        .await;
        self.finish(h, r, State::Ready)
    }
    /// Mask interrupts and leave reverse mode. For receive operation the
    /// platform controls input removal and any end-of-power indication.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Stopped {
            return Ok(());
        }
        if self.detected.is_none() {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Changing);
        let mask = self.set_checked(b, h, INT_ENABLE, 0).await;
        let r = if self.tx && mask != Err(Error::Gone) {
            let exit = self.exit(b, h).await;
            mask.and(exit)
        } else {
            mask
        };
        self.profile = None;
        self.finish(h, r, State::Stopped)
    }
}
