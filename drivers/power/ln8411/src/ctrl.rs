//! LN8411 sequencing and converter interlocks.
use crate::error::bus;
use crate::{
    Adc, Error, Events, Fault, Invalid, Mode, Ratio, Result, Revision, Sample, Source, Status,
    Unsupported, Wait,
    direct::{Loop, Phase, Request, Step, Supply, Target},
    regs::{
        A1_WORKAROUND, ADC_CFG_2, ADC_CTRL, ADC_CTRL2, ADC_DONE, ADC_FN_DISABLE1, ALARM_CTRL,
        BC_STS_C, CFG_1, CFG_10, COMP_FLAG0, COMP_FLAG1, COMP_STAT1, CP_EN, CTRL1, CTRL2, CTRL4,
        DEVICE_ID, FLT_FLAG, IBAT_OCP, IBUS_ADC1, IBUS_OCP, IBUS_UCP, INT_FLAG, INT_MASK,
        INT_MASK_2, INT_STAT, LION_COMP_CTRL_1, LION_COMP_CTRL_2, LION_COMP_CTRL_4, LION_CTRL,
        OVERRIDE, OVPGATE_CTRL_0, OVPGATE_EN, PAUSE_ADC, PMID2OUT_OVP, PMID2OUT_UVP, QB_EN, REG_49,
        RESET, SAFETY_STS, SC_DITHER_CTRL, SYS_STS, TEST_MODE_CTRL, VBAT_OVP, VUSB_OVP, VWPC_OVP,
        WPCGATE_EN,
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
/// Polling limits after mandatory settling times.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// First complete conversion.
    pub adc: Bound,
    /// Transient zero system status.
    pub status: Bound,
    /// Software reset.
    pub reset: Duration,
    /// A1 software reset.
    pub reset_a1: Duration,
    /// Interrupt clear pulse.
    pub clear: Duration,
    /// Initial ADC settling.
    pub warmup: Duration,
    /// QB lead time.
    pub qb: Duration,
    /// QB hold time after pump disable.
    pub disable: Duration,
    /// Wired charge pump settling.
    pub wired: Duration,
    /// Wireless charge pump settling.
    pub wireless: Duration,
    /// Reverse pump settling.
    pub reverse: Duration,
    /// Reverse output gate settling.
    pub gate: Duration,
}

impl Timeouts {
    /// Timing from ln8411_cfg_adc, ln8411_hw_init and ln8411_read_sys_sts.
    pub const LINUX: Self = Self {
        adc: Bound::new(ms(400), ms(10)),
        status: Bound::new(ms(15), ms(5)),
        reset: ms(50),
        reset_a1: ms(150),
        clear: ms(5),
        warmup: ms(350),
        qb: ms(30),
        disable: ms(60),
        wired: ms(250),
        wireless: ms(300),
        reverse: ms(200),
        gate: ms(20),
    };
}
/// Board wiring and pack protection settings.
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Seven-bit I²C address.
    pub addr: Addr,
    /// Required DEVICE_ID value.
    pub device_id: u8,
    /// Required revision nibble if known.
    pub revision: Option<u8>,
    /// Select the Si FET gate drive setting.
    pub si_fet_drive: bool,
    /// Battery high trip in microvolts.
    pub battery_ovp_uv: u32,
    /// Battery overcurrent trip in microamps.
    pub battery_ocp_ua: u32,
    /// Additional conversion channels.
    pub adc: Adc,
    /// Polling limits.
    pub timeouts: Timeouts,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Before identification.
    Attached,
    /// Verifying silicon.
    Starting,
    /// Reset complete, programming thresholds.
    Reset,
    /// Standby with ADC enabled.
    Idle,
    /// Transition or frozen sample in progress, recover with stop.
    Changing,
    /// Input gated, awaiting external source contract.
    Prepared,
    /// Forward conversion active.
    Charging,
    /// Wireless output driven.
    Reverse,
    /// Power path disabled.
    Stopped,
    /// Isolate externally and reinitialize.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Reset => Reset,
        Idle => Configured,
        Changing => Handoff,
        Prepared => Configured,
        Charging => Running,
        Reverse => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Exclusive owner of one LN8411.
pub struct Controller {
    cfg: Config,
    c: Client,
    state: State,
    ovp: u8,
    ocp: u8,
    revision: Option<Revision>,
    mode: Option<Mode>,
    regulation: Option<Loop>,
    die: Option<i32>,
    settle: regulator::Settle,
}
impl Controller {
    /// Validate protection settings. No device access.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.revision.is_some_and(|r| r > 15) {
            return Err(Error::Invalid(Invalid::Limits));
        }
        Ok(Self {
            c: Client::new(cfg.addr),
            state: State::Attached,
            ovp: wire::ovp(cfg.battery_ovp_uv).ok_or(Error::Invalid(Invalid::Limits))?,
            ocp: wire::ocp(cfg.battery_ocp_ua).ok_or(Error::Invalid(Invalid::Limits))?,
            cfg,
            revision: None,
            mode: None,
            regulation: None,
            die: None,
            settle: regulator::Settle::new(),
        })
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Revision sequence selected on successful identification.
    pub const fn revision(&self) -> Option<Revision> {
        self.revision
    }
    /// Prepared or active charge path.
    pub const fn mode(&self) -> Option<Mode> {
        self.mode
    }
    fn a1(&self) -> bool {
        self.revision == Some(Revision::A1)
    }
    async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
    ) -> Result<u8> {
        self.c.read_reg8(b, h, reg).await.map_err(bus)
    }
    async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        val: u8,
    ) -> Result<()> {
        self.c.write_reg8(b, h, reg, val).await.map_err(bus)
    }
    async fn update<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        mask: u8,
        val: u8,
    ) -> Result<()> {
        b.write_masked8(h, self.cfg.addr, reg, mask, val)
            .await
            .map_err(bus)
    }
    async fn verify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        mask: u8,
        expected: u8,
    ) -> Result<()> {
        if self.read(b, h, reg).await? & mask != expected {
            return Err(Error::Device(Fault::Readback(reg)));
        }
        Ok(())
    }
    async fn identify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Revision> {
        let id = self.read(b, h, DEVICE_ID).await?;
        if id != self.cfg.device_id {
            return Err(Error::Unsupported(Unsupported::Id(id)));
        }
        let rev = self.read(b, h, BC_STS_C).await? >> 4;
        if self.cfg.revision.is_some_and(|r| r != rev) {
            return Err(Error::Unsupported(Unsupported::Revision(rev)));
        }
        Ok(if rev == 1 { Revision::A1 } else { Revision::B0 })
    }
    async fn reset<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.write(b, h, LION_CTRL, RESET).await?;
        // The reset request can reach the part without an acknowledgement.
        self.settle.arm(if self.a1() {
            self.cfg.timeouts.reset_a1
        } else {
            self.cfg.timeouts.reset
        });
        self.update(b, h, TEST_MODE_CTRL, 1, 1).await?;
        self.settle.finish(h).await;
        Ok(())
    }
    async fn configure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.update(b, h, CTRL4, 8, 8).await?;
        self.update(b, h, CTRL1, OVPGATE_EN | WPCGATE_EN, 0).await?;
        self.verify(b, h, CTRL1, 0xff, 0).await?;
        self.update(b, h, CTRL2, 0xfe, 0x9a).await?;
        self.write(b, h, LION_CTRL, OVERRIDE).await?;
        self.write(b, h, SC_DITHER_CTRL, 0x7f).await?;
        self.update(b, h, ADC_CFG_2, 0x80, 0x80).await?;
        self.update(b, h, ALARM_CTRL, 0x1c, 0).await?;
        if self.cfg.si_fet_drive {
            self.update(b, h, OVPGATE_CTRL_0, 0x40, 0x40).await?;
        }
        self.write(b, h, LION_CTRL, 0).await?;
        self.update(b, h, VBAT_OVP, 0xbf, self.ovp).await?;
        self.update(b, h, IBAT_OCP, 0xaf, self.ocp).await?;
        self.verify(b, h, VBAT_OVP, 0xbf, self.ovp).await?;
        self.verify(b, h, IBAT_OCP, 0xaf, self.ocp).await?;
        self.write(b, h, IBUS_UCP, 0x10).await?;
        self.update(b, h, PMID2OUT_OVP, 0x9f, if self.a1() { 4 } else { 5 })
            .await?;
        self.update(b, h, INT_MASK_2, 0x80, 0x80).await?;
        self.settle.arm(self.cfg.timeouts.clear);
        self.update(b, h, INT_MASK_2, 0x40, 0x40).await?;
        self.settle.finish(h).await;
        self.update(b, h, INT_MASK_2, 0x40, 0).await?;
        self.update(b, h, INT_MASK_2, 0x80, 0).await?;
        self.write(b, h, ADC_FN_DISABLE1, self.cfg.adc.disable())
            .await?;
        self.update(b, h, ADC_CTRL2, 0xc0, 0xc0).await?;
        self.update(b, h, ADC_CTRL, 0xc9, if self.a1() { 0x80 } else { 0x88 })
            .await?;
        delay(h, self.cfg.timeouts.warmup).await;
        let mut poll = Paced::start(h, Wait::Conversion, self.cfg.timeouts.adc);
        loop {
            let flags = self.read(b, h, COMP_FLAG1).await?;
            if flags & ADC_DONE != 0 {
                return poll.ready(Ok(()));
            }
            poll.not_yet(flags).await?;
        }
    }
    /// Check both ID registers before changing *any* hardware. Reset,
    /// program protection thresholds and await the first complete ADC scan.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Attached | State::Stopped | State::Failed | State::Starting
        ) {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Starting);
        self.revision = None;
        self.mode = None;
        self.regulation = None;
        self.die = None;
        self.settle.finish(h).await;
        match self.identify(b, h).await {
            Ok(r) => self.revision = Some(r),
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        enter(h, &mut self.state, State::Changing);
        let result = async {
            let ctrl = self.read(b, h, CTRL1).await?;
            if ctrl != 0 {
                self.power_down(b, h).await?;
            }
            self.reset(b, h).await?;
            enter(h, &mut self.state, State::Reset);
            self.configure(b, h).await
        }
        .await;
        self.finish(b, h, result, State::Idle).await
    }
    async fn measure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        self.verify(b, h, ADC_CTRL, 0x81, 0x80).await?;
        self.write(b, h, LION_CTRL, OVERRIDE).await?;
        self.update(b, h, ADC_CFG_2, PAUSE_ADC, PAUSE_ADC).await?;
        let mut bytes = [0; 18];
        self.c
            .write_read(b, h, &[IBUS_ADC1], &mut bytes)
            .await
            .map_err(bus)?;
        self.update(b, h, ADC_CFG_2, PAUSE_ADC, 0).await?;
        self.write(b, h, LION_CTRL, 0).await?;
        let sample = Sample::decode(&bytes, self.cfg.adc);
        // linux: ln8411_usb_tz_read_temp. A 16-bit channel has a
        // 500 millidegree step, comfortably within i32.
        self.die = Some((sample.die_decic * 100).cast_signed());
        Ok(sample)
    }
    /// Expire a stale cached die sample after a host age limit.
    pub fn invalidate(&mut self) {
        self.die = None;
    }
    pub(crate) fn temperature(&self) -> Option<i32> {
        if self.accessible() { self.die } else { None }
    }
    fn accessible(&self) -> bool {
        matches!(
            self.state,
            State::Idle | State::Prepared | State::Charging | State::Reverse
        )
    }
    /// Freeze and read all nine ADC channels as one coherent sample.
    pub async fn sample<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        if !self.accessible() {
            return Err(Error::Invalid(Invalid::State));
        }
        let state = self.state;
        enter(h, &mut self.state, State::Changing);
        let r = self.measure(b, h).await;
        self.finish(b, h, r, state).await
    }
    async fn status_inner<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        let mut poll = Paced::start(h, Wait::Status, self.cfg.timeouts.status);
        let system = loop {
            let s = self.read(b, h, SYS_STS).await?;
            if s != 0 {
                break poll.ready(s);
            }
            poll.not_yet(s).await?;
        };
        let mut data = [0; 4];
        self.c
            .write_read(b, h, &[SAFETY_STS], &mut data)
            .await
            .map_err(bus)?;
        let [safety, fault1, fault2, fault3] = data;
        Ok(Status {
            system,
            inserted: self.read(b, h, INT_STAT).await?,
            safety,
            fault1,
            fault2,
            fault3,
        })
    }
    /// Inspect live levels without consuming flags, including after a fault.
    pub async fn status<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        if self.revision.is_none() || self.settle.pending() {
            return Err(Error::Invalid(Invalid::State));
        }
        self.status_inner(b, h).await
    }
    /// Unmask or mask USB, wireless and output insertion edges. Keep
    /// the parent IRQ masked across reset and shutdown. Drain old
    /// flags with [`Self::events`] before unmasking the parent.
    /// linux: ln8411_irq_init.
    pub async fn insertion_irq<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        if !self.accessible() {
            return Err(Invalid::State.into());
        }
        let bits = if on { 0 } else { 0x0b };
        self.update(b, h, INT_MASK, 0x0b, bits).await?;
        self.verify(b, h, INT_MASK, 0x0b, bits).await
    }
    /// Consume IRQ latches once in the bottom half. Follow with `monitor`
    /// when converting. A failed transfer may have consumed some flags.
    pub async fn events<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Events> {
        if !self.accessible() {
            return Err(Error::Invalid(Invalid::State));
        }
        Ok(Events {
            insertion: self.read(b, h, INT_FLAG).await?,
            fault: self.read(b, h, FLT_FLAG).await?,
            comparator: self.read(b, h, COMP_FLAG0).await?,
            alarm: self.read(b, h, COMP_STAT1).await?,
            mode: self.read(b, h, COMP_FLAG1).await?,
        })
    }
    async fn check<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mode: Mode,
        active: bool,
    ) -> Result<()> {
        let s = self.status_inner(b, h).await?;
        if s.faults() != 0 {
            return Err(Error::Device(Fault::Protection(s.faults())));
        }
        if if active {
            s.system != mode.active()
        } else {
            s.system & 0x3f != 2
        } {
            return Err(Error::Device(Fault::Status(s.system)));
        }
        match mode {
            Mode::Forward(source, _) if !s.present(source) => Err(Error::Device(Fault::Source)),
            Mode::Reverse if s.present(Source::Usb) || (!active && s.present(Source::Wireless)) => {
                Err(Error::Device(Fault::Source))
            }
            _ => Ok(()),
        }
    }
    async fn program<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> Result<()> {
        self.verify(b, h, CTRL1, 0xff, 0).await?;
        self.update(b, h, CTRL4, 7, mode.code()).await?;
        if self.a1() && mode.code() != 0 {
            self.write(b, h, LION_CTRL, OVERRIDE).await?;
            self.update(b, h, A1_WORKAROUND, 2, 2).await?;
            self.write(b, h, LION_CTRL, 0).await?;
        }
        self.write(b, h, LION_CTRL, OVERRIDE).await?;
        match mode {
            Mode::Forward(_, ratio) => {
                let two = ratio == Ratio::Two;
                if !self.a1() {
                    self.update(b, h, IBUS_UCP, 3, if two { 3 } else { 0 })
                        .await?;
                }
                let input_limit = if two { 0x81 } else { 0x8b };
                self.update(b, h, VUSB_OVP, 0xcf, input_limit).await?;
                self.update(b, h, VWPC_OVP, 0xcf, input_limit).await?;
                self.update(b, h, CFG_10, 1, u8::from(!two)).await?;
                self.write(b, h, IBUS_OCP, if two { 4 } else { 14 }).await?;
                if self.a1() {
                    self.update(b, h, PMID2OUT_UVP, 0x9f, 4).await?;
                }
            }
            Mode::Reverse => {
                self.update(b, h, CFG_1, 8, 0).await?;
                self.update(b, h, REG_49, 0x80, 0x80).await?;
                self.write(b, h, VBAT_OVP, self.ovp).await?;
                self.update(b, h, VWPC_OVP, 0xcf, 0x81).await?;
                self.update(b, h, CFG_10, 1, 1).await?;
                self.write(b, h, IBUS_OCP, 5).await?;
                self.update(b, h, PMID2OUT_UVP, 0x9f, 0x84).await?;
                self.write(b, h, IBUS_UCP, if self.a1() { 0x90 } else { 0x93 })
                    .await?;
                self.write(b, h, LION_COMP_CTRL_1, 0x78).await?;
                self.write(b, h, LION_COMP_CTRL_2, 8).await?;
                self.write(b, h, LION_COMP_CTRL_4, 13).await?;
            }
        }
        self.write(b, h, LION_CTRL, 0).await?;
        self.verify(b, h, CTRL4, 7, mode.code()).await?;
        self.verify(b, h, VBAT_OVP, 0xbf, self.ovp).await?;
        self.verify(b, h, IBAT_OCP, 0xaf, self.ocp).await?;
        let (bus_limit, voltage, gate) = match mode {
            Mode::Forward(s, Ratio::Two) => (4, 0x81, s.gate()),
            Mode::Forward(s, Ratio::Four) => (14, 0x8b, s.gate()),
            Mode::Reverse => (5, 0x81, 0),
        };
        self.verify(b, h, IBUS_OCP, 0xaf, bus_limit).await?;
        self.verify(b, h, VWPC_OVP, 0xcf, voltage).await?;
        if gate != 0 {
            self.verify(b, h, VUSB_OVP, 0xcf, voltage).await?;
            self.write(b, h, CTRL1, gate).await?;
        }
        self.verify(b, h, CTRL1, 0xff, gate).await
    }
    /// Set input protection and open the selected gate. Caller must apply
    /// and confirm the returned source settings before calling `enable`.
    pub async fn prepare<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        supply: Supply,
        target: Target,
    ) -> Result<Request> {
        if self.state != State::Idle {
            return Err(Error::Invalid(Invalid::State));
        }
        if target.float_uv.saturating_add(25_000) >= self.cfg.battery_ovp_uv {
            return Err(Error::Invalid(Invalid::Limits));
        }
        let sample = self.sample(b, h).await?;
        let regulation = Loop::new(supply, target, sample.vbat_uv)?;
        let mode = Mode::Forward(supply.source, target.ratio);
        enter(h, &mut self.state, State::Changing);
        self.mode = Some(mode);
        self.regulation = Some(regulation);
        let result = self
            .program(b, h, mode)
            .await
            .map(|()| regulation.request());
        self.finish(b, h, result, State::Prepared).await
    }
    async fn switch<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> Result<()> {
        self.check(b, h, mode, false).await?;
        let gate = match mode {
            Mode::Forward(s, _) => s.gate(),
            Mode::Reverse => 0,
        };
        self.verify(b, h, CTRL1, 0xff, gate).await?;
        self.verify(b, h, CTRL4, 7, mode.code()).await?;
        self.update(b, h, CTRL1, QB_EN, QB_EN).await?;
        delay(h, self.cfg.timeouts.qb).await;
        self.verify(b, h, CTRL1, 0xff, gate | QB_EN).await?;
        self.check(b, h, mode, false).await?;
        self.update(b, h, CTRL1, CP_EN, CP_EN).await?;
        delay(
            h,
            match mode {
                Mode::Forward(Source::Usb, _) => self.cfg.timeouts.wired,
                Mode::Forward(Source::Wireless, _) => self.cfg.timeouts.wireless,
                Mode::Reverse => self.cfg.timeouts.reverse,
            },
        )
        .await;
        self.check(b, h, mode, true).await
    }
    /// Start forward switching only after the external supply accepts the
    /// prepared request and the measured voltage is in the allowed range.
    pub async fn enable<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        accepted: Request,
    ) -> Result<()> {
        let (State::Prepared, Some(mode), Some(regulation)) =
            (self.state, self.mode, self.regulation)
        else {
            return Err(Error::Invalid(Invalid::State));
        };
        enter(h, &mut self.state, State::Changing);
        let r = async {
            if accepted != regulation.request() {
                return Err(Error::Invalid(Invalid::Contract));
            }
            regulation.check(self.measure(b, h).await?)?;
            self.switch(b, h, mode).await
        }
        .await;
        self.finish(b, h, r, State::Charging).await
    }
    fn check_reverse(&self, s: Sample) -> Result<()> {
        if s.vbat_uv < 3_500_000 || s.vbat_uv >= self.cfg.battery_ovp_uv {
            return Err(Error::Device(Fault::Battery));
        }
        Ok(())
    }
    /// Start reverse conversion with the wireless output initially
    /// disconnected. Restore the UV comparators after the output settles.
    pub async fn reverse<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Idle {
            return Err(Error::Invalid(Invalid::State));
        }
        let mode = Mode::Reverse;
        enter(h, &mut self.state, State::Changing);
        self.mode = Some(mode);
        let r = async {
            let sample = self.measure(b, h).await?;
            self.check_reverse(sample)?;
            self.check(b, h, mode, false).await?;
            self.program(b, h, mode).await?;
            self.switch(b, h, mode).await?;
            self.update(b, h, PMID2OUT_UVP, 0x9f, 4).await?;
            self.update(b, h, CTRL1, WPCGATE_EN, WPCGATE_EN).await?;
            delay(h, self.cfg.timeouts.gate).await;
            self.write(b, h, LION_CTRL, OVERRIDE).await?;
            self.write(b, h, LION_COMP_CTRL_2, 0).await?;
            self.write(b, h, LION_CTRL, 0).await?;
            self.check(b, h, mode, true).await
        }
        .await;
        self.finish(b, h, r, State::Reverse).await
    }
    /// Check switching state, live protection flags and voltage windows.
    /// A fault initiates shutdown before returning the original error.
    pub async fn monitor<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        let state = self.state;
        if !matches!(state, State::Charging | State::Reverse) {
            return Err(Error::Invalid(Invalid::State));
        }
        let mode = self.mode.ok_or(Error::Invalid(Invalid::State))?;
        enter(h, &mut self.state, State::Changing);
        let r = async {
            self.check(b, h, mode, true).await?;
            let s = self.measure(b, h).await?;
            if let Some(regulation) = self.regulation {
                regulation.check(s)?;
            } else {
                self.check_reverse(s)?;
            }
            Ok(s)
        }
        .await;
        self.finish(b, h, r, state).await
    }
    /// Confirm the previous setting and advance forward regulation once.
    /// Completion turns off switching and disconnects the gate.
    pub async fn tick<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        accepted: Request,
    ) -> Result<Step> {
        if self.state != State::Charging {
            return Err(Error::Invalid(Invalid::State));
        }
        let s = self.monitor(b, h).await?;
        let regulation = self
            .regulation
            .as_mut()
            .ok_or(Error::Invalid(Invalid::State))?;
        let next = if regulation.request() == accepted {
            regulation.advance(s)
        } else {
            Err(Error::Invalid(Invalid::Contract))
        };
        if next.is_ok_and(|step| step.phase == Phase::Done) {
            self.stop(b, h).await?;
            return next;
        }
        if next.is_err() {
            return self.finish(b, h, next, State::Charging).await;
        }
        next
    }
    /// Begin or advance a controlled shutdown. The supply must still
    /// be live at `accepted`. Apply the returned lower voltage and
    /// wait for settling before another call. On `None`, stop now.
    /// Use direct [`Self::stop`] on any safety event.
    pub async fn reduce<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        accepted: Request,
        floor_uv: u32,
    ) -> Result<Option<Request>> {
        if self.state != State::Charging {
            return Err(Invalid::State.into());
        }
        let s = self.monitor(b, h).await?;
        let regulation = self.regulation.as_mut().ok_or(Invalid::State)?;
        let r = if regulation.request() == accepted {
            regulation.reduce(s, floor_uv)
        } else {
            Err(Invalid::Contract.into())
        };
        self.finish(b, h, r, State::Charging).await
    }
    async fn power_down<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        // Keep QB and the input gate in place until CP_EN has dropped.
        // A failed or cancelled shutdown must repeat this interval.
        self.update(b, h, CTRL1, CP_EN, 0).await?;
        delay(h, self.cfg.timeouts.disable).await;
        self.verify(b, h, CTRL1, CP_EN, 0).await?;
        self.write(b, h, CTRL1, 0).await?;
        self.verify(b, h, CTRL1, 0xff, 0).await
    }
    async fn shutdown<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.settle.finish(h).await;
        self.power_down(b, h).await?;
        let key = self.write(b, h, LION_CTRL, OVERRIDE).await;
        let thaw = if key.is_ok() {
            self.update(b, h, ADC_CFG_2, PAUSE_ADC, 0).await
        } else {
            key
        };
        let lock = self.write(b, h, LION_CTRL, 0).await;
        let irq = self.update(b, h, INT_MASK_2, 0xc0, 0).await;
        let adc = self.update(b, h, ADC_CTRL, 0x80, 0).await;
        let r = thaw.and(lock).and(irq).and(adc);
        if self.mode == Some(Mode::Reverse) && r.is_ok() {
            self.reset(b, h).await?;
        }
        r
    }
    async fn finish<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, T>(
        &mut self,
        b: &mut B,
        h: &H,
        result: Result<T>,
        success: State,
    ) -> Result<T> {
        if let Err(e) = result {
            enter(h, &mut self.state, State::Changing);
            if e != Error::Gone {
                // Preserve the triggering error if shutdown also fails.
                hw::ignore(h, Wait::Shutdown, self.shutdown(b, h).await);
            }
            enter(h, &mut self.state, State::Failed);
        } else {
            enter(h, &mut self.state, success);
        }
        result
    }
    /// Disable CP before QB, drop gates, resume any frozen ADC bank, lock
    /// protected writes and disable conversion. Reverse trim requires reset.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state == State::Stopped {
            return Ok(());
        }
        if self.revision.is_none() {
            return Err(Error::Invalid(Invalid::State));
        }
        enter(h, &mut self.state, State::Changing);
        let r = self.shutdown(b, h).await;
        if r.is_ok() {
            self.mode = None;
            self.regulation = None;
            enter(h, &mut self.state, State::Stopped);
        } else {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
}
