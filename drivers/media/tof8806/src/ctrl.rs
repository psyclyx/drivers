//! Wake-up, application start, measurements and calibration.
//! linux: camera_extension cam_tof8806/tmf8806.c, tmf8806_shim.c and
//! tmf8806_driver.c tmf8806_oem_start(), tmf8806_stop().
use crate::{
    Calibration, ClockRatio, Error, Fault, Frame, Invalid, Measure, Result, StateData, Thresholds,
    Unsupported, Wait, error::bus, wire,
};
use core::time::Duration;
use gpio::{Gpio, Line};
use hw::{
    Bound, Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::{Paced, delay},
};
use i2c::{Addr, Client, I2c};

/// Intervals and bounds.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Enable line high until the first access.
    pub enable: Duration,
    /// A pending shutdown completes, or the chip is waking up.
    pub shutdown: Bound,
    /// Processor ready.
    pub cpu: Bound,
    /// Application request until its identifier is stable.
    pub publish: Duration,
    /// Application identifier.
    pub application: Bound,
    /// Command acknowledge.
    pub command: Bound,
    /// Acknowledge of a measurement or calibration.
    pub measure: Bound,
    /// Shortest acknowledge of a stop. The iterations are added.
    pub stop: Bound,
    /// The whole calibration.
    pub calibration: Bound,
}
impl Timeouts {
    /// linux: tmf8806_oem_start() sleeps 10 ms and `ENABLE_TIME_MS`;
    /// `TMF8806_SHUTDOWN_MAX_WAIT`; `CPU_READY_TIME_MS`;
    /// `APP_PUBLISH_VERSION_WAIT_TIME_MS`; `BL_CMD_RAM_REMAP_TIMEOUT_MS`;
    /// `APP_CMD_*_TIMEOUT_MS`; app0_fac_calib_show().
    pub const LINUX: Self = Self {
        enable: ms(20),
        shutdown: Bound::new(us(1500), us(10)),
        cpu: Bound::new(ms(2), us(100)),
        publish: ms(10),
        application: Bound::new(ms(1), us(100)),
        command: Bound::new(ms(1), us(100)),
        measure: Bound::new(ms(5), us(100)),
        stop: Bound::new(ms(5), us(100)),
        calibration: Bound::new(ms(6000), ms(10)),
    };
}

/// What the caller decides.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// Seven-bit target address, 0x41 after power-on.
    pub address: Addr,
    /// Measurement settings.
    pub measure: Measure,
    /// The module's stored calibration.
    pub calibration: Calibration,
    /// Drive the chip's interrupt line on results.
    pub interrupt: bool,
    /// Intervals and bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// The settings of Linux, no calibration and no interrupt line.
    #[must_use]
    pub const fn new(address: Addr) -> Self {
        Self {
            address,
            measure: Measure::LINUX,
            calibration: Calibration::NONE,
            interrupt: false,
            timeouts: Timeouts::LINUX,
        }
    }
}

/// Chip state as seen by the serialized owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// Constructed.
    Attached,
    /// An operation is in progress or was dropped.
    Programming,
    /// The application waits for commands.
    Ready,
    /// Measuring.
    Measuring,
    /// Standby or without power.
    Stopped,
    /// Start again.
    Failed,
    /// Adapter removed.
    Gone,
}
hw::staged! {
    State{
        Attached=>Attached,Programming=>Handoff,Ready=>Configured,Measuring=>Running,
        Stopped=>Stopped,Failed=>Failed,Gone=>Failed,
    }
}

/// Identity of the running chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info {
    /// Silicon revision.
    pub revision: u8,
    /// Application version: major, minor and patch.
    pub version: [u8; 3],
    /// Serial number.
    pub serial: u32,
}

/// Driver state without a bus or GPIO borrow.
pub struct Controller {
    cfg: Config,
    client: Client,
    state: State,
    algorithm: StateData,
    clock: ClockRatio,
    /// A measurement may be running on the chip.
    armed: bool,
    /// The configured period repeats.
    single: bool,
}
impl Controller {
    /// Validate the configuration without touching hardware.
    pub fn new(cfg: Config) -> Result<Self> {
        if cfg.address.is_ten_bit() || !cfg.address.is_valid_strict() {
            return Err(Invalid::Address(cfg.address.raw()).into());
        }
        cfg.measure.check()?;
        Ok(Self {
            client: Client::new(cfg.address),
            state: State::Attached,
            algorithm: StateData::FIRST,
            clock: ClockRatio::new(),
            armed: false,
            single: cfg.measure.period_ms == 0,
            cfg,
        })
    }
    /// Current state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The calibration in use.
    #[must_use]
    pub const fn calibration(&self) -> &Calibration {
        &self.cfg.calibration
    }
    /// The oscillator correction in use.
    #[must_use]
    pub const fn clock(&self) -> &ClockRatio {
        &self.clock
    }

    fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        let next = if e == Error::Gone {
            State::Gone
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        e
    }
    fn require(&self, want: State) -> Result<()> {
        match self.state {
            State::Gone => Err(Error::Gone),
            s if s == want => Ok(()),
            _ => Err(Invalid::State.into()),
        }
    }

    async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        out: &mut [u8],
    ) -> Result<()> {
        self.client.write_read(b, h, &[reg], out).await.map_err(bus)
    }
    async fn byte<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
    ) -> Result<u8> {
        self.client.read_reg8(b, h, reg).await.map_err(bus)
    }
    async fn put<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        value: u8,
    ) -> Result<()> {
        self.client.write_reg8(b, h, reg, value).await.map_err(bus)
    }

    /// The command register returns to zero and the previous command is
    /// the one sent. linux: tmf8806AppCheckCommandDone().
    async fn taken<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        command: u8,
        bound: Bound,
    ) -> Result<()> {
        let mut poll = Paced::start(h, Wait::Command, bound);
        loop {
            let mut r = [0xff; 2];
            self.read(b, h, wire::COMMAND, &mut r).await?;
            if r == [0, command] {
                poll.ready(());
                return Ok(());
            }
            if let Err(e) = poll.not_yet(r[0]).await {
                // The state may be left over from an earlier command, so it
                // only explains a command that was never taken.
                let mut s = [0; 2];
                self.read(b, h, wire::STATE, &mut s).await?;
                if s[0] == wire::STATE_ERROR {
                    return Err(Fault::Application(s[1]).into());
                }
                return Err(e.into());
            }
        }
    }
    async fn command<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        command: u8,
        bound: Bound,
    ) -> Result<()> {
        self.put(b, h, wire::COMMAND, command).await?;
        self.taken(b, h, command, bound).await
    }

    /// linux: tmf8806Wakeup(), tmf8806CheckShutdown().
    async fn wake<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        const UP: u8 = wire::PON | wire::CPU_READY;
        let t = &self.cfg.timeouts;
        let start = h.now();
        let mut enable = self.byte(b, h, wire::ENABLE).await?;
        // The oscillator bit alone: a wake-up or a shutdown is pending.
        // Linux goes on after the interval in either case.
        while enable & UP == wire::PON && h.now() < t.shutdown.deadline(start) {
            delay(h, t.shutdown.poll).await;
            enable = self.byte(b, h, wire::ENABLE).await?;
        }
        if enable & UP != UP {
            self.put(b, h, wire::ENABLE, wire::PON).await?;
        }
        let mut poll = Paced::start(h, Wait::CpuReady, t.cpu);
        loop {
            let enable = self.byte(b, h, wire::ENABLE).await?;
            if enable & wire::CPU_READY != 0 {
                poll.ready(());
                return Ok(());
            }
            poll.not_yet(enable).await?;
        }
    }

    /// linux: tmf8806SwitchToRomApplication(), tmf8806ReadDeviceInfo().
    async fn boot<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Info> {
        let t = self.cfg.timeouts;
        self.wake(b, h).await?;
        let mut id = [0; 2];
        self.read(b, h, wire::ID, &mut id).await?;
        if id[0] & 0x3f != wire::CHIP_ID {
            return Err(Unsupported::Identity(id[0]).into());
        }
        if self.armed {
            self.halt(b, h).await?;
        }
        self.put(b, h, wire::REQ_APP, wire::APPLICATION).await?;
        delay(h, t.publish).await;
        let mut poll = Paced::start(h, Wait::Application, t.application);
        loop {
            let app = self.byte(b, h, wire::APP_ID).await?;
            if app == wire::APPLICATION {
                break poll.ready(());
            }
            poll.not_yet(app).await?;
        }
        let mut major = [0; 2];
        self.read(b, h, wire::APP_ID, &mut major).await?;
        let mut minor = [0; 2];
        self.read(b, h, wire::VERSION_MINOR, &mut minor).await?;
        self.command(b, h, wire::CMD_SERIAL, t.command).await?;
        let mut page = [0; 14];
        self.read(b, h, wire::CONTENT, &mut page).await?;
        wire::expect(page[0], wire::CMD_SERIAL)?;
        let [.., s0, s1, s2, s3] = page;
        self.arm_line(b, h).await?;
        Ok(Info {
            revision: id[1] & 7,
            version: [major[1], minor[0], minor[1]],
            serial: u32::from_le_bytes([s0, s1, s2, s3]),
        })
    }

    /// linux: tmf8806ClrAndEnableInterrupts(),
    /// tmf8806DisableAndClrInterrupts().
    async fn arm_line<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.put(b, h, wire::INT_STATUS, wire::INT_RESULT).await?;
        let old = self.byte(b, h, wire::INT_ENABLE).await?;
        let new = if self.cfg.interrupt {
            old | wire::INT_RESULT
        } else {
            old & !wire::INT_RESULT
        };
        if new != old {
            self.put(b, h, wire::INT_ENABLE, new).await?;
        }
        Ok(())
    }

    /// Wake the chip, start its ROM application and identify both. Also
    /// recovers from a failure or a dropped call.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Info> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        enter(h, &mut self.state, State::Programming);
        self.clock = ClockRatio::new();
        match self.boot(b, h).await {
            Ok(info) => {
                enter(h, &mut self.state, State::Ready);
                Ok(info)
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }

    /// Raise the enable line, wait and start. The supply is on. If the
    /// start fails the line is released again.
    pub async fn power_on<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, G: Gpio + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        g: &mut G,
        en: Line<G::Pin>,
    ) -> Result<Info> {
        if self.state == State::Gone {
            return Err(Error::Gone);
        }
        en.write(g, true)
            .map_err(|_| self.fail(h, Fault::Gpio.into()))?;
        enter(h, &mut self.state, State::Programming);
        delay(h, self.cfg.timeouts.enable).await;
        match self.start(b, h).await {
            Ok(v) => Ok(v),
            Err(e) => {
                self.cut_power(h, g, en)?;
                Err(e)
            }
        }
    }

    /// Release the enable line, even when the bus is gone. The chip
    /// forgets everything but the caller keeps the calibration.
    pub fn cut_power<G: Gpio + ?Sized, H: Diag + ?Sized>(
        &mut self,
        h: &H,
        g: &mut G,
        en: Line<G::Pin>,
    ) -> Result<()> {
        if en.write(g, false).is_err() {
            if self.state != State::Gone {
                enter(h, &mut self.state, State::Failed);
            }
            return Err(Fault::Gpio.into());
        }
        self.armed = false;
        if self.state != State::Gone {
            enter(h, &mut self.state, State::Stopped);
        }
        Ok(())
    }

    /// Load the records and send a command with the measurement layout.
    /// linux: tmf8806ConfigureAndExecute().
    async fn execute<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        command: u8,
        kilo_iterations: u16,
        loaded: bool,
    ) -> Result<()> {
        if loaded {
            let mut page = [0; 1 + wire::CALIBRATION_BYTES + wire::STATE_BYTES];
            page[0] = wire::PAGE;
            page[1..=wire::CALIBRATION_BYTES].copy_from_slice(self.cfg.calibration.bytes());
            page[1 + wire::CALIBRATION_BYTES..].copy_from_slice(self.algorithm.bytes());
            self.client.send(b, h, &page).await.map_err(bus)?;
        }
        let mut frame = [0; 1 + wire::MEASURE_BYTES];
        frame[0] = wire::MEASURE;
        frame[1..].copy_from_slice(&self.cfg.measure.encode(command, kilo_iterations, loaded));
        self.armed = true;
        self.client.send(b, h, &frame).await.map_err(bus)?;
        self.taken(b, h, command, self.cfg.timeouts.measure).await
    }

    /// Start measuring with the configured period. Collect results with
    /// [`service`](Self::service) or [`wait_frame`](Self::wait_frame).
    pub async fn measure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.require(State::Ready)?;
        enter(h, &mut self.state, State::Programming);
        let n = self.cfg.measure.kilo_iterations;
        match self.execute(b, h, wire::CMD_MEASURE, n, true).await {
            Ok(()) => {
                enter(h, &mut self.state, State::Measuring);
                Ok(())
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }

    /// Clear a pending result and say whether there was one.
    /// linux: tmf8806GetAndClrInterrupts().
    async fn pending<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<bool> {
        let set = self.byte(b, h, wire::INT_STATUS).await? & wire::INT_RESULT;
        if set != 0 {
            self.put(b, h, wire::INT_STATUS, set).await?;
        }
        Ok(set != 0)
    }
    async fn collect<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Option<Frame>> {
        if !self.pending(b, h).await? {
            return Ok(None);
        }
        let host = h.now().as_nanos() / 1000;
        let mut raw = [0; wire::FRAME_BYTES];
        self.read(b, h, wire::STATE, &mut raw).await?;
        let mut frame = Frame::parse(&raw).map_err(Fault::Content)?;
        #[allow(clippy::cast_possible_truncation, reason = "the pair wraps")]
        self.clock.add(host as u32, frame.ticks);
        frame.distance_mm = self.clock.correct(frame.distance_mm);
        // A record the chip would discard keeps the last good one.
        if let Ok(s) = StateData::from_bytes(frame.state) {
            self.algorithm = s;
        }
        Ok(Some(frame))
    }

    /// Collect one result if there is one. Call it for the interrupt
    /// line or once per period. The distance is corrected for the chip's
    /// oscillator from the second result on.
    /// linux: tmf8806_app_process_irq().
    pub async fn service<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Option<Frame>> {
        self.require(State::Measuring)?;
        match self.collect(b, h).await {
            Ok(Some(f)) => {
                if self.single {
                    self.armed = false;
                    enter(h, &mut self.state, State::Ready);
                }
                Ok(Some(f))
            }
            Ok(None) => Ok(None),
            Err(e) => Err(self.fail(h, e)),
        }
    }

    /// Wait for the next result. A timeout leaves the measurement
    /// running.
    pub async fn wait_frame<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bound: Bound,
    ) -> Result<Frame> {
        let mut poll = Paced::start(h, Wait::Frame, bound);
        loop {
            if let Some(f) = self.service(b, h).await? {
                return Ok(poll.ready(f));
            }
            poll.not_yet(0u8).await?;
        }
    }

    async fn calibrated<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        kilo_iterations: u16,
    ) -> Result<Calibration> {
        self.execute(b, h, wire::CMD_CALIBRATE, kilo_iterations, false)
            .await?;
        let mut poll = Paced::start(h, Wait::Calibration, self.cfg.timeouts.calibration);
        while !self.pending(b, h).await? {
            poll.not_yet(0u8).await?;
        }
        poll.ready(());
        let mut raw = [0; 2 + wire::CALIBRATION_BYTES];
        self.read(b, h, wire::CONTENT, &mut raw).await?;
        let [content, _, record @ ..] = raw;
        wire::expect(content, wire::CMD_CALIBRATE)?;
        Ok(Calibration::from_bytes(record)?)
    }

    /// Measure the crosstalk of the module, use it from now on and
    /// return it for storage. Nothing may be in front of the sensor.
    /// Linux uses 40960 thousand iterations.
    /// linux: app0_fac_calib_show(), tmf8806FactoryCalibration().
    pub async fn calibrate<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        kilo_iterations: u16,
    ) -> Result<Calibration> {
        self.require(State::Ready)?;
        enter(h, &mut self.state, State::Programming);
        match self.calibrated(b, h, kilo_iterations).await {
            Ok(c) => {
                self.armed = false;
                self.cfg.calibration = c;
                enter(h, &mut self.state, State::Ready);
                Ok(c)
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }

    async fn limits<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        want: Option<Thresholds>,
    ) -> Result<Thresholds> {
        let t = self.cfg.timeouts.command;
        if let Some(want) = want {
            let mut frame = [0; 7];
            frame[0] = wire::COMMAND - 5;
            frame[1..].copy_from_slice(&want.encode());
            self.client.send(b, h, &frame).await.map_err(bus)?;
            self.taken(b, h, wire::CMD_WRITE_CONFIG, t).await?;
        }
        self.command(b, h, wire::CMD_READ_CONFIG, t).await?;
        let mut raw = [0; 7];
        self.read(b, h, wire::CONTENT, &mut raw).await?;
        let [content, _, page @ ..] = raw;
        wire::expect(content, wire::CMD_READ_CONFIG)?;
        Ok(Thresholds::decode(page))
    }

    /// Set the distances that raise the result interrupt and return what
    /// the application kept. `None` only reads them.
    /// linux: tmf8806SetThresholds(), tmf8806GetThresholds().
    pub async fn thresholds<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        want: Option<Thresholds>,
    ) -> Result<Thresholds> {
        self.require(State::Ready)?;
        if want.is_some_and(|w| w.low_mm > w.high_mm) {
            return Err(Invalid::Thresholds.into());
        }
        enter(h, &mut self.state, State::Programming);
        match self.limits(b, h, want).await {
            Ok(t) => {
                enter(h, &mut self.state, State::Ready);
                Ok(t)
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }

    /// linux: tmf8806StopMeasurement(), `APP_CMD_STOP_TIMEOUT_MS`.
    async fn halt<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        // The laser clock is at least 18 MHz.
        let running = ms(u64::from(self.cfg.measure.kilo_iterations / 18));
        let stop = self.cfg.timeouts.stop;
        let bound = stop.with_limit(stop.limit.saturating_add(running));
        self.command(b, h, wire::CMD_STOP, bound).await?;
        self.armed = false;
        Ok(())
    }
    async fn sleep<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let enable = self.byte(b, h, wire::ENABLE).await?;
        if enable & wire::CPU_READY != 0 {
            if self.armed {
                self.halt(b, h).await?;
            }
            // linux: tmf8806Standby().
            self.put(b, h, wire::ENABLE, enable & !wire::PON).await?;
        }
        self.armed = false;
        Ok(())
    }

    /// Stop measuring and put the chip into standby. Works from any
    /// state and may be repeated.
    pub async fn stop<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => {
                enter(h, &mut self.state, State::Stopped);
                return Ok(());
            }
            _ => {}
        }
        enter(h, &mut self.state, State::Programming);
        match self.sleep(b, h).await {
            Ok(()) => {
                enter(h, &mut self.state, State::Stopped);
                Ok(())
            }
            Err(e) => Err(self.fail(h, e)),
        }
    }
}
