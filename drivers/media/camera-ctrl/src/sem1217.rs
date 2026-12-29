//! SEM1217S optical stabilizer: gates, calibration, Hall samples and
//! the application it runs.
//!
//! Oplus `sem1217_fw.c`, `fw_download_interface.c` and `oplus_cam_ois.c`
//! are the only published description. The chip also drives a focus
//! motor and stores the module's calibration behind the same address.
//! None of them shows how a focus position is written, so focus is only
//! read here, and switched off before programming.
//!
//! No published code reads a chip identity. The nearest thing is the
//! version of the application, which Oplus compares with its image.
//! Until that has matched, the servo and calibration calls are refused.

pub use crate::sem::{Outcome, Payload, Status};
use crate::{
    Addressing, Bus, Config, Controller as Port, Error, Fault, Invalid, Poll, Register, Result,
    State, Wait, Width,
    io::Window,
    power::{Action, Step},
    sem::{self, AF_STATUS, DATA, Dialect, Image, Loader, OIS_CONTROL, OIS_STATUS, READY, bytes},
};
use core::time::Duration;
use hw::{
    Bound, Diag, Instant, Sleep,
    lifecycle::enter,
    time::{ms, ns},
    wait::Paced,
};
use i2c::Addr;

/// Address of the chip. Linux `update_ois_firmware_1217s`, which also
/// asks for a 1 MHz bus.
pub const ADDRESS: Addr = Addr::new(0x61);

/// Complete SEM1217S application size in bytes.
pub const APP_BYTES: usize = 48 * 1024;

/// How the published image ends.
const MARK: [u8; 4] = *b"1217";

const MODE: Register = Register::new(0x0002, Width::U8);
const ERROR: u32 = 0x0004;
const STORE: Register = Register::new(0x0300, Width::U8);
const CALIBRATE: Register = Register::new(0x0600, Width::U8);
const OFFSETS: u32 = 0x0604;
const GAINS: u32 = 0x0608;

/// A servo which is on. Linux `IsOISReady` names it.
const RUNNING: u8 = 2;
const ERROR_STORE: u16 = 0x0040;
const ERROR_CALIBRATE: u16 = 0x0300;

/// One transfer of the sample buffer.
const BATCH: usize = 44;
const HALLS: usize = 10;
/// Older than this, the age is not to be believed.
const MAX_AGE: u16 = 60_000;

/// Linux `cam_ext_ois_construct_default_power_setting_1217s`, without
/// the rails the OnePlus 15 leaves out: I/O, then the servo rail and
/// 20 ms, then 10 ms more before the first transfer.
#[must_use]
pub const fn startup<I, P>(io: u8, servo: u8) -> [Step<I, P>; 2] {
    [
        Step {
            action: Action::Supply(io),
            settle: Duration::ZERO,
        },
        Step {
            action: Action::Supply(servo),
            settle: ms(30),
        },
    ]
}

/// The way down: the servo rail first, no delays.
#[must_use]
pub const fn shutdown<I, P>(io: u8, servo: u8) -> [Step<I, P>; 2] {
    [
        Step {
            action: Action::Supply(servo),
            settle: Duration::ZERO,
        },
        Step {
            action: Action::Supply(io),
            settle: Duration::ZERO,
        },
    ]
}

/// Delays and limits of every operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Boot, and a servo's change of state.
    pub servo: Bound,
    /// Calibration and flash requests, after their first delay.
    pub job: Bound,
    /// First delay of a gyro offset calibration.
    pub calibrate: Duration,
    /// First delay of a write to flash.
    pub store: Duration,
    /// Application loader.
    pub loader: sem::Timeouts,
}
impl Timeouts {
    /// Linux `IsOISReady`, `SEM1217S_Gyro_offset_cal`,
    /// `SEM1217S_Store_OIS_Cal_Data` and `sem1217s_fw_download`.
    pub const LINUX: Self = Self {
        servo: Bound::new(ms(50), ms(5)),
        job: Bound::new(ms(50_000), ms(50)),
        calibrate: ms(50),
        store: ms(100),
        loader: sem::Timeouts::LINUX,
    };
}

/// A complete SEM1217S application. The caller has authenticated it.
#[derive(Clone, Copy)]
pub struct Application<'a>(Image<'a, APP_BYTES>);

impl<'a> Application<'a> {
    /// Check the length, a version other than zero, and that the image
    /// ends in "1217" like the published one.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let image = Image::parse(bytes)?;
        if image.mark() != MARK {
            return Err(Invalid::Value(u32::from_be_bytes(image.mark())).into());
        }
        Ok(Self(image))
    }

    /// Version the chip reports once this runs.
    #[must_use]
    pub const fn version(self) -> u32 {
        self.0.version()
    }

    /// Sixteen-bit sum of little-endian application words.
    #[must_use]
    pub const fn checksum(self) -> u16 {
        self.0.checksum()
    }
}

/// Response of the stabilizer. Only one value is published.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mode(u8);
impl Mode {
    /// Still photography.
    pub const STILL: Self = Self(0);

    /// A mode the caller knows of from elsewhere.
    #[must_use]
    pub const fn from_raw(value: u8) -> Self {
        Self(value)
    }
    /// The register's value.
    #[must_use]
    pub const fn raw(self) -> u8 {
        self.0
    }
}

/// What the servo is to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Servo {
    /// Hold the lens in the center. The header names this value and no
    /// published code uses it.
    Center,
    /// Correct for motion.
    Correct(Mode),
}

/// Hall samples of the last few milliseconds, taken by the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Samples {
    newest_first: [[u16; 2]; HALLS],
    reported: u8,
    age: Option<Duration>,
}

impl Samples {
    /// Linux `OIS_READ_HALL_DATA_TO_UMD_SEM1217S`.
    #[must_use]
    pub fn decode(raw: &[u8; BATCH]) -> Self {
        let mut newest_first = [[0; 2]; HALLS];
        for (pair, b) in newest_first.iter_mut().zip(raw[4..].as_chunks::<4>().0) {
            *pair = [
                u16::from_le_bytes([b[0], b[1]]),
                u16::from_le_bytes([b[2], b[3]]),
            ];
        }
        let reported = raw[0] & 0xf;
        let ticks = u16::from_le_bytes([raw[2], raw[3]]);
        Self {
            newest_first,
            reported,
            age: (reported != 0 && ticks <= MAX_AGE).then(|| ns(u64::from(ticks) * 100 / 3)),
        }
    }

    /// Number of samples held.
    #[must_use]
    pub const fn len(&self) -> usize {
        let n = self.reported as usize;
        if n < HALLS { n } else { HALLS }
    }
    /// Nothing sampled since the last read.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.reported == 0
    }
    /// The chip had more than it can hand over.
    #[must_use]
    pub const fn overrun(&self) -> bool {
        self.reported as usize > HALLS
    }
    /// How far the samples lie before the read. Linux subtracts this
    /// from the time at the end of the transfer. None when the chip
    /// gives no usable value.
    #[must_use]
    pub const fn age(&self) -> Option<Duration> {
        self.age
    }
    /// Raw X and Y positions, the oldest first.
    pub fn halls(&self) -> impl Iterator<Item = [u16; 2]> + '_ {
        self.newest_first[..self.len()].iter().rev().copied()
    }
}

/// A one, in the format of the gains.
pub const UNITY: u32 = 0x3f80_0000;

/// Sole owner of the chip's address.
///
/// Focus and the calibration memory answer there too. Serialize any
/// other user of them with this, as Linux does with its merge mutex.
pub struct Controller {
    port: Port<Addr>,
    timeouts: Timeouts,
    /// The application's version is the one the caller expects.
    known: bool,
    loading: bool,
    /// The servo may be on.
    servo: bool,
    /// A request which clears itself may still be running.
    job: Option<Register>,
}

impl Controller {
    /// Check the widths and the bounds. No transfer.
    pub fn new(cfg: Config<Addr>, timeouts: Timeouts) -> Result<Self> {
        if cfg.offset != Width::U16 || cfg.value != Width::U8 {
            return Err(Invalid::Target.into());
        }
        let port = Port::new(cfg)?;
        cfg.writable(OIS_CONTROL.set(0))?;
        cfg.access(DATA, BATCH, Addressing::Single, false)?;
        cfg.poll(done(STORE, timeouts.job))?;
        cfg.poll(done(OIS_STATUS, timeouts.servo))?;
        Ok(Self {
            port,
            timeouts,
            known: false,
            loading: false,
            servo: false,
            job: None,
        })
    }

    /// `Streaming` means the servo is on.
    #[must_use]
    pub const fn state(&self) -> State {
        self.port.state()
    }
    /// The application's version was the expected one.
    #[must_use]
    pub const fn identified(&self) -> bool {
        self.known
    }
    /// An installation began and did not finish. The owner refuses all
    /// further use. Cut the power and start over with a new owner.
    #[must_use]
    pub const fn interrupted_update(&self) -> bool {
        self.loading
    }
    /// Whole application bytes sent by the latest installation.
    #[must_use]
    pub const fn transferred(&self) -> usize {
        self.port.progress().batch
    }

    const fn loader(&self) -> Loader {
        Loader {
            dialect: Dialect::Sem1217,
            bound: self.timeouts.servo,
            timeouts: self.timeouts.loader,
        }
    }

    fn check(&self, state: State) -> Result<()> {
        if self.state() == State::Gone {
            return Err(Error::Gone);
        }
        if self.loading || self.state() != state {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    fn identified_in(&self, state: State) -> Result<()> {
        self.check(state)?;
        if !self.known {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    /// Leave `Applying`, for `next` or for `Failed`.
    fn conclude<T, H: Diag + ?Sized>(&mut self, h: &H, r: Result<T>, next: State) -> Result<T> {
        match r {
            Ok(v) => {
                enter(h, &mut self.port.state, next);
                Ok(v)
            }
            Err(e) => Err(self.port.fail(h, e)),
        }
    }

    /// Wait until the chip has booted: either servo state will do.
    // linux: IsOISReady()
    async fn booted<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        let wait = Wait::Value(OIS_STATUS.offset);
        let mut poll = Paced::start(h, wait, self.timeouts.servo);
        loop {
            let raw = self.port.sample(b, h, self.port.cfg.target, OIS_STATUS);
            let raw = raw.await?;
            let status = raw as u8;
            if matches!(status, READY | RUNNING) {
                return poll.ready(Ok(status));
            }
            poll.not_yet(raw).await?;
        }
    }

    async fn probe<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        expected: Option<u32>,
    ) -> Result<Status> {
        let observed = self.loader().version(&self.port, b, h).await?;
        if let Some(expected) = expected
            && observed != expected
        {
            return Err(Fault::Version { expected, observed }.into());
        }
        let t = self.port.cfg.target;
        let stabilizer = if observed == 0 {
            self.port.sample(b, h, t, OIS_STATUS).await? as u8
        } else {
            self.booted(b, h).await?
        };
        Ok(Status {
            version: observed,
            focus: self.port.sample(b, h, t, AF_STATUS).await? as u8,
            stabilizer,
        })
    }

    /// Read the version and both servo states. Nothing is written.
    ///
    /// With `expected`, the version of the application known to be on
    /// the module, any other version fails and the servo stays out of
    /// reach. Without it, only [`Self::install`] can follow.
    pub async fn start<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        expected: Option<u32>,
    ) -> Result<Status> {
        if expected == Some(0) {
            return Err(Invalid::Value(0).into());
        }
        if self.state() == State::Attached {
            self.check(State::Attached)?;
        } else {
            self.check(State::Stopped)?;
        }
        self.known = false;
        self.port.start(b, h).await?;
        self.port.applying(h);
        let r = self.probe(b, h, expected).await;
        let status = self.conclude(h, r, State::Ready)?;
        self.known = expected.is_some();
        self.servo = self.known && status.stabilizer != READY;
        Ok(status)
    }

    /// Program `app` unless its version is installed, then wait until
    /// it has booted.
    ///
    /// The caller answers for the image, for the decision to write it
    /// to this chip, and for steady power. Both servos are switched off
    /// first. Do not cancel: see [`Self::interrupted_update`].
    // linux: sem1217s_fw_download()
    pub async fn install<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        app: Application<'_>,
        payload: Payload,
        scratch: &mut [u8],
    ) -> Result<Outcome> {
        Loader::check(&self.port, payload, scratch)?;
        self.check(State::Ready)?;
        self.known = false;
        self.port.applying(h);
        let loader = self.loader();
        let link = (&mut *b, h);
        let r = loader
            .update(
                &mut self.port,
                &mut self.loading,
                link,
                app.0,
                (payload, scratch),
            )
            .await;
        let outcome = r.map_err(|e| self.port.fail(h, e))?;
        self.loading = false;
        let r = self.booted(b, h).await;
        let status = self.conclude(h, r, State::Ready)?;
        self.known = true;
        self.servo = status != READY;
        Ok(outcome)
    }

    const fn reads(&self, status: u8) -> Poll {
        Poll {
            reg: OIS_STATUS,
            mask: 0xff,
            expected: status as u32,
            bound: self.timeouts.servo,
        }
    }

    async fn off<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.servo {
            // Just after a cancelled enable the status may still read
            // ready, so it cannot excuse the write.
            let t = self.port.cfg.target;
            self.port.put(b, h, t, OIS_CONTROL.set(0)).await?;
            self.port.poll(b, h, t, self.reads(READY)).await?;
            self.servo = false;
        } else {
            let gate = (OIS_CONTROL, OIS_STATUS);
            self.loader().off(&self.port, b, h, gate).await?;
        }
        Ok(())
    }

    async fn on<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        servo: Servo,
    ) -> Result<()> {
        self.off(b, h).await?;
        let t = self.port.cfg.target;
        let value = match servo {
            Servo::Center => 3,
            Servo::Correct(mode) => {
                let op = MODE.set(u32::from(mode.raw()));
                self.port.put(b, h, t, op).await?;
                1
            }
        };
        self.servo = true;
        self.port.put(b, h, t, OIS_CONTROL.set(value)).await?;
        match servo {
            Servo::Center => self.booted(b, h).await.map(drop),
            Servo::Correct(_) => self.port.poll(b, h, t, self.reads(RUNNING)).await,
        }
    }

    /// Switch the servo on, from off, and wait until it runs. To change
    /// the mode, [`Self::disable`] it first. What the status becomes
    /// after [`Servo::Center`] is not published: either state will do.
    // linux: SEM1217S_Gyro_gain_set()
    pub async fn enable<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        servo: Servo,
    ) -> Result<()> {
        self.identified_in(State::Ready)?;
        self.port.applying(h);
        let r = self.on(b, h, servo).await;
        self.conclude(h, r, State::Streaming)
    }

    /// Switch the servo off and wait until it is.
    pub async fn disable<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.identified_in(State::Streaming)?;
        self.port.applying(h);
        let r = self.off(b, h).await;
        self.conclude(h, r, State::Ready)
    }

    /// Make a request which clears itself, and fail on any of `errors`.
    async fn request<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        (reg, first): (Register, Duration),
        errors: u16,
    ) -> Result<()> {
        self.off(b, h).await?;
        let t = self.port.cfg.target;
        let mut op = reg.set(1);
        op.delay = first;
        self.job = Some(reg);
        self.port.put(b, h, t, op).await?;
        self.port
            .poll(b, h, t, done(reg, self.timeouts.job))
            .await?;
        self.job = None;
        let error = u16::from_le_bytes(bytes(&self.port, b, h, ERROR).await?);
        if error & errors != 0 {
            return Err(Fault::Stabilizer(error).into());
        }
        Ok(())
    }

    /// Measure the gyro's offsets with the servo off and the phone at
    /// rest. Returns them as [`Self::offsets`] does. They are lost with
    /// the power unless [`Self::store`] follows, as it does in Linux.
    // linux: SEM1217S_Gyro_offset_cal()
    pub async fn calibrate<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<[u16; 2]> {
        self.identified_in(State::Ready)?;
        self.port.applying(h);
        let job = (CALIBRATE, self.timeouts.calibrate);
        let r = self.request(b, h, job, ERROR_CALIBRATE).await;
        self.conclude(h, r, State::Ready)?;
        self.offsets(b, h).await
    }

    /// Write the offsets and gains to the chip's flash. This wears it,
    /// and replaces the factory's values. Keep the power on until this
    /// or [`Self::stop`] has returned.
    // linux: SEM1217S_Store_OIS_Cal_Data(), SEM1217S_WriteGyroGainToFlash()
    pub async fn store<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.identified_in(State::Ready)?;
        self.port.applying(h);
        let job = (STORE, self.timeouts.store);
        let r = self.request(b, h, job, ERROR_STORE).await;
        self.conclude(h, r, State::Ready)
    }

    fn readable(&self) -> Result<()> {
        self.port.usable()?;
        self.identified_in(self.state())
    }

    /// Raw gyro offsets, X then Y.
    pub async fn offsets<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<[u16; 2]> {
        self.readable()?;
        let r = bytes::<4, _, _>(&self.port, b, h, OFFSETS).await;
        let raw = r.map_err(|e| self.port.fail(h, e))?;
        Ok([
            u16::from_le_bytes([raw[0], raw[1]]),
            u16::from_le_bytes([raw[2], raw[3]]),
        ])
    }

    /// Gyro gains, X then Y, as the bits of single-precision numbers.
    pub async fn gains<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<[u32; 2]> {
        self.readable()?;
        let mut out = [0; 2];
        for (gain, at) in out.iter_mut().zip([GAINS, GAINS + 4]) {
            let r = bytes(&self.port, b, h, at).await;
            *gain = u32::from_le_bytes(r.map_err(|e| self.port.fail(h, e))?);
        }
        Ok(out)
    }

    async fn write_gains<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        gains: [u32; 2],
    ) -> Result<()> {
        let t = self.port.cfg.target;
        for (gain, (at, latch)) in gains.into_iter().zip([(GAINS, 2), (GAINS + 4, 4)]) {
            for (at, byte) in (at..).zip(gain.to_le_bytes()) {
                let op = Register::new(at, Width::U8).set(u32::from(byte));
                self.port.put(b, h, t, op).await?;
            }
            self.port.put(b, h, t, CALIBRATE.set(latch)).await?;
        }
        Ok(())
    }

    /// Set the gyro gains, X then Y, as the bits of single-precision
    /// numbers. Infinity and NaN are refused. As in Linux the servo is
    /// on. Linux skips the write when both are [`UNITY`], here the
    /// caller decides.
    // linux: SEM1217S_Gyro_gain_set()
    pub async fn set_gains<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        gains: [u32; 2],
    ) -> Result<()> {
        if gains.iter().any(|g| !finite(*g)) {
            return Err(Invalid::Gain.into());
        }
        self.identified_in(State::Streaming)?;
        self.port.applying(h);
        let r = self.write_gains(b, h, gains).await;
        self.conclude(h, r, State::Streaming)
    }

    /// Read the Hall samples taken since the last call, and the time at
    /// which the transfer ended.
    // linux: OIS_READ_HALL_DATA_TO_UMD_SEM1217S()
    pub async fn samples<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<(Samples, Instant)> {
        self.readable()?;
        let mut raw = [0; BATCH];
        let window = Window {
            target: self.port.cfg.target,
            offset: DATA,
            addressing: Addressing::Single,
        };
        self.port.progress = crate::Progress::default();
        let r = self.port.read_batch(b, h, window, &mut raw).await;
        r.map_err(|e| self.port.fail(h, e))?;
        Ok((Samples::decode(&raw), h.now()))
    }

    async fn release<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(reg) = self.job {
            let t = self.port.cfg.target;
            let idle = done(reg, self.timeouts.job);
            self.port.poll(b, h, t, idle).await?;
            self.job = None;
        }
        if self.servo {
            self.off(b, h).await?;
        }
        Ok(())
    }

    /// Wait for a request which may still be running, and switch the
    /// servo off. The way back from an error or a cancelled call, and
    /// to be retried until it succeeds before the power is cut. Writes
    /// nothing to a chip that was never identified.
    pub async fn stop<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.check(self.state())?;
        enter(h, &mut self.port.state, State::Applying);
        let r = self.release(b, h).await;
        self.conclude(h, r, State::Stopped)
    }
}

/// The request bit of `reg` has cleared.
const fn done(reg: Register, bound: Bound) -> Poll {
    Poll {
        reg,
        mask: 1,
        expected: 0,
        bound,
    }
}

const fn finite(gain: u32) -> bool {
    gain & 0x7f80_0000 != 0x7f80_0000
}

#[cfg(kani)]
mod proofs {
    use super::*;

    /// Every buffer decodes, within the ten samples it holds, and the
    /// age stays below what sixteen bits of ticks can say.
    #[kani::proof]
    #[kani::unwind(12)]
    fn samples_decode() {
        let raw: [u8; BATCH] = kani::any();
        let s = Samples::decode(&raw);
        let count = usize::from(raw[0] & 0xf);
        assert_eq!(s.len(), count.min(HALLS));
        assert_eq!(s.overrun(), count > HALLS);
        assert_eq!(s.is_empty(), count == 0);
        if let Some(age) = s.age() {
            assert!(count != 0);
            assert!(age <= ms(2));
        }
        let at: usize = kani::any();
        kani::assume(at < HALLS);
        let word = |i: usize| u16::from_le_bytes([raw[i], raw[i + 1]]);
        assert_eq!(s.newest_first[at], [word(4 + 4 * at), word(6 + 4 * at)]);
    }

    /// The refused gains are exactly the infinities and NaNs.
    #[kani::proof]
    fn gains_are_finite() {
        let bits: u32 = kani::any();
        assert_eq!(finite(bits), f32::from_bits(bits).is_finite());
        assert!(finite(UNITY));
    }
}
