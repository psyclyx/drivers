//! LC898128 optical stabilization commands and startup diagnostics.
//!
//! `Ois.h`, `OisLc898128.h` and `OisCmd.c` define 32-bit command
//! words on 16-bit I²C addresses. The indirect port selects a DSP I/O
//! register. The status command exposes an initialization bit which
//! stays set while an asynchronous command is in progress.
//!
//! The caller provides a compatible running application, power,
//! calibration and the mechanical operating limits. No flash access
//! or calibration adjustment is performed here.

use crate::{
    Bus, Config, Controller as Port, Error, Fault, Invalid, Poll, Register, Result, State, Width,
    Write,
};
use hw::{Bound, Diag, Sleep, lifecycle::enter};
use i2c::Addr;

const fn word(offset: u32) -> Register {
    Register::new(offset, Width::U32)
}
const IO_ADDRESS: Register = word(0xc000);
const IO_DATA: Register = word(0xd000);
const STATUS: Register = word(0xf100);
const STANDBY: Register = word(0xf019);
const ROM_INFO: u32 = 0x00e0_50d4;
const FS_CONTROL: u32 = 0x00d0_1008;

/// Active Hall servos after the centering command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Axes {
    /// Disable both servos.
    Off = 0,
    /// X only.
    X = 1,
    /// Y only.
    Y = 2,
    /// Both horizontal and vertical.
    Both = 3,
}
impl Axes {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Off,
            1 => Self::X,
            2 => Self::Y,
            3 => Self::Both,
            _ => return None,
        })
    }
}

/// Capture or preview response selected in the DSP.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Mode {
    /// Movie recording.
    Movie = 0,
    /// Still photography.
    Still = 1,
    /// Movie preview 1.
    MoviePreview1 = 2,
    /// Still preview 1.
    StillPreview1 = 3,
    /// Movie preview 2.
    MoviePreview2 = 4,
    /// Still preview 2.
    StillPreview2 = 5,
    /// Movie preview 3.
    MoviePreview3 = 6,
    /// Still preview 3.
    StillPreview3 = 7,
}
impl Mode {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Movie,
            1 => Self::Still,
            2 => Self::MoviePreview1,
            3 => Self::StillPreview1,
            4 => Self::MoviePreview2,
            5 => Self::StillPreview2,
            6 => Self::MoviePreview3,
            7 => Self::StillPreview3,
            _ => return None,
        })
    }
}

/// One operation with a completion handshake.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// Return the selected axes to center.
    Center(Axes),
    /// Enable or disable pan/tilt detection.
    PanTilt(bool),
    /// Change the capture profile.
    Mode(Mode),
    /// Enable or disable the DSP SSC feature.
    Ssc(bool),
    /// Enable correction with optional filter history and drift cancellation.
    Enable {
        /// Keep the previous delay line.
        retain: bool,
        /// Force drift offset cancellation.
        drift: bool,
    },
    /// Suspend correction without discarding calculation state.
    Pause,
    /// Disable correction.
    Disable,
}

impl Command {
    /// Register and command word. The owner also waits for completion.
    #[must_use]
    #[inline]
    pub const fn encode(self) -> Write {
        match self {
            Self::Center(axes) => word(0xf010).set(axes as u32),
            Self::PanTilt(on) => word(0xf011).set(on as u32),
            Self::Mode(mode) => word(0xf013).set(mode as u32),
            Self::Ssc(on) => word(0xf01c).set(on as u32),
            Self::Enable { retain, drift } => {
                word(0xf012).set(1 | ((retain as u32) << 1) | ((drift as u32) << 2))
            }
            Self::Pause => word(0xf012).set(8),
            Self::Disable => word(0xf012).set(0),
        }
    }

    fn next(self, old: State) -> State {
        match self {
            Self::Enable { .. } => State::Streaming,
            Self::Pause | Self::Disable => State::Ready,
            _ => old,
        }
    }
}

/// Application and calibration metadata returned after ROM startup.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Info {
    /// Application vendor.
    pub vendor: u8,
    /// Application user.
    pub user: u8,
    /// Module model.
    pub model: u8,
    /// Application version.
    pub version: u8,
    /// Calibration identifier.
    pub calibration: u8,
    /// Application sub-version.
    pub revision: u8,
    /// Actuator type.
    pub actuator: u8,
    /// Gyroscope type.
    pub gyro: u8,
}

impl Info {
    /// Decode the version and calibration words in bus order.
    #[must_use]
    #[inline]
    pub const fn decode(first: u32, second: u32) -> Self {
        let [vendor, user, model, version] = first.to_be_bytes();
        let [calibration, revision, actuator, gyro] = second.to_be_bytes();
        Self {
            vendor,
            user,
            model,
            version,
            calibration,
            revision,
            actuator,
            gyro,
        }
    }
}

/// Power state established by the caller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Entry {
    /// The external power/reset sequence has started the DSP.
    Booted,
    /// Restore sampling control and exit standby.
    Wake,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Release {
    None,
    Correction,
    Ssc,
    Servos,
    Power,
    Acknowledge,
}

/// Sole owner of the indirect I/O selector and stabilization commands.
pub struct Controller {
    port: Port<Addr>,
    idle: Poll,
    release: Release,
    use_ssc: bool,
}

impl Controller {
    /// Validate 16-bit offsets, 32-bit words and a bounded status poll.
    pub fn new(cfg: Config<Addr>, bound: Bound) -> Result<Self> {
        if cfg.offset != Width::U16 || cfg.value != Width::U32 {
            return Err(Invalid::Target.into());
        }
        let port = Port::new(cfg)?;
        cfg.writable(STANDBY.set(1))?;
        let idle = Poll {
            reg: STATUS,
            mask: 1 << 24,
            expected: 0,
            bound,
        };
        cfg.poll(idle)?;
        Ok(Self {
            port,
            idle,
            release: Release::None,
            use_ssc: false,
        })
    }

    /// `Streaming` indicates an acknowledged correction enable.
    #[must_use]
    pub const fn state(&self) -> State {
        self.port.state()
    }

    /// Number of acknowledged commands in the latest batch.
    #[must_use]
    pub const fn completed(&self) -> usize {
        self.port.progress().completed
    }

    async fn ready<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.port.poll(b, h, self.port.cfg.target, self.idle).await
    }

    async fn send<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        op: Write,
    ) -> Result<()> {
        self.port.put(b, h, self.port.cfg.target, op).await?;
        self.ready(b, h).await
    }

    async fn boot<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        entry: Entry,
    ) -> Result<Info> {
        let t = self.port.cfg.target;
        if entry == Entry::Wake {
            self.release = Release::Power;
            self.port.put(b, h, t, IO_ADDRESS.set(FS_CONTROL)).await?;
            self.port.put(b, h, t, IO_DATA.set(0x90)).await?;
            self.port.put(b, h, t, STANDBY.set(0)).await?;
        }
        self.ready(b, h).await?;
        self.port.put(b, h, t, IO_ADDRESS.set(ROM_INFO)).await?;
        let observed = self.port.sample(b, h, t, IO_DATA).await? & 0xff;
        if observed != 0x0a {
            return Err(Fault::Identity {
                expected: 0x0a,
                observed,
            }
            .into());
        }
        self.release = Release::Correction;
        let first = self.port.sample(b, h, t, word(0x8000)).await?;
        let second = self.port.sample(b, h, t, word(0x8004)).await?;
        Ok(Info::decode(first, second))
    }

    /// Probe the optional caller-selected ID, confirm that ROM reached
    /// the application and decode the installed module metadata.
    pub async fn start<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        entry: Entry,
    ) -> Result<Info> {
        match self.state() {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => {}
            _ => return Err(Invalid::State.into()),
        }
        self.port.start(b, h).await?;
        self.port.applying(h);
        let info = self
            .boot(b, h, entry)
            .await
            .map_err(|e| self.port.fail(h, e))?;
        enter(h, &mut self.port.state, State::Ready);
        Ok(info)
    }

    /// Return the two raw signed X/Y gyro gain words in calibration RAM.
    pub async fn gyro_gains<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<[i32; 2]> {
        Ok([
            self.port.read(b, h, word(0x8064)).await?.cast_signed(),
            self.port.read(b, h, word(0x8068)).await?.cast_signed(),
        ])
    }

    /// Submit in order. Wait after every command before touching the
    /// next register. After cancellation or failure use [`Self::stop`].
    pub async fn apply<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        commands: &[Command],
    ) -> Result<()> {
        let mut state = self.port.usable()?;
        self.port.applying(h);
        for &cmd in commands {
            if cmd == Command::Ssc(true) {
                self.use_ssc = true;
            }
            self.send(b, h, cmd.encode())
                .await
                .map_err(|e| self.port.fail(h, e))?;
            if cmd == Command::Ssc(false) {
                self.use_ssc = false;
            }
            state = cmd.next(state);
            self.port.progress.completed += 1;
        }
        enter(h, &mut self.port.state, state);
        Ok(())
    }

    async fn release<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.release != Release::None {
            self.ready(b, h).await?;
        }
        while self.release != Release::None {
            self.release = match self.release {
                Release::Correction => {
                    self.send(b, h, Command::Disable.encode()).await?;
                    if self.use_ssc {
                        Release::Ssc
                    } else {
                        Release::Servos
                    }
                }
                Release::Ssc => {
                    self.send(b, h, Command::Ssc(false).encode()).await?;
                    self.use_ssc = false;
                    Release::Servos
                }
                Release::Servos => {
                    self.send(b, h, Command::Center(Axes::Off).encode()).await?;
                    Release::Power
                }
                Release::Power => {
                    self.port
                        .put(b, h, self.port.cfg.target, STANDBY.set(1))
                        .await?;
                    // On cancellation during this wait retry just the
                    // acknowledgement, not a second standby request.
                    self.release = Release::Acknowledge;
                    self.ready(b, h).await?;
                    Release::None
                }
                Release::Acknowledge | Release::None => Release::None,
            };
        }
        Ok(())
    }

    /// Wait out a pending command, disable stabilization, release the
    /// servos and enter standby. An interrupted stop can be resumed.
    pub async fn stop<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state() == State::Gone {
            return Err(Error::Gone);
        }
        enter(h, &mut self.port.state, State::Applying);
        self.release(b, h).await.map_err(|e| self.port.fail(h, e))?;
        enter(h, &mut self.port.state, State::Stopped);
        Ok(())
    }
}
