//! Shared AF and OIS service port for the SEM1215 protocol.
//!
//! Xiaomi `Sem1215.h` and `cam_sem1215_ois_fw_download` describe
//! controller shutdown, the application header, data port and checks.
//! A separate idle service call is the only path to programming.
//! The caller supplies a verified image for the exact hardware.

use super::{
    Actuator, Drive,
    split::{AF_CONTROL, AF_STATUS},
};
use crate::{
    Addressing, Bus, Controller, Error, Fault, Invalid, Poll, Register, Result, State, Unsupported,
    Width, io::Window,
};
use core::time::Duration;
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait::delay};
use i2c::Addr;

/// Fixed loader delays, independent of the servo readiness poll.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Enter the application loader.
    pub enable: Duration,
    /// Program one complete payload.
    pub payload: Duration,
    /// Verify the application checksum.
    pub verify: Duration,
    /// Boot the installed application.
    pub reboot: Duration,
}
impl Timeouts {
    /// Linux SEM1215S application-loader delays.
    pub const LINUX: Self = Self {
        enable: ms(60),
        payload: ms(20),
        verify: ms(200),
        reboot: ms(200),
    };
}

const OIS_CONTROL: Register = Register::new(0x0000, Width::U8);
const OIS_STATUS: Register = Register::new(0x0001, Width::U8);
const CONTROL: Register = Register::new(0x1000, Width::U8);
const ERROR: Register = Register::new(0x1001, Width::U8);
const CHECKSUM: Register = Register::new(0x1002, Width::U16);
const VERSION: Register = Register::new(0x1008, Width::U32);
const DATA: u32 = 0x1100;

/// Complete SEM1215 application size in bytes.
pub const APP_BYTES: usize = 32 * 1024;

/// Application data per individual I²C message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Payload {
    /// 32 bytes.
    Bytes32 = 1,
    /// 64 bytes.
    Bytes64 = 3,
    /// 128 bytes.
    Bytes128 = 5,
    /// 256 bytes.
    Bytes256 = 7,
}
impl Payload {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u8) -> Option<Self> {
        Some(match value {
            1 => Self::Bytes32,
            3 => Self::Bytes64,
            5 => Self::Bytes128,
            7 => Self::Bytes256,
            _ => return None,
        })
    }

    /// Number of data bytes per message excluding the register offset.
    #[must_use]
    pub const fn bytes(self) -> usize {
        32 << ((self as u8) >> 1)
    }

    /// Minimum caller staging space, including the register offset.
    #[must_use]
    pub const fn staging(self) -> usize {
        self.bytes() + 2
    }
}

/// One complete externally authenticated image. The checksum detects
/// transmission errors only. It provides no authenticity guarantee.
#[derive(Clone, Copy)]
pub struct Application<'a> {
    bytes: &'a [u8; APP_BYTES],
    version: u32,
    checksum: u16,
}

impl<'a> Application<'a> {
    /// Validate the exact length and extract the application version.
    /// A zero version designates a controller without an application.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let bytes: &[u8; APP_BYTES] = bytes.try_into().map_err(|_| Invalid::Length(bytes.len()))?;
        let at = APP_BYTES - 12;
        let version = u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]]);
        if version == 0 {
            return Err(Invalid::Value(version).into());
        }
        let checksum = bytes
            .as_chunks::<2>()
            .0
            .iter()
            .fold(0u16, |sum, p| accumulate(sum, p[0], p[1]));
        Ok(Self {
            bytes,
            version,
            checksum,
        })
    }

    /// Little-endian version stored twelve bytes before the end.
    #[must_use]
    pub const fn version(self) -> u32 {
        self.version
    }

    /// Sixteen-bit sum of little-endian application words.
    #[must_use]
    pub const fn checksum(self) -> u16 {
        self.checksum
    }
}

#[inline]
const fn accumulate(sum: u16, low: u8, high: u8) -> u16 {
    sum.wrapping_add(u16::from_le_bytes([low, high]))
}

/// Observed processor and servo status bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Status {
    /// Installed application version, zero when absent.
    pub version: u32,
    /// Raw AF status. One is idle and two is active.
    pub focus: u8,
    /// Raw OIS status. One is idle.
    pub stabilizer: u8,
}

/// Result of an explicit installation request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// Already at this version. No status or update writes occurred.
    Current,
    /// Controller reset and version readback matched the image.
    Installed {
        /// Version before installation.
        previous: u32,
    },
}

/// Exclusive loan of the combined target. The actuator cannot accept
/// focus commands while an operation on this loan is in progress.
pub struct Service<'a> {
    ctrl: &'a mut Controller<Addr>,
    loading: &'a mut bool,
    bound: Bound,
    timeouts: Timeouts,
}

impl Actuator<Addr> {
    /// Borrow the service port of a split-register SEM1215S actuator.
    pub fn sem1215_service(&mut self) -> Result<Service<'_>> {
        self.sem1215_with_timeouts(Timeouts::LINUX)
    }

    /// Borrow the same service with explicit firmware programming delays.
    /// Servo readiness still uses the actuator's own polling bound.
    pub fn sem1215_with_timeouts(&mut self, timeouts: Timeouts) -> Result<Service<'_>> {
        let Drive::Sem1215s(bound) = self.drive else {
            return Err(Unsupported::Control.into());
        };
        Ok(Service {
            ctrl: &mut self.controller,
            loading: &mut self.loading,
            bound,
            timeouts,
        })
    }
}

impl Service<'_> {
    /// Immutable application-loader timing.
    #[must_use]
    pub const fn timeouts(&self) -> Timeouts {
        self.timeouts
    }
    /// Number of complete payload bytes sent in the latest update.
    /// A failed transfer may also have reached the peripheral.
    #[must_use]
    pub const fn transferred(&self) -> usize {
        self.ctrl.progress().batch
    }

    async fn acquire<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        idle: bool,
    ) -> Result<()> {
        if self.ctrl.state() == State::Gone {
            return Err(Error::Gone);
        }
        if *self.loading {
            return Err(Invalid::State.into());
        }
        self.ctrl.config().readable(VERSION)?;
        match self.ctrl.state() {
            State::Stopped | State::Attached => self.ctrl.start(b, h).await,
            State::Streaming if !idle => Ok(()),
            State::Ready => Ok(()),
            State::Gone => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }

    /// Read the version and both servo states without shutting down AF.
    pub async fn status<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Status> {
        self.acquire(b, h, false).await?;
        Ok(Status {
            version: self.ctrl.read(b, h, VERSION).await?.swap_bytes(),
            focus: self.ctrl.read(b, h, AF_STATUS).await? as u8,
            stabilizer: self.ctrl.read(b, h, OIS_STATUS).await? as u8,
        })
    }

    async fn off<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let t = self.ctrl.cfg.target;
        for (control, reg) in [(OIS_CONTROL, OIS_STATUS), (AF_CONTROL, AF_STATUS)] {
            if self.ctrl.sample(b, h, t, reg).await? != 1 {
                self.ctrl.put(b, h, t, control.set(0)).await?;
                self.ctrl
                    .poll(
                        b,
                        h,
                        t,
                        Poll {
                            reg,
                            mask: 0xff,
                            expected: 1,
                            bound: self.bound,
                        },
                    )
                    .await?;
            }
        }
        Ok(())
    }

    /// Shut down both servos after parking. An active lens must first
    /// be parked with [`Actuator::stop`].
    pub async fn quiesce<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.acquire(b, h, true).await?;
        self.ctrl.applying(h);
        self.off(b, h).await.map_err(|e| self.ctrl.fail(h, e))?;
        enter(h, &mut self.ctrl.state, State::Ready);
        Ok(())
    }

    /// Explicitly install an application if its version differs.
    ///
    /// The caller is responsible for update authorization, authenticity,
    /// compatibility, rollback policy and continuous power. Park the
    /// lens first. Do not cancel an update. After interruption or a
    /// failed programming operation apply the vendor recovery procedure
    /// before reattaching. Never resume a partial message sequence.
    pub async fn install<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        app: Application<'_>,
        payload: Payload,
        scratch: &mut [u8],
    ) -> Result<Outcome> {
        self.ctrl
            .cfg
            .access(DATA, payload.bytes(), Addressing::Single, true)?;
        if scratch.len() < payload.staging() {
            return Err(Invalid::Buffers {
                output: 0,
                scratch: payload.staging(),
            }
            .into());
        }
        self.acquire(b, h, true).await?;
        self.ctrl.applying(h);
        let result = self
            .update(b, h, app, payload, scratch)
            .await
            .map_err(|e| self.ctrl.fail(h, e))?;
        *self.loading = false;
        enter(h, &mut self.ctrl.state, State::Stopped);
        Ok(result)
    }

    async fn update<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        app: Application<'_>,
        payload: Payload,
        scratch: &mut [u8],
    ) -> Result<Outcome> {
        let t = self.ctrl.cfg.target;
        let previous = self.ctrl.sample(b, h, t, VERSION).await?.swap_bytes();
        if previous == app.version {
            return Ok(Outcome::Current);
        }
        if previous != 0 {
            self.off(b, h).await?;
        }

        *self.loading = true;
        let mut enable = CONTROL.set(payload as u32);
        enable.delay = self.timeouts.enable;
        self.ctrl.put(b, h, t, enable).await?;

        for bytes in app.bytes.chunks_exact(payload.bytes()) {
            let window = Window {
                target: t,
                offset: DATA,
                addressing: Addressing::Port,
            };
            self.ctrl.write_batch(b, h, window, bytes, scratch).await?;
            delay(h, self.timeouts.payload).await;
        }

        // Scalar transport is big endian. These two fields are LE.
        let mut finish = CHECKSUM.set(u32::from(app.checksum.swap_bytes()));
        finish.delay = self.timeouts.verify;
        self.ctrl.put(b, h, t, finish).await?;
        let observed = (self.ctrl.sample(b, h, t, CHECKSUM).await? as u16).swap_bytes();
        let error = self.ctrl.sample(b, h, t, ERROR).await? as u8;
        if error != 0 {
            return Err(Fault::Update(error).into());
        }
        if observed != app.checksum {
            return Err(Fault::Checksum {
                expected: app.checksum,
                observed,
            }
            .into());
        }
        let mut reset = CONTROL.set(0x80);
        reset.delay = self.timeouts.reboot;
        self.ctrl.put(b, h, t, reset).await?;
        let observed = self.ctrl.sample(b, h, t, VERSION).await?.swap_bytes();
        if observed != app.version {
            return Err(Fault::Version {
                expected: app.version,
                observed,
            }
            .into());
        }
        Ok(Outcome::Installed { previous })
    }
}

#[cfg(kani)]
mod proofs {
    use super::*;

    #[kani::proof]
    fn payload_divides_image() {
        let code: u8 = kani::any();
        if let Some(p) = Payload::from_raw(code) {
            assert!(matches!(p.bytes(), 32 | 64 | 128 | 256));
            assert_eq!(APP_BYTES % p.bytes(), 0);
            assert_eq!(p.staging(), p.bytes() + 2);
        }
    }
    #[kani::proof]
    fn checksum_word() {
        let sum: u16 = kani::any();
        let data: u16 = kani::any();
        let [a, b] = data.to_le_bytes();
        let next = accumulate(sum, a, b);
        assert_eq!(u32::from(next), (u32::from(sum) + u32::from(data)) & 0xffff);
    }
}
