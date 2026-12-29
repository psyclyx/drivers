//! What the SEM1215 and the SEM1217S have in common: the application
//! loader at 0x1000 and the two servo gates.
//!
//! Xiaomi `cam_sem1215_ois_fw_download` and Oplus `sem1217s_fw_download`
//! run the same sequence with the same delays. They differ in the size
//! of the application, in how the version is read, and in the checksum:
//! only the first is known to read it back.

use crate::{
    Addressing, Bus, Controller, Fault, Invalid, Poll, Register, Result, Width, io::Window,
};
use core::time::Duration;
use hw::{Bound, Diag, Sleep, time::ms, wait::delay};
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
    /// Linux application-loader delays, the same for both chips.
    pub const LINUX: Self = Self {
        enable: ms(60),
        payload: ms(20),
        verify: ms(200),
        reboot: ms(200),
    };
}

pub(crate) const OIS_CONTROL: Register = Register::new(0x0000, Width::U8);
pub(crate) const OIS_STATUS: Register = Register::new(0x0001, Width::U8);
pub(crate) const AF_CONTROL: Register = Register::new(0x0200, Width::U8);
pub(crate) const AF_STATUS: Register = Register::new(0x0201, Width::U8);
const CONTROL: Register = Register::new(0x1000, Width::U8);
const ERROR: Register = Register::new(0x1001, Width::U8);
const CHECKSUM: Register = Register::new(0x1002, Width::U16);
pub(crate) const VERSION: Register = Register::new(0x1008, Width::U32);
pub(crate) const DATA: u32 = 0x1100;

/// A servo which is off and ready.
pub(crate) const READY: u8 = 1;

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

/// One complete externally authenticated image of `N` bytes. The
/// checksum detects transmission errors only. It provides no
/// authenticity guarantee.
#[derive(Clone, Copy)]
pub struct Image<'a, const N: usize> {
    bytes: &'a [u8; N],
    version: u32,
    checksum: u16,
}

impl<'a, const N: usize> Image<'a, N> {
    /// Validate the exact length and extract the application version.
    /// A zero version designates a controller without an application.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let bytes: &[u8; N] = bytes.try_into().map_err(|_| Invalid::Length(bytes.len()))?;
        let Some(&[a, b, c, d, ..]) = bytes.last_chunk::<12>() else {
            return Err(Invalid::Length(N).into());
        };
        let version = u32::from_le_bytes([a, b, c, d]);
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

    /// The last four bytes, after the version and one other word.
    pub(crate) fn mark(self) -> [u8; 4] {
        self.bytes.last_chunk().copied().unwrap_or_default()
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

/// Accesses which differ between the published drivers.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Dialect {
    /// Word reads, and a checksum register which reads back.
    Sem1215,
    /// One transfer per byte. Only the loader's error byte is checked.
    Sem1217,
}

/// Read ascending bytes in one transfer each.
pub(crate) async fn bytes<const N: usize, B, H>(
    ctrl: &Controller<Addr>,
    b: &mut B,
    h: &H,
    offset: u32,
) -> Result<[u8; N]>
where
    B: Bus<Addr> + ?Sized,
    H: Sleep + Diag + ?Sized,
{
    let mut out = [0; N];
    for (at, byte) in (offset..).zip(&mut out) {
        let reg = Register::new(at, Width::U8);
        *byte = ctrl.sample(b, h, ctrl.cfg.target, reg).await? as u8;
    }
    Ok(out)
}

/// The loader's protocol and timing.
#[derive(Clone, Copy)]
pub(crate) struct Loader {
    pub dialect: Dialect,
    /// A servo's change to ready after it is switched off.
    pub bound: Bound,
    pub timeouts: Timeouts,
}

impl Loader {
    /// Check the payload and the staging space without any transfer.
    pub(crate) fn check(ctrl: &Controller<Addr>, payload: Payload, scratch: &[u8]) -> Result<()> {
        ctrl.cfg
            .access(DATA, payload.bytes(), Addressing::Single, true)?;
        if scratch.len() < payload.staging() {
            return Err(Invalid::Buffers {
                output: 0,
                scratch: payload.staging(),
            }
            .into());
        }
        Ok(())
    }

    pub(crate) async fn version<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        ctrl: &Controller<Addr>,
        b: &mut B,
        h: &H,
    ) -> Result<u32> {
        match self.dialect {
            // Scalar transport is big endian. The field is LE.
            Dialect::Sem1215 => {
                let raw = ctrl.sample(b, h, ctrl.cfg.target, VERSION).await?;
                Ok(raw.swap_bytes())
            }
            Dialect::Sem1217 => bytes(ctrl, b, h, VERSION.offset)
                .await
                .map(u32::from_le_bytes),
        }
    }

    /// Switch one servo off unless it is, and confirm that it is.
    pub(crate) async fn off<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        ctrl: &Controller<Addr>,
        b: &mut B,
        h: &H,
        (control, reg): (Register, Register),
    ) -> Result<()> {
        let t = ctrl.cfg.target;
        if ctrl.sample(b, h, t, reg).await? != u32::from(READY) {
            ctrl.put(b, h, t, control.set(0)).await?;
            let ready = Poll {
                reg,
                mask: 0xff,
                expected: u32::from(READY),
                bound: self.bound,
            };
            ctrl.poll(b, h, t, ready).await?;
        }
        Ok(())
    }

    /// Both servos, the stabilizer first.
    pub(crate) async fn quiet<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        ctrl: &Controller<Addr>,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.off(ctrl, b, h, (OIS_CONTROL, OIS_STATUS)).await?;
        self.off(ctrl, b, h, (AF_CONTROL, AF_STATUS)).await
    }

    /// Program `app` unless its version is installed. `loading` is set
    /// before the first loader command and left set for the caller.
    pub(crate) async fn update<const N: usize, B, H>(
        self,
        ctrl: &mut Controller<Addr>,
        loading: &mut bool,
        (b, h): (&mut B, &H),
        app: Image<'_, N>,
        (payload, scratch): (Payload, &mut [u8]),
    ) -> Result<Outcome>
    where
        B: Bus<Addr> + ?Sized,
        H: Sleep + Diag + ?Sized,
    {
        let t = ctrl.cfg.target;
        let previous = self.version(ctrl, b, h).await?;
        if previous == app.version {
            return Ok(Outcome::Current);
        }
        if previous != 0 {
            self.quiet(ctrl, b, h).await?;
        }

        *loading = true;
        let mut enable = CONTROL.set(payload as u32);
        enable.delay = self.timeouts.enable;
        ctrl.put(b, h, t, enable).await?;

        for bytes in app.bytes.chunks_exact(payload.bytes()) {
            let window = Window {
                target: t,
                offset: DATA,
                addressing: Addressing::Port,
            };
            ctrl.write_batch(b, h, window, bytes, scratch).await?;
            delay(h, self.timeouts.payload).await;
        }

        let mut finish = CHECKSUM.set(u32::from(app.checksum.swap_bytes()));
        finish.delay = self.timeouts.verify;
        ctrl.put(b, h, t, finish).await?;
        let observed = match self.dialect {
            Dialect::Sem1215 => (ctrl.sample(b, h, t, CHECKSUM).await? as u16).swap_bytes(),
            Dialect::Sem1217 => app.checksum,
        };
        let error = ctrl.sample(b, h, t, ERROR).await? as u8;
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
        ctrl.put(b, h, t, reset).await?;
        let observed = self.version(ctrl, b, h).await?;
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
            assert_eq!(crate::actuator::sem1215::APP_BYTES % p.bytes(), 0);
            assert_eq!(crate::sem1217::APP_BYTES % p.bytes(), 0);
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
