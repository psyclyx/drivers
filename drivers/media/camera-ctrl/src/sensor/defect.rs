//! IMX471 static defect map.
//!
//! linux: oplus_sensor_imx471_get_dpc_data and oplus_cam_sensor.h.
//! Each eight positions occupy 25 bytes, most significant bit first.
//! The driver retries transient read failures and publishes the counts
//! only after a complete transfer.
use super::{Chip, Sensor, byte, word};
use crate::{Bus, Error, Fault, Register, Result, State, Unsupported};
use hw::{Diag, Sleep};
use i2c::{Addr, ErrorKind};

/// Bounded transport retries for read-only calibration windows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Maximum extra attempts per scalar defect read.
    pub defects: u8,
}
impl Retries {
    /// Five attempts including the first read.
    pub const LINUX: Self = Self { defects: 4 };
}

/// One IMX471 static defect location.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Defect {
    /// Horizontal coordinate in the full sensor array.
    pub x: u16,
    /// Vertical coordinate in the full sensor array.
    pub y: u16,
}
impl Defect {
    /// Decode a four-byte big-endian window starting at byte
    /// `(index * 25) / 8` of one defect bank.
    #[inline]
    pub const fn decode(index: usize, data: [u8; 4]) -> Self {
        let v = u32::from_be_bytes(data) >> (7 - (index & 7));
        Self {
            x: ((v >> 12) & 0x1fff) as u16,
            y: (v & 0xfff) as u16,
        }
    }
    /// Linux userspace coordinate representation.
    pub const fn packed(self) -> u32 {
        ((self.x as u32 & 0x1fff) << 12) | (self.y as u32 & 0xfff)
    }
}
/// Fixed storage for both banks. Lend it to [Sensor::defects] and
/// consume only the validated prefixes returned by the accessors.
pub struct Defects {
    fd: [Defect; 5],
    single: [Defect; 299],
    counts: Option<(u8, u16)>,
}
impl Defects {
    /// Empty destination.
    pub const fn new() -> Self {
        let point = Defect { x: 0, y: 0 };
        Self {
            fd: [point; 5],
            single: [point; 299],
            counts: None,
        }
    }
    /// Complete read of both banks, including the empty-table case.
    pub const fn valid(&self) -> bool {
        self.counts.is_some()
    }
    /// Sensor FD bank.
    pub fn fd(&self) -> &[Defect] {
        &self.fd[..self.counts.map_or(0, |v| usize::from(v.0))]
    }
    /// Single-defect bank.
    pub fn single(&self) -> &[Defect] {
        &self.single[..self.counts.map_or(0, |v| usize::from(v.1))]
    }
}
impl Default for Defects {
    fn default() -> Self {
        Self::new()
    }
}
impl Sensor {
    async fn otp<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: Register,
    ) -> Result<u32> {
        let mut retries = self.retries.defects;
        loop {
            let result = self.fetch(b, h, r).await;
            if retries == 0
                || !matches!(
                    result,
                    Err(Error::Device(Fault::I2c(
                        ErrorKind::NoAck
                            | ErrorKind::DataNak
                            | ErrorKind::ArbitrationLost
                            | ErrorKind::Busy
                            | ErrorKind::Io
                            | ErrorKind::Timeout
                    )))
                )
            {
                return result;
            }
            retries -= 1;
        }
    }
    async fn read_defects<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        out: &mut Defects,
    ) -> Result<()> {
        let fd = (self.otp(b, h, byte(0x7678)).await? & 7).min(5) as u8;
        let singles = (self.otp(b, h, word(0x767a)).await? & 0x1ff).min(299) as u16;
        for (base, bank) in [
            (0x8b00, &mut out.fd[..usize::from(fd)]),
            (0x8b10, &mut out.single[..usize::from(singles)]),
        ] {
            for (i, point) in bank.iter_mut().enumerate() {
                let addr = base + (i as u32 * 25 / 8);
                let high = self.otp(b, h, word(addr)).await?;
                let low = self.otp(b, h, word(addr + 2)).await?;
                *point = Defect::decode(i, (high << 16 | low).to_be_bytes());
                self.device.progress.completed += 1;
            }
        }
        out.counts = Some((fd, singles));
        Ok(())
    }
    /// Read both static banks on an idle IMX471. The result is empty
    /// and invalid if the read fails or is interrupted after it starts.
    pub async fn defects<B: Bus<Addr> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        out: &mut Defects,
    ) -> Result<()> {
        self.idle()?;
        if self.chip != Chip::Imx471 {
            return Err(Unsupported::Control.into());
        }
        out.counts = None;
        self.device.applying(h);
        let result = self.read_defects(b, h, out).await;
        self.device.finish(b, h, State::Ready, result).await
    }
}
