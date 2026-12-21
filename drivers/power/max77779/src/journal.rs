//! Persistent firmware update markers and counters.
//!
//! linux: max77779_fwupdate.c, perform_firmware_update,
//! read_fwupdate_stats and set_firmware_update_tag. These tags are
//! operational records. The caller authenticates the image and checks
//! continued power before starting a transfer. Use [`nvmem::Pair`] for
//! a pack EEPROM and a separate PMIC scratch area.
use crate::{
    Fault, Invalid, Result,
    firmware::{Image, Installed},
    record::storage,
};
use hw::{Diag, Sleep};
use nvmem::{Reader, Span, Writer};

/// FGST operational marker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Status {
    /// No cached version.
    Uncached = 1,
    /// The operation may have been interrupted.
    Updating = 2,
    /// Recovery or base firmware.
    Base = 3,
    /// Completed or erased.
    Normal = 255,
}
impl Status {
    fn parse(v: u8) -> Result<Self> {
        match v {
            1 => Ok(Self::Uncached),
            2 => Ok(Self::Updating),
            3 => Ok(Self::Base),
            255 => Ok(Self::Normal),
            _ => Err(Invalid::Record.into()),
        }
    }
}
/// FWSF counters. The on-media fields are signed. Saturate each
/// component instead of publishing a negative count.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq)]
pub struct Counts {
    /// Verified installations.
    pub success: u8,
    /// Updates without a confirmed success.
    pub failed: u8,
}
impl Counts {
    /// linux: read_fwupdate_stats. Ignore corrupt or erased counters.
    pub const fn decode([lo, hi, success, failed]: [u8; 4]) -> Self {
        if success <= 127
            && failed <= 127
            && u16::from_le_bytes([lo, hi]) == success as u16 + failed as u16
        {
            Self { success, failed }
        } else {
            Self {
                success: 0,
                failed: 0,
            }
        }
    }
    /// Encode a single additional attempt.
    pub const fn increment(self, ok: bool) -> [u8; 4] {
        let successes = self.success.saturating_add(ok as u8);
        let failures = self.failed.saturating_add(!ok as u8);
        let success = if successes > 127 { 127 } else { successes };
        let failed = if failures > 127 { 127 } else { failures };
        [success + failed, 0, success, failed]
    }
}
/// Decoded values. The tag is relevant only to the recorded version.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Record {
    /// Current marker.
    pub status: Status,
    /// Accepted or reset counters.
    pub counts: Counts,
    /// FWHI version, major followed by minor.
    pub version: (u8, u8),
    /// Host's 16-bit revision tag.
    pub tag: u16,
}
impl Record {
    /// Recognize only completed installations for the running version.
    pub fn installed(self, running: (u8, u8)) -> Option<u16> {
        (self.status == Status::Normal && self.version == running && !matches!(running.0, 0 | 255))
            .then_some(self.tag)
    }
}
/// Nonoverlapping NVMEM offsets owned by this maintenance service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Journal {
    fgst: u32,
    fwsf: u32,
    fwhi: u32,
}
/// One armed attempt. Keep this handle when a final storage operation
/// fails and repeat only [`Attempt::finish`] with the same result.
#[derive(Debug)]
pub struct Attempt {
    journal: Journal,
    counts: Counts,
    target: (u8, u8),
    tag: u16,
}
async fn read<const N: usize, B: ?Sized, H: Sleep + Diag + ?Sized, R: Reader<B> + ?Sized>(
    n: &mut R,
    b: &mut B,
    h: &H,
    offset: u32,
) -> Result<[u8; N]> {
    let mut v = [0; N];
    n.read_at(b, h, offset, &mut v).await.map_err(storage)?;
    Ok(v)
}
async fn write<const N: usize, B: ?Sized, H: Sleep + Diag + ?Sized, W: Writer<B> + ?Sized>(
    n: &mut W,
    b: &mut B,
    h: &H,
    offset: u32,
    value: [u8; N],
) -> Result<()> {
    n.write_at(b, h, offset, &value).await.map_err(storage)?;
    if read::<N, _, _, _>(n, b, h, offset).await? != value {
        return Err(Fault::Verification.into());
    }
    Ok(())
}
impl Journal {
    /// Validate the one-byte operation marker and two four-byte fields.
    pub fn new(fgst: u32, fwsf: u32, fwhi: u32) -> Result<Self> {
        let stats = Span::new(fwsf, 0, 4).ok_or(Invalid::Range)?;
        let history = Span::new(fwhi, 0, 4).ok_or(Invalid::Range)?;
        if stats.overlaps(history) || stats.map(fgst, 1).is_some() || history.map(fgst, 1).is_some()
        {
            return Err(Invalid::Range.into());
        }
        Ok(Self { fgst, fwsf, fwhi })
    }
    /// Inspect the marker on startup. An interrupted installation
    /// requires recovery and verification before another attempt.
    pub async fn load<B: ?Sized, H: Sleep + Diag + ?Sized, R: Reader<B> + ?Sized>(
        self,
        n: &mut R,
        b: &mut B,
        h: &H,
    ) -> Result<Record> {
        let [status] = read(n, b, h, self.fgst).await?;
        let counts = Counts::decode(read(n, b, h, self.fwsf).await?);
        let [minor, major, lo, hi] = read(n, b, h, self.fwhi).await?;
        Ok(Record {
            status: Status::parse(status)?,
            counts,
            version: (major, minor),
            tag: u16::from_le_bytes([lo, hi]),
        })
    }
    /// Arm storage immediately before [`crate::firmware::Updater::update`].
    /// Charge one failure up front so a power loss is counted. Refuse
    /// to overwrite an interrupted operation. Exclude other users of
    /// all three cells until the final record is verified.
    pub async fn begin<B: ?Sized, H: Sleep + Diag + ?Sized, W: Writer<B> + ?Sized>(
        self,
        n: &mut W,
        b: &mut B,
        h: &H,
        image: Image<'_>,
        tag: u16,
    ) -> Result<Attempt> {
        let record = self.load(n, b, h).await?;
        if record.status == Status::Updating {
            return Err(Invalid::State.into());
        }
        write(n, b, h, self.fwsf, record.counts.increment(false)).await?;
        write(n, b, h, self.fgst, [Status::Updating as u8]).await?;
        Ok(Attempt {
            journal: self,
            counts: record.counts,
            target: image.version(),
            tag,
        })
    }
    /// Mark recovery after a reboot discarded the attempt handle.
    /// The host must first verify that the device returned to base
    /// firmware. No version or success is inferred.
    pub async fn recovered_base<B: ?Sized, H: Sleep + Diag + ?Sized, W: Writer<B> + ?Sized>(
        self,
        n: &mut W,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let [status] = read(n, b, h, self.fgst).await?;
        match Status::parse(status)? {
            Status::Updating => write(n, b, h, self.fgst, [Status::Base as u8]).await,
            Status::Base => Ok(()),
            _ => Err(Invalid::State.into()),
        }
    }
}
impl Attempt {
    /// Pass the verified updater result or `None` after a failed update
    /// and successful base recovery. Retain `Updating` on uncertain
    /// recovery. A successful tag is published before the final marker.
    pub async fn finish<B: ?Sized, H: Sleep + Diag + ?Sized, W: Writer<B> + ?Sized>(
        &self,
        n: &mut W,
        b: &mut B,
        h: &H,
        installed: Option<Installed>,
    ) -> Result<()> {
        let log = self.journal;
        let Some(info) = installed else {
            return log.recovered_base(n, b, h).await;
        };
        if info.version != self.target || info.crc == 0 {
            return Err(Fault::Verification.into());
        }
        let [status] = read(n, b, h, log.fgst).await?;
        let status = Status::parse(status)?;
        let [lo, hi] = self.tag.to_le_bytes();
        let version = [info.version.1, info.version.0, lo, hi];
        let counts = self.counts.increment(true);
        if status == Status::Normal
            && read::<4, _, _, _>(n, b, h, log.fwhi).await? == version
            && read::<4, _, _, _>(n, b, h, log.fwsf).await? == counts
        {
            return Ok(());
        }
        if status != Status::Updating {
            return Err(Invalid::State.into());
        }
        write(n, b, h, log.fwhi, version).await?;
        write(n, b, h, log.fwsf, counts).await?;
        write(n, b, h, log.fgst, [Status::Normal as u8]).await
    }
}
