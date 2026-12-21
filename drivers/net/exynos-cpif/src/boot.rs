//! ROM and GNSS shared image transports.
//!
//! The host supplies approved images and establishes any required
//! memory grants and authentication. This module moves bytes and
//! reports the ROM's own progress.
//!
//! linux: modem_ctrl.h msi_reg_type, modem_ctrl_s5100.c clear_boot_stage,
//! set_cp_rom_boot_img, check_cp_status, check_boot_status,
//! link_device.c link_load_cp_image, link_{load,read}_gnss_image.
use crate::{Controller, Error, Invalid, Region, Result, State, Wait, transport};
use hw::{
    Barrier, Diag, DmaBuffer, Fence, Hal, Instant, Sleep, error::BusError, lifecycle::enter, wait,
};
use spi::{Client, Spi, Transfer};

/// Bytes through boot_size in `struct msi_reg_type`.
pub const CONTROL: usize = 17 * 4;
/// ROM progress bits.
pub const STAGE: usize = 0x10;
/// Low image address word.
pub const ADDRESS: usize = 0x14;
/// High image address word.
pub const ADDRESS_HI: usize = 0x18;
/// Full image byte count.
pub const SIZE: usize = 0x1c;
const OTP: usize = 0x20;
const FLAG: usize = 0x30;
const SUB: usize = 0x34;
const LOOPS: usize = 0x38;
const RECEIVED: usize = 0x3c;
const BOOT_SIZE: usize = 0x40;
const ERROR: usize = 0x8;

/// ROM protocol and stage masks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rom {
    /// One-stage bootloader.
    S5300,
    /// One-stage or split BL1 and bootloader.
    S5400,
}
/// Outbound image type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Image {
    /// Single-stage boot.
    Single,
    /// First loader of a split boot.
    First,
    /// Final loader after a split first stage.
    Bootloader,
}
impl Rom {
    /// Exact expected boot_stage pattern.
    pub const fn done(self, image: Image) -> Option<u32> {
        match (self, image) {
            (Self::S5300, Image::Single) | (Self::S5400, Image::First) => Some(0x3fff),
            (Self::S5300, _) => None,
            (Self::S5400, _) => Some(0xffff),
        }
    }
}

/// ROM progress and diagnostic snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Progress {
    /// Stage bits, not an ordinal.
    pub stage: u32,
    /// Sub-stage word.
    pub sub: u32,
    /// ROM's error report.
    pub error: u32,
    /// OTP version reported by the CP.
    pub otp: u32,
    /// ROM status flag.
    pub flag: u32,
    /// Doorbell wait iterations.
    pub loops: u32,
    /// Doorbell reception status.
    pub received: u32,
    /// ROM-reported size.
    pub size: u32,
}
#[derive(Debug, Clone, Copy)]
struct Staging {
    region: Region,
    image: Image,
    bytes: u32,
    done: u32,
}
#[derive(Default)]
pub(crate) struct Download {
    staging: Option<Staging>,
    sent: Instant,
    observed: bool,
    settling: Option<(Progress, Instant)>,
}
impl Download {
    pub(crate) fn staging(&self) -> bool {
        self.staging.is_some()
    }
    pub(crate) fn delivered(&mut self, now: Instant) {
        self.sent = now;
    }
}
fn msi_read(mem: &impl DmaBuffer, off: usize) -> u32 {
    mem.sync_for_cpu(off, 4);
    mem.read_u32_le(off)
}
fn msi_write(mem: &mut impl DmaBuffer, off: usize, value: u32) {
    mem.write_u32_le(off, value);
    mem.sync_for_device(off, 4);
}
impl<D: DmaBuffer> Controller<D> {
    pub(crate) fn clear_rom(&mut self, b: &(impl Barrier + ?Sized)) -> Result<()> {
        if self.cfg.rom.is_none() {
            return Ok(());
        }
        let m = self.mem.msi.as_mut().ok_or(Invalid::Missing)?;
        for off in [STAGE, SUB, FLAG, OTP, LOOPS, RECEIVED, BOOT_SIZE] {
            msi_write(m, off, 0);
        }
        b.fence(Fence::Full);
        if msi_read(m, STAGE) == u32::MAX || msi_read(m, SUB) == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(())
    }
    /// Select and size the next image. The host can replace a partially
    /// staged image before [`Self::offer`]. Never stage a runtime buffer.
    pub fn begin_image(&mut self, image: Image, bytes: u32) -> Result<Region> {
        if !matches!(
            (self.state, image),
            (State::Prepared, Image::Single | Image::First) | (State::First, Image::Bootloader)
        ) {
            return Err(Invalid::State.into());
        }
        let done = self
            .cfg
            .rom
            .and_then(|rom| rom.done(image))
            .ok_or(Invalid::Missing)?;
        if bytes == 0 {
            return Err(Invalid::Length(0).into());
        }
        let region = self.cfg.map.image(self.mem.ipc.len() as u32, bytes)?;
        self.boot = Download {
            staging: Some(Staging {
                region,
                image,
                bytes: 0,
                done,
            }),
            ..Download::default()
        };
        Ok(region)
    }
    /// Number of bytes already staged for this image.
    pub fn staged(&self) -> Option<u32> {
        self.boot.staging.map(|s| s.bytes)
    }
    /// Append the next contiguous part. No uninitialized gaps are permitted.
    pub fn append_image(&mut self, bytes: &[u8]) -> Result<u32> {
        if !matches!(self.state, State::Prepared | State::First) {
            return Err(Invalid::State.into());
        }
        let image = self.boot.staging.as_mut().ok_or(Invalid::State)?;
        let off = image.region.check(image.bytes, bytes.len())?;
        self.mem.ipc.write_bytes(off, bytes);
        self.mem.ipc.sync_for_device(off, bytes.len());
        image.bytes += bytes.len() as u32;
        Ok(image.bytes)
    }
    /// Publish a complete image and reserve a ROM message doorbell.
    /// [`Buffers::ipc`](crate::Buffers::ipc) must be mapped at its DMA
    /// address from the perspective of this ROM.
    pub fn offer(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Prepared | State::First) {
            return Err(Invalid::State.into());
        }
        if self.pending() {
            return Err(Invalid::Pending.into());
        }
        let image = self.boot.staging.ok_or(Invalid::State)?;
        if image.bytes != image.region.bytes {
            return Err(Invalid::Length(image.bytes as usize).into());
        }
        self.check_tables(h)?;
        let base = self.mem.ipc.bus_addr().0 + u64::from(image.region.offset);
        let m = self.mem.msi.as_mut().ok_or(Invalid::Missing)?;
        h.fence(Fence::DmaWrite);
        msi_write(m, ADDRESS, base as u32);
        msi_write(m, ADDRESS_HI, (base >> 32) as u32);
        msi_write(m, SIZE, image.bytes);
        h.fence(Fence::Full);
        enter(h, &mut self.state, State::Offered);
        Ok(())
    }
    /// Observe ROM diagnostics without waiting or changing state.
    pub fn progress(&self, b: &(impl Barrier + ?Sized)) -> Result<Progress> {
        let m = self.mem.msi.as_ref().ok_or(Invalid::Missing)?;
        let stage = msi_read(m, STAGE);
        if stage == u32::MAX {
            return Err(Error::Gone);
        }
        b.fence(Fence::DmaRead);
        Ok(Progress {
            stage,
            sub: msi_read(m, SUB),
            error: msi_read(m, ERROR),
            otp: msi_read(m, OTP),
            flag: msi_read(m, FLAG),
            loops: msi_read(m, LOOPS),
            received: msi_read(m, RECEIVED),
            size: msi_read(m, BOOT_SIZE),
        })
    }
    async fn observe(
        &mut self,
        h: &(impl Hal + ?Sized),
        image: Staging,
    ) -> Result<(Progress, Instant)> {
        let timing = self.cfg.timeouts;
        let split = image.image != Image::Single;
        if split && !self.boot.observed {
            wait::delay(
                h,
                self.boot.sent.saturating_add(timing.first).since(h.now()),
            )
            .await;
        }
        let remain = timing.image.deadline(self.boot.sent).since(h.now());
        let mut p = wait::Paced::start(h, Wait::Image, timing.image.with_limit(remain));
        loop {
            let sample = self.progress(h)?;
            let first = !self.boot.observed;
            self.boot.observed = true;
            if sample.stage == image.done {
                let mut until = h.now();
                if first {
                    until = until.saturating_add(if split {
                        timing.split_settle
                    } else {
                        timing.single_settle
                    });
                }
                return p.ready(Ok((sample, until)));
            }
            p.not_yet(sample.stage).await?;
        }
    }
    /// Await the current delivered stage. Cancellation retains both the
    /// acknowledgement deadline and any remaining settle delay.
    /// After BL1, supply a new image. After the final stage re-establish
    /// the PCIe link before calling [`Self::start`].
    pub async fn finish_image(&mut self, h: &(impl Hal + ?Sized)) -> Result<Progress> {
        if self.state != State::Downloading {
            return Err(Invalid::State.into());
        }
        let image = self.boot.staging.ok_or(Invalid::State)?;
        let (sample, until) = if let Some(value) = self.boot.settling {
            value
        } else {
            let value = self.observe(h, image).await?;
            self.boot.settling = Some(value);
            value
        };
        wait::delay(h, until.since(h.now())).await;
        if image.image == Image::Bootloader {
            let m = self.mem.msi.as_mut().ok_or(Invalid::Missing)?;
            msi_write(m, STAGE, 0);
            h.fence(Fence::Full);
            if msi_read(m, STAGE) == u32::MAX {
                return Err(Error::Gone);
            }
        }
        self.boot = Download::default();
        enter(
            h,
            &mut self.state,
            if image.image == Image::First {
                State::First
            } else {
                State::Relink
            },
        );
        Ok(sample)
    }
    /// Copy an approved GNSS image range. The caller serializes access
    /// with the GNSS boot channel and any peer transfers.
    pub fn load_gnss(
        &mut self,
        b: &(impl Barrier + ?Sized),
        offset: u32,
        src: &[u8],
    ) -> Result<()> {
        let mem = self.mem.gnss.as_mut().ok_or(Invalid::Missing)?;
        let off = Region {
            offset: 0,
            bytes: mem.len() as u32,
        }
        .check(offset, src.len())?;
        mem.write_bytes(off, src);
        mem.sync_for_device(off, src.len());
        b.fence(Fence::DmaWrite);
        Ok(())
    }
    /// Read a GNSS image or diagnostic range after peer completion.
    pub fn read_gnss(
        &self,
        b: &(impl Barrier + ?Sized),
        offset: u32,
        dst: &mut [u8],
    ) -> Result<()> {
        let mem = self.mem.gnss.as_ref().ok_or(Invalid::Missing)?;
        let off = Region {
            offset: 0,
            bytes: mem.len() as u32,
        }
        .check(offset, dst.len())?;
        mem.sync_for_cpu(off, dst.len());
        b.fence(Fence::DmaRead);
        mem.read_bytes(off, dst);
        Ok(())
    }
}

/// Send a caller-approved image on a dedicated CP boot SPI connection.
/// One CS assertion covers the entire image. The host must resolve an
/// interrupted transfer before attempting a new boot.
/// linux: boot_device_spi.c cpboot_spi_load_cp_image, MAX_IMAGE_SIZE.
pub async fn spi_image<S: Spi + ?Sized>(
    bus: &mut S,
    h: &(impl Sleep + Diag + ?Sized),
    client: Client,
    image: &[u8],
) -> Result<()> {
    if image.is_empty() || image.len() > 128 * 1024 {
        return Err(Invalid::Length(image.len()).into());
    }
    bus.transfer(h, client, &mut [Transfer::Write(image)])
        .await
        .map_err(|e| transport(e.bus_kind()))
}
