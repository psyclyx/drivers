//! QPNP thermal alarm levels and Shared Direct Access Memory.
use crate::{Error, Fault, Invalid, Result, Unsupported, error::bus, wire};
use hw::{Diag, Sleep};
use spmi::{MAX_BYTES, Peripheral, Spmi};

/// Temperature stage, without inventing an ADC sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Thermal {
    /// 0 for normal, 1 to 3 for stages.
    pub stage: u8,
    /// Stage thresholds, milli-degrees Celsius.
    pub trips: [u32; 3],
}
impl Thermal {
    /// Read the type, revision, stage and current thresholds. Never
    /// change thermal shutdown policy. linux: qcom-spmi-temp-alarm.c.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        page: Peripheral,
    ) -> Result<Self> {
        let mut id = [0; 6];
        page.read(b, h, 0, &mut id).await.map_err(bus)?;
        if let Some(kind) = crate::stages::Kind::from_id(id) {
            let trips = kind.trips(b, h, page).await?.map(i32::cast_unsigned);
            let stage = kind.stage(b, h, page).await?;
            return Ok(Self { stage, trips });
        }
        crate::alarm::Revision::from_id(id)
            .ok_or(Unsupported::Page(id[5]))?
            .settings(b, h, page)
            .await
    }
}
/// One SDAM page. Addresses use the binding's absolute register offsets.
pub struct Sdam {
    page: Peripheral,
    size: u8,
}
impl Sdam {
    /// Require an SDAM peripheral type before reading its size. Use
    /// for child pages identified by type, such as the charger memory.
    /// linux: drivers/power/supply/qcom/qpnp-smb5.c, smb5_parse_sdam.
    pub async fn probe_typed<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        page: Peripheral,
    ) -> Result<Self> {
        let kind = page.byte(b, h, 4).await.map_err(bus)?;
        if kind != 0x2e {
            return Err(Unsupported::Sdam(kind).into());
        }
        Self::probe(b, h, page).await
    }
    /// Read SDAM_SIZE, in 32 byte blocks.
    pub async fn probe<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        b: &mut B,
        h: &H,
        page: Peripheral,
    ) -> Result<Self> {
        let blocks = page.byte(b, h, 0x44).await.map_err(bus)?;
        if !(1..=6).contains(&blocks) {
            return Err(Error::Device(Fault::Size(blocks)));
        }
        Ok(Self {
            page,
            size: blocks * 32,
        })
    }
    /// Bytes starting at 0x40.
    pub const fn size(&self) -> u8 {
        self.size
    }
    /// Read across extended-long command boundaries.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        off: u8,
        out: &mut [u8],
    ) -> Result<()> {
        if !wire::range(self.size, off, out.len()) {
            return Err(Error::Invalid(Invalid::Range));
        }
        for (i, chunk) in out.chunks_mut(MAX_BYTES).enumerate() {
            self.page
                .read(b, h, off + (i * MAX_BYTES) as u8, chunk)
                .await
                .map_err(bus)?;
        }
        Ok(())
    }
    /// Write caller-owned cells. Never touch the map ID, version or size.
    /// linux: nvmem/qcom-spmi-sdam.c is_valid, is_ro.
    pub async fn write<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        off: u8,
        data: &[u8],
    ) -> Result<()> {
        if !wire::range(self.size, off, data.len()) {
            return Err(Error::Invalid(Invalid::Range));
        }
        if [0x40, 0x41, 0x44]
            .into_iter()
            .any(|k| k >= off && usize::from(k - off) < data.len())
        {
            return Err(Error::Unsupported(Unsupported::ReadOnly));
        }
        for (i, chunk) in data.chunks(MAX_BYTES).enumerate() {
            self.page
                .write(b, h, off + (i * MAX_BYTES) as u8, chunk)
                .await
                .map_err(bus)?;
        }
        Ok(())
    }
}

/// Preserve the SDAM binding's absolute offsets, including the first 0x40 bytes.
impl<B: Spmi + ?Sized> nvmem::Reader<B> for Sdam {
    type Error = Error;
    async fn read_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u32,
        out: &mut [u8],
    ) -> Result<()> {
        let off = u8::try_from(offset).map_err(|_| Invalid::Range)?;
        self.read(b, h, off, out).await
    }
}

impl<B: Spmi + ?Sized> nvmem::Writer<B> for Sdam {
    async fn write_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u32,
        data: &[u8],
    ) -> Result<()> {
        let offset = u8::try_from(offset).map_err(|_| Invalid::Range)?;
        self.write(b, h, offset, data).await
    }
}
