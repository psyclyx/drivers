//! Persistent restart reason. linux: qpnp_pon_set_restart_reason
//! and msm_restart_prepare.
use crate::{Fault, Invalid, Result, error::bus, regs::SOFT_RB_SPARE};
use hw::{Diag, Kind, Sleep, error::BusError};
use nvmem::{Cell, Reader, Writer};
use spmi::{Peripheral, Spmi};
/// A single PMIC spare byte. Access is restricted to SOFT_RB_SPARE.
pub struct Spare(Option<Peripheral>);
impl Spare {
    fn check(&self, offset: u32, len: usize) -> core::result::Result<Peripheral, Kind> {
        if len != 1 || offset != u32::from(SOFT_RB_SPARE) {
            return Err(Kind::Invalid);
        }
        self.0.ok_or(Kind::Unsupported)
    }
}
impl<B: Spmi + ?Sized> Reader<B> for Spare {
    type Error = Kind;
    async fn read_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u32,
        out: &mut [u8],
    ) -> core::result::Result<(), Kind> {
        self.check(offset, out.len())?
            .read(b, h, SOFT_RB_SPARE, out)
            .await
            .map_err(|e| e.bus_kind())
    }
}
impl<B: Spmi + ?Sized> Writer<B> for Spare {
    async fn write_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u32,
        data: &[u8],
    ) -> core::result::Result<(), Kind> {
        self.check(offset, data.len())?
            .write(b, h, SOFT_RB_SPARE, data)
            .await
            .map_err(|e| e.bus_kind())
    }
}
/// One reason field in the PMIC or an assigned NVMEM cell.
pub struct Storage<W> {
    provider: W,
    field: Option<Cell>,
}
impl Storage<Spare> {
    /// No persistent reason storage.
    #[must_use]
    pub const fn none() -> Self {
        Self {
            provider: Spare(None),
            field: None,
        }
    }
    /// Use the upper seven bits of the primary PON spare byte. Use
    /// the upper six bits when legacy layout is requested.
    #[must_use]
    pub const fn spare(page: Peripheral, legacy: bool) -> Self {
        let shift = if legacy { 2 } else { 1 };
        Self {
            provider: Spare(Some(page)),
            field: Cell::bits(SOFT_RB_SPARE as u32, 1, shift, 8 - shift as u8),
        }
    }
}
impl<W> Storage<W> {
    /// A reason cell in an exclusively held writable provider on the
    /// same bus, usually an eight-bit SDAM field.
    pub fn cell(provider: W, field: Cell) -> Result<Self> {
        if !(3..=8).contains(&field.width()) {
            return Err(Invalid::Slot.into());
        }
        Ok(Self {
            provider,
            field: Some(field),
        })
    }
    /// Whether the platform retains a reason through power loss.
    #[must_use]
    pub const fn present(&self) -> bool {
        self.field.is_some()
    }
    /// Release the provider.
    #[must_use]
    pub fn into_provider(self) -> W {
        self.provider
    }
    pub(crate) async fn read<B: ?Sized>(
        &mut self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<u8>
    where
        W: Writer<B>,
    {
        match self.field {
            Some(field) => field
                .read(&mut self.provider, b, h)
                .await
                .map(|v| v as u8)
                .map_err(bus),
            None => Ok(0),
        }
    }
    pub(crate) async fn set<B: ?Sized>(
        &mut self,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        v: u8,
    ) -> Result<()>
    where
        W: Writer<B>,
    {
        if let Some(field) = self.field {
            field
                .write(&mut self.provider, b, h, u64::from(v))
                .await
                .map_err(bus)?;
            if self.read(b, h).await? != v {
                return Err(Fault::Reason.into());
            }
        }
        Ok(())
    }
}
