//! Retained charger detection data. linux: smb5-iio.c,
//! PSY_IIO_CHARGER_STATUS and PSY_IIO_USB_INPUT_VOLTAGE_SETTLED.
//! Use only the dedicated charger SDAM. The gauge's shutdown record
//! occupies the same offsets on a different page.
use crate::{Error, Fault, Invalid, Result};
use hw::{Diag, Kind, Sleep, error::BusError};
use nvmem::{Cell, Reader, Writer};

const STATUS: Cell = Cell::bytes(0x58, 1).unwrap();
const ADC: Cell = Cell::bytes(0x54, 2).unwrap();

fn provider(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}

/// One retained result. A zeroed cell is not a live power measurement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detection {
    /// Raw adapter detection status from the PMIC.
    pub status: u8,
    /// Unsigned charge-input ADC code.
    pub code: u16,
}
impl Detection {
    /// Settled USB input voltage in microvolts (smb5-iio.c).
    pub const fn microvolts(self) -> u32 {
        self.code as u32 * 1038
    }
}

/// Exclusive owner of charger SDAM cells in an absolute-offset NVMEM provider.
pub struct Storage<M> {
    cells: M,
    clearing: bool,
}
impl<M> Storage<M> {
    /// Bind the verified charger page. For SPMI, use the QPNP monitor's
    /// typed SDAM probe to check the peripheral type and size first.
    pub const fn new(cells: M) -> Self {
        Self {
            cells,
            clearing: false,
        }
    }
    /// If a clear failed or was cancelled, drain the transport and
    /// finish it on this owner before sampling another attachment.
    pub const fn clearing(&self) -> bool {
        self.clearing
    }
    /// Read the ADC between two matching status observations. Serialize
    /// this with PMIC events and reject stale results after a disconnect.
    pub async fn sample<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detection>
    where
        M: Reader<B>,
    {
        if self.clearing {
            return Err(Invalid::State.into());
        }
        let status = STATUS.read(&mut self.cells, b, h).await.map_err(provider)?;
        let code = ADC.read(&mut self.cells, b, h).await.map_err(provider)?;
        if STATUS.read(&mut self.cells, b, h).await.map_err(provider)? != status {
            return Err(Fault::Unstable.into());
        }
        Ok(Detection {
            status: status as u8,
            code: code as u16,
        })
    }

    /// Invalidate status first, then clear the ADC. Call at takeover or
    /// physical removal after quiescing detection and other writers.
    /// linux: smb5_init_hw and typec_src_removal.
    pub async fn clear<B: ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()>
    where
        M: Writer<B>,
    {
        self.clearing = true;
        for field in [STATUS, ADC] {
            field
                .write(&mut self.cells, b, h, 0)
                .await
                .map_err(provider)?;
            if field.read(&mut self.cells, b, h).await.map_err(provider)? != 0 {
                return Err(Fault::Readback(field.offset() as u8).into());
            }
        }
        if STATUS.read(&mut self.cells, b, h).await.map_err(provider)? != 0 {
            return Err(Fault::Unstable.into());
        }
        self.clearing = false;
        Ok(())
    }
}
