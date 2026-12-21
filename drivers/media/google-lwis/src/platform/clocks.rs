//! Direct clock updates. Linux `lwis_device_dpm.c` and `lwis_clock.c`.
//! Supply a dedicated consumer, e.g. a `clock::Manager` port.
use super::failure;
use crate::{Fault, Invalid, Result};
use clock::{Demand, Provider};
use hw::{Diag, Sleep, error::BusError};

/// Number of clocks in the LWIS device info interface.
pub const MAX_CLOCKS: usize = 20;

/// One minimum rate request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rate {
    /// Zero-based index in this device's clock table.
    pub index: usize,
    /// Request in hertz. Zero releases this vote.
    pub hz: u32,
}

/// Per-device committed consumer rates. The physical rate may be higher
/// because of rounding or demands from other consumers.
pub struct Clocks<'a, I> {
    ids: &'a [I],
    rates: [u32; MAX_CLOCKS],
    pending: Option<usize>,
    completed: usize,
}
impl<'a, I: Copy + Eq> Clocks<'a, I> {
    /// Bind a unique clock for each device index.
    pub fn new(ids: &'a [I]) -> Result<Self> {
        if ids.len() > MAX_CLOCKS {
            return Err(Invalid::Clock(ids.len()).into());
        }
        for (i, x) in ids.iter().enumerate() {
            if ids[..i].contains(x) {
                return Err(Invalid::Clock(i).into());
            }
        }
        Ok(Self {
            ids,
            rates: [0; MAX_CLOCKS],
            pending: None,
            completed: 0,
        })
    }
    /// Consumer rate committed at the requested index.
    pub fn rate(&self, index: usize) -> Result<u32> {
        self.ids.get(index).ok_or(Invalid::Clock(index))?;
        Ok(self.rates[index])
    }
    /// Sample the actual primary clock, as in `lwis_dpm_read_clock`.
    pub fn read<E: BusError>(
        &self,
        read: impl FnOnce(I) -> core::result::Result<u64, E>,
    ) -> Result<u64> {
        let id = self.ids.first().copied().ok_or(Invalid::Clock(0))?;
        read(id).map_err(|e| failure(e, Fault::Clock))
    }
    /// Confirm a running primary clock has the exact requested rate.
    /// Use this before programming a sensor PLL whose mode assumes a
    /// fixed input. Provider rounding and stronger shared votes can
    /// produce a different physical rate. Keep the provider serialized
    /// until the dependent device has stopped.
    pub fn verify_primary<E: BusError>(
        &self,
        read: impl FnOnce(I) -> core::result::Result<u64, E>,
    ) -> Result<u32> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        let requested = self.rate(0)?;
        if requested == 0 {
            return Err(Invalid::State.into());
        }
        let actual = self.read(read)?;
        if actual != u64::from(requested) {
            return Err(Fault::ClockRate { requested, actual }.into());
        }
        Ok(requested)
    }

    /// Index to reconcile before accepting new changes.
    #[must_use]
    pub const fn pending(&self) -> Option<usize> {
        self.pending
    }
    /// Number of completed entries in the most recent validated update.
    #[must_use]
    pub const fn completed(&self) -> usize {
        self.completed
    }

    async fn apply<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        provider: &mut P,
        bus: &mut B,
        h: &H,
        index: usize,
        hz: u32,
    ) -> Result<()> {
        self.pending = Some(index);
        let demand = if hz == 0 {
            Demand::Off
        } else {
            Demand::Rate(u64::from(hz))
        };
        provider
            .request(bus, h, self.ids[index], demand)
            .await
            .map_err(|e| failure(e, Fault::Clock))?;
        self.rates[index] = hz;
        self.pending = None;
        Ok(())
    }

    /// Preflight all indices, then commit changed rates in list order.
    pub async fn update<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        provider: &mut P,
        bus: &mut B,
        h: &H,
        rates: &[Rate],
    ) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        for r in rates {
            self.rate(r.index)?;
        }
        self.completed = 0;
        for &Rate { index, hz } in rates {
            if self.rates[index] != hz {
                self.apply(provider, bus, h, index, hz).await?;
            }
            self.completed += 1;
        }
        Ok(())
    }
    /// Restore the demand preceding a failed or canceled operation.
    /// Recover a lower clock provider or manager first.
    pub async fn recover<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        provider: &mut P,
        bus: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(i) = self.pending {
            self.apply(provider, bus, h, i, self.rates[i]).await?;
        }
        Ok(())
    }
    /// Withdraw all committed rate demands in reverse index order.
    pub async fn stop<B: ?Sized, P: Provider<B, Id = I> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        provider: &mut P,
        bus: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        for i in (0..self.ids.len()).rev() {
            if self.rates[i] != 0 {
                self.apply(provider, bus, h, i, 0).await?;
            }
        }
        Ok(())
    }
}
