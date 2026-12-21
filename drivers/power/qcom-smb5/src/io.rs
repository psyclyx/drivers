//! Ordinary read-write fields. Avoid self-clearing commands.
use crate::{Fault, Result, error::bus};
use core::time::Duration;
use hw::{Diag, Sleep, wait::Delay};
use spmi::{Peripheral, Spmi};
pub(crate) fn adc(e: impl hw::error::BusError) -> crate::Error {
    match e.bus_kind() {
        hw::Kind::Gone => crate::Error::Gone,
        k => Fault::Adc(k).into(),
    }
}
pub(crate) async fn expect<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    r: u8,
    mask: u8,
    value: u8,
) -> Result<()> {
    if page.byte(b, h, r).await.map_err(bus)? & mask != value & mask {
        return Err(Fault::Readback(r).into());
    }
    Ok(())
}
pub(crate) async fn store<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, const N: usize>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    r: u8,
    bytes: [u8; N],
) -> Result<()> {
    page.write(b, h, r, &bytes).await.map_err(bus)?;
    let mut verify = [0; N];
    page.read(b, h, r, &mut verify).await.map_err(bus)?;
    if bytes != verify {
        return Err(Fault::Readback(r).into());
    }
    Ok(())
}
pub(crate) async fn checked<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    r: u8,
    mask: u8,
    value: u8,
) -> Result<()> {
    if !page
        .update_checked(b, h, r, mask, value)
        .await
        .map_err(bus)?
    {
        return Err(Fault::Readback(r).into());
    }
    Ok(())
}

// Retain minimum off times across cancellation, stop and handoff.
// A dropped SPMI command may have taken effect without a response.
enum Progress {
    Idle,
    Inhibit,
    Waiting(Delay),
}

pub(crate) struct Hold {
    page: Peripheral,
    reg: u8,
    mask: u8,
    off: u8,
    duration: Duration,
    progress: Progress,
}
impl Hold {
    pub(crate) const fn new(
        page: Peripheral,
        reg: u8,
        mask: u8,
        off: u8,
        duration: Duration,
    ) -> Self {
        Self {
            page,
            reg,
            mask,
            off,
            duration,
            progress: Progress::Idle,
        }
    }
    pub(crate) const fn pending(&self) -> bool {
        !matches!(self.progress, Progress::Idle)
    }
    pub(crate) fn request(&mut self) {
        if !self.pending() {
            self.progress = Progress::Inhibit;
        }
    }
    async fn disable<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.progress = Progress::Inhibit;
        checked(b, h, self.page, self.reg, self.mask, self.off).await?;
        let mut hold = Delay::new();
        hold.arm(h.now(), self.duration);
        self.progress = Progress::Waiting(hold);
        Ok(())
    }
    pub(crate) async fn confirm<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        match self.progress {
            Progress::Idle => return Ok(()),
            Progress::Inhibit => return self.disable(b, h).await,
            Progress::Waiting(_) => {}
        }
        if let Err(e) = expect(b, h, self.page, self.reg, self.mask, self.off).await {
            self.progress = Progress::Inhibit;
            if e == Fault::Readback(self.reg).into() {
                // Report the unexpected enable and restart the interval
                // from a fresh, confirmed disable.
                self.disable(b, h).await?;
            }
            return Err(e);
        }
        Ok(())
    }
    pub(crate) async fn finish<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if matches!(self.progress, Progress::Inhibit) {
            self.disable(b, h).await?;
        }
        if let Progress::Waiting(hold) = &mut self.progress {
            hold.finish(h).await;
            self.confirm(b, h).await?;
            self.progress = Progress::Idle;
        }
        Ok(())
    }
}
