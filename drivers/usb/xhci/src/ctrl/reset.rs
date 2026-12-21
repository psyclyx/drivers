//! Separate posting a reset from waiting for it. The object stays with
//! the control path across cancellation, including any quiet interval.

use super::{Controller, Port};
use crate::{
    Error, Fault, Invalid, Quirks, Result, Wait,
    regs::{Portsc, USBCMD, USBSTS, Usbcmd, Usbsts},
};
use hw::{Fence, Hal, Instant, Mmio, wait};

/// One posted HCRST. Keep the controller and all memory it can reach
/// pinned, and serialize all access through completion. On Intel hosts
/// do not even read the BAR during the quiet interval.
#[must_use = "call finish before accessing the controller again"]
#[derive(Debug)]
pub struct HostReset<'a, M> {
    ctrl: &'a Controller<M>,
    quiet_until: Instant,
}

impl<M: Mmio> Controller<M> {
    // Spec 5.4.1. Never echo a reset, CSS or CRS pulse on an RMW of RS
    // or INTE. A failed read must not manufacture these command bits.
    pub(super) fn controls(&self) -> Result<Usbcmd> {
        let command = self.usbcmd();
        if command.0 == u32::MAX {
            return Err(Error::Gone);
        }
        if command.is_set(Usbcmd::HCRST) || command.is_set(Usbcmd::LHCRST) {
            return Err(Invalid::Busy.into());
        }
        Ok(command.without(Usbcmd::CSS).without(Usbcmd::CRS))
    }

    // USBSTS.CNR inhibits operational writes, including after a power
    // loss. An asserted RS can precede HCH clearing by several frames.
    pub(super) fn ready(&self) -> Result<Usbsts> {
        let status = self.checked_status()?;
        if status.is_set(Usbsts::CNR) {
            return Err(Invalid::Busy.into());
        }
        Ok(status)
    }

    pub(crate) async fn wait_ready<H: Hal + ?Sized>(&self, h: &H) -> Result<Usbsts> {
        self.handshake(
            h,
            Wait::ControllerReady,
            USBSTS,
            Usbsts::CNR,
            false,
            self.cfg.timeouts.reset,
        )
        .await
    }

    pub(super) fn operational(&self) -> Result<Usbsts> {
        let status = self.ready()?;
        if status.is_set(Usbsts::HCE) || status.is_set(Usbsts::HSE) {
            return Err(Fault::ControllerError.into());
        }
        Ok(status)
    }

    pub(super) fn halted_command(&self) -> Result<(Usbcmd, Usbsts)> {
        let status = self.ready()?;
        let command = self.controls()?;
        if !status.is_set(Usbsts::HCH) || command.is_set(Usbcmd::RS) {
            return Err(Invalid::NotHalted.into());
        }
        Ok((command, status))
    }

    /// Start a reset of a halted host. Neither a pending start nor an
    /// existing reset can be superseded. Keep the returned object until
    /// [completion](HostReset::finish), even if the wait is cancelled.
    /// linux: `xhci_reset`.
    pub fn begin_reset<H: Hal + ?Sized>(&self, h: &H) -> Result<HostReset<'_, M>> {
        let (command, _) = self.halted_command()?;
        h.fence(Fence::DmaWrite);
        self.op().write(USBCMD, command.with(Usbcmd::HCRST, 1));
        let quiet_until = if self.cfg.quirks.contains(Quirks::INTEL_HOST) {
            h.now() + self.cfg.timeouts.intel_reset_delay
        } else {
            Instant::ZERO
        };
        Ok(HostReset {
            ctrl: self,
            quiet_until,
        })
    }
}

impl<M: Mmio> HostReset<'_, M> {
    /// Wait until HCRST and CNR both clear. A retry after cancellation
    /// or timeout grants a new poll budget but never writes HCRST.
    /// Use the same clock as [posting](Controller::begin_reset).
    pub async fn finish<H: Hal + ?Sized>(&mut self, h: &H) -> Result<()> {
        wait::delay(h, self.quiet_until - h.now()).await;
        self.ctrl
            .handshake(
                h,
                Wait::Reset,
                USBCMD,
                Usbcmd::HCRST,
                false,
                self.ctrl.cfg.timeouts.reset,
            )
            .await?;
        let status = self.ctrl.wait_ready(h).await?;
        if status.is_set(Usbsts::HCE) || status.is_set(Usbsts::HSE) {
            return Err(Fault::ControllerError.into());
        }
        if !status.is_set(Usbsts::HCH) {
            return Err(Invalid::NotHalted.into());
        }
        Ok(())
    }
}

/// A root port reset during the initial delay, hardware reset or TRSTRCY.
/// Keep exclusive ownership of the port until [completion](Self::finish).
#[must_use = "call finish before addressing the device"]
#[derive(Debug)]
pub struct PortReset<'a, M> {
    port: Port<'a, M>,
    until: Instant,
    recovering: bool,
}

impl<'a, M: Mmio> Port<'a, M> {
    /// Assert PR and start the root hub reset delay. A reset already
    /// asserted on this port returns [`Invalid::Busy`].
    pub fn begin_reset<H: Hal + ?Sized>(&self, h: &H) -> Result<PortReset<'a, M>> {
        self.begin(h, false)
    }

    /// Assert WPR and start the BH reset delay. Requires a USB 3 port.
    pub fn begin_warm_reset<H: Hal + ?Sized>(&self, h: &H) -> Result<PortReset<'a, M>> {
        self.begin(h, true)
    }

    fn begin<H: Hal + ?Sized>(&self, h: &H, warm: bool) -> Result<PortReset<'a, M>> {
        if warm && !self.is_usb3() {
            return Err(Invalid::NotUsb3Port(self.id).into());
        }
        self.post_reset(self.checked()?, warm)?;
        Ok(PortReset {
            port: self.ctrl.port(self.id),
            until: h.now() + self.ctrl.cfg.timeouts.port_reset_delay,
            recovering: false,
        })
    }

    pub(crate) fn post_reset(&self, status: Portsc, warm: bool) -> Result<()> {
        self.write(status.reset_request(warm).ok_or(Invalid::Busy)?);
        self.checked().map(drop)
    }
}

impl<M: Mmio> PortReset<'_, M> {
    /// Wait for the reset to end, acknowledge just the reset changes
    /// observed then, and wait the recovery interval. A change bit
    /// from a previous reset cannot finish this one. Re-enter with the
    /// same clock after cancellation, including during recovery.
    pub async fn finish<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Portsc> {
        let t = self.port.ctrl.timeouts();
        if !self.recovering {
            wait::delay(h, self.until - h.now()).await;
            let v = wait::until(h, Wait::PortReset, t.port_reset, || {
                match self.port.checked() {
                    Ok(v) if v.resetting() => None,
                    other => Some(other),
                }
            })
            .await??;
            // Warm reset may set both WRC and PRC. Avoid touching USB 2
            // reserved fields and changes arriving after the snapshot.
            if let Some(ack) = v.reset_ack(self.port.is_usb3()) {
                self.port.write(ack);
                self.port.checked()?;
            }
            self.until = h.now() + t.port_reset_recovery;
            self.recovering = true;
        }
        wait::delay(h, self.until - h.now()).await;
        let v = self.port.checked()?;
        if v.resetting() {
            return Err(Invalid::Busy.into());
        }
        Ok(v)
    }
}
