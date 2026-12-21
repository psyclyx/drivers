//! Undervoltage and release.
//! linux: smb5_usbin_uv_irq_handler, smblib_hvdcp_exit_config and
//! smblib_typec_source_removal.
use super::{
    COLLAPSE, FIVE, Link, Mode, OPTIONS, Owner, QC2_MAX, State,
    adapter::{FORCE5, protocol},
};
use crate::{
    Fault, Invalid, Result, Wait,
    error::bus,
    io::{adc as conversion, checked},
    regs::{
        AICL_OPTIONS, APSD_STATUS, CMD_APSD, FSW_SEL, PULSE_MAX, QC_CHANGE, RT_STS, USB_OPTIONS_1,
    },
    secondary::combine,
};
use adc::{Voltage, Window};
use hw::{Diag, Sleep, lifecycle::enter, wait::Paced};
use spmi::Spmi;
impl<B: Spmi + ?Sized, A: Voltage<B> + ?Sized> Link<'_, B, A> {
    /// After a QC2 undervoltage, reduce the ceiling by one hardware band
    /// and rerun APSD at the transition current. The caller must first
    /// stop all secondaries. Until release a lower ceiling stays in force.
    /// A collapse at 5 V requires release and fresh qualification.
    pub async fn collapse<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<u16> {
        self.ctrl.unleased()?;
        let mut owner = self.owner()?;
        if owner.mode() != Ok(Mode::Fixed)
            || !matches!(self.ctrl.qc_state(), State::Active | State::Failed)
        {
            return Err(Invalid::State.into());
        }
        let p = self.ctrl.active()?;
        self.ctrl.qc.interrupt(h);
        self.ctrl.suspend_usb(self.b, h).await?;
        let raw = p.usb.byte(self.b, h, QC_CHANGE).await.map_err(bus)?;
        let lower = match raw & 7 {
            4 => 9000,
            2 => FIVE,
            _ => return Err(Fault::Adapter.into()),
        };
        if lower >= owner.settings.maximum_mv {
            return Err(Invalid::Range.into());
        }
        owner.settings.maximum_mv = lower;
        self.ctrl.qc.owner = Some(owner);
        self.discover(h, true).await?;
        Ok(lower)
    }
    async fn returned<H: Sleep + Diag + ?Sized>(&mut self, h: &H, owner: Owner) -> Result<bool> {
        let p = self.ctrl.cfg.pages.usb;
        let cfg = owner.settings;
        let mut wait = Paced::start(h, Wait::Vbus, cfg.voltage);
        loop {
            let rt = p.byte(self.b, h, RT_STS).await.map_err(bus)?;
            if rt & 0x10 == 0 {
                return Ok(wait.ready(false));
            }
            let samples = adc::measure(self.adc, self.b, h, self.channel, cfg.samples)
                .await
                .map_err(conversion)?;
            if Window::around(5_000_000, cfg.tolerance_uv).accepts(samples) {
                return Ok(wait.ready(true));
            }
            wait.not_yet(samples.mean).await?;
        }
    }
    async fn restore<H: Sleep + Diag + ?Sized>(&mut self, h: &H, owner: Owner) -> Result<()> {
        let p = self.ctrl.cfg.pages;
        self.ctrl.suspend_usb(self.b, h).await?;
        let rt = p.usb.byte(self.b, h, RT_STS).await.map_err(bus)?;
        let mut apsd = [0; 2];
        p.usb
            .read(self.b, h, APSD_STATUS, &mut apsd)
            .await
            .map_err(bus)?;
        if rt & 0x10 != 0 && protocol(apsd[0], apsd[1]).is_some() {
            checked(self.b, h, p.usb, USB_OPTIONS_1, 0x20, 0).await?;
            self.command(h, FORCE5).await?;
        }
        // Never restore autonomous high voltage on a live cable.
        let saved = owner.saved;
        checked(self.b, h, p.usb, USB_OPTIONS_1, OPTIONS, saved.options & 8).await?;
        let attached = self.returned(h, owner).await?;
        let pulse = checked(self.b, h, p.usb, PULSE_MAX, QC2_MAX, saved.ceiling).await;
        let aicl = checked(self.b, h, p.usb, AICL_OPTIONS, COLLAPSE, saved.aicl).await;
        combine(pulse, aicl)?;
        if attached {
            self.fsw(h, FIVE).await?;
            if saved.options & 8 != 0 {
                p.usb.write(self.b, h, CMD_APSD, &[1]).await.map_err(bus)?;
            }
        } else {
            checked(self.b, h, p.dcdc, FSW_SEL, 255, saved.frequency).await?;
        }
        Ok(())
    }
    /// Suspend the USB input, lower a still-attached source to 5 V and
    /// restore the prior pulse limit, collapse setting and BC1.2 enable.
    /// Leave HV operation disabled. Retry after bus recovery or unplug.
    pub async fn release<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.ctrl.unleased()?;
        let Some(owner) = self.ctrl.qc.owner else {
            return Ok(());
        };
        self.ctrl.qc.feed = None;
        enter(h, &mut self.ctrl.qc.state, State::Releasing);
        match self.restore(h, owner).await {
            Ok(()) => {
                self.ctrl.qc.owner = None;
                enter(h, &mut self.ctrl.qc.state, State::Idle);
                Ok(())
            }
            Err(e) => Err(self.failed(h, e).await),
        }
    }
}
