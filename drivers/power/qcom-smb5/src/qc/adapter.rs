//! Manual QC commands and measured transitions.
//! linux: smblib_dp_pulse, smblib_dm_pulse, smblib_force_vbus_voltage,
//! smblib_hvdcp_adaptive_voltage_change and smblib_run_aicl.
use super::{FIVE, Link, MANUAL, Mode, Owner, STEP, frequency};
use crate::{
    Adapter, Controller, Fault, Input, Invalid, Result, Wait,
    error::bus,
    io::{adc as conversion, checked, expect},
    regs::{
        ADAPTER_ALLOW, AICL_OPTIONS, AICL_STATUS, APSD_STATUS, CMD_HVDCP, FSW_SEL, QC_CHANGE,
        USB_LIMIT, USB_OPTIONS_1,
    },
};
use adc::{Samples, Voltage, Window};
use hw::{
    Diag, Sleep,
    wait::{Paced, delay},
};
use spmi::Spmi;
const INCR: u8 = 1;
const DECR: u8 = 2;
pub(super) const FORCE5: u8 = 8;
const FORCE9: u8 = 16;
const FORCE12: u8 = 32;
const fn fixed(mv: u16) -> u8 {
    match mv {
        12000 => FORCE12,
        9000 => FORCE9,
        _ => FORCE5,
    }
}
/// Completed APSD and QC detection. QC3 also requires authentication.
pub(super) const fn protocol(s: u8, r: u8) -> Option<Mode> {
    if s & 3 != 3 {
        return None;
    }
    match Adapter::decode(s, r) {
        Adapter::Qc2 => Some(Mode::Fixed),
        Adapter::Qc3 if s & 4 != 0 => Some(Mode::Pulsed),
        _ => None,
    }
}
pub(crate) const fn next(mode: Mode, mv: u16, target: u16) -> (u16, u8) {
    match mode {
        Mode::Fixed => (target, fixed(target)),
        Mode::Pulsed if mv < target => (mv + STEP, INCR),
        Mode::Pulsed => (mv - STEP, DECR),
    }
}
impl Controller {
    async fn manual<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mode: Mode,
    ) -> Result<()> {
        let p = self.cfg.pages;
        let owner = self.qc.owner.ok_or(Invalid::State)?;
        expect(
            b,
            h,
            p.usb,
            USB_OPTIONS_1,
            owner.settings.options(),
            MANUAL | 0x40,
        )
        .await?;
        let mut apsd = [0; 2];
        p.usb
            .read(b, h, APSD_STATUS, &mut apsd)
            .await
            .map_err(bus)?;
        if protocol(apsd[0], apsd[1]) != Some(mode) {
            return Err(Fault::Adapter.into());
        }
        Ok(())
    }
    pub(crate) async fn confirm_qc<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let owner = self.qc.owner.ok_or(Invalid::State)?;
        let mode = owner.mode()?;
        self.manual(b, h, mode).await?;
        let p = self.cfg.pages;
        let feed = self.negotiated().ok_or(Invalid::Grant)?;
        let limit = p.usb.byte(b, h, USB_LIMIT).await.map_err(bus)?;
        if limit == 0 || u32::from(limit) * 50_000 > feed.point.ua {
            return Err(Invalid::Grant.into());
        }
        expect(b, h, p.usb, ADAPTER_ALLOW, 15, 0).await?;
        expect(b, h, p.usb, AICL_OPTIONS, 4, 4).await?;
        expect(b, h, p.dcdc, AICL_STATUS, 0x41, 1).await?;
        if mode == Mode::Fixed {
            expect(b, h, p.usb, QC_CHANGE, 7, fixed(owner.mv) >> 3).await?;
        }
        Ok(())
    }
}
impl<B: Spmi + ?Sized, A: Voltage<B> + ?Sized> Link<'_, B, A> {
    pub(super) async fn sink<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.ctrl.active()?;
        self.ctrl.check_sink(self.b, h).await
    }
    async fn result<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<[u8; 2]> {
        let mut apsd = [0; 2];
        self.ctrl
            .cfg
            .pages
            .usb
            .read(self.b, h, APSD_STATUS, &mut apsd)
            .await
            .map_err(bus)?;
        Ok(apsd)
    }
    pub(super) async fn identify<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Mode> {
        let mut poll = Paced::start(h, Wait::ChargeAdapter, self.ctrl.cfg.timeouts.apsd);
        loop {
            self.sink(h).await?;
            let [s, r] = self.result(h).await?;
            if let Some(mode) = protocol(s, r) {
                return Ok(poll.ready(mode));
            }
            if s & 0x40 != 0 {
                return Err(Fault::Adapter.into());
            }
            poll.not_yet(u16::from_le_bytes([s, r])).await?;
        }
    }
    async fn authorized<H: Sleep + Diag + ?Sized>(&mut self, h: &H, mode: Mode) -> Result<()> {
        self.sink(h).await?;
        self.ctrl.manual(self.b, h, mode).await
    }
    async fn meter<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Samples> {
        let cfg = self.owner()?.settings;
        adc::measure(self.adc, self.b, h, self.channel, cfg.samples)
            .await
            .map_err(conversion)
    }
    /// Check both the hardware band and a fresh terminal reading. In
    /// pulse mode a stationary reading inside adjacent windows cannot
    /// qualify a new level.
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        mode: Mode,
        mv: u16,
        before: Option<(u32, bool)>,
    ) -> Result<u32> {
        let cfg = self.owner()?.settings;
        let target = Window::around(u32::from(mv) * 1000, cfg.tolerance_uv);
        let mut poll = Paced::start(h, Wait::Vbus, cfg.voltage);
        loop {
            self.authorized(h, mode).await?;
            let s = self.meter(h).await?;
            let band = match mode {
                Mode::Fixed => {
                    self.ctrl
                        .cfg
                        .pages
                        .usb
                        .byte(self.b, h, QC_CHANGE)
                        .await
                        .map_err(bus)?
                        & 7
                        == fixed(mv) >> 3
                }
                Mode::Pulsed => before
                    .is_none_or(|(uv, up)| (s.mean > uv) == up && s.mean.abs_diff(uv) >= 100_000),
            };
            if band && target.accepts(s) {
                return Ok(poll.ready(s.mean));
            }
            poll.not_yet(s.mean).await?;
        }
    }
    pub(super) async fn fsw<H: Sleep + Diag + ?Sized>(&mut self, h: &H, mv: u16) -> Result<()> {
        checked(
            self.b,
            h,
            self.ctrl.cfg.pages.dcdc,
            FSW_SEL,
            0xff,
            frequency(mv).bits(),
        )
        .await
    }
    pub(super) async fn command<H: Sleep + Diag + ?Sized>(&mut self, h: &H, cmd: u8) -> Result<()> {
        self.ctrl
            .cfg
            .pages
            .usb
            .write(self.b, h, CMD_HVDCP, &[cmd])
            .await
            .map_err(bus)?;
        delay(h, self.owner()?.settings.settle).await;
        Ok(())
    }
    pub(super) async fn baseline<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        mode: Mode,
    ) -> Result<()> {
        self.authorized(h, mode).await?;
        let s = self.meter(h).await?;
        let tolerance = self.owner()?.settings.tolerance_uv;
        let wrong_band = mode == Mode::Fixed
            && self
                .ctrl
                .cfg
                .pages
                .usb
                .byte(self.b, h, QC_CHANGE)
                .await
                .map_err(bus)?
                & 7
                != 1;
        if wrong_band || !Window::around(5_000_000, tolerance).accepts(s) {
            self.command(h, FORCE5).await?;
        }
        self.level(h, mode, FIVE, None).await?;
        self.fsw(h, FIVE).await?;
        self.ctrl.qc.owner.as_mut().ok_or(Invalid::State)?.mv = FIVE;
        Ok(())
    }
    pub(super) async fn live<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        mode: Mode,
        mv: u16,
    ) -> Result<()> {
        if self.ctrl.negotiated().is_some() {
            self.sink(h).await?;
            self.ctrl.confirm_qc(self.b, h).await?;
        } else {
            self.authorized(h, mode).await?;
        }
        let s = self.meter(h).await?;
        if !Window::around(u32::from(mv) * 1000, self.owner()?.settings.tolerance_uv).accepts(s) {
            return Err(Fault::Voltage(s.mean).into());
        }
        if mode == Mode::Fixed {
            expect(
                self.b,
                h,
                self.ctrl.cfg.pages.usb,
                QC_CHANGE,
                7,
                fixed(mv) >> 3,
            )
            .await?;
        }
        let status = self.ctrl.status(self.b, h).await?;
        status.check()?;
        if !status.usb() || status.suspended() || status.dc() || status.aicl & 0x41 != 1 {
            return Err(Fault::Input(status.path).into());
        }
        Ok(())
    }
    pub(super) async fn change<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        owner: Owner,
        target: u16,
        ma: u16,
        standby_cap: u16,
    ) -> Result<u16> {
        let mode = owner.mode()?;
        let standby = owner.settings.transition_ma.min(ma).min(standby_cap);
        self.ctrl
            .program_usb(self.b, h, Input::Current(standby))
            .await?;
        let mut mv = owner.mv;
        let mut before = self.level(h, mode, mv, None).await?;
        // At most 35 individual 200 mV commands or one fixed change.
        for _ in 0..35 {
            if mv == target {
                break;
            }
            let (new, cmd) = next(mode, mv, target);
            if new > mv {
                self.fsw(h, new).await?;
            }
            self.authorized(h, mode).await?;
            self.command(h, cmd).await?;
            before = self.level(h, mode, new, Some((before, new > mv))).await?;
            if new < mv {
                self.fsw(h, new).await?;
            }
            mv = new;
        }
        if mv != target {
            return Err(Invalid::Range.into());
        }
        self.ctrl.program_usb(self.b, h, Input::Current(ma)).await?;
        self.ctrl.restart_aicl(self.b, h, true).await?;
        let settled = self.ctrl.wait_aicl(self.b, h).await?.min(ma);
        if settled == 0 {
            return Err(Fault::Input(0).into());
        }
        if settled != ma {
            self.ctrl
                .program_usb(self.b, h, Input::Current(settled))
                .await?;
        }
        self.live(h, mode, mv).await?;
        Ok(settled)
    }
}
