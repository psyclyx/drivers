//! Primary and supply checks for a concurrent branch.
//! linux: smblib_icl_override, smblib_get_prop_typec_mode,
//! smb1398_status_change_work and qg_parallel_status_update.
use crate::{
    Adapter, Charge, Charger, Controller, Fault, Input, Invalid, Partner, Phase, Result, Rp,
    Status,
    error::bus,
    io::expect,
    policy::Setting,
    regs::{
        ADAPTER_ALLOW, AICL_CONT, CHG_ENABLE, CHG_PAUSE, CMD_ICL_OVERRIDE, CMD_IL, DC_LIMIT, FCC,
        FLOAT_VOLTAGE, OTG, RT_STS, USB_ICL_OPTIONS, USB_LIMIT, USB_LOAD, USB_OPTIONS_1,
    },
};
use charger::{
    Load,
    pd::Contract,
    secondary::{Feed, Grant, Role, Supply},
};
use hw::{Diag, Sleep};
use spmi::Spmi;
type Agreement = Option<(Contract, Setting)>;
const fn micro(value: u16) -> u32 {
    value as u32 * 1000
}
const fn load(profile: Charge, input_ma: u16) -> Load {
    Load {
        input_ua: micro(input_ma),
        float_uv: micro(profile.float_mv),
        charge_ua: micro(profile.current_ma),
    }
}
pub(crate) fn enough(grant: Grant, charge: u16, input: u16, voltage: u16) -> bool {
    let primary = grant.primary();
    let rest = grant.remaining();
    rest.float_uv <= micro(voltage)
        && u64::from(primary.input_ua) + u64::from(rest.input_ua) <= u64::from(micro(input))
        && u64::from(primary.charge_ua) + u64::from(rest.charge_ua) <= u64::from(micro(charge))
}
fn pd(grant: Grant, agreement: Agreement) -> Result<Setting> {
    let (contract, setting) = agreement.ok_or(Invalid::Grant)?;
    let source = if contract.pps() {
        Supply::Pps
    } else {
        Supply::Pd
    };
    let feed = grant.feed();
    let Input::Current(ma) = setting.input else {
        return Err(Invalid::Grant.into());
    };
    if feed.supply != source
        || contract.point() != Some(feed.point)
        || grant.primary().input_ua != micro(ma)
    {
        return Err(Invalid::Grant.into());
    }
    Ok(setting)
}
fn usb_limit(port: crate::Port, adapter: Adapter) -> u32 {
    if matches!(adapter, Adapter::Qc2 | Adapter::Qc3) {
        return 0;
    }
    // linux: smblib_get_charge_current. A legacy cable can advertise
    // an invalid Rp, ignore it. USB data limits are host authorization.
    match port.partner {
        Partner::Source(Rp::A3) if !port.legacy => 3_000_000,
        Partner::Source(Rp::A1_5) if !port.legacy => 1_500_000,
        Partner::Source(_) | Partner::Detached
            if matches!(adapter, Adapter::Bc(Charger::Dcp | Charger::Cdp))
                && (port.legacy || port.partner != Partner::Detached) =>
        {
            1_500_000
        }
        Partner::Source(_) if !port.legacy => 900_000,
        _ => 0,
    }
}
fn path(s: Status, wireless: bool) -> Result<()> {
    s.check()?;
    if !matches!(s.phase, Phase::Fast | Phase::Taper) {
        return Err(Fault::Phase(s.phase).into());
    }
    if s.usb() == wireless || s.dc() != wireless || (!wireless && s.suspended()) {
        return Err(Fault::Input(s.path).into());
    }
    if s.temperature & 0x30 != 0 || s.thermal[0] & 0x38 != 0 {
        return Err(Fault::Temperature(if s.temperature & 0x30 != 0 {
            s.temperature
        } else {
            s.thermal[0]
        })
        .into());
    }
    Ok(())
}
impl Controller {
    /// Prepare a grant for a primary current already programmed with
    /// [`Input::Current`] or the DC input DAC. [`super::Link::start`]
    /// checks all retained settings and the independent supply agreement.
    pub fn allocation(&self, role: Role, feed: Feed, total: Load, input_ma: u16) -> Result<Grant> {
        self.exclusive()?;
        let profile = self.profile().ok_or(Invalid::Profile)?;
        let grant =
            Grant::split(role, feed, total, load(profile, input_ma)).ok_or(Invalid::Grant)?;
        self.physical(grant)?;
        Ok(grant)
    }
    fn physical(&self, grant: Grant) -> Result<()> {
        self.termination.available()?;
        let profile = self.profile().ok_or(Invalid::Profile)?;
        let primary = grant.primary();
        let cap = self.cfg.cap;
        let max = if grant.feed().supply == Supply::Wireless {
            cap.dc_ma
        } else {
            cap.usb_ma
        };
        let ma = u16::try_from(primary.input_ua / 1000).map_err(|_| Invalid::Grant)?;
        Input::Current(ma).validate(max)?;
        if primary != load(profile, ma)
            || !enough(
                grant,
                self.cooling.maximum_ma(cap.charge_ma),
                max,
                cap.float_mv,
            )
        {
            return Err(Invalid::Grant.into());
        }
        Ok(())
    }
    pub(super) fn budget(&self, grant: Grant, agreement: Agreement) -> Result<()> {
        self.physical(grant)?;
        let feed = grant.feed();
        match feed.supply {
            Supply::Pps | Supply::Pd => {
                pd(grant, agreement)?;
            }
            _ if agreement.is_some() => return Err(Invalid::Grant.into()),
            Supply::QuickCharge2 | Supply::QuickCharge3 => {
                if self.negotiated() != Some(feed) {
                    return Err(Invalid::Grant.into());
                }
            }
            Supply::Usb => {
                if feed.point.uv != 5_000_000 || self.negotiated().is_some() {
                    return Err(Invalid::Grant.into());
                }
            }
            Supply::Wireless if self.negotiated().is_some() => return Err(Invalid::Grant.into()),
            Supply::Wireless => {}
        }
        Ok(())
    }
    pub(super) async fn qualified<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        grant: Grant,
        agreement: Agreement,
    ) -> Result<()> {
        self.permission()?;
        let p = self.active()?;
        let profile = self.profile().ok_or(Invalid::Profile)?;
        let (fcc, fv) = profile.codes(self.cfg.cap)?;
        for (reg, mask, code) in [
            (CHG_ENABLE, 1, 1),
            (CHG_PAUSE, 1, 0),
            (FCC, 255, fcc),
            (FLOAT_VOLTAGE, 255, fv),
        ] {
            expect(b, h, p.charger, reg, mask, code).await?;
        }
        expect(b, h, p.dcdc, OTG, 1, 0).await?;
        let wireless = grant.feed().supply == Supply::Wireless;
        let status = self.status(b, h).await?;
        path(status, wireless)?;
        if !wireless && self.limited(h.now(), status.aicl) {
            return Err(Fault::Input(status.aicl).into());
        }
        if let Some(zone) = self.zone
            && crate::regulation::Zone::decode(status.temperature)? != zone
        {
            return Err(Fault::Temperature(status.temperature).into());
        }
        let code = (grant.primary().input_ua / 50_000) as u8;
        if wireless {
            expect(b, h, p.dc, CMD_IL, 1, 0).await?;
            expect(b, h, p.dcdc, DC_LIMIT, 255, code).await?;
            let rt = p.dc.byte(b, h, RT_STS).await.map_err(bus)?;
            if rt & 0x10 == 0 {
                return Err(Fault::Input(rt).into());
            }
        } else {
            self.confirm_current(b, h, code).await?;
            self.check_supply(b, h, grant, agreement).await?;
        }
        Ok(())
    }
    pub(crate) async fn confirm_current<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        code: u8,
    ) -> Result<()> {
        let usb = self.active()?.usb;
        for (reg, mask, v) in [
            (CMD_IL, 1, 0),
            (USB_ICL_OPTIONS, 1, 1),
            (CMD_ICL_OVERRIDE, 1, 0),
            (USB_LOAD, 16, 16),
            (USB_LIMIT, 255, code),
        ] {
            expect(b, h, usb, reg, mask, v).await?;
        }
        Ok(())
    }
    pub(crate) async fn confirm_allowance<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        applied: Setting,
    ) -> Result<()> {
        let usb = self.active()?.usb;
        let (code, threshold) = applied.allowance.codes()?;
        expect(b, h, usb, USB_OPTIONS_1, 0x6c, 0).await?;
        expect(b, h, usb, ADAPTER_ALLOW, 0x0f, code).await?;
        if let Some(raw) = threshold {
            expect(b, h, usb, AICL_CONT, 255, raw).await?;
        }
        Ok(())
    }
    async fn check_supply<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        grant: Grant,
        agreement: Agreement,
    ) -> Result<()> {
        let usb = self.cfg.pages.usb;
        let rt = usb.byte(b, h, RT_STS).await.map_err(bus)?;
        if rt & 0x3f != 0x10 {
            return Err(Fault::Input(rt).into());
        }
        let port = self.port(b, h).await?;
        if port.water {
            return Err(Fault::Water.into());
        }
        if port.source || port.vbus_error || port.noncompliant {
            return Err(Invalid::Port.into());
        }
        let attached = matches!(port.partner, Partner::Source(_));
        match grant.feed().supply {
            Supply::Pd | Supply::Pps => {
                if !attached || port.legacy {
                    return Err(Invalid::Port.into());
                }
                let applied = pd(grant, agreement)?;
                self.confirm_allowance(b, h, applied).await?;
            }
            Supply::Usb => {
                expect(b, h, usb, ADAPTER_ALLOW, 15, 0).await?;
                let adapter = self.adapter(b, h).await?;
                if grant.feed().point.ua > usb_limit(port, adapter) {
                    return Err(Invalid::Port.into());
                }
            }
            Supply::QuickCharge2 | Supply::QuickCharge3 => {
                if !(attached || port.legacy && port.partner == Partner::Detached) {
                    return Err(Invalid::Port.into());
                }
                self.confirm_qc(b, h).await?;
            }
            Supply::Wireless => return Err(Invalid::Grant.into()),
        }
        Ok(())
    }
}
