//! Register operations for one converter.
//! linux: smb1398-charger.c.
use crate::{
    Fault, Invalid, Irq, Result, Status, Unsupported,
    error::bus,
    regs::{
        CFG_DIS_FPF_IREV_BIT, CFG_IREV_REF_BIT, CFG_LOCK_SPARE1_MASK, CFG_TEMP_PIN_ITEMP,
        DIV2_PROTECTION, DIV2_WIN_OV_SEL_MASK, DIV2_WIN_UV_SEL_BIT, EN_DIV2_CP,
        EN_HV_OV_OPTION2_BIT, EN_MV_OV_OPTION2_BIT, EN_SLAVE_OWN_FREQ_BIT, EN_SWITCHER,
        EN_WIN_UV_BIT, IIN_SS_DAC_TARGET, IIN_SS_DAC_VALUE_MASK, INPUT_STATUS, INT_RT_STS,
        MISC_CFG0, MISC_CFG1, MISC_CFG2, MISC_DIV2_3LVL_CTRL, MISC_SL_SWITCH_EN,
        MISC_USB_WLS_SUSPEND, MODE_STATUS, NOLOCK_SPARE, OP_MODE_COMBO, OVP_14V, PERPH0,
        PERPH0_CFG_SDCDC, PERPH0_DIV2_REF_CFG, PERPH0_SSUPPLY_CFG0, PERPH1, PERPH1_LOCK_SPARE,
        REVID, REVID_REVISION4, SEL_OUT_HIGHZ, SEL_OUT_TEMP_MAX_MASK, SEL_OUT_VTEMP,
        SSUPLY_TEMP_CTRL, SW_EN_SWITCHER_BIT, USB_SUSPEND, WIN_OV_500_MV,
    },
    wire,
};
use hw::{Diag, Sleep};
use spmi::{Peripheral, Spmi};

/// One physical converter's pages.
#[derive(Clone, Copy)]
pub(crate) struct Device {
    id: Peripheral,
    pub(crate) p: Peripheral,
    aux: Peripheral,
}
impl Device {
    pub(crate) fn new(sid: u8) -> Result<Self> {
        let page = |number| Peripheral::new(sid, number).ok_or(Invalid::Config);
        Ok(Self {
            id: page(REVID)?,
            p: page(PERPH0)?,
            aux: page(PERPH1)?,
        })
    }
    pub(crate) async fn revision(
        self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<u8> {
        let revision = self.id.byte(b, h, REVID_REVISION4).await.map_err(bus)?;
        if revision == 0xff {
            return Err(Unsupported::Revision(revision).into());
        }
        Ok(revision)
    }
    pub(crate) async fn set(
        self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        reg: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        self.p.update(b, h, reg, mask, value).await.map_err(bus)
    }
    pub(crate) async fn get(
        self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        reg: u8,
    ) -> Result<u8> {
        self.p.byte(b, h, reg).await.map_err(bus)
    }
    /// linux: _smb1398_update_ovp, smb1398_div2_cp_hw_init,
    /// smb1398_div2_cp_slave_probe. Start with both switchers off.
    pub(crate) async fn init(
        self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        revision: u8,
        primary: bool,
    ) -> Result<()> {
        if revision > 2 {
            self.set(
                b,
                h,
                PERPH0_SSUPPLY_CFG0,
                EN_HV_OV_OPTION2_BIT | EN_MV_OV_OPTION2_BIT,
                EN_HV_OV_OPTION2_BIT,
            )
            .await?;
            self.aux
                .update(b, h, PERPH1_LOCK_SPARE, CFG_LOCK_SPARE1_MASK, OVP_14V)
                .await
                .map_err(bus)?;
        }
        if primary {
            self.set(b, h, DIV2_PROTECTION, DIV2_WIN_OV_SEL_MASK, WIN_OV_500_MV)
                .await?;
        }
        self.set(b, h, NOLOCK_SPARE, DIV2_WIN_UV_SEL_BIT, 0).await?;
        if !primary {
            self.set(b, h, PERPH0_CFG_SDCDC, EN_WIN_UV_BIT, 0).await?;
        }
        self.mux(
            b,
            h,
            if primary {
                SEL_OUT_VTEMP
            } else {
                SEL_OUT_HIGHZ
            },
        )
        .await?;
        if primary {
            self.set(b, h, PERPH0_DIV2_REF_CFG, CFG_IREV_REF_BIT, 0)
                .await?;
            self.set(b, h, MISC_DIV2_3LVL_CTRL, 0xff, EN_DIV2_CP)
                .await?;
            self.set(b, h, MISC_CFG1, 0xff, OP_MODE_COMBO).await?;
            self.set(b, h, MISC_CFG0, CFG_DIS_FPF_IREV_BIT, 0).await?;
        }
        self.set(b, h, MISC_CFG0, SW_EN_SWITCHER_BIT, SW_EN_SWITCHER_BIT)
            .await?;
        if !primary {
            self.set(
                b,
                h,
                NOLOCK_SPARE,
                EN_SLAVE_OWN_FREQ_BIT,
                EN_SLAVE_OWN_FREQ_BIT,
            )
            .await?;
        }
        self.verify(b, h, revision, primary).await
    }
    /// Recheck protection thresholds and switch ownership. A completed
    /// bridge transaction does not imply the target retained its value.
    pub(crate) async fn verify(
        self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        revision: u8,
        primary: bool,
    ) -> Result<()> {
        if revision > 2 {
            let hv = self.get(b, h, PERPH0_SSUPPLY_CFG0).await?;
            let ovp = self.aux.byte(b, h, PERPH1_LOCK_SPARE).await.map_err(bus)?;
            if hv & (EN_HV_OV_OPTION2_BIT | EN_MV_OV_OPTION2_BIT) != EN_HV_OV_OPTION2_BIT
                || ovp & CFG_LOCK_SPARE1_MASK != OVP_14V
            {
                return Err(Fault::Readback(self.p.sid()).into());
            }
        }
        let spare = self.get(b, h, NOLOCK_SPARE).await?;
        let ctrl = self.get(b, h, MISC_CFG0).await?;
        let correct = if primary {
            ctrl & CFG_DIS_FPF_IREV_BIT == 0
                && self.get(b, h, DIV2_PROTECTION).await? & DIV2_WIN_OV_SEL_MASK == WIN_OV_500_MV
                && self.get(b, h, PERPH0_DIV2_REF_CFG).await? & CFG_IREV_REF_BIT == 0
                && self.get(b, h, MISC_DIV2_3LVL_CTRL).await? == EN_DIV2_CP
                && self.get(b, h, MISC_CFG1).await? == OP_MODE_COMBO
        } else {
            spare & EN_SLAVE_OWN_FREQ_BIT != 0
                && self.get(b, h, PERPH0_CFG_SDCDC).await? & EN_WIN_UV_BIT == 0
        };
        if !correct || spare & DIV2_WIN_UV_SEL_BIT != 0 || ctrl & SW_EN_SWITCHER_BIT == 0 {
            return Err(Fault::Readback(self.p.sid()).into());
        }
        Ok(())
    }
    /// linux: smb1398_div2_cp_isns_mode_control.
    pub(crate) async fn mux(
        self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        selection: u8,
    ) -> Result<()> {
        self.set(b, h, SSUPLY_TEMP_CTRL, SEL_OUT_TEMP_MAX_MASK, selection)
            .await?;
        self.set(b, h, MISC_CFG2, CFG_TEMP_PIN_ITEMP, 0).await
    }
    /// linux: smb1398_div2_cp_switcher_en.
    pub(crate) async fn switch(
        self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        enable: bool,
    ) -> Result<()> {
        let usb = if enable { 0 } else { USB_SUSPEND };
        let en = if enable { EN_SWITCHER } else { 0 };
        self.set(b, h, MISC_USB_WLS_SUSPEND, USB_SUSPEND, usb)
            .await?;
        self.set(b, h, MISC_SL_SWITCH_EN, EN_SWITCHER, en).await?;
        if self.get(b, h, MISC_SL_SWITCH_EN).await? & EN_SWITCHER != en
            || self.get(b, h, MISC_USB_WLS_SUSPEND).await? & USB_SUSPEND != usb
        {
            return Err(Fault::Readback(self.p.sid()).into());
        }
        Ok(())
    }
    /// linux: smb1398_set_iin_ma. The plan contains exact DAC multiples.
    pub(crate) async fn limit(
        self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
        ua: u32,
    ) -> Result<()> {
        let code = (ua / wire::STEP) as u8;
        self.set(b, h, IIN_SS_DAC_TARGET, IIN_SS_DAC_VALUE_MASK, code)
            .await?;
        if wire::input(self.get(b, h, IIN_SS_DAC_TARGET).await?) != ua {
            return Err(Fault::Readback(self.p.sid()).into());
        }
        Ok(())
    }
    pub(crate) async fn status(
        self,
        b: &mut impl Spmi,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Status> {
        let mut values = [0; 6];
        self.p
            .read(b, h, MODE_STATUS, &mut values)
            .await
            .map_err(bus)?;
        let [mode, window, vin, fault, buck, regulation] = values;
        Ok(Status {
            mode,
            window,
            vin,
            fault,
            buck,
            regulation,
            inputs: self.get(b, h, INPUT_STATUS).await?,
            enable: self.get(b, h, MISC_SL_SWITCH_EN).await?,
            lines: Irq {
                first: self.get(b, h, INT_RT_STS).await?,
                second: self.aux.byte(b, h, INT_RT_STS).await.map_err(bus)?,
            },
            limit_ua: wire::input(self.get(b, h, IIN_SS_DAC_TARGET).await?),
        })
    }
}
