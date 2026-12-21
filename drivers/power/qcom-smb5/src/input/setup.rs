//! Detached input preparation. linux: qpnp-smb5.c, smb5_init_hw,
//! smb5_init_dc_peripheral, smb5_configure_float_charger and
//! smb5-lib.c, smblib_set_sdp_current.
use crate::{
    Adapter, Controller, Invalid, Pages, Result, Role, Unsupported,
    error::bus,
    io::checked,
    regs::{
        AICL_OPTIONS, AICL_RERUN_TIME, CHG_ENABLE, CMD_IL, DC_LIMIT, DC_LOAD, DEBUG_SNK, OTG,
        RESUME_1, RESUME_2, RT_STS, TYPE_C_CFG, TYPE_C_MISC, TYPE_C_MODE, U_USB_CFG, USB_LOAD,
        USB_OPTIONS_2, VCONN,
    },
    wire::encode,
};
use hw::{Diag, Sleep};
use spmi::Spmi;

/// PMIC response to floating data lines. This does not grant an input
/// current or enable charging.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Floating {
    /// Use the dedicated charger result.
    Dedicated = 0,
    /// Treat it as a standard data port.
    Standard = 1,
    /// Suspend the input.
    Suspend = 2,
    /// Inhibit charging.
    DisableCharging = 4,
}

/// Optional USB input timing and collapse response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Conditioning {
    /// Preserve existing AICL, resume and accessory settings.
    Preserve,
    /// Oplus SMB5 branch. Enable both collapse responses and the
    /// glitch filter, run periodic AICL, use the short resume delays
    /// and initialize the sink accessory current detector.
    Oplus,
}

/// Settings to install before selecting a power role.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Setup {
    /// Action on a floating BC1.2 result.
    pub floating: Floating,
    /// Select only the sequence supported by the PMIC integration.
    pub conditioning: Conditioning,
    /// Program the DC ceiling in mA and disable the missing-input
    /// poller. Linux uses 100 mA. None leaves the DC input alone.
    pub dc_ma: Option<u16>,
}
impl Setup {
    async fn program<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        p: Pages,
        dc: Option<u8>,
    ) -> Result<()> {
        if let Some(code) = dc {
            checked(b, h, p.dcdc, DC_LIMIT, 255, code).await?;
            checked(b, h, p.dc, DC_LOAD, 0x20, 0).await?;
        }
        if self.conditioning == Conditioning::Oplus {
            // Keep HDC and the hardware AICL enable as handed off.
            // Do not touch the independent thermal protections.
            for (page, reg, mask, bits) in [
                (p.usb, AICL_OPTIONS, 0xbb, 0x13),
                (p.misc, AICL_RERUN_TIME, 0xff, 1),
                (p.usb, USB_LOAD, 0x0f, 3),
                (p.charger, RESUME_1, 0x02, 0),
                (p.charger, RESUME_2, 0x40, 0),
                (p.typec, DEBUG_SNK, 0x1f, 7),
                (p.usb, TYPE_C_CFG, 0x80, 0),
            ] {
                checked(b, h, page, reg, mask, bits).await?;
            }
        }
        // DCD_TIMEOUT_SEL clear selects 300 ms on SMB5.
        checked(b, h, p.usb, USB_OPTIONS_2, 0x27, self.floating as u8).await
    }
}

impl Controller {
    /// Initialize the inputs before configuring a pack. Use [`Self::typec`]
    /// with [`Role::Disabled`] first. Require no USB cable, boost, VCONN
    /// or charging. When initializing DC, disconnect its source as well.
    /// This inhibits SMB_EN and withdraws any existing pack profile.
    /// No path is resumed. On a partial update, stop, start and repeat.
    pub async fn input_setup<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        setup: Setup,
    ) -> Result<()> {
        let p = self.independent()?;
        let dc = match setup.dc_ma {
            None => None,
            Some(0) => return Err(Invalid::Limit.into()),
            Some(ma) => Some(encode(ma, 0, self.cfg.cap.dc_ma, 50)?),
        };
        if p.typec.byte(b, h, U_USB_CFG).await.map_err(bus)? & 1 != 0 {
            return Err(Unsupported::Micro.into());
        }
        if p.typec.byte(b, h, TYPE_C_MODE).await.map_err(bus)? & 31 != Role::Disabled.bits()
            || p.typec.byte(b, h, TYPE_C_MISC).await.map_err(bus)? & 1 != 0
            || p.typec.byte(b, h, VCONN).await.map_err(bus)? & 2 != 0
            || p.usb.byte(b, h, RT_STS).await.map_err(bus)? & 0x10 != 0
            || p.dcdc.byte(b, h, OTG).await.map_err(bus)? & 1 != 0
            || p.charger.byte(b, h, CHG_ENABLE).await.map_err(bus)? & 1 != 0
            || dc.is_some() && p.dc.byte(b, h, RT_STS).await.map_err(bus)? & 0x10 != 0
        {
            return Err(Invalid::Conflict.into());
        }
        self.begin(b, h).await?;
        let result = setup.program(b, h, p, dc).await;
        self.finish(h, result, None)
    }

    /// Correct a floating BC1.2 result after independent enumeration of
    /// an SDP. First suspend USB and stop charging. Use [`Self::usb`] to
    /// apply the approved standard-port current. Restore the selected
    /// [`Floating`] policy on detach with [`Self::input_setup`].
    pub async fn floating_sdp<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let p = self.independent()?;
        if p.charger.byte(b, h, CHG_ENABLE).await.map_err(bus)? & 1 != 0
            || p.dcdc.byte(b, h, OTG).await.map_err(bus)? & 1 != 0
            || p.usb.byte(b, h, CMD_IL).await.map_err(bus)? & 1 == 0
            || p.usb.byte(b, h, RT_STS).await.map_err(bus)? & 0x3f != 0x10
            || p.usb.byte(b, h, USB_OPTIONS_2).await.map_err(bus)? & 6 != 0
        {
            return Err(Invalid::Conflict.into());
        }
        if self.read_adapter(b, h).await? != Adapter::Floating {
            return Err(Invalid::Port.into());
        }
        checked(b, h, p.usb, USB_OPTIONS_2, 1, 1).await
    }
}
