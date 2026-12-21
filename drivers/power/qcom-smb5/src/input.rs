//! Input budget selection, APSD, AICL, OTG and PD thresholds.
//! linux: drivers/power/supply/qcom/smb5-lib.c.
use crate::{
    Adapter, Controller, Error, Fault, Invalid, Result, Wait,
    error::bus,
    io::checked,
    regs::{
        ADAPTER_ALLOW, AICL_5V, AICL_CMD, AICL_CONT, AICL_OPTIONS, AICL_RERUN_TIME, AICL_STATUS,
        APSD_STATUS, CHG_ENABLE, CMD_APSD, CMD_ICL_OVERRIDE, CMD_IL, DC_LIMIT, ICL_MAX_STATUS, OTG,
        OTG_CFG, OTG_CURRENT, RT_STS, TYPE_C_MISC, USB_ICL_OPTIONS, USB_LIMIT, USB_LOAD,
        USB_OPTIONS_1,
    },
    wire::encode,
};
use hw::{Diag, Sleep, wait::Paced};
use spmi::Spmi;
mod setup;
pub use setup::{Conditioning, Floating, Setup};
/// USB51-mode current selection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Standard {
    /// USB 2.0 before configuration.
    Usb2Low,
    /// USB 3 before configuration.
    Usb3Low,
    /// USB 2.0 configured.
    Usb2High,
    /// USB 3 configured.
    Usb3High,
}

impl Standard {
    /// Current limit in milliamps and ICL_OPTIONS bits 2 and 1.
    pub const fn settings(self) -> (u16, u8) {
        match self {
            Self::Usb2Low => (100, 0),
            Self::Usb3Low => (150, 4),
            Self::Usb2High => (500, 2),
            Self::Usb3High => (900, 6),
        }
    }
}
/// USB input policy for an already identified port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input {
    /// Suspend the USB input.
    Suspend,
    /// Software override for a USB data port.
    Standard(Standard),
    /// High current mode with an explicit limit in milliamps.
    Current(u16),
    /// Permit automatic source detection with a configured ceiling in milliamps.
    Automatic(u16),
}

impl Input {
    /// Validate against the wired input cap.
    pub fn validate(self, cap: u16) -> Result<()> {
        match self {
            Self::Suspend => Ok(()),
            Self::Standard(mode) => (mode.settings().0 <= cap)
                .then_some(())
                .ok_or(Error::Invalid(Invalid::Limit)),
            Self::Current(ma) | Self::Automatic(ma) if ma >= 50 => {
                encode(ma, 0, cap.min(5000), 50)?;
                Ok(())
            }
            _ => Err(Error::Invalid(Invalid::Limit)),
        }
    }
}
/// Automatic input current limit configuration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Aicl {
    /// Threshold for 5 V adapters.
    pub usb_mv: u16,
    /// Threshold for continuously adjustable supplies.
    pub continuous_mv: u16,
    /// Reevaluate every 12 seconds.
    pub periodic: bool,
    /// Use the ADC.
    pub adc: bool,
    /// Suspend on collapse.
    pub suspend: bool,
}

impl Aicl {
    /// Two contiguous step ranges. linux: smblib_set_aicl_cont_threshold.
    pub const fn continuous(mv: u16) -> Result<u8> {
        if mv < 5600 {
            return encode(mv, 4000, 5500, 100);
        }
        match encode(mv, 5600, 11800, 200) {
            Ok(v) => Ok(v + 16),
            Err(e) => Err(e),
        }
    }
    /// Threshold readback in millivolts.
    pub const fn threshold(raw: u8) -> Option<u16> {
        if raw < 16 {
            Some(4000 + raw as u16 * 100)
        } else if raw <= 47 {
            Some(5600 + (raw as u16 - 16) * 200)
        } else {
            None
        }
    }
    /// Both threshold codes and USBIN_AICL_OPTIONS_CFG.
    pub fn codes(self) -> Result<(u8, u8, u8)> {
        let low = encode(self.usb_mv, 4000, 4700, 100)?;
        let high = Self::continuous(self.continuous_mv)?;
        Ok((
            low,
            high,
            4 | u8::from(self.periodic) << 4
                | u8::from(self.adc) << 3
                | u8::from(self.suspend) << 7,
        ))
    }
}
/// Adapter allowance for a contract already authorized by policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Allowance {
    /// Release the software voltage override.
    Automatic,
    /// Fixed 5000, 9000 or 12000 mV.
    Fixed(u16),
    /// Continuous mode with an exact AICL threshold in mV.
    Continuous(u16),
}

impl Allowance {
    /// Compute a continuous threshold from a minimum negotiated voltage.
    /// linux: smblib_set_usb_pd_allowed_voltage. Applies 1 V of headroom,
    /// the 5 V constant-current cap and the two AICL step sizes.
    pub const fn for_pps(mv: u16, constant_current: bool) -> Result<Self> {
        if mv < 3300 || mv > 12000 {
            return Err(Error::Invalid(Invalid::Range));
        }
        let mut threshold = mv - 1000;
        if threshold < 4000 {
            threshold = 4000;
        }
        if constant_current && threshold > 5000 {
            threshold = 5000;
        }
        let step = if threshold < 5600 { 100 } else { 200 };
        Ok(Self::Continuous(threshold / step * step))
    }
    /// Adapter override followed by an optional continuous threshold.
    pub fn codes(self) -> Result<(u8, Option<u8>)> {
        match self {
            Self::Automatic => Ok((0, None)),
            Self::Fixed(5000) => Ok((1, None)),
            Self::Fixed(9000) => Ok((2, None)),
            Self::Fixed(12000) => Ok((4, None)),
            Self::Fixed(_) => Err(Error::Invalid(Invalid::Range)),
            Self::Continuous(mv) => Ok((8, Some(Aicl::continuous(mv)?))),
        }
    }
}
impl Controller {
    /// Apply a new budget before unsuspending. The automatic mode
    /// leaves final selection to hardware, subject to the adapter type.
    /// linux: smblib_set_icl_current, smblib_icl_override.
    pub async fn usb<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        input: Input,
    ) -> Result<()> {
        self.exclusive()?;
        if let Some(feed) = self.negotiated() {
            match input {
                Input::Current(ma) if u32::from(ma) * 1000 <= feed.point.ua => {}
                Input::Suspend => {
                    self.qc.interrupt(h);
                    return self.suspend_usb(b, h).await;
                }
                _ => return Err(Invalid::Limit.into()),
            }
        }
        let result = self.program_usb(b, h, input).await;
        if result.is_err() && self.negotiated().is_some() {
            self.qc.interrupt(h);
            return crate::secondary::combine(result, self.suspend_usb(b, h).await);
        }
        result
    }
    pub(crate) async fn program_usb<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        input: Input,
    ) -> Result<()> {
        let pages = self.active()?;
        let usb = pages.usb;
        input.validate(self.cfg.cap.usb_ma)?;
        if input == Input::Suspend {
            return checked(b, h, usb, CMD_IL, 1, 1).await;
        }
        if self.termination.vote.usb {
            return Err(Invalid::Conflict.into());
        }
        if pages.dcdc.byte(b, h, OTG).await.map_err(bus)? & 1 != 0 {
            return Err(Error::Invalid(Invalid::Conflict));
        }
        let automatic = self.set_limit(b, h, input).await?;
        checked(b, h, usb, CMD_IL, 1, 0).await?;
        if automatic {
            self.restart_aicl(b, h, false).await?;
        }
        Ok(())
    }

    // Set the override without resuming a path suspended by hardware.
    pub(crate) async fn set_limit<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        input: Input,
    ) -> Result<bool> {
        let usb = self.cfg.pages.usb;
        input.validate(self.cfg.cap.usb_ma)?;
        let (mode, command, override_after) = match input {
            Input::Standard(standard) => (standard.settings().1, 1, 0),
            Input::Current(ma) | Input::Automatic(ma) => {
                let raw = (ma / 50) as u8;
                usb.write(b, h, USB_LIMIT, &[raw]).await.map_err(bus)?;
                if usb.byte(b, h, USB_LIMIT).await.map_err(bus)? != raw {
                    return Err(Error::Device(Fault::Readback(USB_LIMIT)));
                }
                (
                    1,
                    0,
                    if matches!(input, Input::Current(_)) {
                        16
                    } else {
                        0
                    },
                )
            }
            Input::Suspend => return Err(Error::Invalid(Invalid::State)),
        };
        checked(b, h, usb, USB_ICL_OPTIONS, 7, mode).await?;
        checked(b, h, usb, CMD_ICL_OVERRIDE, 1, command).await?;
        checked(b, h, usb, USB_LOAD, 0x10, override_after).await?;
        Ok(override_after == 0)
    }
    /// Program DC input current or suspend it with zero.
    pub async fn dc<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        ma: u16,
    ) -> Result<()> {
        let p = self.independent()?;
        if ma > 0 {
            if self.termination.vote.dc {
                return Err(Invalid::Conflict.into());
            }
            let raw = encode(ma, 0, self.cfg.cap.dc_ma, 50)?;
            p.dcdc.write(b, h, DC_LIMIT, &[raw]).await.map_err(bus)?;
            if p.dcdc.byte(b, h, DC_LIMIT).await.map_err(bus)? != raw {
                return Err(Error::Device(Fault::Readback(DC_LIMIT)));
            }
        }
        checked(b, h, p.dc, CMD_IL, 1, u8::from(ma == 0)).await
    }
    /// Set an OTG current before enabling the boost converter. Withdraw
    /// charging and suspend USB input first. Zero disables boost.
    /// linux: smblib_vbus_regulator_enable.
    pub async fn otg<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        ma: u16,
    ) -> Result<()> {
        let p = self.independent()?;
        if ma == 0 {
            return checked(b, h, p.dcdc, OTG, 1, 0).await;
        }
        let raw = encode(ma, 500, self.cfg.cap.otg_ma, 500)?;
        if p.usb.byte(b, h, CMD_IL).await.map_err(bus)? & 1 == 0
            || p.charger.byte(b, h, CHG_ENABLE).await.map_err(bus)? & 1 != 0
        {
            return Err(Error::Invalid(Invalid::Conflict));
        }
        if p.typec.byte(b, h, TYPE_C_MISC).await.map_err(bus)? & 0x80 != 0 {
            return Err(Error::Device(Fault::Water));
        }
        let status = p.battery.byte(b, h, RT_STS).await.map_err(bus)?;
        if status & 0xfc != 0 {
            return Err(Error::Device(Fault::Battery(status)));
        }
        checked(b, h, p.dcdc, OTG_CFG, 2, 0).await?;
        p.dcdc.write(b, h, OTG_CURRENT, &[raw]).await.map_err(bus)?;
        if p.dcdc.byte(b, h, OTG_CURRENT).await.map_err(bus)? != raw {
            return Err(Error::Device(Fault::Readback(OTG_CURRENT)));
        }
        checked(b, h, p.dcdc, OTG, 1, 1).await
    }
    /// Set voltage allowance and optional continuous-mode AICL after
    /// negotiation. The caller must enforce the actual source limits.
    pub async fn allowance<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        policy: Allowance,
    ) -> Result<()> {
        let usb = self.independent()?.usb;
        let (code, continuous) = policy.codes()?;
        if code == 1 {
            hw::wait::delay(h, self.cfg.timeouts.safe5v).await;
        }
        checked(b, h, usb, ADAPTER_ALLOW, 15, code).await?;
        if let Some(raw) = continuous {
            checked(b, h, usb, AICL_CONT, u8::MAX, raw).await?;
        }
        Ok(())
    }
    /// Enable BC1.2 or hand the input to PD. Disable autonomous HV
    /// negotiation and authentication when PD is selected.
    pub async fn detection<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        bc: bool,
    ) -> Result<()> {
        let usb = self.independent()?.usb;
        checked(b, h, usb, USB_OPTIONS_1, 0x6c, u8::from(bc) << 3).await
    }
    /// Read APSD once. linux: smblib_get_apsd_result.
    pub async fn adapter<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Adapter> {
        self.active()?;
        self.read_adapter(b, h).await
    }
    pub(crate) async fn read_adapter<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Adapter> {
        let mut data = [0; 2];
        self.cfg
            .pages
            .usb
            .read(b, h, APSD_STATUS, &mut data)
            .await
            .map_err(bus)?;
        Ok(Adapter::decode(data[0], data[1]))
    }
    /// Restart detection on a connected port. The caller must have
    /// enabled BC1.2 and disconnected the data path.
    pub async fn detect<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Adapter> {
        let usb = self.independent()?.usb;
        if usb.byte(b, h, USB_OPTIONS_1).await.map_err(bus)? & 8 == 0 {
            return Err(Error::Invalid(Invalid::State));
        }
        usb.write(b, h, CMD_APSD, &[1]).await.map_err(bus)?;
        let mut poll = Paced::start(h, Wait::Apsd, self.cfg.timeouts.apsd);
        loop {
            let input = usb.byte(b, h, RT_STS).await.map_err(bus)?;
            if input & 0x10 == 0 {
                return Err(Error::Device(Fault::Input(input)));
            }
            let adapter = self.adapter(b, h).await?;
            if adapter != Adapter::Pending {
                return Ok(poll.ready(adapter));
            }
            poll.not_yet_unread().await?;
        }
    }
    /// Set both voltage thresholds before enabling AICL.
    pub async fn aicl<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        aicl: Aicl,
    ) -> Result<()> {
        let p = self.independent()?;
        let (low, high, mode) = aicl.codes()?;
        checked(b, h, p.usb, AICL_5V, 255, low).await?;
        checked(b, h, p.usb, AICL_CONT, 255, high).await?;
        if aicl.periodic {
            checked(b, h, p.misc, AICL_RERUN_TIME, 255, 1).await?;
        }
        checked(b, h, p.usb, AICL_OPTIONS, 0xbc, mode).await
    }
    /// Trigger a rerun, optionally restarting from the lowest step.
    pub async fn trigger_aicl<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        restart: bool,
    ) -> Result<()> {
        self.independent()?;
        self.restart_aicl(b, h, restart).await
    }
    pub(crate) async fn restart_aicl<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        restart: bool,
    ) -> Result<()> {
        self.active()?
            .misc
            .write(b, h, AICL_CMD, &[if restart { 2 } else { 1 }])
            .await
            .map_err(bus)
    }
    /// Wait for the active AICL measurement and return the result in mA.
    pub async fn wait_aicl<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        let page = self.active()?.dcdc;
        if !self.cfg.timeouts.aicl.is_paced() {
            return Err(Invalid::Range.into());
        }
        let mut poll = Paced::start(h, Wait::Aicl, self.cfg.timeouts.aicl);
        loop {
            let status = page.byte(b, h, AICL_STATUS).await.map_err(bus)?;
            if status & 1 != 0 {
                let code = page.byte(b, h, ICL_MAX_STATUS + 2).await.map_err(bus)?;
                return Ok(poll.ready(u16::from(code) * 50));
            }
            poll.not_yet(status).await?;
        }
    }
}
