//! Local connector resistance detection.
//! linux: max77759_contaminant.c and max77779_contaminant.c.
use crate::{
    Controller, Detected, Error, Invalid, Result, State,
    regs::{
        ADC_CTRL1, ADC_STATUS, CC_CTRL1, CC_CTRL2, CC_CTRL3, CC_STATUS2, COMMAND, EXTENDED_STATUS,
        POWER_CTRL, POWER_STATUS, ROLE_CTRL, SBU_CTRL1, TCPC_CTRL, VENDOR_ALERT_MASK,
        VENDOR_EXTBST_CTRL, VENDOR_SBUSW_CTRL,
    },
};
use hw::{Diag, Sleep, lifecycle::enter};
use i2c::I2c;

/// Hardware low-power monitoring while detached.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Watch {
    /// Return to ordinary DRP search.
    Off,
    /// Check for a conductive path.
    Wet,
    /// Wake on a dry transition.
    Dry,
}
/// AP classification from the two pull-up and two sideband samples.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Condition {
    /// No low-resistance path detected.
    Clear,
    /// Comparator reports a sink.
    Sink,
    /// Loading on CC only.
    Floating,
    /// Low resistance on both CC and SBU.
    Contaminant,
}
/// Resistance estimate at 1 µA in kΩ. MAX77779 has a SAR ADC and
/// MAX77759 has a flash converter with an offset.
pub const fn resistance(sar: bool, sample: u8) -> u16 {
    if sar {
        (sample as u32 * 4900 / 1000) as u16
    } else {
        300 + sample as u16 * 25
    }
}
/// Diagnostic values before any policy decision.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Measurement {
    /// CC1 and CC2, kΩ.
    pub cc: [u16; 2],
    /// SBU1 and SBU2, kΩ.
    pub sbu: [u16; 2],
    /// Comparator flags observed in each orientation.
    pub flags: [u8; 2],
}
impl Measurement {
    /// linux: max777x9_detect_contaminant, AP path.
    pub const fn condition(self) -> Condition {
        if self.flags[0] & 2 == 0 || self.flags[1] & 0x20 == 0 {
            Condition::Sink
        } else if self.cc[0] >= 1000 && self.cc[1] >= 1000 {
            Condition::Clear
        } else if self.sbu[0] < 1000 || self.sbu[1] < 1000 {
            Condition::Contaminant
        } else {
            Condition::Floating
        }
    }
}
/// ADC channels required by the selected detection path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Channels {
    /// Initial CC and SBU measurement with both orientation comparators.
    All = 0x10,
    /// Dry-state check after contamination, leave CC current sources off.
    SbuOnly = 0x30,
}
/// Unscaled connector data for the optional MAXQ companion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Raw {
    /// Sampled channels.
    pub channels: Channels,
    /// SAR converter used.
    pub sar: bool,
    /// CC1 and CC2 raw codes, zero in an SBU-only check.
    pub cc: [u8; 2],
    /// SBU1 and SBU2 raw codes.
    pub sbu: [u8; 2],
    /// Raw comparator outputs, zero in an SBU-only check.
    pub flags: [u8; 2],
}
impl Raw {
    /// Apply the local ADC conversion to a complete measurement.
    pub fn measurement(self) -> Option<Measurement> {
        if self.channels == Channels::SbuOnly {
            return None;
        }
        Some(Measurement {
            cc: self.cc.map(|v| resistance(self.sar, v)),
            sbu: self.sbu.map(|v| resistance(self.sar, v)),
            flags: self.flags,
        })
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Saved {
    cc1: u8,
    cc2: u8,
    sbu: Option<u8>,
    adc: u8,
    ctrl: u8,
    power: u8,
    role: u8,
    switch: u8,
}
impl Controller {
    async fn isolated<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.idle()?;
        self.check_extended(true)?;
        if self.read(b, h, POWER_STATUS).await? & 0x37 != 0
            || self.read(b, h, POWER_CTRL).await? & 1 != 0
            || self.read(b, h, EXTENDED_STATUS).await? & 1 == 0
            || self.read(b, h, VENDOR_EXTBST_CTRL).await? & 1 != 0
        {
            return Err(Error::Invalid(Invalid::Powered));
        }
        Ok(())
    }
    /// Configure autonomous detection and restart connection search.
    /// Quiesce all external paths first. linux: max77779_enable_dry_detection,
    /// max77759_enable_contaminant_detection.
    pub async fn watch<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mode: Watch,
    ) -> Result<()> {
        self.isolated(b, h).await?;
        let sar = self.detected().is_some_and(Detected::max77779);
        if mode != Watch::Off {
            self.update(b, h, CC_CTRL3, if sar { 0xfb } else { 0xf9 }, 0x61)
                .await?;
        }
        if mode == Watch::Wet {
            self.update(b, h, VENDOR_ALERT_MASK + 1, 2, 0).await?;
            self.update(b, h, POWER_CTRL, 0x10, 0).await?;
        } else {
            self.update(
                b,
                h,
                VENDOR_ALERT_MASK + 1,
                2,
                (self.cfg.vendor_mask >> 8) as u8,
            )
            .await?;
        }
        self.update(b, h, CC_CTRL1, 0x80, u8::from(mode == Watch::Dry) << 7)
            .await?;
        let lp = match mode {
            Watch::Off => 0,
            Watch::Dry => 8,
            Watch::Wet => 0x18,
        };
        self.update(b, h, CC_CTRL2, 0x18, lp).await?;
        self.write(b, h, ROLE_CTRL, 0x4a).await?;
        self.update(b, h, TCPC_CTRL, 0x40, 0x40).await?;
        self.write(b, h, COMMAND, 0x99).await
    }
    async fn sample<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        sar: bool,
        channel: u8,
    ) -> Result<u8> {
        if sar {
            self.update(b, h, POWER_CTRL, 0x40, 0x40).await?;
        }
        self.update(b, h, ADC_CTRL1, 0xe1, channel << 5).await?;
        self.update(b, h, ADC_CTRL1, 1, 1).await?;
        let t = self.cfg.timeouts;
        hw::wait::delay(
            h,
            if channel == 2 || channel == 5 {
                t.first
            } else {
                t.settle
            },
        )
        .await;
        let raw = self.read(b, h, ADC_STATUS).await?;
        self.update(b, h, ADC_CTRL1, 1, 0).await?;
        self.update(b, h, ADC_CTRL1, 0xe0, 0).await?;
        if sar {
            self.update(b, h, POWER_CTRL, 0x40, 0).await?;
        }
        Ok(raw)
    }
    async fn measure<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        sar: bool,
        channels: Channels,
    ) -> Result<Raw> {
        self.write(b, h, ROLE_CTRL, 15).await?;
        let mut cc = [0; 2];
        let mut sbu = [0; 2];
        let mut flags = [0; 2];
        let cc_ovp = if sar { 0x80 } else { 0x40 };
        if channels == Channels::All {
            for (i, entry) in cc.iter_mut().enumerate() {
                self.update(b, h, CC_CTRL2, 0x1f, 9).await?;
                self.update(b, h, CC_CTRL2, cc_ovp, cc_ovp).await?;
                *entry = self.sample(b, h, sar, 2 + i as u8 * 2).await?;
                self.update(b, h, CC_CTRL2, cc_ovp, 0).await?;
            }
        }
        let (reg, mask, current) = if sar {
            (SBU_CTRL1, 0x64, 0x44)
        } else {
            (CC_CTRL2, 0x20, 0x20)
        };
        for (i, entry) in sbu.iter_mut().enumerate() {
            self.update(b, h, reg, 0x80, 0x80).await?;
            self.update(b, h, reg, mask, current).await?;
            *entry = self.sample(b, h, sar, 5 + i as u8).await?;
            self.update(b, h, reg, mask, 0).await?;
            self.update(b, h, reg, 0x80, 0).await?;
        }
        if channels == Channels::All {
            self.update(b, h, CC_CTRL2, 7, 3).await?;
            self.update(b, h, CC_CTRL1, 0x20, 0x20).await?;
            self.update(b, h, CC_CTRL2, 0x18, 0).await?;
            hw::wait::delay(h, self.cfg.timeouts.settle).await;
            for (i, entry) in flags.iter_mut().enumerate() {
                self.update(b, h, TCPC_CTRL, 1, i as u8).await?;
                hw::wait::delay(h, self.cfg.timeouts.settle).await;
                *entry = self.read(b, h, CC_STATUS2).await?;
            }
        }
        Ok(Raw {
            channels,
            sar,
            cc,
            sbu,
            flags,
        })
    }
    pub(crate) async fn restore<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if let Some(old) = self.saved {
            self.write(b, h, CC_CTRL2, old.cc2).await?;
            if let Some(v) = old.sbu {
                self.write(b, h, SBU_CTRL1, v).await?;
            }
            self.write(b, h, ADC_CTRL1, old.adc).await?;
            self.write(b, h, CC_CTRL1, old.cc1).await?;
            self.write(b, h, POWER_CTRL, old.power).await?;
            self.write(b, h, TCPC_CTRL, old.ctrl).await?;
            self.write(b, h, VENDOR_SBUSW_CTRL, old.switch).await?;
            self.write(b, h, ROLE_CTRL, old.role).await?;
            self.saved = None;
        }
        Ok(())
    }
    /// Measure a detached, externally isolated connector. Temporarily
    /// switches the internal current sources and analog protection.
    /// Keep the port isolated until completion. If cancelled or failed,
    /// run `stop` or `start` on this same controller to restore settings.
    pub async fn connector<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Measurement> {
        self.raw(b, h, Channels::All)
            .await?
            .measurement()
            .ok_or(Invalid::Detection.into())
    }
    /// Read unscaled samples for MAXQ. The same external isolation and
    /// recovery requirements apply as for [`Self::connector`].
    pub async fn raw<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channels: Channels,
    ) -> Result<Raw> {
        self.isolated(b, h).await?;
        let sar = self.detected().is_some_and(Detected::max77779);
        let old = Saved {
            cc1: self.read(b, h, CC_CTRL1).await?,
            cc2: self.read(b, h, CC_CTRL2).await?,
            sbu: if sar {
                Some(self.read(b, h, SBU_CTRL1).await?)
            } else {
                None
            },
            adc: self.read(b, h, ADC_CTRL1).await?,
            ctrl: self.read(b, h, TCPC_CTRL).await?,
            power: self.read(b, h, POWER_CTRL).await?,
            role: self.read(b, h, ROLE_CTRL).await?,
            switch: self.read(b, h, VENDOR_SBUSW_CTRL).await?,
        };
        if old.switch != 0 || old.adc & 1 != 0 {
            return Err(Error::Invalid(Invalid::Powered));
        }
        self.saved = Some(old);
        enter(h, &mut self.state, State::Measuring);
        let result = self.measure(b, h, sar, channels).await;
        if result == Err(Error::Gone) {
            enter(h, &mut self.state, State::Failed);
            return result;
        }
        if let Err(e) = self.restore(b, h).await {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        enter(h, &mut self.state, State::Running);
        result
    }
}
