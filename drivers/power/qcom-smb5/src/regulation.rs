//! Hardware thermal sources and pack JEITA arbitration.
//!
//! linux: qpnp-smb5.c, smb5_configure_internal_pull and
//! smb5_configure_mitigation. smb5-lib.c, smblib_update_jeita,
//! smblib_get_thermal_threshold and smblib_soft_jeita_arb_wa.
use crate::{
    Cap, Charge, Controller, Fault, Invalid, Result,
    error::bus,
    io::{checked, expect},
    regs::{
        ADC_ENABLE, ADC_PULL, CHG_TEMP, DIE_HIGH, JEITA_EN, JEITA_HARD, JEITA_SOFT, SMB_HIGH,
        THERMREG_SRC,
    },
};
use hw::{Diag, Sleep};
mod cooling;
pub use cooling::Governor;
pub(crate) use cooling::Vote;
use spmi::{Peripheral, Spmi};
use thermal::Curve;
/// ADC thermistor bias.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Pull {
    /// No internal bias.
    Off,
    /// 30 kilohms.
    K30,
    /// 100 kilohms.
    K100,
    /// 400 kilohms.
    K400,
}
/// Die-temperature input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Die {
    /// External software management.
    External,
    /// Retain only the hard comparator.
    Comparator,
    /// Hardware ADC and comparator.
    Adc,
}
/// Sources controlling the hardware input current limit. The PMIC's
/// battery and miscellaneous bias fields are retained.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mitigation {
    /// Die sensing mode.
    pub die: Die,
    /// Connector ADC.
    pub connector: bool,
    /// Skin ADC.
    pub skin: bool,
    /// Connector resistor, or retain firmware configuration.
    pub connector_pull: Option<Pull>,
    /// External charger resistor, or retain firmware configuration.
    pub smb_pull: Option<Pull>,
}
impl Mitigation {
    /// BATIF ADC channel and MISC source bits. With no ADC selected
    /// software owns ICL. The external charger source is preserved.
    pub const fn bits(self) -> (u8, u8) {
        let (mut channels, mut source) = match self.die {
            Die::Adc => (4, 3),
            Die::Comparator => (0, 1),
            Die::External => (0, 0),
        };
        if self.connector {
            channels |= 16;
            source |= 16;
        }
        if self.skin {
            channels |= 2;
            source |= 4;
        }
        if channels == 0 {
            source |= 128;
        }
        (channels, source)
    }
}
/// Raw NTC codes, descending as temperature increases.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Band {
    /// Cold comparator.
    pub cold: u16,
    /// Hot comparator.
    pub hot: u16,
}
impl Band {
    /// Convert calibrated millidegree trips to the PMIC's raw units.
    pub fn from_curve(curve: Curve<'_>, cold: i32, hot: i32) -> Result<Self> {
        let code = |t| {
            curve
                .threshold(t)
                .ok()
                .and_then(|raw| u16::try_from(raw).ok())
                .ok_or(Invalid::Range)
        };
        let band = Self {
            cold: code(cold)?,
            hot: code(hot)?,
        };
        if !band.valid() {
            return Err(Invalid::Range.into());
        }
        Ok(band)
    }
    /// Nonempty negative-temperature-coefficient interval.
    pub const fn valid(self) -> bool {
        self.hot < self.cold
    }
    /// Both thresholds lie strictly inside another band.
    pub const fn inside(self, other: Self) -> bool {
        self.valid() && other.hot < self.hot && self.cold < other.cold
    }
    /// CHGR_JEITA_HOT_THRESHOLD_MSB through cold LSB.
    pub const fn bytes(self) -> [u8; 4] {
        let [a, b] = self.hot.to_be_bytes();
        let [c, d] = self.cold.to_be_bytes();
        [a, b, c, d]
    }
    fn parse([a, b, c, d]: [u8; 4]) -> Self {
        Self {
            hot: u16::from_be_bytes([a, b]),
            cold: u16::from_be_bytes([c, d]),
        }
    }
}
/// Outer hardware shutdowns and inner reduction thresholds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Jeita {
    /// Always active hard limits.
    pub hard: Band,
    /// Cool and warm trips.
    pub soft: Band,
}
/// Accepted temperature band when the charge profile was selected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Zone {
    /// No reduction.
    Normal,
    /// Cool pack.
    Cool,
    /// Warm pack.
    Warm,
}
impl Zone {
    /// Reject hard, automatic fault protection or inconsistent flags.
    pub const fn decode(bits: u8) -> Result<Self> {
        match bits & 63 {
            0 => Ok(Self::Normal),
            16 => Ok(Self::Cool),
            32 => Ok(Self::Warm),
            _ => Err(crate::Error::Device(Fault::Temperature(bits))),
        }
    }
}
/// Optional host-controlled reductions beneath independent hard trips.
/// Every profile is prevalidated, including the recharge threshold.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Programmed thermal bands.
    pub trips: Jeita,
    /// Inner pair used while a reduction is active.
    pub release: Band,
    /// Unreduced battery profile.
    pub normal: Charge,
    /// Cool-pack ceiling.
    pub cool: Charge,
    /// Warm-pack ceiling.
    pub warm: Charge,
}
impl Plan {
    /// Validate every limit before an electrical change.
    pub fn validate(self, cap: Cap) -> Result<()> {
        if !self.trips.soft.inside(self.trips.hard) || !self.release.inside(self.trips.soft) {
            return Err(Invalid::Range.into());
        }
        self.normal.codes(cap)?;
        for reduction in [self.cool, self.warm] {
            reduction.codes(cap)?;
            if reduction.float_mv > self.normal.float_mv
                || reduction.current_ma > self.normal.current_ma
            {
                return Err(Invalid::Limit.into());
            }
        }
        Ok(())
    }
    /// Select the profile and the next pair of thresholds.
    pub const fn selection(self, zone: Zone) -> (Charge, Band) {
        match zone {
            Zone::Normal => (self.normal, self.trips.soft),
            Zone::Cool => (self.cool, self.release),
            Zone::Warm => (self.warm, self.release),
        }
    }
}
/// Readback for handoff and verification. Read raw thresholds even if
/// firmware has left an inactive comparator unprogrammed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Analog {
    /// BATIF ADC channel enable bits.
    pub channels: u8,
    /// BATIF internal resistor selectors.
    pub pulls: u8,
    /// MISC thermal regulation sources.
    pub sources: u8,
    /// Charger JEITA enable bits.
    pub enable: u8,
    /// Both sets of pack comparators.
    pub trips: Jeita,
    /// Big-endian die threshold.
    pub die: u16,
    /// Big-endian charger thermistor threshold.
    pub smb: u16,
}
async fn pair<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, const N: usize>(
    b: &mut B,
    h: &H,
    p: Peripheral,
    r: u8,
) -> Result<[u8; N]> {
    let mut bytes = [0; N];
    p.read(b, h, r, &mut bytes).await.map_err(bus)?;
    Ok(bytes)
}
async fn install<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    p: Peripheral,
    r: u8,
    band: Band,
) -> Result<()> {
    for (index, bytes) in band.bytes().as_chunks::<2>().0.iter().enumerate() {
        let reg = r + index as u8 * 2;
        crate::io::store(b, h, p, reg, *bytes).await?;
    }
    Ok(())
}
impl Controller {
    /// Read source settings and trip points without changing the analog mux.
    pub async fn analog<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Analog> {
        let p = self.active()?;
        let charger = p.charger;
        Ok(Analog {
            channels: p.battery.byte(b, h, ADC_ENABLE).await.map_err(bus)?,
            pulls: p.battery.byte(b, h, ADC_PULL).await.map_err(bus)?,
            sources: p.misc.byte(b, h, THERMREG_SRC).await.map_err(bus)?,
            enable: charger.byte(b, h, JEITA_EN).await.map_err(bus)?,
            trips: Jeita {
                soft: Band::parse(pair(b, h, charger, JEITA_SOFT).await?),
                hard: Band::parse(pair(b, h, charger, JEITA_HARD).await?),
            },
            die: u16::from_be_bytes(pair(b, h, p.misc, DIE_HIGH).await?),
            smb: u16::from_be_bytes(pair(b, h, p.misc, SMB_HIGH).await?),
        })
    }
    /// Apply ADC sources and optional JEITA bands with charging off.
    /// Set hardware hard protection whenever writing pack thresholds.
    /// Reapply the pack profile before enabling the converter.
    pub async fn thermal<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mitigation: Mitigation,
        jeita: Option<Jeita>,
    ) -> Result<()> {
        let p = self.exclusive()?;
        if jeita.is_some_and(|t| !t.soft.inside(t.hard)) {
            return Err(Invalid::Range.into());
        }
        self.begin(b, h).await?;
        let result = async {
            for (pull, shift) in [(mitigation.connector_pull, 4), (mitigation.smb_pull, 6)] {
                if let Some(v) = pull {
                    checked(b, h, p.battery, ADC_PULL, 3 << shift, (v as u8) << shift).await?;
                }
            }
            let (channels, source) = mitigation.bits();
            if channels != 0 {
                checked(b, h, p.battery, ADC_ENABLE, 0x16, channels).await?;
            }
            checked(b, h, p.misc, THERMREG_SRC, 0x9f, source).await?;
            if let Some(trips) = jeita {
                install(b, h, p.charger, JEITA_HARD, trips.hard).await?;
                install(b, h, p.charger, JEITA_SOFT, trips.soft).await?;
                checked(b, h, p.charger, JEITA_EN, 0x10, 0x10).await?;
            }
            Ok(())
        }
        .await;
        self.finish(h, result, None)
    }
    /// Last explicitly selected software zone, if any.
    pub const fn zone(&self) -> Option<Zone> {
        self.zone
    }
    // A periodic worker can retain an unchanged active profile. Confirm
    // the hardware zone and both limits before relying on the cache.
    pub(crate) async fn regulated<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        plan: Plan,
    ) -> Result<bool> {
        let Some(zone) = self.zone else {
            return Ok(false);
        };
        let (charge, soft) = plan.selection(zone);
        if self.profile != Some(charge) {
            return Ok(false);
        }
        let p = self.active()?.charger;
        if Zone::decode(p.byte(b, h, CHG_TEMP).await.map_err(bus)?)? != zone {
            return Ok(false);
        }
        expect(b, h, p, JEITA_EN, 31, 16).await?;
        for (offset, band) in [(JEITA_HARD, plan.trips.hard), (JEITA_SOFT, soft)] {
            if pair::<_, _, 4>(b, h, p, offset).await? != band.bytes() {
                return Err(Fault::Readback(offset).into());
            }
        }
        Ok(true)
    }
    /// Select a reduced or normal pack profile on the temperature IRQ.
    /// Stop secondary paths first. Verify the installed hard trips,
    /// suppress hardware soft votes and program hysteresis and limits
    /// while inhibited. [`Self::enable`] verifies the zone again.
    pub async fn regulate<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        plan: Plan,
    ) -> Result<Zone> {
        let p = self.exclusive()?.charger;
        plan.validate(self.cfg.cap)?;
        self.cooling.apply(plan.normal).ok_or(Invalid::Conflict)?;
        self.begin(b, h).await?;
        let result = async {
            expect(b, h, p, JEITA_EN, 16, 16).await?;
            if pair::<_, _, 4>(b, h, p, JEITA_HARD).await? != plan.trips.hard.bytes() {
                return Err(Fault::Readback(JEITA_HARD).into());
            }
            let soft = Band::parse(pair(b, h, p, JEITA_SOFT).await?);
            if soft != plan.release && soft != plan.trips.soft {
                return Err(Fault::Readback(JEITA_SOFT).into());
            }
            let zone = Zone::decode(p.byte(b, h, CHG_TEMP).await.map_err(bus)?)?;
            let (charge, thresholds) = plan.selection(zone);
            checked(b, h, p, JEITA_EN, 15, 0).await?;
            install(b, h, p, JEITA_SOFT, thresholds).await?;
            let effective = self.cooling.apply(charge).ok_or(Invalid::Conflict)?;
            self.program(b, h, effective, effective.codes(self.cfg.cap)?)
                .await?;
            Ok(zone)
        }
        .await;
        let profile = result.as_ref().ok().map(|zone| plan.selection(*zone).0);
        let zone = self.finish(h, result, profile)?;
        self.zone = Some(zone);
        Ok(zone)
    }
}
