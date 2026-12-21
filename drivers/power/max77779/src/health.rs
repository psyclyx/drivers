//! Pack history and gauge aging controls.
//!
//! linux: maxfg_collect_history_data, maxfg_{aafv,aacv}_apply and
//! max77779_fg_{nregister,register}_write. The caller supplies every
//! chemistry limit and selects the appropriate aging band.
use crate::{
    Fault, Gauge, Invalid, Result, Sample, Sense,
    error::bus,
    gauge::{Learned, VLOCK},
};
use hw::{Diag, Sleep};
use i2c::{Addr, Client, I2c};

const NLOCK: u16 = 2;
const RELAX: u8 = 0xb6;
const CONVERGENCE: u8 = 0xb7;
const TEMP: u8 = 9;
const CURRENT: u8 = 10;
const VOLT: u8 = 11;
const MISC: u8 = 0xf;
const FULL: u8 = 0x13;
const EMPTY: u8 = 0x1f;
const TERM: u8 = 0x29;
const HOLD: u8 = 0x3a;
const DQ: u8 = 0x45;
const DP: u8 = 0x46;

/// Health and history snapshot. Apply cycle, time, temperature and SOC
/// qualification to the impedance before using it in a health estimate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct History {
    /// Learned counter state.
    pub learned: Learned,
    /// Nominal gauge capacity in raw counts.
    pub design: u16,
    /// TimerH, 3.2 hours per count.
    pub timer: u16,
    /// Mixed SOC in 1/256 percent.
    pub mixed: u16,
    /// Voltage-derived SOC in 1/256 percent.
    pub voltage_soc: u16,
    /// Signed slow cell resistance in microohms.
    pub resistance_uohm: i64,
    /// Minimum and maximum temperature codes in degrees Celsius.
    pub temperature: [i8; 2],
    /// Minimum and maximum current codes.
    pub current: [i8; 2],
    /// Minimum and maximum voltage in units of 20 mV.
    pub voltage: [u8; 2],
    scale: Sense,
}
impl History {
    /// Integer field age in hours.
    pub const fn hours(self) -> u32 {
        self.timer as u32 * 32 / 10
    }
    /// CLHI layout of maxfg_eeprom_history. The history fields are
    /// lossy. Timer, voltages and current use the low bits of their
    /// respective bins. Temperature and capacity saturate.
    pub fn record(self) -> Result<[u8; 12]> {
        if self.design == 0 {
            return Err(Invalid::Model.into());
        }
        let mut out = [0; 12];
        let capacity = |v: u16| (u32::from(v) * 800 / u32::from(self.design)).min(1023);
        let soc = |v: u16| u32::from(v >> 9) & 63;
        let packed = capacity(self.learned.full_nom)
            | capacity(self.learned.full_rep) << 10
            | soc(self.mixed) << 20
            | soc(self.voltage_soc) << 26;
        out[..2].copy_from_slice(&self.learned.tempco.to_le_bytes());
        out[2..4].copy_from_slice(&self.learned.rcomp0.to_le_bytes());
        out[4] = (u32::from(self.timer) * 192 / 7200) as u8;
        out[5..9].copy_from_slice(&packed.to_le_bytes());
        let [min, max] = self.voltage;
        out[9] = (max.wrapping_sub(210) & 15) | (min.wrapping_sub(125).wrapping_mul(2) << 4);
        let temperature = |value: i16| (value / 3).clamp(0, 15).cast_unsigned() as u8;
        out[10] = temperature(i16::from(self.temperature[1]) - 25)
            | temperature(i16::from(self.temperature[0]) + 20) << 4;
        out[11] = self.scale.current_bin(i16::from(self.current[1]))
            | self.scale.current_bin(-i16::from(self.current[0])) << 4;
        Ok(out)
    }
    /// Reject a mismatched sample or out-of-window observation.
    pub fn impedance(self, sample: Sample, limits: Qualification) -> Option<u32> {
        let p = sample.pack()?;
        if self.learned.cycles != sample.cycles
            || self.timer < limits.min_timer
            || self.learned.cycles < limits.min_quarter_cycles
            || !(limits.soc.0..=limits.soc.1).contains(&p.soc())
            || !(limits.temperature_mc.0..=limits.temperature_mc.1).contains(&p.temperature_mc)
        {
            return None;
        }
        u32::try_from(self.resistance_uohm).ok().filter(|&v| v != 0)
    }
}
/// Pack-specific qualification of the RSlow impedance reading.
#[derive(Debug, Clone, Copy)]
pub struct Qualification {
    /// Inclusive SOC window in basis points.
    pub soc: (u16, u16),
    /// Inclusive temperature window in millidegrees Celsius.
    pub temperature_mc: (i32, i32),
    /// Minimum observation time in TimerH counts.
    pub min_timer: u16,
    /// Required number of quarter cycles.
    pub min_quarter_cycles: u16,
}
/// AAFV full-charge calibration at a caller-selected float voltage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Full {
    /// Full SOC threshold, whole percent.
    pub percent: u8,
    /// Four-bit full-update slope.
    pub fus: u8,
    /// Gauge IChgTerm in sense-resistor current units.
    pub termination: u16,
}
impl Full {
    fn valid(self) -> bool {
        (1..=100).contains(&self.percent)
            && self.fus <= 15
            && (1..=0x7fff).contains(&self.termination)
    }
    /// Pick the highest applicable voltage drop, from an ascending
    /// list in microvolts. Reject malformed or unsorted tables.
    pub fn select(bands: &[(u32, Self)], drop_uv: u32) -> Result<Self> {
        if bands.windows(2).any(|pair| pair[0].0 >= pair[1].0) || bands.iter().any(|p| !p.1.valid())
        {
            return Err(Invalid::Model.into());
        }
        bands
            .iter()
            .rev()
            .find(|p| p.0 <= drop_uv)
            .map(|p| p.1)
            .ok_or(Invalid::Model.into())
    }
    /// Update caller-owned parameters to retain the adjustment on reload.
    pub fn seed(self, model: &mut crate::Model) -> Result<()> {
        if !self.valid() {
            return Err(Invalid::Model.into());
        }
        model.full_soc = u16::from(self.percent) << 8;
        model.misc = (model.misc & 0xfff) | u16::from(self.fus) << 12;
        model.termination = self.termination;
        Ok(())
    }
}
/// Adjust the VEmpty register relative to the original pack setting.
/// VRecovery must remain strictly above VEmpty plus EmptyVoltHold.
/// linux: maxfg_aacv_apply, calculate_vr_threshold.
pub const fn cutoff(base: u16, offset_mv: i16, soc_hold: u16) -> Option<u16> {
    let target = (base as i32 >> 7) * 10 + offset_mv as i32;
    if target < 10 || target > 5110 {
        return None;
    }
    let hold = ((soc_hold >> 5) & 127) * 10;
    let next = (target.cast_unsigned() as u16 + hold) / 40 + 1;
    if next > 127 {
        return None;
    }
    let old = base & 127;
    Some((target.cast_unsigned() as u16 / 10) << 7 | if old > next { old } else { next })
}
/// dPAcc and dQAcc from one accepted relaxation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Accumulators {
    /// Percentage.
    pub dp: u16,
    /// Charge.
    pub dq: u16,
}
/// One replayable maintenance request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Update {
    /// Adjust full SOC, learning slope and termination current.
    Full(Full),
    /// Restore full-update slope after a charge cycle.
    Slope(u8),
    /// Apply a millivolt offset relative to the model's VEmpty word.
    Empty(u16, i16),
    /// NVM shadow convergence parameter for this pack.
    Convergence(Addr, u16),
    /// NVM shadow RelaxCFG.
    Relax(Addr, u16),
    /// Override relax learning with the last qualified accumulators.
    Accumulate(Accumulators),
    /// Reseed extrema after successful host history storage.
    ClearHistory,
}
impl Gauge {
    /// Capture a history entry before clearing extrema. The owner
    /// controls storage frequency and pack association.
    pub async fn history<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        shadow: Addr,
    ) -> Result<History> {
        let learned = self.learned(b, h, shadow).await?;
        let hist = History {
            learned,
            design: self.read(b, h, 0x18).await?,
            timer: self.read(b, h, 0xbe).await?,
            mixed: self.read(b, h, 0x0d).await?,
            voltage_soc: self.read(b, h, 0x39).await?,
            resistance_uohm: self.scale.resistance_uohm(self.read(b, h, 0x14).await?),
            temperature: self
                .read(b, h, TEMP)
                .await?
                .to_le_bytes()
                .map(u8::cast_signed),
            current: self
                .read(b, h, CURRENT)
                .await?
                .to_le_bytes()
                .map(u8::cast_signed),
            voltage: self.read(b, h, VOLT).await?.to_le_bytes(),
            scale: self.scale,
        };
        self.valid(b, h).await?;
        Ok(hist)
    }
    /// Pending after cancellation or a failed write. Replay it or
    /// reload the full model before trusting further measurements.
    pub const fn unfinished(&self) -> Option<Update> {
        self.adjustment
    }
    async fn changes<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        update: Update,
    ) -> Result<([(u8, u16); 3], usize)> {
        let no = (0, 0);
        let fields = match update {
            Update::Full(f) if f.valid() => {
                let misc = (self.read(b, h, MISC).await? & 0xfff) | u16::from(f.fus) << 12;
                (
                    [
                        (FULL, u16::from(f.percent) << 8),
                        (MISC, misc),
                        (TERM, f.termination),
                    ],
                    3,
                )
            }
            Update::Slope(fus) if fus < 16 => {
                let misc = (self.read(b, h, MISC).await? & 0xfff) | u16::from(fus) << 12;
                ([(MISC, misc), no, no], 1)
            }
            Update::Empty(base, offset) => {
                let value =
                    cutoff(base, offset, self.read(b, h, HOLD).await?).ok_or(Invalid::Model)?;
                ([(EMPTY, value), no, no], 1)
            }
            Update::Convergence(_, v) => ([(CONVERGENCE, v), no, no], 1),
            Update::Relax(_, v) => ([(RELAX, v), no, no], 1),
            Update::Accumulate(v) => ([(DP, v.dp), (DQ, v.dq), no], 2),
            Update::ClearHistory => ([(TEMP, 0x807f), (CURRENT, 0x807f), (VOLT, 0x00ff)], 3),
            _ => return Err(Invalid::Model.into()),
        };
        Ok(fields)
    }
    /// Program calibrated runtime settings without a flash commit.
    /// Serialize against model loading, gauge sampling and the IRQ worker.
    /// After cancellation call `secure`, then replay [`Gauge::unfinished`].
    pub async fn tune<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        update: Update,
    ) -> Result<()> {
        let (target, lock) = match update {
            Update::Convergence(addr, _) | Update::Relax(addr, _) => {
                if addr == self.c.addr {
                    return Err(Invalid::Model.into());
                }
                (Client::new(addr), NLOCK)
            }
            _ => (self.c, VLOCK),
        };
        if self.adjustment.is_some_and(|pending| pending != update) {
            return Err(Invalid::State.into());
        }
        self.ready(b, h).await?;
        self.healthy(b, h).await?;
        let (writes, count) = self.changes(b, h, update).await?;
        self.adjustment = Some(update);
        let result = async {
            self.locks(b, h, lock, false).await?;
            for &(r, value) in &writes[..count] {
                target.write_reg16_le(b, h, r, value).await.map_err(bus)?;
                // Max/min registers track new extremes immediately.
                if update != Update::ClearHistory
                    && target.read_reg16_le(b, h, r).await.map_err(bus)? != value
                {
                    return Err(Fault::Mismatch(r).into());
                }
            }
            Ok(())
        }
        .await;
        self.finish(b, h, lock, result).await?;
        self.adjustment = None;
        self.valid(b, h).await
    }
}
