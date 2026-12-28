//! PMIC temperature alarms with independent stage thresholds: TEMP_GEN2
//! v2 (a DAC for each stage) and TEMP_ALARM_LITE (a warning and a shutdown
//! comparator). linux: thermal/qcom/qcom-spmi-temp-alarm.c.
//!
//! [`crate::alarm`] drives the older blocks, whose single threshold code
//! moves all three stages. Both of these keep their shutdown in hardware,
//! so there is no handoff to undo when the worker stops.
use crate::{
    Fault, Invalid, Result, Unsupported,
    alarm::{Sample, State},
    error::bus,
    wire,
};
use hw::{Diag, Sleep, lifecycle::enter};
use spmi::{Peripheral, Spmi};
use thermal::Zones;

const STATUS: u8 = 0x08;
const IRQ_STATUS: u8 = 0x10;
const ALARM_CTRL: u8 = 0x46;
const TEMP_DAC_STG1: u8 = 0x47;
const LITE_TEMP_CFG1: u8 = 0x50;
const LITE_THRESHOLD: u8 = 0x0c;
const FORCE_ENABLE: u8 = 1 << 7;
const HYSTERESIS: i32 = 2_000;
const DEFAULT_TEMP: i32 = 37_000;

/// Threshold hardware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Gen2 v2.0 and later. Stages at 80 °C and up in 0.625 °C steps.
    Dac,
    /// Warning and shutdown comparators with four settings each.
    Lite,
}
impl Kind {
    /// Highest setting of each stage. linux: temp_dac_max.
    const DAC_MAX: [i32; 3] = [119_375, 159_375, 159_375];
    /// linux: temp_map_lite_warning, temp_map_lite_shutdown.
    const LITE: [[i32; 4]; 2] = [
        [115_000, 125_000, 135_000, 145_000],
        [135_000, 145_000, 160_000, 175_000],
    ];
    /// Register field and effective temperature of one stage, rounded down
    /// to a hardware step. `None` outside the range. The middle stage of
    /// [`Kind::Lite`] has no comparator, so it has no field either.
    /// linux: qpnp_tm_set_temp_dac_thresh, qpnp_tm_set_temp_lite_thresh.
    #[must_use]
    pub const fn code(self, stage: usize, temperature: i32) -> Option<(u8, i32)> {
        if stage > 2 {
            return None;
        }
        match self {
            Self::Dac => {
                if temperature < 80_000 || temperature > Self::DAC_MAX[stage] {
                    return None;
                }
                let code = ((temperature - 80_000).cast_unsigned() / 625) as u8;
                Some((code, self.decode(stage, code)))
            }
            Self::Lite => {
                if stage == 1 {
                    return None;
                }
                let map = Self::LITE[stage / 2];
                if temperature < map[0] || temperature > map[3] {
                    return None;
                }
                let mut code = 3;
                while map[code] > temperature {
                    code -= 1;
                }
                Some(((code as u8) << 2, map[code]))
            }
        }
    }
    /// Temperature of a register value. The middle Lite stage reads as the
    /// shutdown.
    #[must_use]
    pub const fn decode(self, stage: usize, value: u8) -> i32 {
        match self {
            Self::Dac => 80_000 + value as i32 * 625,
            Self::Lite => {
                Self::LITE[if stage == 0 { 0 } else { 1 }][((value & LITE_THRESHOLD) >> 2) as usize]
            }
        }
    }
    const fn register(self, stage: usize) -> (u8, u8) {
        match self {
            Self::Dac => (TEMP_DAC_STG1 + stage as u8, 0xff),
            Self::Lite => (LITE_TEMP_CFG1 + (stage != 0) as u8, LITE_THRESHOLD),
        }
    }
    /// Match the first six registers: revision, type and subtype.
    #[must_use]
    pub const fn from_id(id: [u8; 6]) -> Option<Self> {
        match id {
            [_, 2..=255, _, _, 9, 9] => Some(Self::Dac),
            [_, _, _, _, 9, 0xc0] => Some(Self::Lite),
            _ => None,
        }
    }
    pub(crate) async fn stage<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        page: Peripheral,
    ) -> Result<u8> {
        Ok(match self {
            Self::Dac => wire::stage(true, page.byte(b, h, STATUS).await.map_err(bus)?),
            Self::Lite => page.byte(b, h, IRQ_STATUS).await.map_err(bus)? & 1,
        })
    }
    pub(crate) async fn trips<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        b: &mut B,
        h: &H,
        page: Peripheral,
    ) -> Result<[i32; 3]> {
        let mut out = [0; 3];
        for (i, t) in out.iter_mut().enumerate() {
            let value = page.byte(b, h, self.register(i).0).await.map_err(bus)?;
            *t = self.decode(i, value);
        }
        Ok(out)
    }
}

/// Next estimate from a stage change. A rising stage reports its own
/// threshold plus the hysteresis, a falling one the threshold it dropped
/// below minus the hysteresis. linux: qpnp_tm_update_temp_no_adc.
#[must_use]
pub fn estimate(trips: &[i32; 3], last: Sample, stage: u8) -> Sample {
    let trip = |s: u8| trips.get(usize::from(s) - 1).copied().unwrap_or(trips[2]);
    let temperature = match stage.cmp(&last.stage) {
        core::cmp::Ordering::Greater => trip(stage) + HYSTERESIS,
        core::cmp::Ordering::Less => trip(stage + 1) - HYSTERESIS,
        core::cmp::Ordering::Equal => last.temperature,
    };
    Sample { stage, temperature }
}

/// One temperature alarm page. Route its interrupt on both edges.
pub struct StageAlarm {
    page: Peripheral,
    trips: [i32; 3],
    kind: Option<Kind>,
    state: State,
    last: Option<Sample>,
}
impl StageAlarm {
    /// Bind a page with trips in millidegrees Celsius, in stage order. On
    /// [`Kind::Lite`] the middle trip is the worker's own.
    #[must_use]
    pub const fn new(page: Peripheral, trips: [i32; 3]) -> Self {
        Self {
            page,
            trips,
            kind: None,
            state: State::Attached,
            last: None,
        }
    }
    /// Lifecycle including cancelled requests.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Hardware found by [`Self::start`].
    #[must_use]
    pub const fn kind(&self) -> Option<Kind> {
        self.kind
    }
    /// Effective trips once running, the requested ones before.
    #[must_use]
    pub const fn trips(&self) -> [i32; 3] {
        self.trips
    }
    /// Last estimate of the current run.
    #[must_use]
    pub fn sample_cached(&self) -> Option<Sample> {
        self.last.filter(|_| self.state == State::Running)
    }
    /// Program and verify the thresholds, then force the comparators on.
    /// The whole request is checked before the first write. Repeat it
    /// after a resume, a failure or a cancellation.
    /// linux: qpnp_tm_init.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Starting);
        self.last = None;
        let result = self.program(b, h).await;
        self.finish(h, result)
    }
    async fn program<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        let mut id = [0; 6];
        self.page.read(b, h, 0, &mut id).await.map_err(bus)?;
        let kind = Kind::from_id(id).ok_or(Unsupported::Page(id[5]))?;
        let mut trips = self.trips;
        let mut codes = [None; 3];
        for (stage, (trip, slot)) in trips.iter_mut().zip(&mut codes).enumerate() {
            if kind == Kind::Lite && stage == 1 {
                continue;
            }
            let (code, exact) = kind.code(stage, *trip).ok_or(Invalid::Trip)?;
            *trip = exact;
            *slot = Some(code);
        }
        if trips[0] >= trips[1] || trips[1] >= trips[2] {
            return Err(Invalid::Trip.into());
        }
        for (stage, code) in codes.into_iter().enumerate() {
            let Some(code) = code else { continue };
            let (reg, mask) = kind.register(stage);
            self.update(b, h, reg, mask, code).await?;
        }
        self.update(b, h, ALARM_CTRL, 0xff, FORCE_ENABLE).await?;
        self.kind = Some(kind);
        self.trips = trips;
        let stage = kind.stage(b, h, self.page).await?;
        Ok(Sample {
            stage,
            temperature: match stage {
                0 => DEFAULT_TEMP,
                n => trips[usize::from(n) - 1],
            },
        })
    }
    async fn update<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        if self
            .page
            .update_checked(b, h, reg, mask, value)
            .await
            .map_err(bus)?
        {
            Ok(())
        } else {
            Err(Fault::Control(reg).into())
        }
    }
    fn finish<H: Diag + ?Sized>(&mut self, h: &H, result: Result<Sample>) -> Result<()> {
        self.last = result.as_ref().ok().copied();
        let next = if result.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        result.map(|_| ())
    }
    /// Read the stage on an alarm edge or a poll and update the estimate.
    pub async fn sample<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        let (State::Running, Some(kind), Some(last)) = (self.state, self.kind, self.last) else {
            return Err(Invalid::State.into());
        };
        enter(h, &mut self.state, State::Sampling);
        let next = kind
            .stage(b, h, self.page)
            .await
            .map(|stage| estimate(&self.trips, last, stage));
        self.finish(h, next)?;
        next
    }
    /// Release the page after masking its interrupt. The comparators and
    /// their shutdown stay armed.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) {
        self.last = None;
        enter(h, &mut self.state, State::Stopped);
    }
}
impl Zones for StageAlarm {
    type Id = ();
    #[inline]
    fn cached_temperature(&self, (): ()) -> Option<i32> {
        self.sample_cached().map(|s| s.temperature)
    }
}
