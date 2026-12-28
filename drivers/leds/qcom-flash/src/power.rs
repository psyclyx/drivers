//! Flash converter input power and battery impedance.
//! linux: leds-qpnp-flash-v2.c, qpnp_flash_led_calc_max_current.
use crate::{Invalid, Plan, Result};
pub use charger::Battery;
/// PM6150L sum of three source ratings.
pub const MAX_TOTAL_UA: u32 = 3_750_000;

/// Source of available flash current.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input {
    /// Bound based on gauge measurements.
    Gauge(Battery),
    /// External flash budget in µA after power conversion.
    Limit(u32),
}

/// Input model for the buck-boost converter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Power {
    /// Maximum LED forward voltage in µV.
    pub led_uv: u32,
    /// Battery overcurrent threshold in µA.
    pub ocp_ua: u32,
    /// Additional resistance in µΩ.
    pub parasitic_uohm: u32,
    /// VPH droop threshold in mV.
    pub droop_mv: u16,
    /// Request mitigation below this open-circuit voltage in µV.
    pub lmh_ocv_uv: u32,
    /// Request mitigation above this total resistance in µΩ.
    pub lmh_resistance_uohm: u32,
}

/// Current ceilings after power conversion and thermal derating.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Budget {
    /// Power path ceiling.
    pub input_ua: u32,
    /// Temperature ceiling.
    pub thermal_ua: u32,
    /// Request a software LMH vote.
    pub mitigate: bool,
}

impl Budget {
    /// Shared upper bound in µA.
    pub fn available(self) -> u32 {
        self.input_ua.min(self.thermal_ua).min(MAX_TOTAL_UA)
    }
}
impl Power {
    /// linux: qpnp_flash_led_parse_common_dt.
    pub const LINUX: Self = Self {
        led_uv: 3_500_000,
        ocp_ua: 4_500_000,
        parasitic_uohm: 0,
        droop_mv: 3000,
        lmh_ocv_uv: 3_700_000,
        lmh_resistance_uohm: 400_000,
    };
    /// VPH_DROOP_THRESHOLD setting.
    pub const fn droop(self) -> Option<u8> {
        if self.droop_mv >= 2500 && self.droop_mv <= 3200 && self.droop_mv.is_multiple_of(100) {
            Some((self.droop_mv / 100 - 25) as u8)
        } else {
            None
        }
    }
    /// Limit for a plan of the three-channel block.
    pub fn budget(self, input: Input, plan: Plan) -> Result<Budget> {
        self.budget_at(input, plan.headroom())
    }
    /// Limit by battery voltage sag, protection threshold and 90% efficiency.
    /// Widen intermediate products so malformed samples cannot wrap into
    /// a higher current. Absent impedance must use an explicit input limit.
    pub fn budget_at(self, input: Input, headroom_uv: u32) -> Result<Budget> {
        let (ua, mitigate) = match input {
            Input::Limit(ua) => (ua, false),
            Input::Gauge(b) => {
                if b.resistance_uohm == 0 {
                    return Err(Invalid::Battery.into());
                }
                let resistance = u128::from(b.resistance_uohm) + u128::from(self.parasitic_uohm);
                let mitigate =
                    b.ocv_uv < self.lmh_ocv_uv || resistance > u128::from(self.lmh_resistance_uohm);
                let ocv = u128::from(b.ocv_uv);
                let dip = u128::from(self.droop_mv) * 1000 + 50_000;
                if ocv <= dip {
                    return Ok(Budget {
                        input_ua: 0,
                        thermal_ua: MAX_TOTAL_UA,
                        mitigate,
                    });
                }
                let sag_limit = (ocv - dip) * 1_000_000 / resistance;
                let ocp = u128::from(self.ocp_ua);
                let (safe, vph) = if sag_limit <= ocp {
                    (sag_limit, dip)
                } else {
                    (ocp, ocv - resistance * ocp / 1_000_000)
                };
                let current = safe.saturating_add_signed(-i128::from(b.load_ua));
                let vin = (u128::from(self.led_uv) + u128::from(headroom_uv)).max(3_300_000);
                let converted = 900 * vph * current / (1000 * vin);
                (converted.min(u128::from(MAX_TOTAL_UA)) as u32, mitigate)
            }
        };
        Ok(Budget {
            input_ua: ua.min(MAX_TOTAL_UA),
            thermal_ua: MAX_TOTAL_UA,
            mitigate,
        })
    }
}
