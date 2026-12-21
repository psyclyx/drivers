//! Current DACs, safety timers, trigger pins and fault reports.
//! linux: leds-qpnp-flash-v2.c, qpnp_flash_led_node_set,
//! qpnp_flash_led_switch_set and qpnp_flash_led_parse_strobe_sel_dt.
use crate::{
    Channel, Invalid, Result,
    regs::{
        ALL_RAMP_DOWN_DONE, ALL_RAMP_UP_DONE, BOB_THM_OVERLOAD, CURRENT_MASK, HW_SW_STROBE_SEL_BIT,
        LED_FAULT, OVERCURRENT, SAFETY_TMR_DISABLED, SAFETY_TMR_ENABLE, SOURCES, THERMAL_OTST_MASK,
        VPH_DROOP_FAULT_MASK,
    },
};
/// Target current resolution, two bits per sink.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Resolution {
    /// 12.5 mA.
    Ua12500,
    /// 10 mA.
    Ua10000,
    /// 7.5 mA.
    Ua7500,
    /// 5 mA.
    Ua5000,
}

impl Resolution {
    /// Effective current per DAC step.
    pub const fn ua(self) -> u32 {
        12_500 - 2_500 * self as u32
    }
    /// Match a register field.
    pub const fn decode(v: u8) -> Self {
        match v & 3 {
            0 => Self::Ua12500,
            1 => Self::Ua10000,
            2 => Self::Ua7500,
            _ => Self::Ua5000,
        }
    }
}
/// Representable current at or below the request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Current {
    /// Selected DAC step.
    pub resolution: Resolution,
    /// Number of steps minus one.
    pub code: u8,
}

impl Current {
    /// Prefer the requested step. Increase it for large currents. The
    /// PM6150L IRES workaround selects a 5 mA step through 20 mA.
    pub const fn select(ua: u32, preferred: Resolution) -> Option<Self> {
        if ua < 5_000 || ua > 1_600_000 {
            return None;
        }
        let best = match ua {
            ..=640_000 => Resolution::Ua5000,
            640_001..=960_000 => Resolution::Ua7500,
            960_001..=1_280_000 => Resolution::Ua10000,
            _ => Resolution::Ua12500,
        };
        let resolution = if ua <= 20_000 || preferred.ua() < best.ua() {
            best
        } else {
            preferred
        };
        Some(Self {
            resolution,
            code: (ua / resolution.ua() - 1) as u8,
        })
    }
    /// Current in µA.
    pub const fn ua(self) -> u32 {
        self.resolution.ua() * ((self.code & CURRENT_MASK) as u32 + 1)
    }
}
/// Trigger source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Strobe {
    /// Start with the enable write.
    Software,
    /// External trigger.
    Pin {
        /// Edge instead of level.
        edge: bool,
        /// High or rising.
        active_high: bool,
    },
    /// Pulse generator input on source three.
    Lpg,
}

impl Strobe {
    /// STROBE_CTRL bits.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Software => 0,
            Self::Pin { edge, active_high } => {
                HW_SW_STROBE_SEL_BIT | ((edge as u8) << 1) | active_high as u8
            }
            Self::Lpg => HW_SW_STROBE_SEL_BIT | 1,
        }
    }
}
/// Safety timer policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Continuous torch.
    Torch,
    /// One shot with maximum duration in ms.
    Flash(u16),
}

impl Mode {
    /// Timer code in ten millisecond units, including the first tick.
    /// linux: get_safety_timer_code.
    pub const fn timer(self) -> Option<u8> {
        match self {
            Self::Torch => Some(SAFETY_TMR_DISABLED),
            Self::Flash(ms @ 10..=1280) if ms % 10 == 0 => {
                Some(SAFETY_TMR_ENABLE | ((ms / 10 - 1) as u8))
            }
            Self::Flash(_) => None,
        }
    }
}
/// One channel request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Requested current ceiling in µA.
    pub ua: u32,
    /// Torch or timed flash.
    pub mode: Mode,
}

impl Request {
    /// Split a current ceiling evenly among a nonempty set of outputs.
    /// linux: qpnp_flash_led_symmetry_config.
    pub fn split(self, mask: u8) -> Result<[Option<Self>; 3]> {
        if mask == 0 || mask & !SOURCES != 0 {
            return Err(Invalid::Channel.into());
        }
        let ua = self.ua / mask.count_ones();
        if ua < 5_000 {
            return Err(Invalid::Current.into());
        }
        Ok(core::array::from_fn(|i| {
            (mask & (1 << i) != 0).then_some(Self { ua, ..self })
        }))
    }
}
/// Programmed values for a single sink.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Setting {
    /// Current DAC.
    pub current: Current,
    /// Safety timer.
    pub timer: u8,
    /// Trigger.
    pub strobe: Strobe,
}

/// Validated set of simultaneously enabled sinks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Active channels.
    pub channels: [Option<Setting>; 3],
}

impl Plan {
    /// All sinks off.
    pub const OFF: Self = Self {
        channels: [None; 3],
    };
    /// Validate all channels before programming any of them.
    pub fn new(channels: [Option<Channel>; 3], requests: [Option<Request>; 3]) -> Result<Self> {
        let mut plan = Self::OFF;
        for (i, request) in requests.into_iter().enumerate() {
            if let Some(r) = request {
                let ch = channels[i].ok_or(Invalid::Channel)?;
                let (limit, strobe) = match r.mode {
                    Mode::Torch => (ch.torch_ua, Strobe::Software),
                    Mode::Flash(ms) => {
                        if ms > ch.max_ms {
                            return Err(Invalid::Duration.into());
                        }
                        (ch.flash_ua, ch.strobe)
                    }
                };
                if r.ua > limit {
                    return Err(Invalid::Current.into());
                }
                let current = Current::select(r.ua, ch.resolution).ok_or(Invalid::Current)?;
                let timer = r.mode.timer().ok_or(Invalid::Duration)?;
                plan.channels[i] = Some(Setting {
                    current,
                    timer,
                    strobe,
                });
            }
        }
        if plan.channels[0].is_some_and(|s| s.strobe == Strobe::Software)
            && plan.channels[1..]
                .iter()
                .flatten()
                .any(|s| matches!(s.strobe, Strobe::Pin { .. }))
        {
            return Err(Invalid::Pair.into());
        }
        Ok(plan)
    }
    /// Hardware enable bits.
    pub fn enabled(self) -> u8 {
        self.channels
            .into_iter()
            .enumerate()
            .fold(0, |a, (i, c)| a | (u8::from(c.is_some()) << i))
    }
    /// Aggregate programmed current in µA.
    pub fn total(self) -> u32 {
        self.channels
            .into_iter()
            .flatten()
            .map(|s| s.current.ua())
            .sum()
    }
    /// Required converter headroom for the highest-load channel in µV.
    /// linux: qpnp_flash_led_get_voltage_headroom.
    pub fn headroom(self) -> u32 {
        self.channels
            .into_iter()
            .enumerate()
            .filter_map(|(i, c)| {
                let factor = if i == 2 { 2 } else { 1 };
                Some(match c?.current.ua() * factor {
                    ..750_000 => 125_000,
                    750_000..1_000_000 => 175_000,
                    1_000_000..1_250_000 => 250_000,
                    _ => 350_000,
                })
            })
            .max()
            .unwrap_or(350_000)
    }
}
/// Live and latched events from a single sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Two bits per source as read from STATUS1.
    pub sources: u8,
    /// Regulator and thermal flags from STATUS2.
    pub power: u8,
    /// Hardware timer expiration mask.
    pub expired: u8,
    /// Parent latches combined with the live interrupt register.
    pub irq: u8,
}

impl Status {
    /// Decode the three status bytes and pending interrupt bits.
    pub const fn decode(status: [u8; 3], irq: u8) -> Self {
        Self {
            sources: status[0] & 0x3f,
            power: status[1],
            expired: status[2] & SOURCES,
            irq,
        }
    }
    /// Fault on one or more sources.
    pub const fn fault(self) -> bool {
        self.irq & LED_FAULT != 0 || self.sources != 0 || self.supply_fault()
    }
    /// Input droop, current limiting, or thermal overload.
    pub const fn supply_fault(self) -> bool {
        self.power & (BOB_THM_OVERLOAD | VPH_DROOP_FAULT_MASK | OVERCURRENT) != 0
    }
    /// Most severe temperature level, zero through three.
    pub const fn level(self) -> u8 {
        let levels = self.power & THERMAL_OTST_MASK;
        if levels & 4 != 0 {
            3
        } else if levels & 2 != 0 {
            2
        } else {
            levels & 1
        }
    }
    /// All channels ramped up.
    pub const fn up(self) -> bool {
        self.irq & ALL_RAMP_UP_DONE != 0
    }
    /// All channels ramped down.
    pub const fn down(self) -> bool {
        self.irq & ALL_RAMP_DOWN_DONE != 0
    }
}
