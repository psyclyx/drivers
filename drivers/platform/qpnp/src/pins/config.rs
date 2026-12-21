//! SPMI GPIO programming for 4CH, 8CH, LV and MV pads.
//! linux: pinctrl-spmi-gpio.c pmic_gpio_set_mux and pmic_gpio_config_set.
use super::{Buffer, Mode, Pin};
use crate::{Invalid, Result};
use gpio::Bias;
use spmi::Peripheral;

/// Physical routing of the digital output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Function {
    /// Software GPIO.
    Normal,
    /// Route the paired pin.
    Paired,
    /// FUNC1 through FUNC4. Only LV and MV have FUNC3 and FUNC4.
    Alternate(u8),
    /// DTEST1 through DTEST4.
    Test(u8),
}
impl Function {
    fn code(self, modern: bool) -> Result<u8> {
        match self {
            Self::Normal => Ok(0),
            Self::Paired => Ok(1),
            Self::Alternate(n @ 1..=4) if modern || n <= 2 => Ok(n + 1),
            Self::Test(n @ 1..=4) => Ok(if modern { n + 5 } else { n + 3 }),
            _ => Err(Invalid::Pad.into()),
        }
    }
}

/// Input pull. Standard pull-up sources 30 µA.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pull {
    /// Ordinary bias selection.
    Bias(Bias),
    /// Weak 1.5 µA source.
    Up1p5,
    /// Combined 31.5 µA source.
    Up31p5,
    /// Hardware 1.5/30 µA mode.
    Up1p5And30,
}
impl Pull {
    const fn code(self) -> u8 {
        match self {
            Self::Bias(b) => crate::wire::pull(b),
            Self::Up1p5 => 1,
            Self::Up31p5 => 2,
            Self::Up1p5And30 => 3,
        }
    }
}

/// Fields to change on one pin. Omitted fields keep their hardware values.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Settings {
    /// Direction and drive level. On an alternate output, high inverts the source.
    pub mode: Option<Mode>,
    /// Output source.
    pub function: Option<Function>,
    /// VIN selector, starting at zero.
    pub source: Option<u8>,
    /// Input bias and pull current.
    pub pull: Option<Pull>,
    /// Push-pull or open buffer.
    pub buffer: Option<Buffer>,
    /// Drive strength from zero (off) to three (high).
    pub strength: Option<u8>,
    /// Input DTEST buffer one through four, or zero to disconnect.
    pub test_buffer: Option<u8>,
    /// Master enable. A disabled pad is high impedance.
    pub enabled: Option<bool>,
}

/// Saved pad state, including the original master enable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    pub(super) page: Peripheral,
    pub(super) sources: u8,
    pub(super) buffer: bool,
    pub(super) fields: [Field; 8],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Field {
    pub offset: u8,
    pub mask: u8,
    pub bits: u8,
}
const fn field(offset: u8, mask: u8) -> Field {
    Field {
        offset,
        mask,
        bits: 0,
    }
}
impl Field {
    fn select(&mut self, mask: u8, bits: u8) {
        self.mask |= mask;
        self.bits = (self.bits & !mask) | (bits & mask);
    }
}
impl Pin {
    // Preload output routing and electrical controls before MODE_CTL.
    pub(super) fn layout(&self) -> [Field; 8] {
        [
            field(0x41, 7),
            field(0x42, 7),
            field(0x45, if self.buffer { 0x33 } else { 3 }),
            field(0x43, if self.modern { 0x87 } else { 0x0f }),
            field(0x4a, if self.modern { 3 } else { 0 }),
            field(0x44, if self.modern { 0x8f } else { 0 }),
            field(0x40, if self.modern { 3 } else { 0x7f }),
            field(0x46, 0x80),
        ]
    }
    pub(super) fn fields(&self, s: Settings) -> Result<[Field; 8]> {
        let mut f = self.layout();
        for entry in &mut f {
            entry.mask = 0;
        }
        let [vin, pull, out, input, analog, routing, mode, enable] = &mut f;
        if let Some(v) = s.source {
            if v >= self.sources {
                return Err(Invalid::Pad.into());
            }
            vin.select(7, v);
        }
        if let Some(p) = s.pull {
            pull.select(7, p.code());
        }
        if let Some(buffer) = s.buffer {
            if self.buffer {
                out.select(0x30, (buffer as u8) << 4);
            } else if buffer != Buffer::PushPull {
                return Err(Invalid::Pad.into());
            }
        }
        if let Some(strength) = s.strength {
            if strength > 3 {
                return Err(Invalid::Pad.into());
            }
            out.select(3, strength);
        }
        if let Some(n) = s.test_buffer {
            if n > 4 {
                return Err(Invalid::Pad.into());
            }
            if self.modern {
                input.select(0x87, if n == 0 { 0 } else { 0x80 | (n - 1) });
            } else {
                input.select(15, if n == 0 { 0 } else { 1 << (n - 1) });
            }
        }
        if let Some(function) = s.function {
            let code = function.code(self.modern)?;
            if self.modern {
                routing.select(15, code);
            } else {
                mode.select(14, code << 1);
            }
        }
        if let Some(m) = s.mode {
            let dir = match m {
                Mode::Input => 0,
                Mode::Output(_) => 1,
                Mode::Bidirectional(_) => 2,
                Mode::Analog(n @ 1..=4) if self.modern => {
                    analog.select(3, n - 1);
                    3
                }
                Mode::Analog(_) => return Err(Invalid::Pad.into()),
            };
            if self.modern {
                mode.select(3, dir);
            } else {
                mode.select(0x70, dir << 4);
            }
            if let Mode::Output(level) | Mode::Bidirectional(level) = m {
                if self.modern {
                    routing.select(128, u8::from(level) << 7);
                } else {
                    mode.select(1, level.into());
                }
            }
        }
        if let Some(on) = s.enabled {
            enable.select(128, u8::from(on) << 7);
        }
        Ok(f)
    }
}

#[cfg(kani)]
#[kani::proof]
fn function_codes() {
    let n: u8 = kani::any();
    let modern: bool = kani::any();
    let alt = Function::Alternate(n).code(modern);
    let test = Function::Test(n).code(modern);
    assert_eq!(alt.is_ok(), n > 0 && n <= if modern { 4 } else { 2 });
    assert_eq!(test.is_ok(), (1..=4).contains(&n));
    if let Ok(v) = alt {
        assert_eq!(v, n + 1);
    }
    if let Ok(v) = test {
        assert_eq!(v, n + if modern { 5 } else { 3 });
        assert!(v < if modern { 10 } else { 8 });
    }
}
#[cfg(kani)]
#[kani::proof]
fn shared_mode() {
    let level: bool = kani::any();
    let modern: bool = kani::any();
    let pin = Pin {
        page: Peripheral::new(0, 1).unwrap(),
        modern,
        buffer: true,
        sources: if modern { 2 } else { 4 },
    };
    let s = Settings {
        mode: Some(Mode::Bidirectional(level)),
        function: Some(Function::Test(4)),
        ..Settings::default()
    };
    let fields = pin.fields(s).unwrap();
    let mux = fields[5];
    let mode = fields[6];
    if modern {
        assert_eq!(mode.mask, 3);
        assert_eq!(mode.bits, 2);
        assert_eq!(mux.mask, 0x8f);
        assert_eq!(mux.bits, 9 | (u8::from(level) << 7));
    } else {
        assert_eq!(mode.mask, 0x7f);
        assert_eq!(mode.bits, 0x2e | u8::from(level));
        assert_eq!(mux.mask, 0);
    }
}
