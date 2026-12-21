//! MPM pin identities and wake replay. linux: qcom-mpm-holi.c,
//! msm_get_mpm_pin and msm_mpm_set_type.
use crate::{
    Invalid, Result,
    regs::{PINS, WORDS},
};
use hw::irq::Trigger;
/// Wake pin in the 96-input controller. For a GPIO use the wake number
/// supplied by the pin controller. Do not pass the GPIO's local index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pin(u8);
impl Pin {
    /// Check a source number.
    pub const fn new(n: u8) -> Result<Self> {
        if n < PINS {
            Ok(Self(n))
        } else {
            Err(crate::Error::Invalid(Invalid::Pin(n)))
        }
    }
    /// Hardware wake number.
    pub const fn number(self) -> u8 {
        self.0
    }
    /// Index of its bank.
    pub const fn index(self) -> usize {
        self.0 as usize / 32
    }
    /// Single pin in that bank.
    pub const fn bit(self) -> u32 {
        1 << (self.0 % 32)
    }
    /// Parent SPI number from mpm_holi_gic_chip_data. GPIO wake
    /// sources have their own interrupt domain.
    pub const fn spi(self) -> Option<u16> {
        match self.0 {
            5 => Some(296),
            12 => Some(422),
            86 => Some(183),
            89 => Some(314),
            90 => Some(315),
            93 | 94 => Some(260),
            _ => None,
        }
    }
    /// GIC interrupt ID including the private interrupt range.
    pub const fn intid(self) -> Option<u32> {
        match self.spi() {
            Some(spi) => Some(spi as u32 + 32),
            None => None,
        }
    }
    /// Both EUD lines feed one parent. Program and mask them together.
    pub const fn group(self) -> u32 {
        match self.0 {
            93 | 94 => (1 << 29) | (1 << 30),
            _ => self.bit(),
        }
    }
}
/// Three complete 32-bit words.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mask(pub [u32; WORDS]);
impl Mask {
    /// Test a single physical source.
    pub const fn has(self, pin: Pin) -> bool {
        self.0[pin.index()] & pin.bit() != 0
    }
    /// Intersection.
    pub fn intersect(self, mask: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] & mask.0[i]))
    }
    /// Enumerate asserted pins in increasing order.
    pub fn pins(self) -> impl Iterator<Item = Pin> {
        (0..PINS).map(Pin).filter(move |p| self.has(*p))
    }
    fn set(&mut self, pin: Pin, on: bool) {
        let word = &mut self.0[pin.index()];
        if on {
            *word |= pin.group();
        } else {
            *word &= !pin.group();
        }
    }
}
/// Persistent wake settings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Settings {
    /// Wake mask.
    pub enable: Mask,
    /// Rising edges.
    pub rising: Mask,
    /// Falling edges.
    pub falling: Mask,
    /// High-level polarity.
    pub polarity: Mask,
}

impl Settings {
    /// Prepare one logical IRQ and any second physical line.
    pub fn configure(&mut self, pin: Pin, trigger: Trigger, enabled: bool) {
        self.rising
            .set(pin, matches!(trigger, Trigger::Rising | Trigger::Both));
        self.falling
            .set(pin, matches!(trigger, Trigger::Falling | Trigger::Both));
        self.polarity.set(pin, trigger == Trigger::High);
        self.set_enabled(pin, enabled);
    }
    /// Change the enable bits without changing the trigger.
    pub fn set_enabled(&mut self, pin: Pin, enabled: bool) {
        self.enable.set(pin, enabled);
    }
    /// Enabled wake sources and the subset needing edge replay.
    pub fn pending(self, status: Mask) -> Wake {
        let pending = self.enable.intersect(status);
        let edges = Mask(core::array::from_fn(|i| {
            self.rising.0[i] | self.falling.0[i]
        }));
        Wake {
            pending,
            edges: pending.intersect(edges),
        }
    }
}
/// Resume report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wake {
    /// Enabled physical sources.
    pub pending: Mask,
    /// Sources needing interrupt replay.
    pub edges: Mask,
}

impl Wake {
    /// Re-pend each affected edge interrupt once. Level sources are
    /// resampled by the parent interrupt controller.
    pub fn replay(self) -> impl Iterator<Item = Pin> {
        self.edges
            .pins()
            .filter(move |p| p.0 != 94 || !self.edges.has(Pin(93)))
    }
}
