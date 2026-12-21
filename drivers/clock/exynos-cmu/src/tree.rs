//! Published clocks and SoC-level clock tree descriptions.
use crate::{Cmu, Error, Invalid, Result, id};
use hw::{Field, Reg};
/// A typed identity preserves distinct clocks sharing a binding number.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Clock(pub(crate) u8);
impl Clock {
    pub(crate) fn output(self) -> Output {
        id::DESCRIPTIONS[self.0 as usize].output
    }
    /// Symbol in dt-bindings/clock/zuma.h.
    pub fn name(self) -> &'static str {
        id::DESCRIPTIONS[self.0 as usize].name
    }
    /// Published numeric binding. Some numbers have multiple names.
    pub fn binding(self) -> u16 {
        id::DESCRIPTIONS[self.0 as usize].id
    }
    /// Clocks sharing a numeric binding.
    pub fn candidates(binding: u16) -> impl Iterator<Item = Self> {
        id::ALL
            .iter()
            .copied()
            .filter(move |id| id.binding() == binding)
    }
    /// Decode an unambiguous binding.
    pub fn from_binding(binding: u16) -> Result<Self> {
        let mut ids = Self::candidates(binding);
        let first = ids.next().ok_or(Invalid::Clock(binding))?;
        if ids.next().is_some() {
            return Err(Error::Invalid(Invalid::Alias(binding)));
        }
        Ok(first)
    }
    /// Look up the exact binding name.
    pub fn named(name: &str) -> Option<Self> {
        id::ALL.iter().copied().find(|id| id.name() == name)
    }
    /// The programmable divider, selector or Q-channel, if present.
    pub fn address(self) -> Option<Address> {
        match self.output() {
            Output::Qch(a, ..) | Output::Qactive(a, _) => Some(a),
            Output::Pad(_) => None,
            other => other.source()?.address(),
        }
    }
    /// Framework parent used for a gate's rate and user mux vote.
    pub fn parent(self) -> Option<Self> {
        match self.output() {
            Output::Qch(_, p, _) => p,
            Output::Qactive(_, parent) => Some(parent),
            _ => None,
        }
    }
    /// Supported serial steps, in descending nominal frequency order.
    pub fn steps(self) -> &'static [Step] {
        match self.output() {
            Output::Serial(_, steps) => steps,
            _ => &[],
        }
    }
}
/// The bank and offset of one CMU register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Address {
    /// Register bank.
    pub unit: Cmu,
    /// Within that bank.
    pub reg: Reg<u32>,
}
impl Address {
    pub(crate) const fn new(unit: Cmu, offset: usize) -> Self {
        Self {
            unit,
            reg: Reg::new(offset),
        }
    }
}
/// Serial engine parameters, linux: cmucal-vclklut.c.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    /// Rate used for Linux lookup in Hz. Read the actual rate after
    /// switching, since the oscillator may run at 24.576 MHz.
    pub nominal: u32,
    /// Physical divisor.
    pub ratio: u16,
    /// Parent code for a paired mux. None leaves the upstream mux alone.
    pub parent: Option<u8>,
}
pub(crate) struct Description {
    pub name: &'static str,
    pub id: u16,
    pub output: Output,
}
#[derive(Clone, Copy)]
pub(crate) enum Output {
    Auto(&'static Source),
    Qch(Address, Option<Clock>, bool),
    Qactive(Address, Clock),
    Select(&'static Source),
    User(&'static Source),
    Divide(&'static Source),
    Serial(&'static Source, &'static [Step]),
    Pad(u8),
}
impl Output {
    pub(crate) fn source(self) -> Option<&'static Source> {
        match self {
            Self::Auto(s)
            | Self::Select(s)
            | Self::User(s)
            | Self::Divide(s)
            | Self::Serial(s, _) => Some(s),
            Self::Qch(..) | Self::Qactive(..) | Self::Pad(_) => None,
        }
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Control {
    pub address: Address,
    pub bits: Field<u32>,
}
impl Control {
    const fn new(unit: Cmu, offset: usize, shift: u32, width: u32) -> Self {
        Self {
            address: Address::new(unit, offset),
            bits: Field::new(shift, width),
        }
    }
}
pub(crate) enum Source {
    Osc,
    Tcxo,
    Fixed(u32),
    Pll(Address),
    Mux(Control, &'static [&'static Self]),
    Div(Control, &'static Self),
}
impl Source {
    pub(crate) const fn pll(unit: Cmu, offset: usize) -> Self {
        Self::Pll(Address::new(unit, offset))
    }
    pub(crate) const fn div(unit: Cmu, offset: usize, width: u32, parent: &'static Self) -> Self {
        Self::Div(Control::new(unit, offset, 0, width), parent)
    }
    pub(crate) const fn mux(
        unit: Cmu,
        offset: usize,
        shift: u32,
        width: u32,
        parents: &'static [&'static Self],
    ) -> Self {
        assert!(parents.len() == 1 << width);
        Self::Mux(Control::new(unit, offset, shift, width), parents)
    }
    pub(crate) fn address(&self) -> Option<Address> {
        match self {
            Self::Mux(c, _) | Self::Div(c, _) => Some(c.address),
            Self::Pll(a) => Some(*a),
            Self::Osc | Self::Tcxo | Self::Fixed(_) => None,
        }
    }
}
