//! Validated TGU trigger and comparison image.
use crate::{
    Invalid, Result,
    regs::{
        CONDITION_DECODE_STEP, CONDITION_SELECT_STEP, COUNTER0_COMPARE_STEP, DEFAULT_DECODE,
        GROUPS, SLOTS, STRIDE, TIMER0_COMPARE_STEP, WORDS,
    },
};
use hw::Reg;

/// Numbers of implemented resources from the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Trigger sequence steps.
    pub steps: u8,
    /// Conditions per step.
    pub conditions: u8,
    /// Register words per group.
    pub registers: u8,
    /// Timer and counter compare slots, independent of steps.
    pub comparisons: u8,
    /// Connected interrupt outputs.
    pub lines: u8,
}

impl Limits {
    /// Check all dimensions against the nonoverlapping aperture.
    pub const fn valid(self) -> bool {
        self.steps > 0
            && self.steps <= SLOTS as u8
            && self.conditions > 0
            && self.conditions <= 4
            && self.registers > 0
            && self.registers as usize <= WORDS
            && self.comparisons as usize <= SLOTS
            && self.lines <= 4
    }
}
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Step {
    group: [[u32; WORDS]; 4],
    decode: [u32; 4],
    select: [u32; 4],
}
/// Bounded program image. Every active register is initialized on arm.
/// Values are hardware-specific words supplied by the host.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Program {
    limits: Limits,
    step: [Step; SLOTS],
    compare: [[u32; 2]; SLOTS],
}
impl Program {
    /// Begin with the kernel's inactive decode pattern and zero inputs.
    pub const fn new(limits: Limits) -> Result<Self> {
        if !limits.valid() {
            return Err(crate::Error::Invalid(Invalid::Shape));
        }
        Ok(Self {
            limits,
            step: [Step {
                group: [[0; WORDS]; 4],
                decode: [DEFAULT_DECODE; 4],
                select: [0; 4],
            }; SLOTS],
            compare: [[0; 2]; SLOTS],
        })
    }
    /// Hardware dimensions checked at construction.
    pub const fn limits(&self) -> Limits {
        self.limits
    }
    /// Set one word in a trigger input group.
    pub fn group(&mut self, step: u8, group: u8, reg: u8, value: u32) -> Result<()> {
        if step >= self.limits.steps || group >= 4 || reg >= self.limits.registers {
            return Err(Invalid::Group.into());
        }
        self.step[usize::from(step)].group[usize::from(group)][usize::from(reg)] = value;
        Ok(())
    }
    /// Set a decode and select word for one condition.
    pub fn condition(&mut self, step: u8, index: u8, decode: u32, select: u32) -> Result<()> {
        if step >= self.limits.steps || index >= self.limits.conditions {
            return Err(Invalid::Condition.into());
        }
        let target = &mut self.step[usize::from(step)];
        target.decode[usize::from(index)] = decode;
        target.select[usize::from(index)] = select;
        Ok(())
    }
    /// Set both compare values for one slot.
    pub fn compare(&mut self, slot: u8, timer: u32, counter: u32) -> Result<()> {
        if slot >= self.limits.comparisons {
            return Err(Invalid::Compare.into());
        }
        self.compare[usize::from(slot)] = [timer, counter];
        Ok(())
    }
    /// Enumerate writes in setup order. The caller keeps the unit
    /// disabled throughout. linux: enable_tgu_store.
    pub fn visit<E>(
        &self,
        mut write: impl FnMut(Reg<u32>, u32) -> core::result::Result<(), E>,
    ) -> core::result::Result<(), E> {
        let steps = &self.step[..usize::from(self.limits.steps)];
        for (s, step) in steps.iter().enumerate() {
            for (base, group) in GROUPS.into_iter().zip(&step.group) {
                for (i, &value) in group[..usize::from(self.limits.registers)]
                    .iter()
                    .enumerate()
                {
                    write(base.at(s, STRIDE).at(i, 4), value)?;
                }
            }
        }
        for (base, decode) in [
            (CONDITION_DECODE_STEP, true),
            (CONDITION_SELECT_STEP, false),
        ] {
            for (s, step) in steps.iter().enumerate() {
                let values = if decode { &step.decode } else { &step.select };
                for (i, &v) in values[..usize::from(self.limits.conditions)]
                    .iter()
                    .enumerate()
                {
                    write(base.at(s, STRIDE).at(i, 4), v)?;
                }
            }
        }
        for (which, reg) in [TIMER0_COMPARE_STEP, COUNTER0_COMPARE_STEP]
            .into_iter()
            .enumerate()
        {
            for (i, values) in self.compare[..usize::from(self.limits.comparisons)]
                .iter()
                .enumerate()
            {
                write(reg.at(i, STRIDE), values[which])?;
            }
        }
        Ok(())
    }
}
