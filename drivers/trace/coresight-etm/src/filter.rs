//! Nonsecure instruction ranges, start/stop points and context qualifiers.
//! linux: etm4_get_comparator_access_type, etm4_set_event_filters.
use crate::{Caps, Invalid, Result, Unsupported};
use arm_sysreg::trace::{E0TRE, EX_TRE};

/// Nonsecure translation levels to trace under host authorization.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scope {
    /// EL0.
    User,
    /// EL1.
    Kernel,
    /// EL0 and EL1.
    Both,
}

impl Scope {
    /// Secure levels and hypervisor execution are always excluded.
    pub const fn exclude(self, caps: Caps) -> u8 {
        let ns = match self {
            Self::User => 6,
            Self::Kernel => 5,
            Self::Both => 4,
        };
        caps.secure | (ns << 4)
    }
    /// TRFCR_EL1 enable bits.
    pub const fn enables(self) -> u64 {
        match self {
            Self::User => E0TRE,
            Self::Kernel => EX_TRE,
            Self::Both => E0TRE | EX_TRE,
        }
    }
    pub(crate) fn validate(self, caps: Caps) -> Result<()> {
        let mask = self.enables() as u8;
        if caps.nonsecure & mask != mask {
            return Err(Unsupported::Feature.into());
        }
        Ok(())
    }
}

/// Context identifier and byte-ignore mask.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Context {
    /// Identifier to compare.
    pub value: u64,
    /// One bit per byte to ignore.
    pub ignore: u8,
}

impl Context {
    /// Clear each ignored byte in the comparator value.
    pub const fn masked(self) -> u64 {
        let mut val = self.value;
        let mut i = 0;
        while i < 8 {
            if self.ignore & (1 << i) != 0 {
                val &= !(0xffu64 << (i * 8));
            }
            i += 1;
        }
        val
    }
}
/// Optional context qualification for an instruction address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Match {
    /// No qualifier.
    Any,
    /// Context comparator index.
    Context(u8),
    /// VMID comparator index.
    Vmid(u8),
    /// Same index in both comparator banks.
    Both(u8),
}

impl Match {
    /// TRCACATR context fields, checked against initialized comparators.
    pub const fn bits(self, contexts: usize, vmids: usize) -> Option<u64> {
        let (kind, i) = match self {
            Self::Any => return Some(0),
            Self::Context(i) => (4, i),
            Self::Vmid(i) => (8, i),
            Self::Both(i) => (12, i),
        };
        if i >= 8 || kind & 4 != 0 && i as usize >= contexts || kind & 8 != 0 && i as usize >= vmids
        {
            return None;
        }
        Some(kind | ((i as u64) << 4))
    }
}
/// Instruction address range using one comparator pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Range {
    /// Lower comparator.
    pub start: u64,
    /// Upper comparator.
    pub end: u64,
    /// Optional identifier match.
    pub context: Match,
    /// Exclude matching instructions.
    pub exclude: bool,
}

/// Instruction address trigger.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Point {
    /// Instruction address.
    pub address: u64,
    /// Optional identifier match.
    pub context: Match,
    /// Stop on match, start otherwise.
    pub stop: bool,
}

/// Linux trace filter forms. Do not mix a start/stop program with ranges.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Filter<'a> {
    /// No address qualification.
    All,
    /// Include and exclude pairs.
    Ranges(&'a [Range]),
    /// Start or stop tracing when an address is encountered.
    Points {
        /// One comparator per point.
        points: &'a [Point],
        /// Trace before the first start event.
        started: bool,
    },
}
/// ViewInst address selects and initial start/stop state.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub struct Selection {
    /// TRCVIIECTLR.
    pub ranges: u32,
    /// TRCVISSCTLR.
    pub points: u32,
    /// TRCVICTLR.SSSTATUS.
    pub started: bool,
}
impl Filter<'_> {
    /// Check resource counts, ranges, address alignment and qualifiers.
    pub fn selection(self, pairs: u8, contexts: usize, vmids: usize) -> Result<Selection> {
        let mut fields = Selection {
            ranges: 0,
            points: 0,
            started: true,
        };
        let limit = usize::from(pairs.min(8));
        match self {
            Self::All => {}
            Self::Ranges(items) => {
                if items.is_empty() || items.len() > limit {
                    return Err(Invalid::Filter.into());
                }
                for (i, item) in items.iter().enumerate() {
                    if item.start >= item.end || (item.start | item.end) & 1 != 0 {
                        return Err(Invalid::Filter.into());
                    }
                    item.context.bits(contexts, vmids).ok_or(Invalid::Context)?;
                    fields.ranges |= 1 << (i + if item.exclude { 16 } else { 0 });
                }
            }
            Self::Points { points, started } => {
                if points.is_empty() || points.len() > limit * 2 {
                    return Err(Invalid::Filter.into());
                }
                for (i, item) in points.iter().enumerate() {
                    if item.address & 1 != 0 {
                        return Err(Invalid::Filter.into());
                    }
                    item.context.bits(contexts, vmids).ok_or(Invalid::Context)?;
                    fields.points |= 1 << (i + if item.stop { 16 } else { 0 });
                }
                fields.started = started;
            }
        }
        Ok(fields)
    }
    pub(crate) fn comparator(self, index: usize) -> Option<(u64, Match)> {
        match self {
            Self::All => None,
            Self::Ranges(items) => items.get(index / 2).map(|r| {
                (
                    if index.is_multiple_of(2) {
                        r.start
                    } else {
                        r.end
                    },
                    r.context,
                )
            }),
            Self::Points { points, .. } => points.get(index).map(|p| (p.address, p.context)),
        }
    }
}
