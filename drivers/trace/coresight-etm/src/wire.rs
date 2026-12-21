//! CPU trace source configuration and validated control fields.
use crate::{Arch, Caps, Context, Features, Filter, Invalid, Result, Scope, Timeouts, Unsupported};
use arm_sysreg::trace::{ENABLES, TS_MASK, TS_PHYSICAL};
use coresight::TraceId;

/// Timestamp domain for a processor with trace filtering.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Clock {
    /// Kernel default virtual count.
    Virtual,
    /// Physical count used by the Exynos monitor.
    Physical,
}

/// A 16-bit ETM event counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Counter {
    /// Value on a reload event.
    pub reload: u16,
    /// Initial count.
    pub initial: u16,
    /// TRCCNTCTLR event and reload controls.
    pub control: u32,
}

impl Counter {
    /// Disabled counter.
    pub const OFF: Self = Self {
        reload: 0,
        initial: 0,
        control: 0,
    };
}
/// Single-shot event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shot {
    /// TRCSSCCR resources.
    pub control: u32,
    /// Processing element comparator mask.
    pub pe: u8,
}

/// Optional trigger resources. Arrays start at index zero except for
/// resource selectors, which begin at two after the fixed selectors.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub struct Events<'a> {
    /// One selector per instruction event.
    pub sources: [u8; 4],
    /// Instruction event enable mask.
    pub enabled: u8,
    /// Emit an ATB trigger.
    pub trigger: bool,
    /// Override low-power entry while tracing.
    pub low_power_override: bool,
    /// External input numbers.
    pub external: &'a [u8],
    /// TRCRSCTLR2 and subsequent programmable selectors.
    pub resources: &'a [u32],
    /// Counter configurations.
    pub counters: &'a [Counter],
    /// Single-shot controls.
    pub single: &'a [Shot],
    /// Forward and backward sequencer events.
    pub sequence: &'a [u16],
    /// Reset event selector.
    pub reset: u8,
    /// Initial sequencer state.
    pub state: u8,
}
impl Events<'_> {
    /// No optional resources.
    pub const NONE: Self = Self {
        sources: [0; 4],
        enabled: 0,
        trigger: false,
        low_power_override: false,
        external: &[],
        resources: &[],
        counters: &[],
        single: &[],
        sequence: &[],
        reset: 0,
        state: 0,
    };
    fn validate(self, c: Caps) -> Result<()> {
        let r = c.resources;
        if self.counters.len() > usize::from(r.counters)
            || self.resources.len() > usize::from(r.selectors.saturating_sub(2))
            || self.sequence.len() > usize::from(r.states.saturating_sub(1))
            || self.state >= r.states.max(1)
            || self.reset != 0 && r.states == 0
            || self.single.len() > usize::from(r.single)
            || self.external.len() > usize::from(r.external)
            || self.external.iter().any(|&n| u16::from(n) >= r.inputs)
            || self.enabled >> c.events != 0
            || self.sources[usize::from(c.events)..]
                .iter()
                .any(|&n| n != 0)
            || self
                .single
                .iter()
                .any(|s| u16::from(s.pe) >> r.pe != 0 || s.control & !0x01ff_ffff != 0)
            || self
                .resources
                .iter()
                .enumerate()
                .any(|(i, &v)| v & !0x003f_ffff != 0 || i % 2 != 0 && v & (1 << 21) != 0)
            || self.counters.iter().any(|c| c.control & !0x0003_ffff != 0)
        {
            return Err(Invalid::Resource.into());
        }
        if self.trigger && !c.features.contains(Features::ATB_TRIGGER)
            || self.low_power_override && !c.features.contains(Features::OVERRIDE)
        {
            return Err(Unsupported::Feature.into());
        }
        Ok(())
    }
}
/// Instruction trace Q element reporting. linux: mode_store.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum QElements {
    /// Never emit Q elements.
    Off = 0,
    /// Counted elements only.
    Counted = 1,
    /// Allow Q elements with and without instruction counts.
    Both = 3,
}
/// Trace point configuration. Borrow optional tables from the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// Unique trace ID. None only for local trace without a programmable ID.
    pub id: Option<TraceId>,
    /// Processor selector on multi-PE units.
    pub pe: u8,
    /// Execution scope.
    pub scope: Scope,
    /// Processor timestamp clock when TRFCR is implemented.
    pub clock: Clock,
    /// Program TRCPDCR.PU. Keep clear on system interfaces and on
    /// integrations declaring qcom,tupwr-disable or skip-power-up.
    pub request_power: bool,
    /// Exynos auxiliary control and implementation-specific configuration.
    pub exynos: bool,
    /// Synchronization period encoding (12 is the Linux default).
    pub sync: u8,
    /// Return stack compression.
    pub returns: bool,
    /// Conditional instruction mode (TRCCONFIGR.COND).
    pub conditional: u8,
    /// Q element reporting.
    pub q: QElements,
    /// Trace reset exceptions.
    pub trace_reset: bool,
    /// Trace system error exceptions.
    pub trace_error: bool,
    /// Include context identifiers when authorized by the host.
    pub context_id: bool,
    /// Include VMIDs when authorized by the host.
    pub vmid: bool,
    /// Cycle counting and threshold.
    pub cycles: Option<u16>,
    /// Periodic timestamp interval using the first unused counter and
    /// selector, in trace counter ticks. Linux uses one.
    pub timestamp: Option<u16>,
    /// Optional branch broadcast selection.
    pub branches: Option<u32>,
    /// Stall control (ISTALL, INSTPRIORITY and NOOVERFLOW).
    pub stall: u32,
    /// Address filtering.
    pub filter: Filter<'a>,
    /// Context identifier comparisons.
    pub contexts: &'a [Context],
    /// VMID comparisons.
    pub vmids: &'a [Context],
    /// Trigger setup.
    pub events: Events<'a>,
    /// Bounded status transitions.
    pub timeouts: Timeouts,
}
/// Allocated periodic timestamp event.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Period {
    /// Counter index.
    pub counter: u8,
    /// Resource selector number.
    pub resource: u8,
    /// Reload interval.
    pub ticks: u16,
}
/// Validated scalar programming words.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Plan {
    /// TRCCONFIGR.
    pub config: u32,
    /// TRCVICTLR.
    pub view: u32,
    /// TRCVIIECTLR.
    pub ranges: u32,
    /// TRCVISSCTLR.
    pub points: u32,
    /// TRCEVENTCTL1R.
    pub event_enable: u32,
    /// TRFCR_EL1 field update when trace filtering is available.
    pub filter: Option<u64>,
    /// TRCACATR exception-level exclusions.
    pub attributes: u64,
    /// Periodic timestamp resource assignment.
    pub period: Option<Period>,
}
impl Plan {
    /// Preserve unrelated fields in the CPU's saved trace filter.
    pub const fn trfcr(self, prior: u64) -> Option<u64> {
        match self.filter {
            Some(value) => Some((prior & !(ENABLES | TS_MASK)) | value),
            None => None,
        }
    }
}
impl Config<'_> {
    /// Basic instruction stream. Select the allowed levels explicitly.
    pub const fn new(id: Option<TraceId>, scope: Scope) -> Self {
        Self {
            id,
            scope,
            pe: 0,
            clock: Clock::Virtual,
            request_power: false,
            exynos: false,
            sync: 12,
            returns: false,
            conditional: 0,
            q: QElements::Off,
            trace_reset: false,
            trace_error: false,
            context_id: false,
            vmid: false,
            cycles: None,
            timestamp: None,
            branches: None,
            stall: 0,
            filter: Filter::All,
            contexts: &[],
            vmids: &[],
            events: Events::NONE,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Exynos MMIO integration. linux: exynos_etm_enable.
    pub const fn exynos(id: TraceId, scope: Scope) -> Self {
        Self {
            exynos: true,
            clock: Clock::Physical,
            context_id: true,
            vmid: true,
            ..Self::new(Some(id), scope)
        }
    }
    fn options(self, c: Caps, system: bool) -> Result<()> {
        self.scope.validate(c)?;
        match self.id {
            Some(id) if !id.fits(c.id_bits) => return Err(Invalid::Id.into()),
            None if c.id_bits != 0 => return Err(Invalid::Id.into()),
            _ => {}
        }
        if system && (self.request_power || self.exynos)
            || self.events.low_power_override && !self.request_power
            || self.pe > c.resources.processors
            || self.pe != 0 && matches!(c.arch, Arch::Ete(_))
            || self.stall & !0x2500 != 0
            || self.conditional > 7
            || self.branches.is_some_and(|v| {
                c.resources.pairs == 0
                    || v & !0x1ff != 0
                    || v == 0x100
                    || (v & 0xff) >> c.resources.pairs != 0
            })
        {
            return Err(Invalid::Option.into());
        }
        if self.sync > 31
            || self.cycles.is_some_and(|v| v < c.minimum || v > 4095)
            || self.timestamp == Some(0)
        {
            return Err(Invalid::Interval.into());
        }
        if self.exynos && !c.filtering {
            return Err(Unsupported::Filter.into());
        }
        if self.contexts.len() > usize::from(c.resources.contexts)
            || self.vmids.len() > usize::from(c.resources.vmids)
        {
            return Err(Invalid::Context.into());
        }
        if self.conditional != 0 && !c.features.contains(Features::CONDITIONAL)
            || self.q != QElements::Off && !c.features.contains(Features::Q)
            || self.q == QElements::Both && !c.features.contains(Features::Q_BOTH)
            || self.trace_error && !c.features.contains(Features::TRACE_ERROR)
            || self.returns && !c.features.contains(Features::RETURN)
            || self.branches.is_some() && !c.features.contains(Features::BRANCH)
            || self.cycles.is_some() && !c.features.contains(Features::CYCLES)
            || self.timestamp.is_some() && c.timestamp_bits == 0
            || (self.context_id || !self.contexts.is_empty()) && c.context_bits == 0
            || (self.vmid || !self.vmids.is_empty()) && c.vmid_bits == 0
            || self.stall != 0 && !c.features.contains(Features::STALL)
            || self.stall & 0x100 != 0 && !c.features.contains(Features::SYSTEM_STALL)
            || self.stall & 0x2000 != 0 && !c.features.contains(Features::NO_OVERFLOW)
        {
            return Err(Unsupported::Feature.into());
        }
        self.events.validate(c)
    }
    /// Check the entire configuration before activating the trace unit.
    pub fn plan(self, c: Caps, system: bool) -> Result<Plan> {
        c.validate()?;
        self.options(c, system)?;
        let selected =
            self.filter
                .selection(c.resources.pairs, self.contexts.len(), self.vmids.len())?;
        let exclude = self.scope.exclude(c);
        let mut config =
            u32::from(self.exynos) | (u32::from(self.conditional) << 8) | ((self.q as u32) << 13);
        for (on, bit) in [
            (self.branches.is_some(), 3),
            (self.cycles.is_some(), 4),
            (self.context_id, 6),
            (self.vmid, 7),
            (self.timestamp.is_some(), 11),
            (self.returns, 12),
        ] {
            if on {
                config |= 1 << bit;
            }
        }
        let period = if let Some(ticks) = self.timestamp {
            let next = Period {
                counter: self.events.counters.len() as u8,
                resource: self.events.resources.len() as u8 + 2,
                ticks,
            };
            if next.counter >= c.resources.counters || next.resource >= c.resources.selectors {
                return Err(Invalid::Resource.into());
            }
            Some(next)
        } else {
            None
        };
        let clock = match self.clock {
            Clock::Physical => TS_PHYSICAL,
            Clock::Virtual => 1 << 5,
        };
        Ok(Plan {
            config,
            period,
            view: 1
                | (u32::from(selected.started) << 9)
                | (u32::from(self.trace_reset) << 10)
                | (u32::from(self.trace_error) << 11)
                | (u32::from(exclude) << 16),
            ranges: selected.ranges,
            points: selected.points,
            attributes: u64::from(exclude) << 8,
            filter: c.filtering.then_some(clock | self.scope.enables()),
            event_enable: u32::from(self.events.enabled)
                | (u32::from(self.events.trigger) << 11)
                | (u32::from(self.events.low_power_override) << 12),
        })
    }
}
