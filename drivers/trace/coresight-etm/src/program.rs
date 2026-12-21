//! Transfer of the validated program and dynamic context.
//! linux: etm4_enable_hw, etm4_config_timestamp_event, etm4_disable_hw.
use crate::{
    Arch, Caps, Config, Context, Counter, Fault, Features, Invalid, Plan, Result, Unsupported,
    port::{Bank, Window},
    regs::{
        TA, TRCACATR, TRCACVR, TRCAUXCTLR, TRCBBCTLR, TRCCCCTLR, TRCCIDCCTLR0, TRCCIDCCTLR1,
        TRCCIDCVR, TRCCNTCTLR, TRCCNTRLDVR, TRCCNTVR, TRCCONFIGR, TRCEVENTCTL0R, TRCEVENTCTL1R,
        TRCEXTINSELR, TRCPROCSELR, TRCRSCTLR, TRCRSR, TRCSEQEVR, TRCSEQRSTEVR, TRCSEQSTR, TRCSSCCR,
        TRCSSCSR, TRCSSPCICR, TRCSTALLCTLR, TRCSYNCPR, TRCTRACEIDR, TRCTSCTLR, TRCVICTLR,
        TRCVIIECTLR, TRCVIPCSSCTLR, TRCVISSCTLR, TRCVMIDCCTLR0, TRCVMIDCCTLR1, TRCVMIDCVR,
    },
};
use hw::Reg;

/// Live state saved after the trace unit reaches PM stable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    /// Current start and stop state.
    pub started: bool,
    /// Sequencer state.
    pub sequence: u8,
    /// Control counter values.
    pub counters: [u16; 4],
    /// Single-shot status including implemented features.
    pub single: [u32; 8],
}

impl Snapshot {
    pub(crate) fn read(io: &impl Bank, caps: Caps) -> Result<Self> {
        let r = caps.resources;
        let mut s = Self {
            started: io.control(TRCVICTLR)? & (1 << 9) != 0,
            sequence: 0,
            counters: [0; 4],
            single: [0; 8],
        };
        if r.states != 0 {
            s.sequence = (io.control(TRCSEQSTR)? & 3) as u8;
        }
        for (i, slot) in s
            .counters
            .iter_mut()
            .enumerate()
            .take(usize::from(r.counters))
        {
            *slot = io.control(TRCCNTVR.at(i, 4))? as u16;
        }
        for (i, slot) in s.single.iter_mut().enumerate().take(usize::from(r.single)) {
            *slot = io.read(TRCSSCSR.at(i, 4))?;
        }
        io.verify()?;
        Ok(s)
    }
}

pub(crate) fn program(
    io: &impl Window,
    c: Caps,
    cfg: &Config<'_>,
    plan: Plan,
    prior: Option<&Snapshot>,
    ss: [u32; 8],
) -> Result<()> {
    if c.resources.processors != 0 && matches!(c.arch, Arch::Etm(_)) {
        io.write(TRCPROCSELR, u32::from(cfg.pe))?;
    }
    io.write(TRCCONFIGR, plan.config)?;
    io.write(TRCAUXCTLR, if cfg.exynos { 2 } else { 0 })?;
    io.write(TRCEVENTCTL0R, u32::from_le_bytes(cfg.events.sources))?;
    io.write(TRCEVENTCTL1R, plan.event_enable)?;
    if c.features.contains(Features::STALL) {
        io.write(TRCSTALLCTLR, cfg.stall)?;
    }
    if c.timestamp_bits != 0 {
        io.write(TRCTSCTLR, plan.period.map_or(0, |p| u32::from(p.resource)))?;
    }
    if !c.features.contains(Features::FIXED_SYNC) {
        io.write(TRCSYNCPR, u32::from(cfg.sync))?;
    }
    if c.features.contains(Features::CYCLES) {
        io.write(TRCCCCTLR, u32::from(cfg.cycles.unwrap_or(0)))?;
    }
    if c.features.contains(Features::BRANCH) {
        io.write(TRCBBCTLR, cfg.branches.unwrap_or(0))?;
    }
    if let Some(id) = cfg.id {
        io.write(TRCTRACEIDR, u32::from(id.get()))?;
    }
    let view = plan.view_with(prior);
    io.write(TRCVICTLR, view)?;
    io.write(TRCVIIECTLR, plan.ranges)?;
    io.write(TRCVISSCTLR, plan.points)?;
    if c.resources.pe != 0 {
        io.write(TRCVIPCSSCTLR, 0)?;
    }
    events(io, c, cfg, plan, prior, ss)?;
    for i in 0..2 * usize::from(c.resources.pairs) {
        let (v, attr) = if let Some((v, qualifier)) = cfg.filter.comparator(i) {
            let bits = qualifier
                .bits(cfg.contexts.len(), cfg.vmids.len())
                .ok_or(Invalid::Context)?;
            (v, plan.attributes | bits)
        } else {
            (0, 0)
        };
        io.wide(TRCACVR.at(i, 8), v)?;
        io.wide(TRCACATR.at(i, 8), attr)?;
    }
    contexts(
        io,
        cfg.contexts,
        c.resources.contexts,
        TRCCIDCVR,
        [TRCCIDCCTLR0, TRCCIDCCTLR1],
    )?;
    contexts(
        io,
        cfg.vmids,
        c.resources.vmids,
        TRCVMIDCVR,
        [TRCVMIDCCTLR0, TRCVMIDCCTLR1],
    )?;
    if matches!(c.arch, Arch::Ete(_)) {
        io.write(TRCRSR, TA)?;
    }
    io.verify()
}
fn events(
    io: &impl Window,
    c: Caps,
    cfg: &Config<'_>,
    plan: Plan,
    prior: Option<&Snapshot>,
    ss: [u32; 8],
) -> Result<()> {
    let r = c.resources;
    let events = cfg.events;
    if r.states > 0 {
        for i in 0..usize::from(r.states - 1) {
            io.write(
                TRCSEQEVR.at(i, 4),
                u32::from(events.sequence.get(i).copied().unwrap_or(0)),
            )?;
        }
        io.write(TRCSEQRSTEVR, u32::from(events.reset))?;
        io.write(
            TRCSEQSTR,
            u32::from(prior.map_or(events.state, |p| p.sequence)),
        )?;
    }
    if r.external != 0 {
        let mut select = [0; 4];
        select[..events.external.len()].copy_from_slice(events.external);
        io.write(TRCEXTINSELR, u32::from_le_bytes(select))?;
    }
    for i in 0..usize::from(r.counters) {
        let mut counter = events.counters.get(i).copied().unwrap_or(Counter::OFF);
        if let Some(p) = plan.period
            && usize::from(p.counter) == i
        {
            counter = Counter {
                reload: p.ticks,
                initial: p.ticks,
                control: 0x1_0001,
            };
        }
        io.write(TRCCNTRLDVR.at(i, 4), u32::from(counter.reload))?;
        io.write(TRCCNTCTLR.at(i, 4), counter.control)?;
        io.write(
            TRCCNTVR.at(i, 4),
            u32::from(prior.map_or(counter.initial, |p| p.counters[i])),
        )?;
    }
    for i in 2..usize::from(r.selectors) {
        let mut ctrl = events.resources.get(i - 2).copied().unwrap_or(0);
        if let Some(p) = plan.period
            && usize::from(p.resource) == i
        {
            ctrl = 0x2_0000 | (1 << p.counter);
        }
        io.write(TRCRSCTLR.at(i, 4), ctrl)?;
    }
    for (i, &features) in ss.iter().enumerate().take(usize::from(r.single)) {
        let (ctrl, pe) = events.single.get(i).map_or((0, 0), |s| (s.control, s.pe));
        let status = prior.map_or(features & !(1 << 31), |s| s.single[i]);
        io.write(TRCSSCCR.at(i, 4), ctrl)?;
        io.write(TRCSSCSR.at(i, 4), status)?;
        if r.processors != 0 && features & 8 != 0 {
            io.write(TRCSSPCICR.at(i, 4), u32::from(pe))?;
        } else if pe != 0 {
            return Err(Unsupported::Feature.into());
        }
    }
    Ok(())
}
fn contexts(
    io: &impl Window,
    items: &[Context],
    count: u8,
    base: Reg<u64>,
    control: [Reg<u32>; 2],
) -> Result<()> {
    let mut masks = [0u32; 2];
    for i in 0..usize::from(count) {
        let value = if let Some(item) = items.get(i) {
            masks[i / 4] |= u32::from(item.ignore) << ((i % 4) * 8);
            item.masked()
        } else {
            0
        };
        io.wide(base.at(i, 8), value)?;
    }
    if count > 0 {
        io.write(control[0], masks[0])?;
    }
    if count > 4 {
        io.write(control[1], masks[1])?;
    }
    Ok(())
}

impl Plan {
    pub(crate) fn view_with(self, prior: Option<&Snapshot>) -> u32 {
        prior.map_or(self.view, |p| {
            (self.view & !(1 << 9)) | (u32::from(p.started) << 9)
        })
    }
}

// Read every live qualifier back while tracing is still off. Reject a
// partially implemented address or context width before enabling the source.
pub(crate) fn check_filters(io: &impl Bank, cfg: &Config<'_>, plan: Plan, c: Caps) -> Result<()> {
    if c.resources.processors != 0
        && matches!(c.arch, Arch::Etm(_))
        && io.control(TRCPROCSELR)? & 31 != u32::from(cfg.pe)
    {
        return Err(Fault::Write(TRCPROCSELR.offset).into());
    }
    let el = u64::from(c.secure | ((c.nonsecure & 7) << 4)) << 8;
    for i in 0..2 * usize::from(c.resources.pairs) {
        let Some((v, q)) = cfg.filter.comparator(i) else {
            break;
        };
        let bits = q
            .bits(cfg.contexts.len(), cfg.vmids.len())
            .ok_or(Invalid::Context)?;
        for (reg, expected, mask) in [
            (TRCACVR.at(i, 8), v, u64::MAX),
            (TRCACATR.at(i, 8), plan.attributes | bits, el | 127),
        ] {
            if (io.read_wide(reg)? ^ expected) & mask != 0 {
                io.verify()?;
                return Err(Fault::Write(reg.offset).into());
            }
        }
    }
    for (items, base, mask) in [
        (cfg.contexts, TRCCIDCVR, TRCCIDCCTLR0),
        (cfg.vmids, TRCVMIDCVR, TRCVMIDCCTLR0),
    ] {
        for (i, item) in items.iter().enumerate() {
            let reg = base.at(i, 8);
            if io.read_wide(reg)? != item.masked() {
                io.verify()?;
                return Err(Fault::Write(reg.offset).into());
            }
            let reg = mask.at(i / 4, 4);
            if (io.read(reg)? >> (i % 4 * 8)) as u8 != item.ignore {
                io.verify()?;
                return Err(Fault::Write(reg.offset).into());
            }
        }
    }
    io.verify()
}
