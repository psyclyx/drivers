//! RSC with its TCS engine and the accelerators behind it.
//!
//! The model checks the rules the hardware imposes: no trigger while a TCS
//! is busy, no two requests for one resource in flight, and the trigger
//! bit cleared before the mode bit. Breaches are kept in
//! [`Model::violations`].
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, time::us};
use qcom_rpmh_rsc::{
    Config,
    regs::{
        CH_CLEAR_STATUS, CMD_MSGID_RESP_REQ, CMD_MSGID_WRITE, CMD_STATUS_COMPL, CMD_STATUS_ISSUED,
        DRV_PRNT_CHLD_CONFIG, DRV_SOLVER_CONFIG, HW_SOLVER, RSC, RSC_DRV_CHN_BUSY, RSC_DRV_CHN_EN,
        RSC_DRV_CHN_TCS_COMPLETE, RSC_DRV_CHN_UPDATE, RSC_DRV_ID, RSC_DRV_IRQ_CLEAR,
        RSC_DRV_IRQ_ENABLE, RSC_DRV_IRQ_STATUS, TCS, TCS_AMC_MODE_ENABLE, TCS_AMC_MODE_TRIGGER,
        Tcs,
    },
    tcs::{Groups, Kind},
};
use rpmh::Set;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

const LAYOUT: qcom_rpmh_rsc::regs::Layout = qcom_rpmh_rsc::regs::Layout::V3;
/// Audit map with the TCS window in place.
pub fn map(cfg: &Config) -> hw::RegMap {
    let rows: Vec<hw::RegInfo> = RSC
        .iter()
        .copied()
        .chain(TCS.iter().map(|r| hw::RegInfo {
            offset: cfg.offset + r.offset,
            ..*r
        }))
        .collect();
    Box::leak(rows.into_boxed_slice())
}
/// Block parameters.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// The platform description the driver gets.
    pub platform: Config,
    /// TCSes of the DRV.
    pub tcs: u8,
    /// Commands in each TCS.
    pub commands: u8,
    /// Solver present.
    pub solver: bool,
    /// Time until the accelerators answer.
    pub latency: Duration,
}
impl ModelConfig {
    /// The application RSC of SM8850.
    pub const APPS: Self = Self {
        platform: Config::SM8850_APPS,
        tcs: 8,
        commands: 16,
        solver: false,
        latency: us(120),
    };
    /// A camera RSC of SM8850.
    pub const CAMERA: Self = Self {
        platform: Config::sm8850_camera(1),
        tcs: 4,
        commands: 10,
        solver: false,
        latency: us(20),
    };
}
/// Device faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Accelerators never answer.
    Mute,
    /// A register keeps its value.
    Stuck(usize),
}
/// A command as the accelerators saw it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Seen {
    /// Why it was sent.
    pub set: Set,
    /// TCS.
    pub tcs: u8,
    /// Resource.
    pub addr: u32,
    /// Value.
    pub data: u32,
    /// An answer was asked for.
    pub respond: bool,
}
/// The device.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    groups: [Groups; 2],
    mem: BTreeMap<usize, u32>,
    pending: Vec<(Instant, u8)>,
    fault: Option<Injection>,
    /// State of every resource.
    pub resources: BTreeMap<u32, u32>,
    /// Commands in order.
    pub seen: Vec<Seen>,
    /// Broken hardware rules.
    pub violations: Vec<String>,
}
impl Model {
    /// Power-on state.
    pub fn new(cfg: ModelConfig) -> Self {
        let p = cfg.platform;
        let first = Groups::new(p.first, 0).expect("layout");
        let used = first.mask().count_ones() as u8;
        let second = p
            .second
            .map(|c| Groups::new(c, used).expect("layout"))
            .unwrap_or_default();
        let mut mem = BTreeMap::new();
        mem.insert(RSC_DRV_ID.offset, 0x0003_0100);
        mem.insert(
            DRV_PRNT_CHLD_CONFIG.offset,
            u32::from(cfg.commands) << 27 | u32::from(cfg.tcs) << (6 * p.drv),
        );
        mem.insert(
            DRV_SOLVER_CONFIG.offset,
            if cfg.solver { HW_SOLVER } else { 0 },
        );
        for i in 0..cfg.tcs {
            mem.insert(at(&p, Tcs::Status, i), 1);
        }
        Self {
            presence: Presence::new(0x1_0000),
            cfg,
            groups: [first, second],
            mem,
            pending: Vec::new(),
            fault: None,
            resources: BTreeMap::new(),
            seen: Vec::new(),
            violations: Vec::new(),
        }
    }
    /// Parameters.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Set or clear a fault.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Raw register.
    pub fn register(&self, offset: usize) -> u32 {
        self.mem.get(&offset).copied().unwrap_or(0)
    }
    fn commands(&self, tcs: u8) -> Vec<(usize, u32, u32, u32)> {
        let p = &self.cfg.platform;
        let enabled = self.register(at(p, Tcs::Enable, tcs));
        (0..usize::from(self.cfg.commands))
            .filter(|n| enabled >> n & 1 != 0)
            .map(|n| {
                let o = p.offset
                    + p.distance.unwrap_or(LAYOUT.distance) * usize::from(tcs)
                    + 0x34
                    + n * LAYOUT.command;
                (
                    o,
                    self.register(o),
                    self.register(o + 4),
                    self.register(o + 8),
                )
            })
            .collect()
    }
    fn apply(&mut self, tcs: u8, set: Set) {
        for (o, header, addr, data) in self.commands(tcs) {
            if header & CMD_MSGID_WRITE != 0 {
                self.resources.insert(addr, data);
                self.seen.push(Seen {
                    set,
                    tcs,
                    addr,
                    data,
                    respond: header & CMD_MSGID_RESP_REQ != 0,
                });
            } else {
                let v = self.resources.get(&addr).copied().unwrap_or(0);
                self.mem.insert(o + 16, v);
            }
            self.mem
                .insert(o + 12, CMD_STATUS_ISSUED | CMD_STATUS_COMPL);
        }
    }
    /// Power down: the hardware sends the sleep set.
    pub fn sleep(&mut self) {
        for tcs in self.groups[0].get(Kind::Sleep).iter() {
            self.apply(tcs, Set::Sleep);
        }
    }
    /// Power up: the hardware sends the wake set.
    pub fn wake(&mut self) {
        for tcs in self.groups[0].get(Kind::Wake).iter() {
            if self.register(at(&self.cfg.platform, Tcs::Control, tcs)) & TCS_AMC_MODE_ENABLE != 0 {
                self.violations.push(format!("wake TCS {tcs} in AMC mode"));
            }
            self.apply(tcs, Set::Wake);
        }
    }
    fn trigger(&mut self, now: Instant, tcs: u8) -> Instant {
        if self.pending.iter().any(|p| p.1 == tcs) {
            self.violations
                .push(format!("TCS {tcs} triggered while busy"));
        }
        for (_, _, a, _) in self.commands(tcs) {
            for (_, other) in self.pending.clone() {
                if other != tcs
                    && self
                        .commands(other)
                        .iter()
                        .any(|c| cmd_db::same_resource(a, c.2))
                {
                    self.violations.push(format!("{a:#x} already in flight"));
                }
            }
        }
        self.mem.insert(at(&self.cfg.platform, Tcs::Status, tcs), 0);
        let done = now + self.cfg.latency;
        if self.fault != Some(Injection::Mute) {
            self.pending.push((done, tcs));
        }
        done
    }
    fn next(&mut self, now: Instant) -> Option<Instant> {
        let (done, rest): (Vec<_>, Vec<_>) = self.pending.drain(..).partition(|p| p.0 <= now);
        self.pending = rest;
        for (_, tcs) in done {
            self.apply(tcs, Set::Active);
            self.mem.insert(at(&self.cfg.platform, Tcs::Status, tcs), 1);
            let o = self.cfg.platform.offset + RSC_DRV_IRQ_STATUS.offset;
            *self.mem.entry(o).or_default() |= 1 << tcs;
        }
        self.pending.iter().map(|p| p.0).min()
    }
    fn switch(&mut self, v: u32) {
        if self.register(RSC_DRV_CHN_EN.offset) == 0 || !matches!(v, 1..=2) {
            self.mem.insert(RSC_DRV_CHN_BUSY.offset, v & 3);
            return;
        }
        let ch = usize::from(v & 2 != 0);
        for tcs in self.groups[ch].get(Kind::Wake).iter() {
            self.apply(tcs, Set::Wake);
        }
        self.mem.insert(RSC_DRV_CHN_BUSY.offset, v & 3);
        *self.mem.entry(RSC_DRV_CHN_TCS_COMPLETE.offset).or_default() |= 1 << (2 * ch);
    }
}
fn at(p: &Config, r: Tcs, tcs: u8) -> usize {
    p.offset + LAYOUT.tcs(r).offset + usize::from(tcs) * p.distance.unwrap_or(LAYOUT.distance)
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        self.next(cx.now());
        self.register(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if self.fault == Some(Injection::Stuck(o)) {
            return;
        }
        self.next(cx.now());
        let base = self.cfg.platform.offset;
        if o == RSC_DRV_CHN_TCS_COMPLETE.offset {
            if v & CH_CLEAR_STATUS != 0 {
                self.mem.insert(o, 0);
            }
            return;
        }
        if o == base + RSC_DRV_IRQ_CLEAR.offset {
            *self
                .mem
                .entry(base + RSC_DRV_IRQ_STATUS.offset)
                .or_default() &= !v;
            return;
        }
        let old = self.mem.insert(o, v).unwrap_or(0);
        if o == RSC_DRV_CHN_UPDATE.offset {
            self.switch(v);
        }
        let p = self.cfg.platform;
        let Some(tcs) = (0..self.cfg.tcs).find(|t| at(&p, Tcs::Control, *t) == o) else {
            return;
        };
        if old & TCS_AMC_MODE_TRIGGER != 0 && v & TCS_AMC_MODE_ENABLE == 0 {
            self.violations
                .push(format!("TCS {tcs} mode cleared before its trigger"));
        }
        let both = TCS_AMC_MODE_ENABLE | TCS_AMC_MODE_TRIGGER;
        if v & both == both && old & TCS_AMC_MODE_TRIGGER == 0 {
            let t = self.trigger(cx.now(), tcs);
            cx.wake_at(t);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        let base = self.cfg.platform.offset;
        self.presence.is_present()
            && self.register(base + RSC_DRV_IRQ_STATUS.offset)
                & self.register(base + RSC_DRV_IRQ_ENABLE.offset)
                != 0
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.next(cx.now())
    }
}

/// Client drivers over a real controller.
pub mod link {
    use crate::{Model, ModelConfig, map};
    use hw::{Kind, time::s};
    use probe::{Faulty, Removal, audit};
    use qcom_rpmh_rsc::Controller;
    use sim::{DMA_BASE, Sim, SimMmio};

    /// Controller whose registers can disappear.
    pub type Link<'a> = Controller<Faulty<SimMmio<Model>, &'a Removal>, 64, 64>;

    /// Run a client over the application RSC once.
    pub fn run(
        plan: &Removal,
        exercise: &impl AsyncFn(&mut Link<'_>, &Sim<Model>) -> Result<(), Kind>,
    ) -> (Sim<Model>, Result<(), Kind>) {
        let h = Sim::new(Model::new(ModelConfig::APPS), DMA_BASE);
        let m = Faulty::new(h.mmio(), plan);
        let r = h
            .run_within(s(20), async {
                let mut c = Link::new(m, ModelConfig::APPS.platform).map_err(|e| e.kind())?;
                c.start(&h).map_err(|e| e.kind())?;
                exercise(&mut c, &h).await?;
                c.flush(&h, None).await.map_err(|e| e.kind())
            })
            .expect("client stalled");
        (h, r)
    }
    /// Run a client, audit it and replay it with removal at every access.
    pub fn sweep(exercise: &(impl AsyncFn(&mut Link<'_>, &Sim<Model>) -> Result<(), Kind> + Sync)) {
        let full = Removal::after(u64::MAX);
        let (h, r) = run(&full, exercise);
        r.unwrap();
        let trace = h.records();
        let regs = map(&ModelConfig::APPS.platform);
        assert_eq!(audit::fences(&trace, regs).count(), 0);
        assert_eq!(audit::sync(&trace, regs).count(), 0);
        h.with_device(|d, _| assert_eq!(d.violations, [""; 0]));
        println!("{} accesses", full.accesses());
        sim::sweep(full.accesses() + 1, |k| {
            let plan = Removal::after(k);
            match run(&plan, exercise).1 {
                Ok(()) => assert_eq!(plan.lost_reads(), 0, "at {k}"),
                Err(e) => assert_eq!(e, Kind::Gone, "at {k}"),
            }
        });
    }
}
