//! Sparse clock controller with shared votes, PLL latch and DFS state, for
//! the Holi and canoe register layouts.
#![forbid(unsafe_code)]
mod evo;
pub mod gpu;
pub mod meter;
use hw::{Diag, Kind as Failure, Sleep};
pub use meter::{Injection, ModelConfig};
use qcom_cc::{
    Block, Power, Rail,
    regs::{
        ACK_LATCH, ACTIVE, APCS_PLL_ENA_VOTE, BYPASSNL, CFG_RCGR, CLK_OFF, FSM_ENA, LOCK,
        PLL_CAL_L_VAL, PLL_FRAC, PLL_L_VAL, PLL_OPMODE, PLL_UPDATE, PLL_USER_CTL, RESET_N, ROOT_EN,
        ROOT_OFF, SE_CMD_DFSR, SE_PERF_DFSR, SE_PERF_M_DFSR, SE_PERF_N_DFSR, UPDATE, UPDATE_BYPASS,
    },
    tree::{Branch, Frequency, Halt, Kind, Layout, Pll},
    wire::Multiplier,
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;
/// Faults independently injectable at one transition point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stall {
    /// Suppress clock counter completion.
    Measure,
    /// Block a gate status change.
    Branch,
    /// A branch memory never answers a power request.
    Memory,
    /// Root remains stopped.
    Root,
    /// Root update bit never clears.
    Update,
    /// PLL receives no lock or active acknowledgement.
    Lock,
    /// PLL multiplier load is not acknowledged.
    Latch,
    /// PLL latch acknowledgement remains set.
    Release,
}
#[derive(Clone, Copy)]
enum Action {
    Gate(Branch),
    Root,
    Mode(Pll),
    Vote(Pll),
    Run(Pll),
    Evo(Pll),
    Memory(qcom_cc::tree::Memory),
}
/// One independent clock controller aperture.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    /// Oscillator reference and measurement activity.
    pub counter: meter::Counter,
    words: BTreeMap<usize, u32>,
    actions: BTreeMap<usize, Vec<Action>>,
    /// Inject a stalled control signal.
    pub stall: Option<Stall>,
    /// Offset whose writes are ignored.
    pub ignore: Option<usize>,
    /// Ordered raw writes.
    pub writes: Vec<(usize, u32)>,
    /// Report a gate running through its NoC state, with CLK_OFF still set.
    pub noc: bool,
    /// Canoe gates that opened while the source their root selects stood
    /// still, or before their memory was powered.
    pub dead: Vec<usize>,
    gpu: Option<gpu::Gpu>,
}
impl Model {
    /// Create firmware-configured fixed PLLs, all software gates disabled.
    pub fn new(block: Block) -> Self {
        Self::with_config(ModelConfig::Clock(block))
    }
    /// Create one named register aperture.
    pub fn with_config(cfg: ModelConfig) -> Self {
        use qcom_cc::regs::debug::MCCC_PERIOD;
        let mut model = Self {
            presence: Presence::new(match cfg {
                ModelConfig::Clock(block) => block.window(),
                ModelConfig::Cpu => 4,
                ModelConfig::Memory { .. } => MCCC_PERIOD.offset + 4,
            }),
            cfg,
            counter: meter::Counter::default(),
            words: BTreeMap::new(),
            actions: BTreeMap::new(),
            stall: None,
            ignore: None,
            writes: Vec::new(),
            noc: false,
            dead: Vec::new(),
            gpu: None,
        };
        let ModelConfig::Clock(block) = cfg else {
            if let ModelConfig::Memory { period_ps } = cfg {
                model.poke(MCCC_PERIOD.offset, period_ps);
            }
            return model;
        };
        if block == Block::Gpucc {
            model.gpu_reset();
            return model;
        }
        for d in block.clocks() {
            match d.kind {
                Kind::Pll(p) if p.layout.evo() => model.evo_reset(block, p),
                Kind::Post(post) if model.evo_post(block, post) => (),
                Kind::Pll(p) => {
                    let base = p.base;
                    model.act(base, Action::Mode(p));
                    if p.vote.is_some() {
                        model.poke(base, FSM_ENA);
                        model.act(APCS_PLL_ENA_VOTE.offset, Action::Vote(p));
                    }
                    if p.layout != Layout::Agera {
                        model.act(base + PLL_OPMODE.offset, Action::Run(p));
                    }
                    if p.init.is_none() {
                        let mult = Multiplier::for_rate(p.nominal).unwrap();
                        model.poke(base + PLL_L_VAL.offset, mult.l);
                        model.poke(base + PLL_CAL_L_VAL.offset, 50);
                        model.poke(base + PLL_FRAC.offset, u32::from(mult.alpha));
                    }
                }
                Kind::Post(post) => {
                    if let Some(shift) = post.shift {
                        let Kind::Pll(p) = block.clock(post.parent).unwrap().kind else {
                            unreachable!()
                        };
                        let reg = p.base + PLL_USER_CTL.offset;
                        let code = if post.div == 2 { 1 } else { 3 };
                        model.poke(reg, model.word(reg) | (code << shift));
                    }
                }
                Kind::Root(r) => {
                    model.poke(r.cmd, ROOT_OFF);
                    model.poke(r.cmd + CFG_RCGR.offset, 1);
                    model.act(r.cmd, Action::Root);
                }
                Kind::Branch(g) => {
                    model.act(g.offset, Action::Gate(g));
                    if let Some(mem) = block.memory(d.id) {
                        model.poke(mem.offset, mem.mask);
                        model.act(mem.offset, Action::Memory(mem));
                    }
                    if matches!(g.check, Halt::Voted | Halt::Poll) {
                        model.poke(g.halt, CLK_OFF);
                    }
                }
                _ => (),
            }
        }
        model
    }
    /// Initial bank configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Select a failure or override clock samples.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Stall(v) => self.stall = Some(v),
            Injection::Ignore(o) => self.ignore = Some(o),
            Injection::Counts(v) => self.counter.counts = Some(v),
            Injection::Gone => self.vanish(),
            Injection::Clear => {
                self.stall = None;
                self.ignore = None;
                self.counter.counts = None;
            }
        }
    }
    fn act(&mut self, offset: usize, a: Action) {
        self.actions.entry(offset).or_default().push(a);
    }
    /// Set a firmware register before takeover.
    pub fn poke(&mut self, offset: usize, value: u32) {
        self.words.insert(offset, value);
    }
    /// Peek at a register without recording an MMIO transaction.
    pub fn word(&self, offset: usize) -> u32 {
        self.words.get(&offset).copied().unwrap_or(0)
    }
    /// Make subsequent accesses observe all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Supply eight preconfigured performance levels and select one.
    pub fn dfs(&mut self, id: u16, levels: [Frequency; 8], selected: u8) {
        let ModelConfig::Clock(block) = self.cfg else {
            panic!("expected clock controller")
        };
        let Kind::Root(root) = block.clock(id).unwrap().kind else {
            panic!("expected RCG")
        };
        assert!(root.dfs && selected < 8);
        self.poke(
            root.cmd + SE_CMD_DFSR.offset,
            1 | (u32::from(selected) << 1),
        );
        for (i, f) in levels.into_iter().enumerate() {
            let base = root.cmd + i * 4;
            self.poke(base + SE_PERF_DFSR.offset, f.config().unwrap());
            if let Some(c) = f.counters(root.mnd, 1, 2).unwrap() {
                self.poke(base + SE_PERF_M_DFSR.offset, c.m);
                self.poke(base + SE_PERF_N_DFSR.offset, c.n);
            }
        }
    }
    fn flag(&mut self, offset: usize, mask: u32, on: bool) {
        self.poke(
            offset,
            if on {
                self.word(offset) | mask
            } else {
                self.word(offset) & !mask
            },
        );
    }
    fn action(&mut self, op: Action, offset: usize, value: u32) {
        match op {
            Action::Gate(g) => {
                if matches!(g.check, Halt::Poll | Halt::Voted) && self.stall != Some(Stall::Branch)
                {
                    self.gated(g, value & (1 << g.bit) != 0);
                }
            }
            Action::Evo(p) => self.evo_step(p),
            Action::Memory(mem) => {
                if self.stall != Some(Stall::Memory) {
                    self.flag(mem.ack, mem.ack_mask, value & mem.mask == 0);
                }
            }
            Action::Root => {
                self.flag(
                    offset,
                    ROOT_OFF,
                    value & ROOT_EN == 0 || self.stall == Some(Stall::Root),
                );
                if self.stall != Some(Stall::Update) {
                    self.flag(offset, UPDATE, false);
                }
            }
            Action::Mode(p) => {
                if p.layout == Layout::Agera && value & FSM_ENA == 0 {
                    self.flag(
                        p.base,
                        LOCK,
                        value & (RESET_N | BYPASSNL) == RESET_N | BYPASSNL
                            && self.stall != Some(Stall::Lock),
                    );
                }
                if value & PLL_UPDATE != 0 {
                    if self.stall != Some(Stall::Latch) {
                        if value & UPDATE_BYPASS != 0 {
                            self.flag(p.base, ACK_LATCH, true);
                        } else {
                            self.flag(p.base, PLL_UPDATE, false);
                        }
                    }
                } else if self.stall != Some(Stall::Release) {
                    self.flag(p.base, ACK_LATCH, false);
                }
            }
            Action::Vote(p) => {
                let active = value & (1 << p.vote.unwrap()) != 0 && self.stall != Some(Stall::Lock);
                self.flag(p.base, ACTIVE | LOCK, active);
            }
            Action::Run(p) => {
                if self.word(p.base) & FSM_ENA == 0 {
                    self.flag(
                        p.base,
                        LOCK,
                        value & 1 != 0 && self.stall != Some(Stall::Lock),
                    );
                }
            }
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.word(o)
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, value: u32) {
        self.writes.push((o, value));
        if self.ignore == Some(o) {
            return;
        }
        if self.gpu.is_some() {
            self.gpu_write(cx.now(), o, value);
            if let Some(at) = self.gpu_tick(cx.now()) {
                cx.wake_at(at);
            }
            return;
        }
        self.poke(o, value);
        if o == qcom_cc::regs::debug::MEASURE_CTL.offset
            && self.cfg == ModelConfig::Clock(Block::Gcc)
        {
            self.control(cx.now(), value);
        }
        for i in 0..self.actions.get(&o).map_or(0, Vec::len) {
            self.action(self.actions[&o][i], o, value);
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
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        self.gpu_tick(cx.now()).or(self.counted(cx.now()))
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
/// Independent railway votes, recording attempted changes.
#[derive(Default)]
pub struct Supplies {
    /// Core and memory levels.
    pub levels: [u16; 2],
    /// Graphics core level.
    pub gx: u16,
    /// Multimedia core and memory levels.
    pub media: [u16; 2],
    /// All voltage requests.
    pub attempts: Vec<(Rail, u16)>,
    /// Per-vote ramp delay.
    pub delay: core::time::Duration,
    /// Fail a zero-based update.
    pub fail: Option<(usize, Failure)>,
}
impl Power for Supplies {
    type Error = Failure;
    async fn set<H: Diag + Sleep + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> Result<(), Self::Error> {
        let index = self.attempts.len();
        self.attempts.push((rail, level));
        if let Some((i, k)) = self.fail
            && i == index
        {
            return Err(k);
        }
        hw::wait::delay(h, self.delay).await;
        *self.slot(rail) = level;
        Ok(())
    }
}
impl Supplies {
    /// One rail's vote.
    pub fn slot(&mut self, rail: Rail) -> &mut u16 {
        match rail {
            Rail::Gx => &mut self.gx,
            Rail::Cx | Rail::Mx => &mut self.levels[rail as usize],
            Rail::Mmcx => &mut self.media[0],
            Rail::Mxc => &mut self.media[1],
        }
    }
}
/// [`Supplies`] whose levels also reach hardware. A drop lands as soon as
/// it is requested and a rise only once the ramp ends, so a client that
/// drops its future early finds the worse of the two.
pub struct Wired<F> {
    /// Votes.
    pub votes: Supplies,
    /// Receives every level reached.
    pub apply: F,
}
impl<F: FnMut(Rail, u16)> Power for Wired<F> {
    type Error = Failure;
    async fn set<H: Diag + Sleep + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> Result<(), Self::Error> {
        let old = *self.votes.slot(rail);
        if level < old {
            (self.apply)(rail, level);
        }
        self.votes.set(h, rail, level).await?;
        (self.apply)(rail, level);
        Ok(())
    }
}
