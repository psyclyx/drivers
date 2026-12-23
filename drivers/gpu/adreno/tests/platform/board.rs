//! The graphics corner of the phone: one register window with the GPU, its
//! SMMU and its clock controller in it, as on the chip, and GCC beside it.
//!
//! Each block is its own crate's model. The board carries the effects from
//! one to the next (a switch takes the GPU's and the SMMU's registers with
//! it, a table switch lands in the SMMU) and notes the mistakes no single
//! model can see.
use adreno::RetainGx;
use adreno::regs::{
    CORE_LEN, GMU_GX_SPTPRAC_POWER_CONTROL, GPUCC_BASE, GPUCC_LEN, SPTPRAC_POWER_OFF, WRAPPER_BASE,
};
use adreno_model::{
    Access, Client, Model as Gpu, ModelConfig, Rail as Part, Refused, Request, Translate,
};
use hw::{
    BusAddr, Instant,
    time::{ns, us},
};
use qcom_cc::{Block, Rail};
use qcom_cc_model::{Model as Clocks, gpu::GMU as GMU_ROOT};
use qcom_gdsc::Config as SwitchConfig;
use qcom_gdsc_model::gpu::{Domain, Model as Switches};
use sim::{Ctx, DMA_BASE, Device, Sim, Width};
use smmu_v2::{Query, Resume};
use smmu_v2_model::{GPU_BYTES, GPU_IDS, Held, Model as Unit, Refusal, Transaction};

/// The SMMU at `0x5940000`, from the GPU at `0x5900000`.
pub(crate) const SMMU: usize = 0x4_0000;
/// Not where the chip has it, but outside the graphics window.
pub(crate) const GCC: usize = 0x20_0000;
/// Votes: the clocks' by rail, then the GX switch's parent.
pub(crate) const PARENT: usize = 3;
/// GCC gates: configuration and memory interface.
const IFACE: usize = 0x3_6004;
const MEM: usize = 0x7_1154;
/// The GX switch's control word in the clock controller's window.
const HOLI_GPU_GX: usize = SwitchConfig::HOLI_GPU_GX.layout.gdscr;

/// The SMMU as the GPU's translation.
pub(crate) struct Smmu {
    pub(crate) unit: Unit,
    held: Option<(Request, Held)>,
}
impl Translate for Smmu {
    fn translate(&mut self, cx: &mut Ctx, request: Request) -> Result<BusAddr, Refused> {
        if let Some((mine, held)) = self.held {
            match self.unit.outcome(held) {
                None => return Err(Refused::Stalled),
                Some(Resume::Terminate) if mine == request => {
                    self.held = None;
                    return Err(Refused::Terminated);
                }
                Some(_) => self.held = None,
            }
        }
        let transaction = Transaction {
            query: Query {
                sid: 0,
                iova: request.iova,
                access: match request.access {
                    Access::Write => iommu::Access::Write,
                    Access::Read | Access::Execute => iommu::Access::Read,
                },
                privileged: request.privileged,
                instruction: request.access == Access::Execute,
            },
            client: match request.client {
                Client::Uche => 1,
                Client::Ccu => 4,
                _ => 0,
            },
        };
        match self.unit.transact(cx.bus(), transaction) {
            Ok(pa) => Ok(BusAddr(pa)),
            Err(Refusal::Held(held)) => {
                self.held = Some((request, held));
                Err(Refused::Stalled)
            }
            Err(Refusal::Halted) => Err(Refused::Stalled),
            Err(Refusal::Fault(_) | Refusal::UnderFault) => Err(Refused::Terminated),
        }
    }
    fn switch_table(&mut self, _: &mut Ctx, bank: u32, ttbr0: u64, contextidr: u32) -> bool {
        self.unit.switch_table(bank as u8, ttbr0, contextidr);
        bank == 0
    }
    fn stalled(&self) -> bool {
        self.held
            .is_some_and(|(_, held)| self.unit.outcome(held).is_none())
    }
    fn power_lost(&mut self) {
        self.unit.collapse();
        self.held = None;
    }
}

pub(crate) struct Board {
    pub(crate) gpu: Gpu<Smmu>,
    pub(crate) clocks: Clocks,
    pub(crate) switches: Switches,
    pub(crate) gcc: Clocks,
    pub(crate) votes: [u16; 4],
    pub(crate) faults: Vec<String>,
    /// What the GPU was last told is on: CX, GX, clocks.
    on: [bool; 3],
}
pub(crate) type World = Sim<Board>;

pub(crate) fn world() -> World {
    let mut clocks = Clocks::new(Block::Gpucc);
    clocks.latency(us(2));
    let mmu = Smmu {
        unit: Unit::new(GPU_IDS),
        held: None,
    };
    let mut board = Board {
        gpu: Gpu::with_translation(ModelConfig::holi(), mmu),
        clocks,
        switches: Switches::default(),
        gcc: Clocks::new(Block::Gcc),
        votes: [0; 4],
        faults: Vec::new(),
        on: [false; 3],
    };
    board.supply();
    let sim = Sim::new(board, DMA_BASE);
    sim.with_bus(|bus| bus.set_cpu_cache(64));
    sim
}

/// Who answers at an offset.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Owner {
    Gpu,
    Smmu,
    Switches,
    Clocks,
    Gcc,
}
fn owner(o: usize) -> (Owner, usize) {
    if o >= GCC {
        (Owner::Gcc, o - GCC)
    } else if (GPUCC_BASE..GPUCC_BASE + GPUCC_LEN).contains(&o) {
        let o = o - GPUCC_BASE;
        let own = Switches::claims(o);
        (if own { Owner::Switches } else { Owner::Clocks }, o)
    } else if (SMMU..SMMU + GPU_BYTES).contains(&o) {
        (Owner::Smmu, o - SMMU)
    } else {
        (Owner::Gpu, o)
    }
}

impl Board {
    /// Carry the rail votes to who depends on them.
    pub(crate) fn supply(&mut self) {
        let [cx, mx, gx, parent] = self.votes;
        // CX is shared with the rest of the chip and never lower than this.
        self.clocks.supply(Rail::Cx, cx.max(0x30));
        self.clocks.supply(Rail::Mx, mx);
        self.clocks.supply(Rail::Gx, gx.max(parent));
        self.switches.parent = Some(gx.max(parent));
    }
    pub(crate) fn note(&mut self, what: String) {
        if !self.faults.contains(&what) {
            self.faults.push(what);
        }
    }
    fn gate(&self, offset: usize) -> bool {
        self.gcc.word(offset) & 1 != 0
    }
    /// Tell the GPU what the clock controller and the switches did. What
    /// goes off goes in the order clocks, GX, CX, so that a switch cut under
    /// a running clock is the switch model's to report.
    fn carry(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        let core = self.clocks.core_hz() != 0;
        self.switches.clocked(core);
        if core && !self.switches.usable(Domain::Gx, now) {
            self.note("core clock into a dead domain".into());
        }
        let want = [
            self.switches.usable(Domain::Cx, now),
            self.switches.usable(Domain::Gx, now),
            self.gate(IFACE) && self.gate(MEM) && self.clocks.output_hz(GMU_ROOT) != 0,
        ];
        let parts = [Part::Cx, Part::Gx, Part::Clocks];
        for i in [2, 1, 0] {
            if self.on[i] && !want[i] {
                self.gpu.set_power(cx, parts[i], false);
            }
        }
        for i in 0..3 {
            if !self.on[i] && want[i] {
                self.gpu.set_power(cx, parts[i], true);
            }
        }
        self.on = want;
    }
    /// The GX switch keeps the domain's flip-flops.
    fn retained(&self) -> bool {
        self.switches.word(HOLI_GPU_GX) & RetainGx::BIT.0 != 0
    }
    /// May this register be touched?
    fn reach(&mut self, now: Instant, who: Owner, o: usize) {
        if who != Owner::Gcc && !self.gate(IFACE) {
            self.note(format!("graphics register {o:#x} without its bus clock"));
        }
        if who == Owner::Smmu && !self.switches.usable(Domain::Cx, now) {
            self.note(format!("SMMU register {o:#x} without power"));
        }
        // The bus halt is in CX and has no use for the core clock.
        let halt = (0x3c00 * 4..0x3cc4 * 4).contains(&o);
        if who == Owner::Gpu && o < CORE_LEN && !halt && self.clocks.core_hz() == 0 {
            self.note(format!("GPU register {o:#x} without the core clock"));
        }
    }
}
impl Device for Board {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, w: Width) -> u64 {
        sim::catch_up(self, cx);
        let (who, o) = owner(offset);
        self.reach(cx.now(), who, o);
        match who {
            Owner::Gpu => self.gpu.mmio_read(cx, o, w),
            Owner::Smmu => self.gpu.mmu.unit.mmio_read(cx, o, w),
            Owner::Switches => self.switches.mmio_read(cx, o, w),
            Owner::Clocks => self.clocks.mmio_read(cx, o, w),
            Owner::Gcc => self.gcc.mmio_read(cx, o, w),
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, w: Width, v: u64) {
        sim::catch_up(self, cx);
        let (who, o) = owner(offset);
        self.reach(cx.now(), who, o);
        let shader = WRAPPER_BASE + GMU_GX_SPTPRAC_POWER_CONTROL.offset;
        if o == shader && v == u64::from(SPTPRAC_POWER_OFF) && !self.retained() {
            self.note("shader core cut without retention in GX".into());
        }
        match who {
            Owner::Gpu => self.gpu.mmio_write(cx, o, w, v),
            Owner::Smmu => self.gpu.mmu.unit.mmio_write(cx, o, w, v),
            Owner::Switches => self.switches.mmio_write(cx, o, w, v),
            Owner::Clocks => self.clocks.mmio_write(cx, o, w, v),
            Owner::Gcc => self.gcc.mmio_write(cx, o, w, v),
        }
        sim::catch_up(self, cx);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let mut next = vec![
            self.clocks.tick(cx),
            self.switches.tick(cx),
            self.gcc.tick(cx),
        ];
        // Clocks and switches first: the GPU runs on what they deliver now.
        self.carry(cx);
        next.push(self.gpu.tick(cx));
        // A switch settles without an event of its own.
        if !self.on[0] || !self.on[1] {
            let moving = [Domain::Cx, Domain::Gx]
                .iter()
                .any(|&d| self.switches.powered(d) && !self.switches.usable(d, cx.now()));
            next.push(moving.then(|| cx.now() + ns(500)));
        }
        next.into_iter().flatten().min()
    }
    fn irq_asserted(&self) -> bool {
        self.gpu.irq_asserted() || self.gpu.mmu.unit.irq_asserted()
    }
}
