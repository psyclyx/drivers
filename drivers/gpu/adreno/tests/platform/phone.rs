//! The embedder: the README's lists, with the real driver behind each line.
use crate::board::{Board, GCC, PARENT, SMMU, World};
use adreno::regs::{GPUCC_BASE, WRAPPER_BASE};
use adreno::{
    Action, ChipId, Completion, Config, Controller, Doorbell, Globals, Level, Microcode, Outcome,
    PAGE, Pages, Queue, Refused, SecureExit, SecureWorld, SmmuFault, Space, StallsTerminated,
    State, Stream, Table, Variant, Verdict, Watchdog,
};
use clock::Demand;
use core::future::{Future, ready};
use gpu::{Fault, Point};
use hw::{BusAddr, Diag, DmaBuffer, Sleep, Window, time::us};
use iommu::arm::{Tcr, tree::Extent};
use iommu::prot::Prot;
use qcom_cc::{
    Block, Edit, Inputs, Power, Rail, Retention,
    gcc::{
        GCC_BIMC_GPU_AXI_CLK as MEM, GCC_GPU_CFG_AHB_CLK as IFACE,
        GCC_GPU_GPLL0_DIV_CLK_SRC as REFERENCE,
    },
    gpucc::{GPU_CC_CX_GMU_CLK as GMU, GPU_CC_CXO_CLK as TIMER, GPU_CC_GX_GFX3D_CLK as CORE},
};
use qcom_cc_model::Supplies;
use qcom_gdsc::{Config as SwitchConfig, Controller as Switch, Vote};
use qcom_gdsc_model::gpu::PARENT_MIN;
use regulator::Level as _;
use scm_model::aperture::Monitor;
use sim::{SimDma, SimMmio};
use smmu_v2::{Config as SmmuConfig, Event, External, Faults, Resume, Root};
use smmu_v2_model::GPU_BYTES;

pub(crate) type Regs = Window<SimMmio<Board>>;
pub(crate) type Dma = SimDma<Board>;
pub(crate) type User = Space<Dma, 2>;
type Clocks = qcom_cc::Controller<Regs>;
type Smmu = smmu_v2::Controller<Regs>;

/// Rail votes with their ramps.
struct Rails<'a>(&'a World);
impl Rails<'_> {
    async fn vote(&self, h: &(impl Sleep + Diag + ?Sized), slot: usize, level: u16) {
        let put = |level| {
            self.0.with_device(|b, _| {
                b.votes[slot] = level;
                b.supply();
            });
        };
        if level < self.0.with_device(|b, _| b.votes[slot]) {
            put(level);
        }
        hw::wait::delay(h, us(20)).await;
        put(level);
    }
}
impl Power for Rails<'_> {
    type Error = hw::Kind;
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        rail: Rail,
        level: u16,
    ) -> Result<(), hw::Kind> {
        self.vote(h, rail as usize, level).await;
        Ok(())
    }
}

/// The secure world: the aperture through the real call, the image by hand.
struct Firmware<'a>(&'a World);
impl SecureWorld for Firmware<'_> {
    async fn open_aperture(&mut self) -> Result<(), Refused> {
        let mut monitor = Monitor::endpoint(self.0);
        let r = scm::aperture::set(&mut monitor, self.0, 0).await;
        r.map_err(|_| Refused)?;
        self.0.with_device(|b, _| b.gpu.set_aperture(true));
        Ok(())
    }
    fn load_zap(&mut self) -> impl Future<Output = Result<SecureExit, Refused>> {
        self.0.with_device(|b, cx| b.gpu.load_zap(cx));
        ready(Ok(SecureExit::ZapLoaded))
    }
}

pub(crate) struct Phone<'a> {
    pub(crate) s: &'a World,
    gcc: Clocks,
    global: Supplies,
    cc: Clocks,
    rails: Rails<'a>,
    cx: Switch<Regs>,
    gx: Switch<Regs>,
    bus: Vote,
    core: Vote,
    pub(crate) smmu: Smmu,
    /// The empty table for the upper half.
    upper: Dma,
    /// How the SMMU treats faults from the next power up on.
    pub(crate) faults: Faults,
    pub(crate) gpu: Controller<Regs>,
    pub(crate) q: Queue<Dma, 8, 4>,
    bell: Doorbell<Regs>,
    pub(crate) kernel: User,
    dog: Watchdog,
    level: Level,
    pub(crate) done: Vec<(Point, Outcome)>,
    pub(crate) seen: Vec<SmmuFault>,
}

fn queue(s: &World) -> Queue<Dma, 8, 4> {
    let words = s.with_device(|b, _| b.gpu.config().microcode.clone());
    let file: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    let code = Microcode::parse(&file).unwrap();
    let page = |len: usize| s.alloc(len.next_multiple_of(PAGE), PAGE as u64);
    let pages = Pages {
        ring: page(0x8000),
        shadow: page(PAGE),
        fence: page(PAGE),
        microcode: page(code.body().len()),
    };
    let chip = config().chip;
    Queue::new(chip, pages, &code, Globals::VENDOR_BASE, 1)
        .map_err(|e| e.0)
        .unwrap()
}
fn config() -> Config {
    Config::for_chip(ChipId(0x0601_0900), Variant::Wrapper).unwrap()
}
fn space(s: &World, q: &Queue<Dma, 8, 4>, asid: u16, tag: u32) -> User {
    let chunk = s.alloc(16 * PAGE, PAGE as u64);
    Space::new(s, chunk, &q.globals(), asid, tag)
        .map_err(|e| e.0)
        .unwrap()
}

/// What the GPU driver wants to know of the SMMU's record.
fn record(e: &Event) -> SmmuFault {
    SmmuFault {
        fsr: e.status,
        far: e.address,
        fsynr0: e.syndrome[0],
        fsynr1: e.syndrome[1],
        ttbr0: e.ttbr0,
        contextidr: e.contextidr,
    }
}

impl<'a> Phone<'a> {
    /// Everything probed and dark. Speed is the slowest level.
    pub(crate) fn new(s: &'a World) -> Self {
        let at = |base| Window::new(s.mmio(), base);
        let clocks =
            |base, block| Clocks::new(at(base), qcom_cc::Config::new(block, Inputs::default()));
        let mut upper = s.alloc(PAGE, PAGE as u64);
        upper.zero(0, PAGE);
        upper.sync_for_device(0, PAGE);
        let q = queue(s);
        let kernel = space(s, &q, 1, 0);
        let gpu = Controller::new(at(0), at(WRAPPER_BASE), config());
        let mut p = Self {
            s,
            gcc: clocks(GCC, Block::Gcc),
            global: Supplies::default(),
            cc: clocks(GPUCC_BASE, Block::Gpucc),
            rails: Rails(s),
            cx: Switch::new(at(GPUCC_BASE), SwitchConfig::HOLI_GPU_CX).unwrap(),
            gx: Switch::new(at(GPUCC_BASE), SwitchConfig::HOLI_GPU_GX).unwrap(),
            bus: Vote::new(),
            core: Vote::new(),
            smmu: Smmu::new(at(SMMU), SmmuConfig::holi_gpu(GPU_BYTES)),
            upper,
            faults: Faults::TERMINATE,
            bell: gpu.doorbell(),
            gpu,
            q,
            kernel,
            dog: Watchdog::new(config().patience),
            level: *levels().last().unwrap(),
            done: Vec::new(),
            seen: Vec::new(),
        };
        s.run(async {
            p.gcc.start(&mut p.global, s).await.unwrap();
            p.gcc.sync(&mut p.global, s).await.unwrap();
            p.cc.start(&mut p.rails, s).await.unwrap();
            p.cc.sync(&mut p.rails, s).await.unwrap();
            p.rails.vote(s, PARENT, PARENT_MIN).await;
            p.cx.start(s).await.unwrap();
            p.bus.level(&mut p.cx, s, 1).await.unwrap();
            p.gx.start(s).await.unwrap();
        });
        p.dark();
        p
    }
    pub(crate) fn space(&self, asid: u16, tag: u32) -> User {
        space(self.s, &self.q, asid, tag)
    }
    async fn gcc(&mut self, id: u16, demand: Demand) {
        let r = self.gcc.set(&mut self.global, self.s, id, demand).await;
        r.unwrap();
    }

    /// README, "Power up".
    pub(crate) fn up(&mut self) {
        let s = self.s;
        s.run(async {
            self.bus.level(&mut self.cx, s, 1).await.unwrap();
            self.rails.vote(s, PARENT, PARENT_MIN).await;
            self.core.level(&mut self.gx, s, 1).await.unwrap();
            self.gcc(REFERENCE, Demand::Gate).await;
            let inputs = Inputs {
                gpu_gpll0_div: self.gcc.rate(REFERENCE).unwrap(),
                ..Inputs::default()
            };
            self.cc.set_inputs(inputs).unwrap();
            for (id, demand) in [(GMU, Demand::Rate(200_000_000)), (TIMER, Demand::Gate)] {
                self.cc.set(&mut self.rails, s, id, demand).await.unwrap();
            }
            for id in [MEM, IFACE] {
                self.gcc(id, Demand::Gate).await;
            }
            self.cc.set_retention(s, CORE, Retention::ON).await.unwrap();
        });
        self.speed(self.level);
        let ext = self.external();
        s.run(self.smmu.restart(s, &ext)).unwrap();
        self.smmu.set_faults(s, 0, self.faults).unwrap();
        let table = self.kernel.table();
        s.run(self.gpu.start(s, &mut self.q, table, &mut Firmware(s)))
            .unwrap();
    }
    fn external(&self) -> External {
        let layout = self.kernel.tree().layout();
        let tcr = Tcr::s1_4k(layout.ias, layout.oas, false).unwrap();
        External {
            stream: smmu_v2::Stream::exact(0),
            bank: 0,
            root: Root::new(self.kernel.tree().root(), layout.asid, tcr),
            policy: SmmuConfig::holi_gpu(GPU_BYTES).policy,
            upper: self.upper.bus_addr().0,
        }
    }
    /// The clock driver raises the rail for the rate, the level's corner is
    /// what it has to come to at least.
    pub(crate) fn speed(&mut self, level: Level) {
        let rate = Demand::Rate(level.hz.into());
        self.s
            .run(self.cc.set(&mut self.rails, self.s, CORE, rate))
            .unwrap();
        self.level = level;
        let got = self.s.with_device(|b, _| (b.clocks.core_hz(), b.votes));
        assert!(got.0.abs_diff(level.hz.into()) < 1000, "{} Hz", got.0);
        assert!(got.1[Rail::Gx as usize] >= level.corner, "{got:?}");
    }

    /// README, "Power down", with nothing in flight.
    pub(crate) fn down(&mut self) {
        self.s.run(self.gpu.stop(self.s, &mut self.q)).unwrap();
        self.off();
    }
    /// From stopped or aborted to dark.
    fn off(&mut self) {
        let s = self.s;
        self.smmu.terminate_stall(s, 0).unwrap();
        let retain = s.run(self.gpu.halt(s, StallsTerminated)).unwrap();
        self.gx.retain(true).unwrap();
        s.run(self.gpu.power_off(s, retain)).unwrap();
        s.run(self.cc.set_retention(s, CORE, Retention::OFF))
            .unwrap();
        self.dark();
        self.gpu.power_lost(s, &mut self.q);
        self.smmu.power_lost(s);
        assert_eq!(self.gpu.state(), State::Asleep);
    }
    fn dark(&mut self) {
        let s = self.s;
        s.run(async {
            let off = [CORE, TIMER, GMU].map(|id| Edit {
                id,
                demand: Demand::Off,
            });
            self.cc.apply(&mut self.rails, s, &off).await.unwrap();
            self.rails.vote(s, PARENT, PARENT_MIN).await;
            self.core.level(&mut self.gx, s, 0).await.unwrap();
            self.gx.sync(s).await.unwrap();
            self.rails.vote(s, PARENT, 0).await;
            self.bus.level(&mut self.cx, s, 0).await.unwrap();
            self.cx.sync(s).await.unwrap();
            self.cx.collapsed(s).await.unwrap();
            for id in [IFACE, MEM, REFERENCE] {
                self.gcc(id, Demand::Off).await;
            }
        });
        let votes = s.with_device(|b, _| b.votes);
        assert_eq!(votes, [0; 4]);
    }

    pub(crate) fn submit(&mut self, to: Table, streams: &[Stream]) -> Point {
        self.q.submit(self.s, &self.bell, to, streams).unwrap()
    }
    /// README, "Interrupts". True if the hardware asks for a recovery.
    fn interrupt(&mut self) -> bool {
        let mut recover = false;
        while let Some(e) = self.smmu.irq_handle().unwrap().take_irq(0).unwrap() {
            let fault = record(&e);
            self.seen.push(fault);
            if e.stalled() {
                // Held until the bus is about to be halted.
                self.smmu
                    .set_faults(self.s, 0, self.faults.masked())
                    .unwrap();
                recover = true;
                break;
            }
            self.smmu.on_irq(self.s, e, Resume::Terminate).unwrap();
        }
        if let Some(irq) = self.gpu.irq_handle().take_irq().unwrap() {
            recover |= matches!(irq.action(), Action::Recover(_));
        }
        self.collect();
        recover
    }
    fn collect(&mut self) {
        while let Some(Completion { point, outcome, .. }) = self.q.poll(self.s) {
            self.done.push((point, outcome));
        }
    }
    /// Until idle (true), or until something needs a recovery.
    pub(crate) fn settle(&mut self) -> bool {
        for _ in 0..1_000_000 {
            if self.interrupt() {
                return false;
            }
            let gpu = &self.gpu;
            let running = self.q.running(self.s);
            match self
                .dog
                .look(self.s.now(), running, || gpu.progress())
                .unwrap()
            {
                Verdict::Idle => {
                    self.collect();
                    return true;
                }
                Verdict::Hung(_) => return false,
                Verdict::Wait(_) => self.s.advance(us(20)),
            }
        }
        panic!("neither done nor hung");
    }
    /// README, "Recovery".
    pub(crate) fn recover(&mut self, fault: Fault, ttbr0: Option<u64>) {
        self.gpu.abort(self.s, &mut self.q).unwrap();
        self.off();
        self.q.settle(self.s, fault, ttbr0).unwrap();
        self.up();
        self.q.replay(self.s, &self.bell, |_, _| true).unwrap();
        self.collect();
    }
    pub(crate) fn outcomes(&mut self) -> Vec<(Point, Outcome)> {
        core::mem::take(&mut self.done)
    }

    pub(crate) fn map(&self, to: &mut User, va: u64, bytes: &[u8]) -> Dma {
        let len = bytes.len().max(1).next_multiple_of(PAGE);
        let mut mem = self.s.alloc(len, PAGE as u64);
        mem.zero(0, len);
        mem.write_bytes(0, bytes);
        mem.sync_for_device(0, len);
        let BusAddr(pa) = mem.bus_addr();
        let backing = core::iter::once(Extent {
            pa,
            len: len as u64,
        });
        to.map(self.s, va, backing, Prot::RW).unwrap();
        mem
    }
    pub(crate) fn code(&self, to: &mut User, va: u64, commands: &adreno_model::Stream) -> Stream {
        let bytes = commands.bytes();
        self.map(to, va, &bytes);
        Stream {
            va,
            dwords: (bytes.len() / 4) as u32,
        }
    }

    /// No model has anything to complain about.
    pub(crate) fn clean(&self) {
        self.s.with_device(|b, _| {
            assert_eq!(b.faults, [""; 0]);
            assert_eq!(b.gpu.take_violations(), []);
            assert_eq!(b.clocks.hazards(), []);
            assert_eq!(b.switches.violations, []);
        });
    }
}

pub(crate) fn levels() -> &'static [Level] {
    config().chip.levels(0).unwrap()
}
pub(crate) fn words(mem: &Dma, n: usize) -> Vec<u32> {
    mem.sync_for_cpu(0, n * 4);
    (0..n).map(|i| mem.read_u32_le(i * 4)).collect()
}
