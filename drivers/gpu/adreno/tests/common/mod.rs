//! An embedder for the driver: rails, SMMU, secure world, buffers and an
//! interrupt handler, all of them the model's.
#![allow(dead_code, reason = "the test binaries use different subsets")]
use adreno::{
    Action, Capture, ChipId, Completion, Config, Controller, Doorbell, Globals, IrqHandle,
    Microcode, Outcome, Pages, Patience, Queue, Refused, Result, SecureExit, SecureWorld,
    SmmuFault, Space, StallsTerminated, State, Stream, Table, Timeouts, Variant, Verdict, Watchdog,
    regs,
};
use adreno_model::{Injection, Model, ModelConfig, Resume};
use core::time::Duration;
use gpu::{Cause, Fault, Point, Scope};
use hw::time::{ms, us};
use hw::{Bound, BusAddr, DmaBuffer, Hal, Mmio, Window};
use iommu::arm::Request;
use iommu::arm::tree::Extent;
use iommu::prot::Prot;
use sim::{Sim, SimDma, SimMmio};

pub(crate) type World = Sim<Model>;
pub(crate) type Dma = SimDma<Model>;
pub(crate) type Regs = Window<SimMmio<Model>>;
pub(crate) type Ring = Queue<Dma, 8, 4>;
pub(crate) type User = Space<Dma, 2>;
pub(crate) const PAGE: usize = adreno::PAGE;
pub(crate) const BASE: u64 = Globals::VENDOR_BASE;
/// Where the tests map things.
pub(crate) const CODE: u64 = 0x40_0000_0000;
pub(crate) const DATA: u64 = 0x40_1000_0000;

pub(crate) fn fast() -> Timeouts {
    let bound = Bound::new(ms(5), us(10));
    Timeouts {
        measure: us(100),
        shader: bound,
        command: bound,
        drain: bound,
        halt: bound,
    }
}
pub(crate) fn config() -> Config {
    Config {
        timeouts: fast(),
        patience: Patience {
            period: ms(2),
            extensions: 3,
        },
        ..Config::for_chip(ChipId(0x0601_0900), Variant::Wrapper).unwrap()
    }
}
pub(crate) fn world_with(cfg: ModelConfig) -> World {
    adreno_model::world(cfg)
}
pub(crate) fn world() -> World {
    world_with(ModelConfig::holi())
}
pub(crate) fn windows<M: Mmio + Clone>(m: M) -> Controller<Window<M>> {
    Controller::new(
        Window::new(m.clone(), 0),
        Window::new(m, regs::WRAPPER_BASE),
        config(),
    )
}
fn file(s: &World) -> Vec<u8> {
    let words = s.with_device(|m, _| m.config().microcode.clone());
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}
pub(crate) fn queue(s: &World) -> Ring {
    let file = file(s);
    let code = Microcode::parse(&file).unwrap();
    let page = |len: usize| s.alloc(len.next_multiple_of(PAGE), PAGE as u64);
    let pages = Pages {
        ring: page(0x8000),
        shadow: page(PAGE),
        fence: page(PAGE),
        microcode: page(code.body().len()),
    };
    Queue::new(config().chip, pages, &code, BASE, 1)
        .map_err(|e| e.0)
        .unwrap()
}
pub(crate) fn space(s: &World, q: &Ring, asid: u16, tag: u32) -> User {
    let chunk = s.alloc(16 * PAGE, PAGE as u64);
    Space::new(s, chunk, &q.globals(), asid, tag)
        .map_err(|e| e.0)
        .unwrap()
}

/// The secure world and what it is told to refuse.
pub(crate) struct Firmware<'a> {
    pub(crate) s: &'a World,
    pub(crate) refuse: Option<&'static str>,
}
impl SecureWorld for Firmware<'_> {
    async fn open_aperture(&mut self) -> core::result::Result<(), Refused> {
        self.s.sleep(us(1)).await;
        if self.refuse == Some("aperture") {
            return Err(Refused);
        }
        self.s.with_device(|m, _| m.set_aperture(true));
        Ok(())
    }
    async fn load_zap(&mut self) -> core::result::Result<SecureExit, Refused> {
        self.s.sleep(us(1)).await;
        if self.refuse == Some("zap") {
            return Err(Refused);
        }
        let exit = self.s.with_device(|m, _| m.config().secure_exit);
        Ok(match exit {
            adreno_model::SecureExit::Zap => {
                self.s.with_device(Model::load_zap);
                SecureExit::ZapLoaded
            }
            adreno_model::SecureExit::TrustRegister => SecureExit::TrustRegister,
        })
    }
}

/// The SMMU's invalidation channel.
pub(crate) struct Tlb<'a>(pub(crate) &'a World);
impl iommu::Invalidate<Request> for Tlb<'_> {
    type Error = ();
    async fn invalidate<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        r: &Request,
    ) -> core::result::Result<(), ()> {
        hal.sleep(us(1)).await;
        self.0.with_device(|m, _| {
            if r.size > 1 << 24 {
                m.mmu.invalidate_asid(r.asid);
            } else {
                for page in (0..r.size).step_by(PAGE) {
                    m.mmu.invalidate_page(r.asid, r.iova + page);
                }
            }
        });
        Ok(())
    }
}

pub(crate) fn power_up(s: &World, kernel: Table) {
    s.with_device(|m, cx| {
        m.power_up(cx);
        m.mmu.start(kernel.ttbr0);
    });
}

/// A running GPU with everything around it.
pub(crate) struct Rig<'a> {
    pub(crate) s: &'a World,
    pub(crate) gpu: Controller<Regs>,
    pub(crate) q: Ring,
    pub(crate) kernel: User,
    pub(crate) bell: Doorbell<Regs>,
    pub(crate) irq: IrqHandle<Regs>,
    pub(crate) dog: Watchdog,
    pub(crate) done: Vec<Completion>,
    /// What the interrupt handler decided, except to collect.
    pub(crate) actions: Vec<Action>,
    /// Page faults handled so far.
    pub(crate) faults: Vec<SmmuFault>,
}

/// Powered, not started.
pub(crate) fn cold(s: &World) -> Rig<'_> {
    let q = queue(s);
    let kernel = space(s, &q, 1, 0);
    let gpu = windows(s.mmio());
    power_up(s, kernel.table());
    Rig {
        s,
        bell: gpu.doorbell(),
        irq: gpu.irq_handle(),
        dog: Watchdog::new(config().patience),
        gpu,
        q,
        kernel,
        done: Vec::new(),
        actions: Vec::new(),
        faults: Vec::new(),
    }
}
pub(crate) fn bring_up(s: &World) -> Rig<'_> {
    let mut r = cold(s);
    r.start().unwrap();
    r
}

pub(crate) const HANG: Fault = Fault {
    cause: Cause::Hang,
    scope: Scope::Device,
    code: 0,
};

impl Rig<'_> {
    pub(crate) fn start(&mut self) -> Result<()> {
        let mut world = Firmware {
            s: self.s,
            refuse: None,
        };
        let table = self.kernel.table();
        self.s
            .run(self.gpu.start(self.s, &mut self.q, table, &mut world))
    }

    /// Memory with `bytes` in it, mapped at `va`.
    pub(crate) fn map(&mut self, to: &mut User, va: u64, bytes: &[u8]) -> Dma {
        map(self.s, to, va, bytes)
    }
    /// Put a stream at `va` in `to`.
    pub(crate) fn code(
        &mut self,
        to: &mut User,
        va: u64,
        commands: &adreno_model::Stream,
    ) -> Stream {
        let bytes = commands.bytes();
        map(self.s, to, va, &bytes);
        Stream {
            va,
            dwords: (bytes.len() / 4) as u32,
        }
    }
    pub(crate) fn submit(&mut self, to: Table, streams: &[Stream]) -> Point {
        self.q.submit(self.s, &self.bell, to, streams).unwrap()
    }

    /// The interrupt handler. The queue is looked at for no other reason, so
    /// a completion that the interrupt comes too early for stays unseen.
    pub(crate) fn interrupt(&mut self) {
        self.page_faults();
        while self.s.irq_asserted() {
            let Some(irq) = self.irq.take_irq().unwrap() else {
                break;
            };
            match irq.action() {
                Action::Collect => {}
                other => self.actions.push(other),
            }
            self.collect();
        }
    }
    /// The SMMU driver's interrupt handler, which goes first.
    fn page_faults(&mut self) {
        let next = |n| self.s.with_device(|m, _| m.mmu.record(n));
        while let Some(f) = next(self.faults.len()) {
            self.faults.push(record(&f));
        }
    }
    pub(crate) fn collect(&mut self) {
        while let Some(c) = self.q.poll(self.s) {
            self.done.push(c);
        }
    }

    /// Let time pass, serving interrupts and the watchdog, until nothing is
    /// running. `Err` names the submission that hangs, or 0 if the hardware
    /// says so first. A completion whose interrupt was lost stays in the
    /// queue, so that a test notices.
    pub(crate) fn settle(&mut self) -> core::result::Result<(), u64> {
        let mut idle = 0;
        for n in 0..200_000 {
            self.interrupt();
            if self.actions.iter().any(|a| matches!(a, Action::Recover(_))) {
                return Err(0);
            }
            let now = self.s.now();
            let gpu = &self.gpu;
            match self
                .dog
                .look(now, self.q.running(self.s), || gpu.progress())
                .unwrap()
            {
                // The interrupt comes a moment after the end.
                Verdict::Idle if self.q.outstanding() > 0 && idle < 10 => {
                    idle += 1;
                    self.s.advance(us(5));
                }
                Verdict::Idle => return Ok(()),
                Verdict::Hung(seqno) => return Err(seqno),
                Verdict::Wait(_) => self.s.advance(us(if n < 200 { 5 } else { 100 })),
            }
        }
        panic!("neither done nor hung");
    }

    /// The whole of a recovery, as the README orders it.
    pub(crate) fn recover(
        &mut self,
        fault: Fault,
        ttbr0: Option<u64>,
        keep: impl FnMut(Point, Table) -> bool,
    ) -> Capture {
        let capture = self.gpu.abort(self.s, &mut self.q).unwrap();
        self.down();
        self.q.settle(self.s, fault, ttbr0).unwrap();
        power_up(self.s, self.kernel.table());
        self.start().unwrap();
        self.q.replay(self.s, &self.bell, keep).unwrap();
        self.actions.clear();
        self.collect();
        capture
    }
    /// From stopped or aborted to unpowered.
    pub(crate) fn down(&mut self) {
        self.s.with_device(|m, _| m.mmu.resume(Resume::Terminate));
        let retain = self.s.run(self.gpu.halt(self.s, StallsTerminated)).unwrap();
        self.s.run(self.gpu.power_off(self.s, retain)).unwrap();
        self.s.with_device(Model::power_down);
        self.gpu.power_lost(self.s, &mut self.q);
        assert_eq!(self.gpu.state(), State::Asleep);
    }

    /// Outcomes since the last call.
    pub(crate) fn outcomes(&mut self) -> Vec<(Point, Outcome)> {
        self.done.drain(..).map(|c| (c.point, c.outcome)).collect()
    }
    /// Retire a space and carry out the invalidation.
    #[allow(clippy::result_large_err, reason = "the space comes back")]
    pub(crate) fn retire(&mut self, gone: User) -> core::result::Result<(), User> {
        let gone = gone.retire(&self.q)?;
        self.s
            .run(iommu::Invalidate::invalidate(
                &mut Tlb(self.s),
                self.s,
                &gone.request(),
            ))
            .unwrap();
        let _memory = gone.flushed();
        Ok(())
    }
    pub(crate) fn inject(&self, what: Injection) {
        self.s.with_device(|m, _| m.inject(what));
    }
    /// The driver and this embedder made no mistake the model can see, and
    /// the GPU used no outdated translation.
    pub(crate) fn clean(&self) {
        clean(self.s);
    }
}

/// What the SMMU driver would report.
fn record(f: &adreno_model::Record) -> SmmuFault {
    use adreno_model::{Access, Client};
    SmmuFault {
        fsr: 2 | u32::from(f.stalled) << 30,
        far: f.request.iova,
        fsynr0: match f.request.access {
            Access::Read => 0,
            Access::Write => 1 << 4,
            Access::Execute => 1 << 6,
        },
        fsynr1: match f.request.client {
            Client::Uche => 1,
            Client::Ccu => 4,
            _ => 0,
        },
        ttbr0: f.ttbr0,
        contextidr: f.contextidr,
    }
}

pub(crate) fn clean(s: &World) {
    s.with_device(|m, _| {
        assert_eq!(m.take_violations(), []);
        assert!(m.mmu.stale.is_empty(), "{:?}", m.mmu.stale);
    });
}

pub(crate) fn map(s: &World, to: &mut User, va: u64, bytes: &[u8]) -> Dma {
    let len = bytes.len().max(1).next_multiple_of(PAGE);
    let mut mem = s.alloc(len, PAGE as u64);
    mem.zero(0, len);
    mem.write_bytes(0, bytes);
    mem.sync_for_device(0, len);
    let backing = core::iter::once(Extent {
        pa: mem.bus_addr().0,
        len: len as u64,
    });
    to.map(s, va, backing, Prot::RW).unwrap();
    mem
}

/// The first `n` words the GPU left at `mem`.
pub(crate) fn words(mem: &Dma, n: usize) -> Vec<u32> {
    mem.sync_for_cpu(0, n * 4);
    (0..n).map(|i| mem.read_u32_le(i * 4)).collect()
}

pub(crate) fn wait(s: &World, d: Duration) {
    s.advance(d);
}
pub(crate) const fn at(a: u64) -> BusAddr {
    BusAddr(a)
}
