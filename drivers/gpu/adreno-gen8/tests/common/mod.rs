//! An embedder for the driver: power, SMMU, secure world, buffers and
//! interrupt handlers, all of them the model's.
#![allow(dead_code, reason = "the test binaries use different subsets")]
use adreno_gen8::regs::{GMU_BASE, MISC_BASE, RSCC_BASE};
use adreno_gen8::rpmh::{Bcm, Buses, CoreLevel, HubLevel, Power, Rails, Tables};
use adreno_gen8::sched::{FencePages, MEMSTORE_BYTES, PARAMETER_BYTES, Provider, Source, Want};
use adreno_gen8::{
    Action, Capture, Completion, Config, Controller, Doorbell, Global, GmuPages, IrqHandle,
    LOG_BYTES, Level, Microcode, Outcome, Pages, Patience, Platform, Preemption, Queue, Refused,
    Result, RingPages, Rings, Scheduler, SchedulerPages, SecureExit, SmmuFault, StallsTerminated,
    State, Stream, Submitted, Table, Taken, Timeouts, Verdict, Watchdog, Windows, fw, hfi,
};
use adreno_gen8_model::{Injection, Model, ModelConfig};
use core::future::{Future, poll_fn};
use core::task::Poll;
use core::time::Duration;
use gpu::{Cause, Fault, Point, Scope};
use hw::time::{ms, us};
use hw::{Bound, DmaBuffer, Mmio, Window};
use iommu::prot::Prot;
use sim::{Sim, SimDma, SimMmio};

pub(crate) type World = Sim<Model>;
pub(crate) type Dma = SimDma<Model>;
pub(crate) type Regs = Window<SimMmio<Model>>;
pub(crate) type Ring = Queue<Dma, 8, 4>;
/// Regions the model's firmware asks for.
pub(crate) const REGIONS: usize = 2;
pub(crate) type Gmu = adreno_gen8::Gmu<'static, Dma, REGIONS>;
pub(crate) const PAGE: usize = adreno_gen8::PAGE;
pub(crate) const BASE: u64 = 0x1_0000_0000;
/// Where the tests map things.
pub(crate) const CODE: u64 = 0x40_0000_0000;
pub(crate) const DATA: u64 = 0x40_1000_0000;
/// Enough for any one step.
pub(crate) const PATIENCE: Duration = ms(200);

pub(crate) const fn fast() -> Timeouts {
    let bound = Bound::new(ms(5), us(10));
    Timeouts {
        gmu: bound,
        message: bound,
        votes: Bound::new(us(500), us(10)),
        command: bound,
        gating: Bound::new(us(10), us(1)),
        doorbell: Bound::new(ms(2), us(10)),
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
        ..Config::for_chip(0x4405_0a01).unwrap()
    }
}
pub(crate) const LEVEL: Level = Level { core: 1, memory: 1 };
pub(crate) fn world_with(cfg: ModelConfig) -> World {
    adreno_gen8_model::world(cfg)
}
/// For tests that build very many of them.
pub(crate) fn quick() -> World {
    adreno_gen8_model::coherent(ModelConfig::canoe())
}
pub(crate) fn world() -> World {
    world_with(ModelConfig::canoe())
}
pub(crate) fn windows<M: Mmio + Clone>(m: &M) -> Windows<Window<M>> {
    let at = |base| Window::new(m.clone(), base);
    Windows {
        core: at(0),
        gmu: at(GMU_BASE),
        misc: at(MISC_BASE),
        rscc: at(RSCC_BASE),
    }
}
pub(crate) fn tables() -> Tables {
    let bcm = Bcm {
        addr: 0x5_0000,
        unit: 1_000_000,
        width: 32,
        vcd: 0,
    };
    let level = |khz, corner| CoreLevel {
        khz,
        corner,
        hub_corner: None,
        acd: None,
    };
    Tables::new(
        config().chip,
        &Power {
            rails: Rails {
                gx: &[0, 48, 64, 128, 256],
                cx: &[0, 48, 64, 128, 256],
                mx: &[0, 64, 256, 384],
                gmxc: &[],
            },
            buses: Buses {
                ddr: [bcm; 3],
                cnoc: bcm,
                levels: &[0, 762_000, 2_086_000, 8_171_000],
                cnoc_levels: &[0, 100],
            },
            core: &[
                level(160_000, 48),
                level(607_000, 64),
                level(1_200_000, 256),
            ],
            hub: &[HubLevel {
                khz: 475_000,
                corner: 56,
            }],
        },
    )
    .unwrap()
}

fn pages(s: &World, len: usize) -> Dma {
    s.alloc(len.next_multiple_of(PAGE), PAGE as u64)
}
pub(crate) fn queue(s: &World) -> Ring {
    let file = adreno_gen8_model::microcode();
    let code = Microcode::parse(&file).unwrap();
    let mem = Pages {
        ring: pages(s, 0x8000),
        shared: pages(s, PAGE),
        restore: pages(s, PAGE),
        microcode: pages(s, code.body().len()),
    };
    Queue::new(config().chip, mem, &code, BASE, 1)
        .map_err(|e| e.0)
        .unwrap()
}
pub(crate) fn gmu(s: &World) -> Gmu {
    let protocol = s.with_device(|m, _| m.config().protocol);
    let file = Box::leak(adreno_gen8_model::firmware(protocol).into_boxed_slice());
    let image = fw::Image::parse(file).unwrap();
    let mut wanted = image.regions();
    let mut region = || pages(s, wanted.next().unwrap().len as usize);
    let regions = [region(), region()];
    let mem = GmuPages {
        queues: pages(s, hfi::BYTES),
        log: pages(s, LOG_BYTES),
        regions,
    };
    Gmu::new(image, tables(), mem).map_err(|e| e.0).unwrap()
}

/// The rest of the system, and what it is told to refuse.
pub(crate) struct Rest<'a> {
    pub(crate) s: &'a World,
    pub(crate) refuse: Option<&'static str>,
}
impl Rest<'_> {
    async fn ask(&self, what: &str) -> core::result::Result<(), Refused> {
        self.s.sleep(us(1)).await;
        if self.refuse == Some(what) {
            return Err(Refused);
        }
        Ok(())
    }
}
impl Platform for Rest<'_> {
    async fn init_registers(&mut self, _: u32) -> core::result::Result<bool, Refused> {
        self.ask("registers").await?;
        Ok(self.refuse != Some("limits"))
    }
    fn ticks(&mut self) -> u64 {
        self.s.now().as_nanos() * 192 / 10_000
    }
    async fn vote_memory(&mut self) -> core::result::Result<(), Refused> {
        self.ask("memory").await
    }
    async fn open_aperture(&mut self) -> core::result::Result<(), Refused> {
        self.ask("aperture").await?;
        self.s.with_device(|m, _| m.set_aperture(true));
        Ok(())
    }
    async fn load_zap(&mut self) -> core::result::Result<SecureExit, Refused> {
        self.ask("zap").await?;
        let exit = self.s.with_device(|m, _| m.config().secure_exit);
        Ok(match exit {
            adreno_gen8_model::SecureExit::Zap => {
                self.s.with_device(Model::load_zap);
                SecureExit::ZapLoaded
            }
            adreno_gen8_model::SecureExit::TrustRegister => SecureExit::TrustRegister,
        })
    }
}

/// CX, the clocks and the SMMU on.
pub(crate) fn power_up(s: &World, gmu: &Gmu, kernel: Table) {
    s.with_device(|m, cx| {
        for page in gmu.mappings() {
            m.maps.map_gmu(page.va, page.pa, page.len);
        }
        m.power_up(cx, kernel.ttbr0);
    });
}

/// A new address space with the globals in it.
pub(crate) fn space(
    s: &World,
    globals: impl Iterator<Item = Global>,
    asid: u16,
    tag: u32,
) -> Table {
    let ttbr0 = (u64::from(asid) << 48) | (0x9000_0000 + u64::from(asid) * 0x1000);
    s.with_device(|m, _| {
        for g in globals {
            m.maps.map(ttbr0, g.va, g.pa, g.len, g.prot);
        }
    });
    Table { ttbr0, tag }
}
/// Memory with `bytes` in it, mapped at `va`.
pub(crate) fn map(s: &World, to: Table, va: u64, bytes: &[u8]) -> Dma {
    let len = bytes.len().max(1).next_multiple_of(PAGE);
    let mut mem = pages(s, len);
    mem.zero(0, len);
    mem.write_bytes(0, bytes);
    mem.sync_for_device(0, len);
    let pa = mem.bus_addr();
    s.with_device(|m, _| m.maps.map(to.ttbr0, va, pa, len as u64, Prot::RW));
    mem
}
/// Put a stream at `va` in `to`.
pub(crate) fn code(s: &World, to: Table, va: u64, commands: &adreno_gen8_model::Stream) -> Stream {
    let bytes = commands.bytes();
    map(s, to, va, &bytes);
    Stream {
        va,
        dwords: (bytes.len() / 4) as u32,
    }
}
/// The first `n` words the GPU left at `mem`.
pub(crate) fn words(mem: &Dma, n: usize) -> Vec<u32> {
    mem.sync_for_cpu(0, n * 4);
    (0..n).map(|i| mem.read_u32_le(i * 4)).collect()
}

pub(crate) const HANG: Fault = Fault {
    cause: Cause::Hang,
    scope: Scope::Device,
    code: 0,
};

/// A running GPU with everything around it.
pub(crate) struct Rig<'a> {
    pub(crate) s: &'a World,
    pub(crate) gpu: Controller<Regs>,
    pub(crate) gmu: Gmu,
    pub(crate) q: Ring,
    pub(crate) kernel: Table,
    pub(crate) bell: Doorbell<Regs>,
    pub(crate) irq: IrqHandle<Regs>,
    pub(crate) dog: Watchdog,
    pub(crate) done: Vec<Completion>,
    /// What the interrupt handler decided, except to collect.
    pub(crate) actions: Vec<Action>,
    pub(crate) faults: Vec<SmmuFault>,
    pub(crate) refuse: Option<&'static str>,
}

/// Powered, not started.
pub(crate) fn cold_with<'a>(s: &'a World, cfg: &Config) -> Rig<'a> {
    let q = queue(s);
    let gmu = gmu(s);
    let kernel = space(s, q.globals(), 1, 0);
    let gpu = Controller::new(windows(&s.mmio()), *cfg, LEVEL);
    power_up(s, &gmu, kernel);
    Rig {
        s,
        bell: gpu.doorbell(),
        irq: gpu.irq_handle(),
        dog: Watchdog::new(config().patience),
        gpu,
        gmu,
        q,
        kernel,
        done: Vec::new(),
        actions: Vec::new(),
        faults: Vec::new(),
        refuse: None,
    }
}
pub(crate) fn cold(s: &World) -> Rig<'_> {
    cold_with(s, &config())
}
pub(crate) fn bring_up(s: &World) -> Rig<'_> {
    let mut r = cold(s);
    r.start().unwrap();
    // The first fence raised it.
    r.interrupt();
    r
}

impl Rig<'_> {
    pub(crate) fn start(&mut self) -> Result<()> {
        let mut rest = Rest {
            s: self.s,
            refuse: self.refuse,
        };
        let (gmu, q) = (&mut self.gmu, &mut self.q);
        let f = self.gpu.start(self.s, gmu, q, self.kernel, &mut rest);
        self.s.run_within(PATIENCE, f).expect("start ends")
    }
    pub(crate) fn space(&self, asid: u16, tag: u32) -> Table {
        space(self.s, self.q.globals(), asid, tag)
    }
    pub(crate) fn map(&self, to: Table, va: u64) -> Dma {
        map(self.s, to, va, &[])
    }
    pub(crate) fn code(&self, to: Table, va: u64, c: &adreno_gen8_model::Stream) -> Stream {
        code(self.s, to, va, c)
    }
    /// Submit, and repeat the write pointer until it is through.
    pub(crate) fn submit(&mut self, to: Table, streams: &[Stream]) -> Point {
        let Submitted { point, .. } = self.q.submit(self.s, &self.bell, to, streams).unwrap();
        self.flush().unwrap();
        point
    }
    pub(crate) fn flush(&mut self) -> Result<()> {
        let f = self.q.flush(self.s, &self.bell);
        self.s.run_within(PATIENCE, f).expect("flush ends")
    }

    /// The interrupt handlers. The queue is looked at for no other reason,
    /// so a completion that the interrupt comes too early for stays unseen.
    pub(crate) fn interrupt(&mut self) {
        while let Some(f) = self.s.with_device(|m, _| m.take_fault()) {
            self.faults.push(f);
        }
        while self.s.with_device(|m, _| m.gmu_line()) {
            let irq = self.irq.take_gmu_irq().unwrap().expect("a cause");
            if let Some(f) = irq.fault() {
                self.actions.push(Action::Recover(f));
            }
        }
        while self.s.with_device(|m, _| m.core_line()) {
            let irq = match self.irq.take_irq().unwrap() {
                Taken::Irq(irq) => irq,
                Taken::Fenced => {
                    self.s.advance(us(1));
                    continue;
                }
                Taken::Nothing => break,
            };
            match irq.action() {
                Action::Collect => {}
                other => self.actions.push(other),
            }
            self.collect();
        }
    }
    pub(crate) fn collect(&mut self) {
        while let Some(c) = self.q.poll(self.s) {
            self.done.push(c);
        }
    }
    fn failed(&self) -> bool {
        let fatal = |a: &Action| matches!(a, Action::Recover(_));
        self.actions.iter().any(fatal)
    }

    /// Let time pass, serving interrupts and the watchdog, until nothing is
    /// running. `Err` names the submission that hangs, or 0 if the hardware
    /// says so first. A completion whose interrupt was lost stays in the
    /// queue, so that a test notices.
    pub(crate) fn settle(&mut self) -> core::result::Result<(), u64> {
        let mut idle = 0;
        for n in 0..20_000 {
            self.interrupt();
            if self.failed() {
                return Err(0);
            }
            let (now, gpu) = (self.s.now(), &self.gpu);
            let running = self.q.running(self.s);
            match self.dog.look(now, running, || gpu.progress()).unwrap() {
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

    /// Abort, power down, sort out, power up, replay.
    pub(crate) fn recover(
        &mut self,
        fault: Fault,
        ttbr0: Option<u64>,
        keep: impl FnMut(Point, Table) -> bool,
    ) -> Option<Capture> {
        let capture = self.gpu.abort(self.s, &mut self.q).unwrap();
        self.suspend();
        self.q.settle(self.s, fault, ttbr0).unwrap();
        self.again(keep);
        capture
    }
    /// From unpowered to running.
    pub(crate) fn again(&mut self, keep: impl FnMut(Point, Table) -> bool) {
        power_up(self.s, &self.gmu, self.kernel);
        self.start().unwrap();
        if !self.q.replay(self.s, &self.bell, keep).unwrap() {
            self.flush().unwrap();
        }
        self.actions.clear();
        self.interrupt();
        self.collect();
    }
    /// From aborted to unpowered.
    pub(crate) fn suspend(&mut self) {
        let s = self.s;
        s.with_device(|m, _| m.terminate());
        let f = self.gpu.suspend(s, StallsTerminated);
        let core = s.run_within(PATIENCE, f).expect("suspend ends").unwrap();
        if core.is_on() {
            s.with_device(Model::cut_core);
        }
        let f = self.gpu.sleep(s, core);
        s.run_within(PATIENCE, f).expect("sleep ends").unwrap();
        self.cut();
    }
    /// From running to unpowered, the orderly way.
    pub(crate) fn down(&mut self) -> Result<()> {
        let s = self.s;
        let f = self.gpu.stop(s, &mut self.q);
        s.run_within(PATIENCE, f).expect("stop ends")?;
        let f = self.gpu.slumber(s, &mut self.gmu);
        s.run_within(PATIENCE, f).expect("slumber ends")?;
        self.cut();
        Ok(())
    }
    pub(crate) fn cut(&mut self) {
        self.s.with_device(Model::power_down);
        self.gpu.power_lost(self.s, &mut self.q);
        assert_eq!(self.gpu.state(), State::Asleep);
    }

    /// Outcomes since the last call.
    pub(crate) fn outcomes(&mut self) -> Vec<(Point, Outcome)> {
        self.done.drain(..).map(|c| (c.point, c.outcome)).collect()
    }
    pub(crate) fn inject(&self, what: Injection) {
        self.s.with_device(|m, cx| m.inject(cx, what));
    }
    pub(crate) fn core_on(&self) -> bool {
        self.s.with_device(|m, _| m.core_on())
    }
    pub(crate) fn clean(&self) {
        clean(self.s);
    }
}

/// The driver and this embedder made no mistake the model can see.
pub(crate) fn clean(s: &World) {
    assert_eq!(s.with_device(|m, _| m.take_violations()), []);
}
/// Poll `f` up to `n` times, then drop it.
pub(crate) fn cut<T>(s: &World, f: impl Future<Output = T>, n: usize) -> Option<T> {
    let mut left = n;
    let mut f = Box::pin(f);
    let f = poll_fn(move |cx| match f.as_mut().poll(cx) {
        Poll::Ready(v) => Poll::Ready(Some(v)),
        Poll::Pending if left <= 1 => Poll::Ready(None),
        Poll::Pending => {
            left -= 1;
            Poll::Pending
        }
    });
    s.run_within(PATIENCE, f).expect("it ends")
}

pub(crate) const ROOM: u64 = 128 << 20;
pub(crate) type Work = Scheduler<Dma, 6, 24, 3>;

/// Finds and maps what the firmware wants.
pub(crate) struct Finder<'a> {
    pub(crate) s: &'a World,
    pub(crate) asked: Vec<Want>,
    pub(crate) refuse: Option<u32>,
}
impl Provider<Dma> for Finder<'_> {
    async fn provide(&mut self, want: &Want) -> core::result::Result<Option<Dma>, Refused> {
        self.s.sleep(us(2)).await;
        self.asked.push(*want);
        if self.refuse == Some(want.kind) {
            return Err(Refused);
        }
        let mem = (want.source == Source::New).then(|| {
            // Somebody else's data.
            let mut mem = self.s.alloc(want.bytes, PAGE as u64);
            mem.write_u32_le(0, 0x5ec2_e700);
            mem.sync_for_device(0, 4);
            mem
        });
        let pa = match want.source {
            Source::New => mem.as_ref().unwrap().bus_addr(),
            Source::Own(pa) | Source::Fences(pa) => pa,
            Source::Ipc => Model::ipc_registers(),
            Source::Protected => return Err(Refused),
        };
        self.s.with_device(|m, _| {
            if let Some(p) = want.gmu {
                m.maps.map_gmu(p.va, pa, want.bytes);
            }
            if let Some(p) = want.gpu {
                assert!(p.prot.contains(Prot::PRIV));
                m.maps.map_everywhere(p.va, pa, want.bytes as u64, p.prot);
            }
        });
        Ok(mem)
    }
}

/// A phone whose firmware knows hardware fences.
pub(crate) fn fenced() -> World {
    world_with(ModelConfig {
        protocol: 7,
        ..ModelConfig::canoe()
    })
}

pub(crate) fn work(s: &World, gmu: &Gmu) -> Work {
    let file = adreno_gen8_model::microcode();
    let code = Microcode::parse(&file).unwrap();
    let page = |len: usize| s.alloc(len.next_multiple_of(PAGE), PAGE as u64);
    let pages = SchedulerPages {
        memstore: page(MEMSTORE_BYTES),
        restore: page(PAGE),
        microcode: page(code.body().len()),
        parameters: page(PARAMETER_BYTES),
        contexts: [(); 6].map(|()| page(PAGE)),
        // What an old firmware is given anyway.
        fences: Some(FencePages {
            at: page(3 * PAGE).bus_addr(),
            bytes: 3 * PAGE,
            entries: 8192,
            contexts: page(6 * PAGE),
        }),
    };
    Work::new(config().chip, gmu, pages, &code, BASE, ROOM)
        .map_err(|e| e.0)
        .unwrap()
}

pub(crate) const LEVELS: usize = 3;
pub(crate) type Many = Rings<Dma, LEVELS, 6, 3>;
pub(crate) const HOW: Preemption = Preemption {
    timeout_ms: 1,
    ..Preemption::LINUX
};
/// Rings with small records, or making them would take most of the time.
pub(crate) fn rings(s: &World, how: Preemption) -> Many {
    let chip = config().chip;
    let file = adreno_gen8_model::microcode_with(16);
    let code = Microcode::parse(&file).unwrap();
    let record = Many::record_bytes(chip, &code);
    let page = |len: usize| s.alloc(len.next_multiple_of(PAGE), PAGE as u64);
    let pages = RingPages {
        rings: [(); LEVELS].map(|()| page(0x8000)),
        shared: [(); LEVELS].map(|()| page(PAGE)),
        records: [(); LEVELS].map(|()| page(record)),
        info: page(PAGE),
        restore: page(PAGE),
        microcode: page(code.body().len()),
    };
    Rings::new(chip, pages, &code, BASE, [10, 11, 12], how).unwrap()
}
