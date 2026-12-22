//! A simulated Zuma Pro GPU, the driver, and an embedder small enough to
//! read: it takes interrupts, ticks when asked, answers the tiler and
//! collects what jobs report.
#![allow(dead_code, unreachable_pub)]

use core::task::Poll;
use core::time::Duration;
use hw::time::{Instant, ms, us};
use hw::{Bound, BusAddr, DmaBuffer};
use iommu::arm::tree::Extent;
use mali_csf::heap::{Heap, oom::Limits};
use mali_csf::jobs::{Jobs, Stream};
use mali_csf::mmu::{Attributes, MemoryType, Space};
use mali_csf::sched::{Class, Endpoints, Group, Groups, Handle, Queue, Report, Seen, SyncWait};
use mali_csf::wire::image::Image;
use mali_csf::wire::timer::Source;
use mali_csf::{Config, Controller, Error, Escalation, Rails, Timeouts};
use mali_csf::{GpuIrqHandle, JobIrqHandle, MmuIrqHandle};
use mali_csf_model::image::Builder;
#[allow(unused_imports)]
pub use mali_csf_model::{Injection, Line, Model, ModelConfig, Violation, asm};
use sim::{Sim, SimDma, SimMmio};

pub const N: usize = 8;
pub const Q: usize = 2;
pub const G: usize = 16;
pub type S = Sim<Model>;
pub type Dma = SimDma<Model>;
pub type Ctrl<M = SimMmio<Model>> = Controller<M, Dma, N, Q>;

pub const PAGE: usize = 4096;
/// The group's address space, as this embedder lays it out.
pub const RING: u64 = 0x10_0000;
pub const SYNC: u64 = 0x20_0000;
pub const CODE: u64 = 0x30_0000;
/// Cached by the GPU.
pub const DATA: u64 = 0x40_0000;
/// Not cached by the GPU.
pub const SHARED: u64 = 0x50_0000;
/// Nothing there.
pub const SPARE: u64 = 0x80_0000;
pub const CONTEXT: u64 = 0x60_0000;
pub const CHUNKS: u64 = 0x100_0000;
/// Memory all clients see: sync objects between them.
pub const COMMON: u64 = 0x70_0000;
pub const RING_BYTES: u32 = 4096;
pub const CHUNK: u32 = 128 << 10;

pub const RW: Attributes = Attributes {
    memory: MemoryType::Uncached,
    write: true,
    execute: false,
    pbha: 0,
};
pub const CACHED: Attributes = Attributes {
    memory: MemoryType::Cached,
    ..RW
};
pub const RO: Attributes = Attributes { write: false, ..RW };

/// The one set of short bounds. The model answers within microseconds.
pub fn fast() -> Timeouts {
    let b = |limit, step| Bound::new(limit, step);
    Timeouts {
        reset: b(ms(5), us(50)),
        l2: b(ms(1), us(10)),
        flush: b(ms(1), us(10)),
        as_command: b(ms(1), us(5)),
        cores: b(ms(1), us(10)),
        boot: b(ms(20), us(100)),
        global: b(ms(2), us(20)),
        halt: b(ms(2), us(20)),
        mcu_off: b(ms(1), us(10)),
        group: b(ms(5), us(20)),
    }
}

pub fn config() -> Config {
    Config {
        eviction: ms(5),
        timeouts: fast(),
        ..Config::zuma_pro(Source::Timestamp(24_576_000))
    }
}

/// A user of the GPU: one address space, one group.
pub struct Client {
    pub space: Space<Dma, 4>,
    pub group: Handle,
    pub jobs: [Jobs<Dma, 16>; Q],
    pub code: Dma,
    pub code_at: usize,
    pub data: Dma,
    pub shared: Dma,
    pub maps: Vec<(u64, u64, usize)>,
    pub heap: Option<Heap<Dma, 8>>,
    pub done: Vec<(usize, u64, bool)>,
    pub issued: [u64; Q],
    pub reports: Vec<Report>,
}

pub struct World {
    pub sim: S,
    pub c: Ctrl,
    pub g: Groups<Dma, Q, G>,
    pub image: Vec<u8>,
    pub job: JobIrqHandle<SimMmio<Model>>,
    pub mmu: MmuIrqHandle<SimMmio<Model>>,
    pub gpu: GpuIrqHandle<SimMmio<Model>>,
    pub clients: Vec<Option<Client>>,
    pub common: Dma,
    /// Where page tables are or were, 16 pages each.
    pub tables: Vec<u64>,
    /// Reports of clients that are out of the list for a moment.
    pub early: Vec<(Handle, Report)>,
    pub seen: Seen,
    pub ticks: usize,
    pub next: Instant,
    pub idle: bool,
    /// Serve interrupts? Off, only deadlines drive the driver.
    pub interrupts: bool,
    /// How long the embedder takes from an interrupt to its answer.
    pub lag: Duration,
    /// Have the model look for ways to every buffer that comes back, which
    /// takes long, or only to those the GPU caches.
    pub thorough: bool,
}

/// Firmware that says how far it has read only when asked, and then takes its
/// time.
pub fn model() -> ModelConfig {
    let mut model = ModelConfig::default();
    model.latency.extract = Some(us(60));
    model
}

pub fn world() -> World {
    world_with(model(), &config())
}

/// A GPU with this many group slots, and address spaces for users.
pub fn small(groups: u32, spaces: u32) -> ModelConfig {
    ModelConfig {
        firmware: Builder {
            groups,
            ..Builder::default()
        }
        .build(),
        as_present: (2 << spaces) - 1,
        ..model()
    }
}

pub fn world_with(model: ModelConfig, cfg: &Config) -> World {
    let image = model.firmware.clone();
    let sim = mali_csf_model::sim(model);
    let mut tables = Vec::new();
    let c = controller(&sim, sim.mmio(), &image, cfg, &mut tables);
    World {
        job: c.job_irq_handle(),
        mmu: c.mmu_irq_handle(),
        gpu: c.gpu_irq_handle(),
        g: Groups::new(),
        common: zeroed(&sim, PAGE),
        clients: Vec::new(),
        tables,
        early: Vec::new(),
        seen: Seen::default(),
        ticks: 0,
        next: Instant::ZERO,
        idle: false,
        interrupts: true,
        lag: Duration::ZERO,
        thorough: true,
        sim,
        c,
        image,
    }
}

pub fn controller<M: hw::Mmio + Clone>(
    sim: &S,
    regs: M,
    image: &[u8],
    cfg: &Config,
    tables: &mut Vec<u64>,
) -> Ctrl<M> {
    let need = Image::parse(image).unwrap().footprint() as usize;
    let own = sim.alloc(16 * PAGE, PAGE as u64);
    tables.push(own.bus_addr().0);
    Controller::new(regs, sim.alloc(need, PAGE as u64), own, cfg)
}

pub fn zeroed(sim: &S, len: usize) -> Dma {
    let mut d = sim.alloc(len, PAGE as u64);
    d.zero(0, len);
    d.sync_for_device(0, len);
    d
}

pub fn extent(d: &Dma) -> core::iter::Once<Extent> {
    core::iter::once(Extent {
        pa: d.bus_addr().0,
        len: d.len() as u64,
    })
}

/// What the GPU sees at an address, through a client's mappings.
fn peek(sim: &S, clients: &[Option<Client>], space: u64, w: &SyncWait) -> Option<u64> {
    let c = clients.iter().flatten().find(|c| c.space.id() == space)?;
    let (va, pa, _) = *c
        .maps
        .iter()
        .find(|(va, _, len)| w.va >= *va && w.va + 8 <= va + *len as u64)?;
    Some(sim.with_bus(|b| b.read_u64_le(BusAddr(pa + w.va - va))))
}

impl World {
    pub fn up(mut self) -> Self {
        self.bring_up();
        self
    }
    /// The whole ladder.
    pub fn bring_up(&mut self) {
        let image = Image::parse(&self.image).unwrap();
        let r = self.sim.run(self.c.start(&self.sim, &image));
        assert_eq!(r, Ok(Escalation::Done));
    }
    pub fn recover(&mut self) -> Result<Escalation, Error> {
        let image = Image::parse(&self.image).unwrap();
        self.next = Instant::ZERO;
        let r = self.sim.run(self.c.recover(&self.sim, &mut self.g, &image));
        self.collect();
        r
    }

    pub fn suspend(&mut self) -> Result<(), Error> {
        let r = self.sim.run(self.c.suspend(&self.sim, &mut self.g));
        self.collect();
        r
    }
    pub fn resume(&mut self, rails: Rails) -> Result<Escalation, Error> {
        self.seen.tick = true;
        self.sim.run(self.c.resume(&self.sim, rails))
    }
    /// The board's part: the rails go, or stay, or come back.
    pub fn rails(&self, on: bool, kept: bool) {
        self.sim.with_device(|m, cx| {
            if on {
                m.rails_on(cx, kept);
            } else {
                m.rails_off();
            }
        });
    }
    /// The answer to [`Escalation::CycleRails`].
    pub fn cycle_rails(&mut self) {
        self.rails(false, false);
        self.c.power_lost(&self.sim, &mut self.g);
        self.rails(true, false);
        self.collect();
    }

    /// Nothing the model minds has happened.
    pub fn clean(&self) {
        self.expect(&[]);
    }
    pub fn expect(&self, want: &[Violation]) {
        let got = self.sim.with_device(|m, _| m.take_violations());
        assert_eq!(got, want);
    }
    pub fn inject(&self, i: Injection) {
        self.sim.with_device(|m, _| m.inject(i));
    }
    pub fn heal(&self) {
        self.sim.with_device(|m, _| m.heal());
    }

    // ---- clients ---------------------------------------------------------------

    pub fn space(&mut self) -> Space<Dma, 4> {
        let tables = self.sim.alloc(16 * PAGE, PAGE as u64);
        self.tables.push(tables.bus_addr().0);
        self.c.new_space(tables).map_err(|(e, _)| e).unwrap()
    }
    pub fn map(&mut self, s: &mut Space<Dma, 4>, va: u64, d: &Dma, a: Attributes) {
        let r = self.c.map(&self.sim, s, va, extent(d), a);
        self.sim.run(r).unwrap();
    }

    /// A client in a new space, with a group of class `class` attached.
    pub fn client(&mut self, class: Class) -> usize {
        self.try_client(class).unwrap()
    }
    pub fn try_client(&mut self, class: Class) -> Result<usize, Error> {
        let layout = *self.c.interface().unwrap();
        let mut space = self.space();
        let (code, data, shared) = (
            zeroed(&self.sim, 4 * PAGE),
            zeroed(&self.sim, 4 * PAGE),
            zeroed(&self.sim, PAGE),
        );
        let common = BusAddr(self.common.bus_addr().0);
        let mut maps = Vec::new();
        let mut group = Group::new(
            self.sim.alloc(layout.suspend_size as usize, PAGE as u64),
            class,
            Endpoints::all(self.c.chip().unwrap()),
        );
        let jobs = core::array::from_fn(|q| {
            let ring = self.sim.alloc(RING_BYTES as usize, PAGE as u64);
            let va = RING + (q as u64) * 0x1_0000;
            self.map(&mut space, va, &ring, RO);
            let pages = self.sim.alloc(2 * PAGE, PAGE as u64);
            let queue = Queue::new(pages, va, RING_BYTES, q as u8)
                .map_err(|(e, _)| e)
                .unwrap();
            group.set_queue(q, queue).map_err(drop).unwrap();
            let sync = self.sim.alloc(PAGE, PAGE as u64);
            let at = SYNC + (q * PAGE) as u64;
            self.map(&mut space, at, &sync, RW);
            maps.push((at, sync.bus_addr().0, PAGE));
            let id = q as u32;
            Jobs::new(ring, RING_BYTES, sync, at, id, layout.features)
                .map_err(|(e, ..)| e)
                .unwrap()
        });
        for (va, d, a) in [
            (CODE, &code, RO),
            (DATA, &data, CACHED),
            (SHARED, &shared, RW),
        ] {
            self.map(&mut space, va, d, a);
            maps.push((va, d.bus_addr().0, d.len()));
        }
        let all = Extent {
            pa: common.0,
            len: PAGE as u64,
        };
        let once = core::iter::once(all);
        self.sim
            .run(self.c.map(&self.sim, &mut space, COMMON, once, RW))
            .unwrap();
        maps.push((COMMON, common.0, PAGE));
        let group = self.g.insert(group).map_err(|_| ()).unwrap();
        let r = self
            .sim
            .run(self.c.attach(&self.sim, &mut self.g, group, &mut space));
        r?;
        let client = Client {
            space,
            group,
            jobs,
            code,
            code_at: 0,
            data,
            shared,
            maps,
            heap: None,
            done: Vec::new(),
            issued: [0; Q],
            reports: Vec::new(),
        };
        let at = self.clients.iter().position(Option::is_none);
        let at = at.unwrap_or_else(|| {
            self.clients.push(None);
            self.clients.len() - 1
        });
        self.clients[at] = Some(client);
        Ok(at)
    }

    pub fn at(&mut self, i: usize) -> &mut Client {
        self.clients[i].as_mut().unwrap()
    }
    pub fn group(&self, i: usize) -> &Group<Dma, Q> {
        let c = self.clients[i].as_ref().unwrap();
        self.g.get(c.group).unwrap()
    }

    /// Write a stream into the client's code pages.
    pub fn stream(&mut self, i: usize, program: &[u64]) -> Stream {
        let c = self.at(i);
        let bytes = asm::bytes(program);
        if c.code_at + bytes.len() > c.code.len() {
            c.code_at = 0;
        }
        let at = c.code_at;
        c.code.write_bytes(at, &bytes);
        c.code.sync_for_device(at, bytes.len());
        c.code_at = (at + bytes.len()).next_multiple_of(64);
        Stream {
            va: CODE + at as u64,
            len: bytes.len() as u32,
        }
    }
    pub fn try_submit(&mut self, i: usize, q: usize, program: &[u64]) -> Result<u64, Error> {
        let stream = self.stream(i, program);
        let c = self.clients[i].as_mut().unwrap();
        let (point, tick) =
            self.c
                .submit(&self.sim, &mut self.g, c.group, q, &mut c.jobs[q], stream)?;
        c.issued[q] = point.seqno;
        self.seen.tick |= tick;
        Ok(point.seqno)
    }
    pub fn submit(&mut self, i: usize, q: usize, program: &[u64]) -> u64 {
        self.try_submit(i, q, program).unwrap()
    }

    /// Give a client a tiler heap of `total` chunks, `ready` of them linked,
    /// and set its context up as a user driver would.
    pub fn heap(&mut self, i: usize, total: usize, ready: u32, limits: Limits) {
        let mut c = self.clients[i].take().unwrap();
        let context = zeroed(&self.sim, PAGE);
        self.map(&mut c.space, CONTEXT, &context, RW);
        context.sync_for_device(0, 8);
        let mut heap = Heap::new(context, CONTEXT, CHUNK, limits)
            .map_err(|(e, _)| e)
            .unwrap();
        for n in 0..total as u64 {
            let va = CHUNKS + n * 0x10_0000;
            let d = self.sim.alloc(CHUNK as usize, PAGE as u64);
            self.map(&mut c.space, va, &d, CACHED);
            heap.give(d, va).map_err(drop).unwrap();
        }
        let first = heap.start(ready).unwrap();
        c.heap = Some(heap);
        self.clients[i] = Some(c);
        let first = mali_csf::heap::oom::chunk_pointer(first, CHUNK);
        self.submit(
            i,
            0,
            &[
                asm::mov48(0, CONTEXT),
                asm::mov32(2, first as u32),
                asm::mov32(3, (first >> 32) as u32),
                asm::store(2, 0, 3, 0),
                asm::wait(asm::ALL_SCOREBOARDS),
            ],
        );
    }

    // ---- the embedder ------------------------------------------------------------

    fn heard(&mut self, s: Seen) {
        self.seen.tick |= s.tick;
        self.seen.sync |= s.sync;
        self.seen.memory |= s.memory;
        self.idle |= s.idle;
    }

    /// The three top halves, each followed by its bottom half.
    pub fn take_interrupts(&mut self) -> Result<(), Error> {
        for v in self.sim.asserted_vectors() {
            let s = match v {
                0 => match self.job.take_irq() {
                    Some(irq) => self.c.on_job_irq(&self.sim, &mut self.g, irq)?,
                    None => continue,
                },
                1 => match self.mmu.take_irq() {
                    Some(irq) => self.c.on_mmu_irq(&self.sim, &mut self.g, &irq)?,
                    None => continue,
                },
                _ => match self.gpu.take_irq() {
                    Some(irq) => self.c.on_gpu_irq(&self.sim, &mut self.g, &irq)?,
                    None => continue,
                },
            };
            self.heard(s);
        }
        while let Some((id, fault)) = self.c.space_fault() {
            for c in self.clients.iter_mut().flatten() {
                if c.space.id() == id {
                    c.space.fail(fault);
                }
            }
        }
        Ok(())
    }

    pub fn tick(&mut self) -> Result<(), Error> {
        let (sim, clients) = (&self.sim, &self.clients);
        let t = sim.run(
            self.c
                .tick(sim, &mut self.g, |s, w| peek(sim, clients, s, w)),
        )?;
        (self.next, self.idle) = (t.next, t.idle);
        self.ticks += 1;
        self.seen.tick = false;
        self.heard(t.seen);
        Ok(())
    }
    pub fn wake(&mut self) -> bool {
        let (sim, clients) = (&self.sim, &self.clients);
        self.c.wake(&mut self.g, |s, w| peek(sim, clients, s, w))
    }

    /// Hand out reports, then finished jobs, but only if there is a reason
    /// to look for some: the driver has to say when.
    pub fn collect(&mut self) {
        let news = self.c.news();
        self.heard(news);
        let mut look = self.seen.sync;
        let mut all = core::mem::take(&mut self.early);
        while let Some(r) = self.g.report() {
            all.push(r);
        }
        for (h, report) in all {
            look |= matches!(report, Report::Ended(_));
            match self.clients.iter_mut().flatten().find(|c| c.group == h) {
                Some(c) => c.reports.push(report),
                None if self.g.get(h).is_some() => self.early.push((h, report)),
                None => {}
            }
        }
        if !look {
            return;
        }
        for c in self.clients.iter_mut().flatten() {
            for (q, jobs) in c.jobs.iter_mut().enumerate() {
                let r = self.c.poll_jobs(&self.sim, &self.g, c.group, q, jobs);
                self.seen.tick |= r.unwrap().tick;
                while let Some(d) = jobs.next_done() {
                    c.done.push((q, d.point.seqno, d.failed));
                }
            }
        }
    }

    /// Answer every queue that ran out of heap.
    pub fn feed(&mut self) -> Result<(), Error> {
        while let Some(what) = self.c.out_of_memory(&self.g) {
            let heap = self.clients.iter_mut().flatten().find_map(|c| {
                (c.space.id() == what.space)
                    .then_some(c.heap.as_mut())
                    .flatten()
                    .filter(|h| h.context() == what.context)
            });
            let answer = match heap {
                Some(h) => h.answer(what.passes),
                None => Ok(None),
            };
            let Ok(answer) = answer else {
                let fault = gpu::Fault {
                    cause: gpu::Cause::Command,
                    scope: gpu::Scope::Group,
                    code: 0,
                };
                self.c.condemn(&mut self.g, what.group, fault)?;
                self.seen.tick = true;
                continue;
            };
            let taken = self.c.answer(&self.sim, &mut self.g, &what, answer)?;
            assert!(taken, "nothing came between");
        }
        self.seen.memory = false;
        Ok(())
    }

    /// One turn of the embedder's loop.
    pub fn step(&mut self) -> Result<(), Error> {
        if self.interrupts {
            self.take_interrupts()?;
        }
        if self.seen.memory || !self.interrupts {
            self.sim.advance(self.lag);
            self.feed()?;
        }
        if self.seen.sync {
            self.collect();
            self.seen.sync = false;
            self.seen.tick |= self.wake();
        }
        if self.seen.tick || self.sim.now() >= self.next {
            self.tick()?;
        }
        self.collect();
        Ok(())
    }

    /// Run the loop until `done`, or fail after `limit`.
    pub fn until(&mut self, limit: Duration, done: impl Fn(&Self) -> bool) -> Result<bool, Error> {
        let end = self.sim.now().saturating_add(limit);
        loop {
            self.step()?;
            if done(self) {
                return Ok(true);
            }
            if self.sim.now() >= end {
                return Ok(false);
            }
            self.sim.advance(us(50));
        }
    }
    /// Until every client's every job is over.
    pub fn drain(&mut self) {
        let finished = self.until(ms(2000), Self::drained).unwrap();
        assert!(finished, "stuck: {}", self.stuck());
    }
    /// Until this client's jobs are over.
    pub fn drain_one(&mut self, i: usize) {
        let of = |w: &Self| {
            let c = w.clients[i].as_ref().unwrap();
            c.jobs
                .iter()
                .all(|j| j.timeline().done() == j.timeline().issued())
        };
        assert!(self.until(ms(2000), of).unwrap(), "stuck: {}", self.stuck());
    }
    pub fn drained(&self) -> bool {
        self.clients.iter().flatten().all(|c| {
            c.jobs
                .iter()
                .all(|j| j.timeline().done() == j.timeline().issued())
        })
    }
    pub fn stuck(&self) -> String {
        let of = |c: &Client| {
            let g = self.g.get(c.group).unwrap();
            let j: Vec<_> = c
                .jobs
                .iter()
                .map(|j| (j.timeline().done(), j.timeline().issued()))
                .collect();
            format!("{:?} {:?} {j:?} {:?}\n", g.phase(), g.fault(), g.wait(0))
        };
        self.clients.iter().flatten().map(of).collect()
    }
    /// Has job `n` of queue `q` ended, and well?
    pub fn result(&self, i: usize, q: usize, n: u64) -> Option<bool> {
        let c = self.clients[i].as_ref().unwrap();
        c.done.iter().find(|d| (d.0, d.1) == (q, n)).map(|d| !d.2)
    }

    /// Queue a shader that writes `value` to `address` after `micros`, or
    /// fails.
    pub fn shade(&mut self, i: usize, q: usize, job: asm::Job) -> u64 {
        let at = 0x400 + 32 * (self.at(i).issued[q] as usize % 16 + 16 * q);
        let d = &mut self.at(i).shared;
        d.write_bytes(at, &job.bytes());
        d.sync_for_device(at, 32);
        self.submit(i, q, &compute(SHARED + at as u64))
    }

    // ---- memory ----------------------------------------------------------------------

    /// What the CPU finds in the client's uncached page.
    pub fn shared(&mut self, i: usize, at: usize) -> u32 {
        let d = &self.at(i).shared;
        d.sync_for_cpu(at, 4);
        d.read_u32_le(at)
    }
    /// The CPU signals a sync object there.
    pub fn signal(&mut self, i: usize, at: usize, value: u64) {
        let d = &mut self.at(i).shared;
        d.write_u64_le(at, value);
        d.sync_for_device(at, 8);
        let (sim, clients) = (&self.sim, &self.clients);
        self.seen.tick |= self
            .c
            .signalled(sim, &mut self.g, |s, w| peek(sim, clients, s, w));
    }
    /// The same for memory the GPU caches.
    pub fn data(&mut self, i: usize, at: usize) -> u32 {
        let d = &self.at(i).data;
        d.sync_for_cpu(at, 4);
        d.read_u32_le(at)
    }

    /// Detach a client and take everything back.
    pub fn retire(&mut self, i: usize) -> Client {
        let mut c = self.clients[i].take().unwrap();
        self.sim
            .run(self.c.detach(&self.sim, &mut self.g, c.group))
            .unwrap();
        let (state, queues) = self.g.remove(c.group).unwrap().into_buffers();
        self.sim
            .run(self.c.release_space(&self.sim, &self.g, &mut c.space))
            .unwrap();
        self.freed(&c.data);
        if self.thorough {
            self.freed(&state);
            self.freed(&c.shared);
            for q in queues.into_iter().flatten() {
                self.freed(&q.into_buffer());
            }
        }
        c
    }
    /// The GPU must have nothing left to do with this memory.
    pub fn freed(&self, d: &Dma) {
        let (at, len) = (d.bus_addr(), d.len());
        self.sim.with_device(|m, cx| m.release(cx, at, len));
    }
}

/// Run `f` and drop it at its `k`th suspension point. `None` if it got that
/// far.
pub fn cut<F: Future>(sim: &S, f: F, k: usize) -> Option<F::Output> {
    let mut f = core::pin::pin!(f);
    let mut n = 0;
    sim.run(core::future::poll_fn(|cx| match f.as_mut().poll(cx) {
        Poll::Ready(r) => Poll::Ready(Some(r)),
        Poll::Pending => {
            n += 1;
            if n == k {
                Poll::Ready(None)
            } else {
                Poll::Pending
            }
        }
    }))
}

// ---- streams --------------------------------------------------------------------------

/// Store a word through the uncached mapping, from the command stream.
pub fn store(va: u64, value: u32) -> Vec<u64> {
    vec![
        asm::mov48(0, va),
        asm::mov32(2, value),
        asm::store(2, 0, 1, 0),
        asm::wait(asm::ALL_SCOREBOARDS),
    ]
}
/// Wait until the 64-bit object at `va` exceeds `value`.
pub fn wait_above(va: u64, value: u64) -> Vec<u64> {
    vec![
        asm::mov48(4, va),
        asm::mov48(6, value),
        asm::sync_wait(true, 4, 6, asm::Condition::Gt, false),
    ]
}
/// Add to the 64-bit object at `va`.
pub fn signal(va: u64, add: u64) -> Vec<u64> {
    vec![
        asm::mov48(4, va),
        asm::mov48(6, add),
        asm::sync_add(true, 4, 6, false),
    ]
}
/// Tile into `chunks` heap chunks, then render.
pub fn render(chunks: u32) -> Vec<u64> {
    vec![
        asm::mov48(0, CONTEXT),
        asm::heap_set(0),
        asm::mov32(2, chunks),
        asm::run_idvs(2, 2),
        asm::wait(1 << 2),
        asm::run_fragment(3),
        asm::wait(1 << 3),
    ]
}
/// A shader that writes `value` through the caches. `job` is where in the
/// client's shared page its description goes.
pub fn compute(job: u64) -> Vec<u64> {
    vec![
        asm::mov48(0, job),
        asm::run_compute(0, 2),
        asm::wait(asm::ALL_SCOREBOARDS),
    ]
}
/// Copy a word from `from` to `to`.
pub fn copy(from: u64, to: u64) -> Vec<u64> {
    vec![
        asm::mov48(0, from),
        asm::load(2, 0, 1, 0),
        asm::wait(asm::ALL_SCOREBOARDS),
        asm::mov48(0, to),
        asm::store(2, 0, 1, 0),
        asm::wait(asm::ALL_SCOREBOARDS),
    ]
}
/// Never ends, but stays busy.
pub fn spin() -> Vec<u64> {
    vec![asm::branch(-1)]
}
pub fn limits() -> Limits {
    Limits {
        chunks: 8,
        in_flight: 2,
    }
}
