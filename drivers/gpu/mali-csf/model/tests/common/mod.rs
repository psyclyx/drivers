//! A driver small enough to break on purpose.
//!
//! Register offsets, values and layouts are typed in from the hardware
//! notes, so that they check the model's register map rather than share it.
#![allow(dead_code)]

use core::time::Duration;
use hw::{BusAddr, DmaBuffer, Mmio, time::us};
use mali_csf_model::{Injection, Model, ModelConfig, Violation, image};
use sim::{Sim, SimDma, SimMmio};
use std::collections::BTreeMap;

pub(crate) type Dma = SimDma<Model>;

pub(crate) const GPU_IRQ_RAWSTAT: usize = 0x20;
pub(crate) const GPU_IRQ_CLEAR: usize = 0x24;
pub(crate) const GPU_IRQ_MASK: usize = 0x28;
pub(crate) const GPU_CMD: usize = 0x30;
pub(crate) const GPU_FAULT_STATUS: usize = 0x3c;
pub(crate) const L2_CONFIG: usize = 0x48;
pub(crate) const L2_READY: usize = 0x160;
pub(crate) const L2_PWRON: usize = 0x1a0;
pub(crate) const L2_PWROFF: usize = 0x1e0;
pub(crate) const L2_PWRTRANS: usize = 0x220;
pub(crate) const SHADER_PWRTRANS: usize = 0x200;
pub(crate) const ASN_HASH: usize = 0x2c0;
pub(crate) const COHERENCY_ENABLE: usize = 0x304;
pub(crate) const MCU_CONTROL: usize = 0x700;
pub(crate) const MCU_STATUS: usize = 0x704;
pub(crate) const JOB_IRQ_RAWSTAT: usize = 0x1000;
pub(crate) const JOB_IRQ_CLEAR: usize = 0x1004;
pub(crate) const JOB_IRQ_MASK: usize = 0x1008;
pub(crate) const MMU_IRQ_RAWSTAT: usize = 0x2000;
pub(crate) const MMU_IRQ_CLEAR: usize = 0x2004;
pub(crate) const MMU_IRQ_MASK: usize = 0x2008;
pub(crate) const LATEST_FLUSH: usize = 0x1_0000;

pub(crate) const RESET_COMPLETED: u32 = 1 << 8;
pub(crate) const CLEAN_CACHES_COMPLETED: u32 = 1 << 17;
pub(crate) const GLOBAL_IF: u32 = 1 << 31;

pub(crate) const FLUSH_ALL: u32 = 0x3304;
pub(crate) const CLEAN_ALL: u32 = 0x1104;

pub(crate) const UPDATE: u32 = 1;
pub(crate) const LOCK: u32 = 2;
pub(crate) const UNLOCK: u32 = 3;
pub(crate) const FLUSH_PT: u32 = 4;
pub(crate) const FLUSH_MEM: u32 = 5;

/// Attribute indexes of kbase's `MEMATTR`.
pub(crate) const MEMATTR: u64 = 0x0008_4c8d_888d_8f88;
pub(crate) const WB: u64 = 0;
/// A cached leaf, inner shareable.
pub(crate) const CACHED: u64 = WB << 2 | 3 << 8;
pub(crate) const NC: u64 = 5;

/// Read-write, not executable, access flag set.
pub(crate) const RW: u64 = 1 << 6 | 1 << 10 | 1 << 54 | 3;

pub(crate) const GLB_IN: u32 = 0x0400_2000;
pub(crate) const GLB_OUT: u32 = 0x0400_6000;

pub(crate) const START: u32 = 1;
pub(crate) const SUSPEND: u32 = 2;
pub(crate) const RESUME: u32 = 3;
pub(crate) const TERMINATE: u32 = 0;

/// Where the pieces of group `g` lie, `g` counting groups, not slots.
pub(crate) const RING: u64 = 0x10_0000;
pub(crate) const RING_SIZE: u64 = 0x1000;
pub(crate) const STREAM: u64 = 0x20_0000;
pub(crate) const SYNC: u64 = 0x30_0000;
pub(crate) const DATA: u64 = 0x40_0000;
pub(crate) const HEAP: u64 = 0x50_0000;

pub(crate) fn space_regs(space: usize) -> usize {
    0x2400 + space * 0x40
}

/// Page tables written by the CPU.
pub(crate) struct Tables {
    pub(crate) pages: Vec<Dma>,
}

impl Tables {
    pub(crate) fn new(sim: &Sim<Model>) -> Self {
        Self {
            pages: vec![sim.alloc(4096, 4096)],
        }
    }
    pub(crate) fn root(&self) -> u64 {
        self.pages[0].bus_addr().0
    }

    /// Entry `va` uses in level `last`: page and offset. Makes tables.
    pub(crate) fn entry(&mut self, sim: &Sim<Model>, va: u64, last: u32) -> (usize, usize) {
        let mut table = 0;
        for level in 0..last {
            let at = (va >> (39 - 9 * level) & 0x1ff) as usize * 8;
            let entry = self.pages[table].read_u64_le(at);
            table = if entry == 0 {
                let page = sim.alloc(4096, 4096);
                self.pages[table].write_u64_le(at, page.bus_addr().0 | 3);
                self.pages[table].sync_for_device(at, 8);
                self.pages.push(page);
                self.pages.len() - 1
            } else {
                let pa = entry & !0xfff;
                let next = self.pages.iter().position(|p| p.bus_addr().0 == pa);
                next.expect("a table of ours")
            };
        }
        (table, (va >> (39 - 9 * last) & 0x1ff) as usize * 8)
    }

    pub(crate) fn set(&mut self, sim: &Sim<Model>, va: u64, pte: u64) {
        let (table, at) = self.entry(sim, va, 3);
        self.pages[table].write_u64_le(at, pte);
        self.pages[table].sync_for_device(at, 8);
    }

    pub(crate) fn map(&mut self, sim: &Sim<Model>, va: u64, dma: &Dma, pte: u64) {
        for page in (0..dma.len() as u64).step_by(4096) {
            self.set(sim, va + page, (dma.bus_addr().0 + page) | pte);
        }
    }
}

/// Memory of one group with one queue.
pub(crate) struct Group {
    pub(crate) space: usize,
    pub(crate) tables: Tables,
    pub(crate) ring: Dma,
    pub(crate) stream: Dma,
    pub(crate) sync: Dma,
    pub(crate) data: Dma,
    /// MCU addresses of the queue's two pages and of the suspend buffer.
    pub(crate) user: u32,
    pub(crate) suspend: u32,
    pub(crate) insert: u64,
}

pub(crate) struct World {
    pub(crate) sim: Sim<Model>,
    pub(crate) mmio: SimMmio<Model>,
    pub(crate) mcu: Tables,
    /// Everything mapped for the MCU, by address.
    pub(crate) shared: BTreeMap<u32, Dma>,
    next_shared: u32,
}

/// Up to and including L2.
pub(crate) fn powered(cfg: ModelConfig) -> World {
    let sim = mali_csf_model::sim(cfg);
    let world = World {
        mmio: sim.mmio(),
        mcu: Tables::new(&sim),
        shared: BTreeMap::new(),
        next_shared: 0x0480_0000,
        sim,
    };
    world.reset();
    world.l2_on();
    world
}

/// Firmware running and configured.
pub(crate) fn booted() -> World {
    booted_with(ModelConfig::default())
}

pub(crate) fn booted_with(cfg: ModelConfig) -> World {
    let mut world = powered(cfg);
    world.load_firmware();
    world.enable_space(0, world.mcu.root());
    assert!(world.boot(), "{:?}", world.violations());
    world.init_global();
    world
}

impl World {
    pub(crate) fn w(&self, at: usize, v: u32) {
        self.mmio.write32(at, v);
    }
    pub(crate) fn r(&self, at: usize) -> u32 {
        self.mmio.read32(at)
    }

    /// Wait for register bits. `false` after `limit`.
    pub(crate) fn poll(&self, at: usize, mask: u32, want: u32, limit: Duration) -> bool {
        let end = self.sim.now() + limit;
        while self.r(at) & mask != want {
            if self.sim.now() >= end {
                return false;
            }
            self.sim.advance(us(5));
        }
        true
    }
    pub(crate) fn wait(&self, at: usize, mask: u32, want: u32) {
        assert!(
            self.poll(at, mask, want, us(50_000)),
            "{at:#x} is {:#x}; {:?}",
            self.r(at),
            self.violations()
        );
    }

    pub(crate) fn violations(&self) -> Vec<Violation> {
        self.sim.with_device(|m, _| m.take_violations())
    }
    /// Exactly this went wrong.
    #[track_caller]
    pub(crate) fn expect(&self, wanted: &[Violation]) {
        assert_eq!(self.violations(), wanted);
    }
    #[track_caller]
    pub(crate) fn clean(&self) {
        self.expect(&[]);
    }
    pub(crate) fn inject(&self, i: Injection) {
        self.sim.with_device(|m, _| m.inject(i));
        self.sim.tick();
    }
    pub(crate) fn model<R>(&self, f: impl FnOnce(&mut Model) -> R) -> R {
        self.sim.with_device(|m, _| f(m))
    }

    // --- Power ---------------------------------------------------------

    pub(crate) fn reset(&self) {
        self.w(GPU_IRQ_CLEAR, !0);
        self.w(GPU_IRQ_MASK, RESET_COMPLETED);
        self.w(GPU_CMD, 0x101);
        self.wait(GPU_IRQ_RAWSTAT, RESET_COMPLETED, RESET_COMPLETED);
        self.w(GPU_IRQ_CLEAR, RESET_COMPLETED);
        self.w(COHERENCY_ENABLE, 31);
        self.w(JOB_IRQ_MASK, !0);
        self.w(MMU_IRQ_MASK, 0xffff);
    }

    pub(crate) fn l2_on(&self) {
        for (i, hash) in [0x36_db6d, 0x5b_6db6, 0].into_iter().enumerate() {
            self.w(ASN_HASH + 4 * i, hash);
        }
        self.w(L2_CONFIG, self.r(L2_CONFIG) | 1 << 24);
        self.w(L2_PWRON, 1);
        self.wait(L2_READY, 1, 1);
        self.wait(L2_PWRTRANS, 1, 0);
    }
    pub(crate) fn l2_off(&self) {
        self.w(L2_PWROFF, 1);
        self.wait(L2_READY, 1, 0);
        self.wait(L2_PWRTRANS, 1, 0);
    }

    pub(crate) fn flush(&self, command: u32) {
        self.w(GPU_CMD, command);
        self.wait(
            GPU_IRQ_RAWSTAT,
            CLEAN_CACHES_COMPLETED,
            CLEAN_CACHES_COMPLETED,
        );
        self.w(GPU_IRQ_CLEAR, CLEAN_CACHES_COMPLETED);
    }

    // --- MMU -----------------------------------------------------------

    pub(crate) fn command(&self, space: usize, command: u32) {
        self.w(space_regs(space) + 0x18, command);
        self.wait(space_regs(space) + 0x28, 1, 0);
    }
    pub(crate) fn w64(&self, at: usize, v: u64) {
        self.w(at, v as u32);
        self.w(at + 4, (v >> 32) as u32);
    }
    pub(crate) fn enable_space(&self, space: usize, root: u64) {
        let at = space_regs(space);
        self.w64(at, root);
        self.w64(at + 8, MEMATTR);
        self.w64(at + 0x30, 0x4200_01c6);
        self.command(space, UPDATE);
    }
    pub(crate) fn disable_space(&self, space: usize) {
        let at = space_regs(space);
        self.w64(at, 0);
        self.w64(at + 8, 0);
        self.w64(at + 0x30, 1);
        self.command(space, UPDATE);
        self.flush(FLUSH_ALL);
    }
    /// The notes' formula. `end` is exclusive.
    pub(crate) fn lockaddr(start: u64, end: u64) -> u64 {
        let log2 = (64 - (start ^ (end - 1)).leading_zeros()).max(15);
        start & !((1 << log2) - 1) | u64::from(log2 - 1)
    }
    pub(crate) fn lock(&self, space: usize, start: u64, end: u64) {
        self.w64(space_regs(space) + 0x10, Self::lockaddr(start, end));
        self.command(space, LOCK);
    }
    pub(crate) fn unlock(&self, space: usize) {
        self.flush(FLUSH_ALL);
        self.wait(SHADER_PWRTRANS, !0, 0);
        self.command(space, UNLOCK);
    }

    // --- Firmware ------------------------------------------------------

    /// Fill the MCU's sections, mapping them the first time.
    pub(crate) fn load_firmware(&mut self) {
        let file = self.model(|m| m.config().firmware.clone());
        for s in image::Image::parse(&file).unwrap().sections {
            if s.flags & 1 << 5 != 0 {
                continue;
            }
            let len = (s.end - s.start) as usize;
            let sim = &self.sim;
            let dma = self.shared.entry(s.start).or_insert_with(|| {
                let dma = sim.alloc(len, 4096);
                let index = if s.flags >> 3 & 3 == 1 { WB } else { NC };
                let mut pte = 3 | index << 2 | 1 << 10 | 1 << 6 | 1 << 7 | 1 << 54;
                if s.flags & 2 != 0 {
                    pte &= !(1 << 7);
                }
                if s.flags & 4 != 0 {
                    pte &= !(1 << 54);
                }
                self.mcu.map(sim, s.start.into(), &dma, pte);
                dma
            });
            dma.zero(0, len);
            dma.write_bytes(0, &s.data);
            dma.sync_for_device(0, len);
        }
    }

    /// Start the MCU. `false`: no answer.
    pub(crate) fn boot(&self) -> bool {
        self.w(MCU_CONTROL, 2);
        if !self.poll(JOB_IRQ_RAWSTAT, GLOBAL_IF, GLOBAL_IF, us(20_000)) {
            return false;
        }
        self.w(JOB_IRQ_CLEAR, GLOBAL_IF);
        self.get(0x0400_0000) != 0
    }

    fn at(&self, va: u32) -> (&u32, &Dma, usize) {
        let (base, dma) = self.shared.range(..=va).next_back().unwrap();
        (base, dma, (va - base) as usize)
    }
    /// Read a word of shared memory.
    pub(crate) fn get(&self, va: u32) -> u32 {
        let (_, dma, at) = self.at(va);
        dma.sync_for_cpu(at, 4);
        dma.read_u32_le(at)
    }
    pub(crate) fn get64(&self, va: u32) -> u64 {
        u64::from(self.get(va)) | u64::from(self.get(va + 4)) << 32
    }
    pub(crate) fn put_unclean(&mut self, va: u32, v: u32) {
        let (base, dma) = self.shared.range_mut(..=va).next_back().unwrap();
        dma.write_u32_le((va - base) as usize, v);
    }
    pub(crate) fn put(&mut self, va: u32, v: u32) {
        self.put_unclean(va, v);
        let (_, dma, at) = self.at(va);
        dma.sync_for_device(at, 4);
    }
    pub(crate) fn put64(&mut self, va: u32, v: u64) {
        self.put(va, v as u32);
        self.put(va + 4, (v >> 32) as u32);
    }
    pub(crate) fn ring(&self, doorbell: usize) {
        self.w(0x8_0000 + doorbell * 0x1_0000, 1);
    }

    /// Poll shared memory. `false` after `limit`.
    pub(crate) fn poll_word(&self, va: u32, mask: u32, want: u32, limit: Duration) -> bool {
        let end = self.sim.now() + limit;
        let step = us(10).max(limit / 2000);
        while self.get(va) & mask != want {
            if self.sim.now() >= end {
                return false;
            }
            self.sim.advance(step);
        }
        true
    }
    #[track_caller]
    pub(crate) fn wait_word(&self, va: u32, mask: u32, want: u32) {
        assert!(
            self.poll_word(va, mask, want, us(50_000)),
            "{va:#x} is {:#x}, wanted {want:#x}; {:?}",
            self.get(va),
            self.violations()
        );
    }

    /// Toggle request bits of a REQ/ACK pair.
    pub(crate) fn toggle(&mut self, req: u32, ack: u32, bits: u32) -> u32 {
        let new = self.get(req) & !bits | (self.get(ack) ^ bits) & bits;
        self.put(req, new);
        new & bits
    }

    pub(crate) fn init_global(&mut self) {
        self.put(GLB_IN + 4, 0x0400_0000 | 0x50e);
        self.put64(GLB_IN + 0x18, 0x0111_1111);
        self.put(GLB_IN + 0x14, 240); // 10 ms
        self.put(GLB_IN + 0x10, 0x0026_0000);
        let bits = self.toggle(GLB_IN, GLB_OUT, 1 << 1 | 1 << 2 | 1 << 3);
        self.put(GLB_IN + 0x80, 19); // 0.8 ms
        self.put(GLB_IN, self.get(GLB_IN) | 1 << 10);
        self.ring(0);
        self.wait_word(GLB_OUT, 0x40e, bits | 1 << 10);
        self.w(JOB_IRQ_CLEAR, GLOBAL_IF);
    }

    /// Memory for the MCU above the interface. Edits the live tables.
    pub(crate) fn share(&mut self, len: usize, index: u64) -> u32 {
        let va = self.next_shared;
        self.next_shared += len as u32;
        let dma = self.sim.alloc(len, 4096);
        let (start, end) = (u64::from(va), u64::from(va) + len as u64);
        self.lock(0, start, end);
        self.mcu.map(&self.sim, start, &dma, RW | index << 2);
        self.unlock(0);
        self.shared.insert(va, dma);
        va
    }

    // --- Groups --------------------------------------------------------

    pub(crate) fn csg_in(slot: u32) -> u32 {
        0x0400_3000 + slot * 0x80
    }
    pub(crate) fn csg_out(slot: u32) -> u32 {
        0x0400_7000 + slot * 0x40
    }
    pub(crate) fn cs_in(slot: u32) -> u32 {
        0x0400_8000 + slot * 8 * 0x80
    }
    pub(crate) fn cs_out(slot: u32) -> u32 {
        0x0400_c000 + slot * 8 * 0x100
    }

    pub(crate) fn group(&mut self, space: usize) -> Group {
        let sim = self.sim.clone();
        let mut tables = Tables::new(&sim);
        let [ring, stream, sync, data] = [0; 4].map(|_| sim.alloc(4096, 4096));
        tables.map(&sim, RING, &ring, RW | NC << 2);
        tables.map(&sim, STREAM, &stream, RW | CACHED);
        tables.map(&sim, SYNC, &sync, RW | NC << 2);
        tables.map(&sim, DATA, &data, RW | CACHED);
        self.enable_space(space, tables.root());
        Group {
            space,
            tables,
            ring,
            stream,
            sync,
            data,
            user: self.share(0x2000, NC),
            suspend: self.share(0x3000, WB),
            insert: 0,
        }
    }

    /// Program slot and queue registers and set `state`, without a
    /// doorbell.
    pub(crate) fn program(&mut self, slot: u32, group: &Group, state: u32, priority: u32) {
        let (csg, cs) = (Self::csg_in(slot), Self::cs_in(slot));
        let extract = self.get64(group.user + 0x1000);
        self.put64(group.user + 8, extract);
        self.put64(cs + 0x10, RING);
        self.put(cs + 0x18, RING_SIZE as u32);
        self.put64(cs + 0x30, group.user.into());
        self.put64(cs + 0x38, u64::from(group.user) + 0x1000);
        self.put(cs + 4, 1 | (slot + 1) << 8);
        self.put(cs + 0xc, !0);
        // Events acknowledged, START, idle when empty or waiting.
        let events = self.get(Self::cs_out(slot)) & 0xcc00_0000;
        self.put(cs, events | 1 | 1 << 8 | 1 << 10);
        self.put64(csg + 0x20, !0);
        self.put64(csg + 0x28, !0);
        self.put(csg + 0x30, 1);
        self.put(csg + 0x34, 7 | 7 << 8 | 1 << 16 | priority << 28);
        self.put64(csg + 0x40, group.suspend.into());
        self.put(csg + 0x50, group.space as u32);
        self.put(csg + 4, !0);
        self.toggle(csg + 8, Self::csg_out(slot) + 8, 1);
        self.state(slot, state);
    }

    pub(crate) fn state(&mut self, slot: u32, state: u32) {
        let req = Self::csg_in(slot);
        self.put(req, self.get(req) & !7 | state);
        self.toggle(GLB_IN + 8, GLB_OUT + 8, 1 << slot);
    }
    #[track_caller]
    pub(crate) fn wait_state(&self, slot: u32, state: u32) {
        self.wait_word(Self::csg_out(slot), 7, state);
    }

    #[track_caller]
    pub(crate) fn start(&mut self, slot: u32, group: &Group, state: u32) {
        self.program(slot, group, state, 15 - slot);
        self.ring(0);
        self.wait_state(slot, state);
    }
    #[track_caller]
    pub(crate) fn change(&mut self, slot: u32, state: u32) {
        self.state(slot, state);
        self.ring(0);
        self.wait_state(slot, state);
    }

    /// The three steps that announce a change of queue 0's requests.
    pub(crate) fn announce_queue(&mut self, slot: u32) {
        self.toggle(Self::csg_in(slot) + 8, Self::csg_out(slot) + 8, 1);
        self.toggle(GLB_IN + 8, GLB_OUT + 8, 1 << slot);
        self.ring(0);
    }

    /// Put instructions in the ring and move INSERT, without a doorbell.
    pub(crate) fn push(&mut self, group: &mut Group, program: &[u64]) {
        for i in program {
            let at = (group.insert % RING_SIZE) as usize;
            group.ring.write_u64_le(at, *i);
            group.ring.sync_for_device(at, 8);
            group.insert += 8;
        }
        self.put64(group.user, group.insert);
    }
    pub(crate) fn submit(&mut self, slot: u32, group: &mut Group, program: &[u64]) {
        self.push(group, program);
        self.ring(slot as usize + 1);
    }
    #[track_caller]
    pub(crate) fn drained(&self, group: &Group) {
        self.wait_word(group.user + 0x1000, !0, group.insert as u32);
    }
    /// The 64-bit sync object `n`.
    pub(crate) fn sync_value(group: &Group, n: usize) -> u64 {
        group.sync.sync_for_cpu(n * 16, 16);
        group.sync.read_u64_le(n * 16)
    }

    // --- Shutdown ------------------------------------------------------

    pub(crate) fn halt(&mut self) {
        self.put(GLB_IN, self.get(GLB_IN) | 1);
        self.ring(0);
        self.wait(MCU_STATUS, 3, 2);
    }
    /// Halt, L2 off, MCU off.
    pub(crate) fn suspend(&mut self) {
        self.halt();
        self.l2_off();
        self.w(MCU_CONTROL, 0);
        self.wait(MCU_STATUS, 3, 0);
    }
    pub(crate) fn resume(&mut self) -> bool {
        self.l2_on();
        self.enable_space(0, self.mcu.root());
        self.put(GLB_IN, self.get(GLB_IN) & !1);
        self.boot()
    }
}

/// The kernel's job of notes 5.9, for `sequence`.
pub(crate) fn job(stream: u64, size: u32, flush_id: u32, sync: u64) -> [u64; 16] {
    let (a, v) = (92_u64, 94_u64);
    let mut ring = [0; 16];
    ring[..11].copy_from_slice(&[
        2 << 56 | v << 48 | u64::from(flush_id),
        36 << 56 | v << 40 | 0x233,
        1 << 56 | a << 48 | stream,
        2 << 56 | v << 48 | u64::from(size),
        3 << 56 | 1 << 16,
        32 << 56 | a << 40 | v << 32,
        1 << 56 | a << 48 | sync,
        1 << 56 | v << 48 | 1,
        3 << 56 | 0xff << 16,
        51 << 56 | a << 40 | v << 32 | 1,
        47 << 56,
    ]);
    ring
}

pub(crate) fn pa(dma: &Dma, at: u64) -> u64 {
    dma.bus_addr().0 + at
}
pub(crate) fn bus(at: u64) -> BusAddr {
    BusAddr(at)
}
