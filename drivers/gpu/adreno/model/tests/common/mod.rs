//! A bring-up typed from the notes, register number by register number. It
//! uses neither the driver nor the driver's register map, so a wrong offset
//! in the map cannot cancel out. Every step a hazard needs to break is a
//! field of [`Plan`].
#![allow(dead_code, unreachable_pub, clippy::struct_excessive_bools)]

use adreno_model::{Injection, Model, ModelConfig, Stream, Violation, pm4::op, world};
use core::time::Duration;
use hw::{BusAddr, Mmio, Reg};
use sim::{Ctx, Sim, SimMmio};

pub const US: Duration = Duration::from_micros(1);

// ---- page attributes (Arm ARM D8.3) ---------------------------------------
pub const USER: u64 = 1 << 6;
pub const RO: u64 = 1 << 7;
pub const NG: u64 = 1 << 11;
pub const XN: u64 = 1 << 54;
const PAGE: u64 = 1 << 10 | 3;

// ---- device virtual addresses ----------------------------------------------
pub const RING: u64 = 0x1_0000_0000;
pub const SHADOW: u64 = 0x1_0010_0000;
pub const FENCE: u64 = 0x1_0020_0000;
pub const SQE: u64 = 0x1_0030_0000;
/// Two pages of user data and one of user commands, in each user table.
pub const DATA: u64 = 0x20_0000;
pub const IB: u64 = 0x40_0000;
/// Mapped nowhere.
pub const HOLE: u64 = 0x7000_0000;

// ---- register numbers (notes, 1.3) -----------------------------------------
pub const GBIF_HALT: u32 = 0x3c45;
pub const GBIF_HALT_ACK: u32 = 0x3c46;
pub const GPR0: u32 = 0x018;
pub const GX_RESET_STATUS: u32 = 0x215;
pub const HANG_CNTL: u32 = 0x01f;
pub const INT_CLEAR: u32 = 0x037;
pub const INT_MASK: u32 = 0x038;
pub const INT_STATUS: u32 = 0x201;
pub const STATUS: u32 = 0x210;
pub const STATUS3: u32 = 0x213;
pub const SW_RESET: u32 = 0x043;
pub const RB_RPTR: u32 = 0x806;
pub const RB_WPTR: u32 = 0x807;
pub const SQE_CNTL: u32 = 0x808;
pub const CP_INT: u32 = 0x823;
pub const PROTECT_STATUS: u32 = 0x824;
pub const POWER_CONTROL: u32 = 0x1a881;
pub const PWR_CLK_STATUS: u32 = 0x1f8d0;
pub const SP_CLOCK: u32 = 0x1a880;

pub const HANG: u32 = 1 << 23;
pub const CP_ERROR: u32 = 1 << 9;
pub const FLUSH_TS: u32 = 1 << 20;

const ADDR_MODE: [u32; 12] = [
    0x842, 0xc01, 0x8601, 0x8e05, 0x9e01, 0xbe05, 0xa601, 0x9601, 0xe00, 0xae01, 0xb601, 0xf810,
];
/// Notes, 1.4.
pub const PROTECT: [u32; 32] = [
    0x13fc_0000,
    0x0014_0501,
    0x0bd0_050b,
    0x8000_050e,
    0x8000_0510,
    0x8000_0534,
    0x8208_0800,
    0x8020_08a0,
    0x8090_08ab,
    0x02f0_08d0,
    0x8134_0900,
    0x89c8_098d,
    0x8004_0e00,
    0x8030_0e03,
    0x830c_3c00,
    0x7ffc_3cc4,
    0x873c_8630,
    0x8000_8e00,
    0x8000_8e08,
    0x807c_8e50,
    0x876c_9624,
    0x8004_9e70,
    0x861c_9e78,
    0x873c_a630,
    0x8000_ae02,
    0x8cbc_ae50,
    0x8000_b604,
    0x8004_be02,
    0xdf7c_be20,
    0xaffc_f000,
    0x7ffc_fc00,
    0x8001_1c00,
];

/// How to bring the chip up. The default is right.
pub struct Plan {
    pub cfg: ModelConfig,
    pub injection: Option<Injection>,
    pub aperture: bool,
    pub sptprac: bool,
    /// Leave `GPR0_CNTL` as this before the start.
    pub halted: u32,
    pub address_modes: usize,
    pub gate_sp_clock: bool,
    pub protect: bool,
    pub rb_cntl: u32,
    pub ring: u64,
    pub shadow: u64,
    pub fence: u64,
    pub sqe: u64,
    /// Leading dwords of the microcode file to leave out.
    pub skip: usize,
    pub me_init: Vec<u32>,
    pub zap: bool,
    pub leave_secure: bool,
    pub hang_cycles: u32,
}

impl Default for Plan {
    fn default() -> Self {
        Self {
            cfg: ModelConfig::holi(),
            injection: None,
            aperture: true,
            sptprac: true,
            halted: 0,
            address_modes: 12,
            gate_sp_clock: true,
            protect: true,
            rb_cntl: 0x0800_020c,
            ring: USER | RO | XN | NG,
            shadow: XN | NG,
            fence: USER | XN | NG,
            sqe: USER | RO | NG,
            skip: 1,
            me_init: vec![0x2f, 3, 0x2000_0000, 0, 0, 0, 0, 0],
            zap: true,
            leave_secure: true,
            hang_cycles: 0x3f_ffff,
        }
    }
}

/// A user address space.
#[derive(Clone, Copy)]
pub struct Space {
    pub ttbr0: u64,
    pub data: BusAddr,
    pub commands: BusAddr,
}

pub struct Gpu {
    pub sim: Sim<Model>,
    mmio: SimMmio<Model>,
    /// The kernel's own table.
    pub table: u64,
    pub ring: BusAddr,
    pub shadow: BusAddr,
    pub fence: BusAddr,
    pub sqe: BusAddr,
    globals: Vec<(u64, BusAddr, u64, u64)>,
    pub wptr: u32,
}

fn descriptor(cx: &mut Ctx, table: u64, index: u64) -> u64 {
    let at = BusAddr(table + index * 8);
    let old = cx.read_u64_le(at);
    if old != 0 {
        return old & 0xffff_ffff_f000;
    }
    let next = cx.alloc(4096, 4096).0;
    cx.write_u64_le(at, next | 3);
    next
}
/// Write one leaf entry (0 unmaps).
pub fn set_leaf(cx: &mut Ctx, ttbr0: u64, iova: u64, entry: u64) {
    let root = ttbr0 & 0xffff_ffff_f000;
    let middle = descriptor(cx, root, iova >> 30 & 511);
    let last = descriptor(cx, middle, iova >> 21 & 511);
    cx.write_u64_le(BusAddr(last + (iova >> 12 & 511) * 8), entry);
}
pub fn map(cx: &mut Ctx, ttbr0: u64, iova: u64, pa: BusAddr, bytes: u64, attrs: u64) {
    for at in (0..bytes).step_by(4096) {
        set_leaf(cx, ttbr0, iova + at, (pa.0 + at) | attrs | PAGE);
    }
}

impl Gpu {
    /// Memory and power, but no register written yet.
    pub fn new(plan: &Plan) -> Self {
        let sim = world(plan.cfg.clone());
        let mmio = sim.mmio();
        let file = &plan.cfg.microcode[plan.skip..];
        let bytes: Vec<u8> = file.iter().flat_map(|w| w.to_le_bytes()).collect();
        let sqe_len = bytes.len().next_multiple_of(4096) as u64;
        let mut gpu = sim.with_device(|m, cx| {
            let table = cx.alloc(4096, 4096).0;
            let mut page = |len: u64| cx.alloc(len as usize, 4096);
            let (ring, shadow, fence, sqe) = (page(32768), page(4096), page(4096), page(sqe_len));
            cx.write(sqe, &bytes);
            let globals = vec![
                (RING, ring, 32768, plan.ring),
                (SHADOW, shadow, 4096, plan.shadow),
                (FENCE, fence, 4096, plan.fence),
                (SQE, sqe, sqe_len, plan.sqe),
            ];
            for &(iova, pa, len, attrs) in &globals {
                map(cx, table, iova, pa, len, attrs);
            }
            m.power_up(cx);
            m.mmu.start(table);
            m.set_aperture(plan.aperture);
            if let Some(injection) = plan.injection {
                m.inject(injection);
            }
            (table, ring, shadow, fence, sqe, globals)
        });
        let globals = core::mem::take(&mut gpu.5);
        let (table, ring, shadow, fence, sqe, _) = gpu;
        Self {
            sim,
            mmio,
            table,
            ring,
            shadow,
            fence,
            sqe,
            globals,
            wptr: 0,
        }
    }
    /// A table with the globals, plus a process's data and commands.
    pub fn space(&self, asid: u64) -> Space {
        self.sim.with_device(|_, cx| {
            let root = cx.alloc(4096, 4096).0;
            for &(iova, pa, len, attrs) in &self.globals {
                map(cx, root, iova, pa, len, attrs);
            }
            let (data, commands) = (cx.alloc(8192, 4096), cx.alloc(4096, 4096));
            map(cx, root, DATA, data, 8192, USER | XN | NG);
            map(cx, root, IB, commands, 4096, USER | RO | XN | NG);
            Space {
                ttbr0: root | asid << 48,
                data,
                commands,
            }
        })
    }

    pub fn wr(&self, n: u32, v: u32) {
        self.mmio.write(Reg::<u32>::new(n as usize * 4), v);
    }
    pub fn rd(&self, n: u32) -> u32 {
        self.mmio.read(Reg::<u32>::new(n as usize * 4))
    }
    pub fn mem(&self, at: BusAddr) -> u32 {
        self.sim.with_bus(|bus| bus.read_u32_le(at))
    }
    pub fn with<R>(&self, f: impl FnOnce(&mut Model, &mut Ctx) -> R) -> R {
        self.sim.with_device(f)
    }
    pub fn run(&self, time: Duration) {
        self.sim.advance(time);
    }
    /// Poll for up to 1 ms.
    pub fn poll(&self, n: u32, mask: u32, want: u32) -> bool {
        (0..100).any(|_| {
            let met = self.rd(n) & mask == want;
            if !met {
                self.run(10 * US);
            }
            met
        })
    }
    pub fn violations(&self) -> Vec<Violation> {
        self.with(|m, _| m.take_violations())
    }

    /// Steps 1 to 20 of the notes' table 3.1, without starting anything.
    pub fn program(&self, plan: &Plan) {
        self.wr(GBIF_HALT, 0);
        self.wr(GPR0, plan.halted);
        self.rd(GPR0);
        if plan.sptprac {
            self.sptprac_on();
        }
        for n in [0xf803, 0xf800, 0xf801, 0xf802] {
            self.wr(n, 0);
        }
        for n in &ADDR_MODE[..plan.address_modes] {
            if plan.sptprac || !(0xa800..0xb800).contains(n) {
                self.wr(*n, 1);
            }
        }
        if plan.gate_sp_clock {
            self.wr(SP_CLOCK, 0);
        }
        self.wr(0x0b0, 0x0222_2222);
        self.wr(SP_CLOCK, 1);
        self.wr(0x0ae, 0x8aa8_aa82);
        self.wr(0x50b, 0xffff_ffff);
        // Write range, write-through and trap base, GMEM.
        for (n, v) in [
            (0xe05, 0xffff_ffc0),
            (0xe06, 0x1_ffff),
            (0xe07, 0xffff_f000),
            (0xe08, 0x1_ffff),
            (0xe09, 0xffff_f000),
            (0xe0a, 0x1_ffff),
            (0xe0b, 0x10_0000),
            (0xe0d, 0x17_ffff),
            (0x500, 1),
            (HANG_CNTL, 1 << 30 | plan.hang_cycles),
            (0x23b0e, 0xff00_0000),
            (0x1f841, 0x20),
            (0x1f840, 1),
        ] {
            self.wr(n, v);
        }
        if plan.protect {
            self.wr(0x84f, 0xb);
            for (n, v) in (0x850..).zip(PROTECT) {
                self.wr(n, v);
            }
        }
        self.wr(INT_CLEAR, !0);
        self.wr(INT_MASK, 0x03d0_e242);
        for (n, v) in [
            (0x830, SQE as u32),
            (0x831, (SQE >> 32) as u32),
            (0x800, RING as u32),
            (0x801, (RING >> 32) as u32),
            (0x802, plan.rb_cntl),
            (0x804, SHADOW as u32),
            (0x805, (SHADOW >> 32) as u32),
            (RB_WPTR, 0),
        ] {
            self.wr(n, v);
        }
    }
    pub fn sptprac_on(&self) {
        self.wr(POWER_CONTROL, 0x77_8000);
        self.poll(PWR_CLK_STATUS, 0x38, 0x28);
    }

    /// The whole bring-up. Violations are left for the caller.
    pub fn up(plan: &Plan) -> Self {
        let mut gpu = Self::new(plan);
        gpu.start(plan);
        gpu
    }
    pub fn start(&mut self, plan: &Plan) {
        self.wptr = 0;
        self.program(plan);
        self.wr(SQE_CNTL, 1);
        self.commit(&Stream::new().op(op::ME_INIT, &plan.me_init));
        self.idle();
        if plan.zap {
            self.with(Model::load_zap);
        }
        if plan.leave_secure {
            self.commit(&Stream::new().op(op::SET_SECURE_MODE, &[0]));
            self.idle();
        }
    }
    /// Up, and known to be without violations.
    pub fn clean() -> Self {
        Self::clean_with(&Plan::default())
    }
    pub fn clean_with(plan: &Plan) -> Self {
        let gpu = Self::up(plan);
        assert_eq!(gpu.violations(), []);
        gpu
    }
    pub fn idle(&self) -> bool {
        self.poll(STATUS, !1, 0)
    }

    /// Put commands in the ring and tell the CP.
    pub fn commit(&mut self, commands: &Stream) {
        self.sim.with_bus(|bus| {
            for (i, word) in (self.wptr..).zip(commands.words()) {
                bus.write_u32_le(self.ring.offset(u64::from(i % 8192) * 4), *word);
            }
        });
        self.wptr = (self.wptr + commands.words().len() as u32) % 8192;
        self.wr(RB_WPTR, self.wptr);
    }
    /// Put a stream in a process's command page.
    pub fn load(&self, space: Space, commands: &Stream) -> u32 {
        let bytes = commands.bytes();
        self.sim.with_bus(|bus| bus.write(space.commands, &bytes));
        commands.words().len() as u32
    }
    /// Submit a stream the way the notes, 5.2, recommend.
    pub fn submit(&mut self, space: Space, commands: &Stream, seqno: u32) {
        let size = self.load(space, commands);
        self.commit(&job(space, size, seqno));
    }
    pub fn fence(&self) -> u32 {
        self.mem(self.fence)
    }

    /// The halt of the notes, 2.6. Leaves everything asserted.
    pub fn halt(&self) -> bool {
        self.wr(GPR0, 0x1e0);
        let gx = self.poll(GX_RESET_STATUS, 0xf0, 0xf0);
        self.wr(GBIF_HALT, 1);
        let client = self.poll(GBIF_HALT_ACK, 1, 1);
        self.wr(GBIF_HALT, 2);
        gx && client && self.poll(GBIF_HALT_ACK, 2, 2)
    }
    pub fn sptprac_off(&self) {
        self.wr(POWER_CONTROL, 0x77_8001);
        self.poll(PWR_CLK_STATUS, 4, 4);
    }
    pub fn power_off(&self) {
        self.with(Model::power_down);
    }
}

/// Switch to `space`'s table.
pub fn switch(space: Space) -> Stream {
    let (lo, hi) = (space.ttbr0 as u32, (space.ttbr0 >> 32) as u32);
    Stream::new()
        .op(op::SET_PROTECTED_MODE, &[0])
        .poke(0x50e, &[1])
        .op(op::SMMU_TABLE_UPDATE, &[lo, hi, 0, 0])
        .event(0x31)
        .op(op::WAIT_REG_MEM, &[3, 0x50f, 0, 1, 1, 0])
        .op(op::SET_PROTECTED_MODE, &[1])
}
/// The fence with its interrupt, then the read pointer.
pub fn finish(commands: Stream, seqno: u32) -> Stream {
    commands
        .poke(0x885, &[seqno])
        .timestamp(4 | 1 << 31, FENCE, seqno)
        .op(op::WHERE_AM_I, &[SHADOW as u32, (SHADOW >> 32) as u32])
}
/// A whole submission.
pub fn job(space: Space, dwords: u32, seqno: u32) -> Stream {
    let commands = switch(space).event(0x18).event(0x19).call(IB, dwords);
    finish(commands, seqno)
}
