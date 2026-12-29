//! The GMU: a processor whose firmware answers messages, turns the core on
//! and off, and votes for power through the resource controller.
use crate::sched::Scheduling;
use crate::{Event, Injection, Model, Violation, g, r};
use adreno_gen8::hfi::{self, id};
use adreno_gen8::regs::{self, FwInitResult, HostIntr};
use hw::BusAddr;
use hw::time::{Instant, us};
use sim::Ctx;

const CODE: u32 = 0x474d_5538;
const DATA: u32 = 0x4441_5441;
/// Where the image wants memory: some it caches, some it does not.
const CACHED: u32 = 0x4000;
const UNCACHED: u32 = 0x6000_0000;

/// A firmware file whose message protocol has this minor version.
#[must_use]
pub fn firmware(protocol: u32) -> Vec<u8> {
    let blocks: [(u32, u32, u32, &[u32]); 8] = [
        (0, 2, 0x0a00_1000, &[]),
        (0, 6, 1 << 28 | protocol << 16, &[]),
        (UNCACHED, 1, 0x3000, &[]),
        (CACHED, 7, 0x2000, &[]),
        (0, 0, 0, &[CODE, 0, 0, 0]),
        (0x1000_4000, 0, 0, &[DATA]),
        (CACHED, 0, 0, &[CODE + 1]),
        (UNCACHED + 0x1000, 0, 0, &[DATA + 1, 7]),
    ];
    let words = blocks.iter().flat_map(|(va, kind, value, data)| {
        let head = [*va, data.len() as u32 * 4, *kind, *value];
        head.into_iter().chain(data.iter().copied())
    });
    words.flat_map(u32::to_le_bytes).collect()
}

/// What the firmware knows.
#[derive(Debug, Default)]
#[allow(clippy::struct_excessive_bools)] // independent conditions
pub(crate) struct Firmware {
    /// Out of reset.
    pub(crate) up: bool,
    /// It says that it runs.
    booted: bool,
    pub(crate) dead: bool,
    /// Indices of the queue table, once taken.
    queues: bool,
    /// Where it reads commands, and writes answers and the log.
    index: [u32; 3],
    pub(crate) seq: u32,
    /// Causes for the host.
    pub(crate) host_status: u32,
    pub(crate) ao_status: u32,
    pub(crate) unmasked: bool,
    /// Tables it has.
    levels: Option<u32>,
    bus: bool,
    limits: bool,
    core_start: bool,
    /// The start message has come.
    pub(crate) started: bool,
    /// The host asked for the core.
    pub(crate) held: bool,
    /// How long to wait before a collapse.
    pub(crate) collapse: Option<u32>,
    pub(crate) min_bandwidth: bool,
    pub(crate) slumbering: bool,
    /// Votes in force.
    pub(crate) votes: bool,
    pub(crate) rscc_asleep: bool,
    pub(crate) rscc_busy: bool,
    /// The last levels voted for: core, memory, average.
    pub(crate) level: (u32, u32, u32),
    /// Features the host has turned on, with their data.
    pub(crate) features: Vec<(u32, u32)>,
    pub(crate) sched: Scheduling,
}

impl Firmware {
    pub(crate) const fn running(&self) -> bool {
        self.up && self.booted && !self.dead
    }
}

const TABLE: u32 = 24;
const HEADER: u32 = 48;

impl Model {
    /// The levels last voted for: core, memory, and average bandwidth.
    #[must_use]
    pub const fn level(&self) -> (u32, u32, u32) {
        self.gmu.level
    }
    /// Features the host has turned on, with their data.
    #[must_use]
    pub fn features(&self) -> &[(u32, u32)] {
        &self.gmu.features
    }
    pub(crate) fn gmu_word(&self, cx: &mut Ctx, va: u32) -> Option<u32> {
        self.maps.gmu(va).map(|pa| cx.read_u32_le(pa))
    }
    pub(crate) fn gmu_at(&self, va: u32) -> Option<BusAddr> {
        self.maps.gmu(va)
    }

    pub(crate) fn gmu_reset(&mut self, cx: &mut Ctx, value: u32) {
        let now = cx.now();
        self.set(g(regs::GMUCX_CM3_SYSRESET), value);
        if value & 1 != 0 {
            let old = std::mem::take(&mut self.gmu);
            // The rest of the chip does not notice.
            self.gmu.rscc_asleep = old.rscc_asleep;
            self.gmu.votes = old.votes;
            self.gmu.unmasked = old.unmasked;
            self.gmu.host_status = old.host_status;
            self.gmu.ao_status = old.ao_status;
            let mine = [
                Event::Boot,
                Event::TakeQueues,
                Event::Messages,
                Event::Hold,
                Event::Wake,
                Event::Collapse,
                Event::Patience,
            ];
            let work = |e: &Event| matches!(e, Event::Work(..) | Event::Look | Event::Doubt);
            self.events.retain(|(_, e)| !mine.contains(e) && !work(e));
            return;
        }
        if self.gmu.up {
            return;
        }
        if self.gmu.rscc_asleep {
            self.complain(Violation::StartedAsleep);
        }
        for (reg, want, name) in [
            (g(regs::GMUCX_CM3_BOOT_CONFIG), 2, "boot configuration"),
            (g(regs::GMUCX_CM3_CFG), 0x4052, "processor configuration"),
            (g(regs::GMUCX_HFI_QTBL_INFO), 1, "queue table"),
            (g(regs::GMUCX_ICACHE_CONFIG), 1, "caches"),
            (g(regs::GMUCX_DCACHE_CONFIG), 1, "caches"),
            (g(regs::GMUCX_SYS_BUS_CONFIG), 1, "caches"),
        ] {
            if self.get(reg) != want {
                self.complain(Violation::GmuSetup(name));
            }
        }
        if self.get(regs::GBIF_HALT.offset) & 3 != 0 {
            self.complain(Violation::StartedWhileHalted);
        }
        self.gmu.up = true;
        self.later(now, us(300), Event::Boot);
    }

    /// It runs if all of it is where it should be.
    pub(crate) fn gmu_boots(&mut self, cx: &mut Ctx) {
        let code = self.get(g(regs::GMU_CM3_ITCM_START)) == CODE;
        let data = self.get(g(regs::GMU_CM3_DTCM_START)) == DATA;
        let main = self.gmu_word(cx, CACHED) == Some(CODE + 1)
            && self.gmu_word(cx, UNCACHED + 0x1000) == Some(DATA + 1);
        let log = self.get(g(regs::GMUCX_GENERAL_8)) & !0xfff;
        let index = self.get(g(regs::GMUCX_GENERAL_9));
        let line = self.gmu_at(log + index % 0x4000 * 4);
        let (true, Some(line)) = (code && data && main, line) else {
            return;
        };
        if self.active(Injection::NoBoot) {
            return;
        }
        cx.write_u32_le(line, 0x626f_6f74);
        self.set(g(regs::GMUCX_GENERAL_9), index + 1);
        self.gmu.booted = true;
        if !self.gx {
            self.set(g(regs::GMUAO_AHB_FENCE_CTRL), 1);
        }
        self.set(g(regs::GMUCX_CM3_FW_INIT_RESULT), 0x100);
    }

    pub(crate) fn gmu_takes_queues(&mut self, cx: &mut Ctx) {
        let table = self.get(g(regs::GMUCX_HFI_QTBL_ADDR));
        let read = |m: &Self, cx: &mut Ctx, at| m.gmu_word(cx, table + at);
        let head: Vec<_> = (0..6).map(|i| read(self, cx, i * 4)).collect();
        // Version, size, first header, words of one, how many, how many used.
        let mut fine = head == [0, 210, 6, 12, 3, 3].map(Some);
        for (q, kind) in [0xa00, 0xa01, 0x2802].into_iter().enumerate() {
            let at = TABLE + q as u32 * HEADER;
            let h: Vec<_> = (0..12).map(|i| read(self, cx, at + i * 4)).collect();
            let start = h[1].is_some_and(|va| self.gmu_at(va).is_some());
            let rest = h[0] == Some(1) && h[2] == Some(kind) && h[3] == Some(1024);
            fine &= start && rest && h[10] == Some(0) && h[11] == Some(0);
        }
        if !fine {
            self.complain(Violation::QueueTable);
            return;
        }
        self.gmu.queues = true;
        self.set(g(regs::GMUCX_HFI_CTRL_STATUS), 1);
    }

    pub(crate) fn gmu_doorbell(&mut self, now: Instant, value: u32) {
        if !self.gmu.running() {
            return;
        }
        if value & 1 != 0 {
            self.later(now, us(10), Event::Messages);
        }
        self.sched_doorbell(now, value);
        if value & 1 << 30 != 0 {
            self.gmu.held = true;
            self.later(now, us(60), Event::Hold);
        }
        if value & 1 << 31 != 0 {
            self.gmu.held = false;
        }
    }

    /// Put a message in one of its queues, unless the host is asleep.
    pub(crate) fn gmu_sends(&mut self, cx: &mut Ctx, queue: usize, words: &[u32]) {
        let table = self.get(g(regs::GMUCX_HFI_QTBL_ADDR));
        let header = table + TABLE + queue as u32 * HEADER;
        let read = self.gmu_word(cx, header + 40).unwrap_or(0) % 1024;
        let start = self.gmu_word(cx, header + 4).unwrap_or(0);
        let write = self.gmu.index[queue];
        let need = (words.len() as u32).next_multiple_of(4);
        if 1024 - (write + 1024 - read) % 1024 <= need {
            return;
        }
        for i in 0..need {
            let w = words.get(i as usize).copied().unwrap_or(0xfafa_fafa);
            if let Some(pa) = self.gmu_at(start + (write + i) % 1024 * 4) {
                cx.write_u32_le(pa, w);
            }
        }
        self.gmu.index[queue] = (write + need) % 1024;
        if let Some(pa) = self.gmu_at(header + 44) {
            cx.write_u32_le(pa, self.gmu.index[queue]);
        }
        self.gmu.host_status |= if queue == 2 {
            HostIntr::DBGQ.mask()
        } else {
            HostIntr::MSGQ.mask()
        };
    }

    pub(crate) fn gmu_trace(&mut self, cx: &mut Ctx, word: u32) {
        if self.gmu.running() && self.gmu.queues {
            let head = u32::from(id::DEBUG) | 4 << 8;
            self.gmu_sends(cx, 2, &[head, 44, 0, word]);
        }
    }

    pub(crate) fn gmu_asserts(&mut self) {
        self.gmu.dead = true;
        let failed = self.get(g(regs::GMUCX_CM3_FW_INIT_RESULT)) | 1 << 9;
        debug_assert_ne!(FwInitResult(failed).get(FwInitResult::RESET_STATUS), 0);
        self.set(g(regs::GMUCX_CM3_FW_INIT_RESULT), failed);
        self.gmu.host_status |= HostIntr::CM3_FAULT.mask();
    }

    /// All that is in the command queue.
    pub(crate) fn gmu_messages(&mut self, cx: &mut Ctx) {
        if !self.gmu.running() || !self.gmu.queues || self.active(Injection::Mute) {
            return;
        }
        let table = self.get(g(regs::GMUCX_HFI_QTBL_ADDR));
        let header = table + TABLE;
        let start = self.gmu_word(cx, header + 4).unwrap_or(0);
        loop {
            let write = self.gmu_word(cx, header + 44).unwrap_or(0);
            let read = self.gmu.index[0];
            if write >= 1024 || !write.is_multiple_of(4) {
                self.complain(Violation::CommandQueue);
                return;
            }
            if write == read {
                return;
            }
            let word = |m: &Self, cx: &mut Ctx, i: u32| {
                m.gmu_word(cx, start + (read + i) % 1024 * 4).unwrap_or(0)
            };
            let head = word(self, cx, 0);
            let len = head >> 8 & 0xff;
            let whole = len.next_multiple_of(4);
            if len == 0 || whole > (write + 1024 - read) % 1024 {
                self.complain(Violation::CommandQueue);
                return;
            }
            let body: Vec<_> = (1..len).map(|i| word(self, cx, i)).collect();
            self.gmu.index[0] = (read + whole) % 1024;
            if let Some(pa) = self.gmu_at(header + 40) {
                cx.write_u32_le(pa, self.gmu.index[0]);
            }
            self.gmu_message(cx, head, &body);
        }
    }

    fn gmu_message(&mut self, cx: &mut Ctx, head: u32, body: &[u32]) {
        let which = head as u8;
        if head >> 16 & 7 == 1 {
            // The host answers.
            if which == id::MEMORY {
                self.sched_given(cx, body);
            } else if which != id::COUNTER || body[3..] != [0, 0] {
                self.complain(Violation::Early(which));
            }
            return;
        }
        let refused = [Injection::Refuse(which), Injection::Unknown(which)];
        let refused = refused.into_iter().any(|i| self.active(i));
        match which {
            // Answered later.
            id::START if self.gmu.sched.on && !refused => {
                if !self.gmu.core_start || self.gx {
                    self.complain(Violation::Early(which));
                }
                return self.sched_start(cx, head);
            }
            id::UNREGISTER if !refused => return self.sched_leaves(cx, head, body),
            id::FEATURE if body[0] == hfi::FEATURE_FENCES && self.active(Injection::NoFences) => {
                return self.gmu_acks(cx, head, (1, 8));
            }
            id::FEATURE => self.sched_feature(cx, body[0], body[2]),
            id::SIGNAL if !refused => self.fences_order(cx.now(), body),
            id::QUESTION => self.fences_told(cx, body),
            _ => {}
        }
        let mut answer = self.gmu_obeys(cx, which, body);
        if self.active(Injection::Refuse(which)) {
            answer = (1, 1);
        }
        if self.active(Injection::Unknown(which)) {
            answer = (1, 8);
        }
        if let Some(code) = self.once(|i| match i {
            Injection::ReportError(code) => Some(*code),
            _ => None,
        }) {
            self.gmu_sends(cx, 1, &[u32::from(id::ERROR) | 2 << 8, code]);
        }
        let stale = self.once(|i| matches!(i, Injection::StaleAnswer).then_some(()));
        if stale.is_some() {
            self.gmu_acks(cx, head.wrapping_sub(1 << 20), (0x5a, 0x5a));
        }
        self.gmu_acks(cx, head, answer);
    }
    pub(crate) fn gmu_acks(&mut self, cx: &mut Ctx, to: u32, (result, error): (u32, u32)) {
        self.gmu.seq += 1;
        // Old protocols have no error code.
        let n = if self.cfg.protocol > 4 { 4 } else { 3 };
        let head = (self.gmu.seq & 0xfff) << 20 | 1 << 16 | n << 8;
        // The record bit is the firmware's to set.
        let words = [head, to | 1 << 19, result, error];
        self.gmu_sends(cx, 1, &words[..n as usize]);
    }

    /// Do what a message asks for: its result and error code.
    fn gmu_obeys(&mut self, cx: &mut Ctx, which: u8, body: &[u32]) -> (u32, u32) {
        let now = cx.now();
        let at = |i: usize| body.get(i).copied().unwrap_or(0);
        let f = &mut self.gmu;
        let early = match which {
            id::TABLE if at(1) == hfi::TABLE_PERF => {
                f.levels = Some(at(2));
                f.core_start
            }
            id::TABLE => {
                f.limits = true;
                f.core_start
            }
            id::BUS_TABLE => {
                f.bus = true;
                f.core_start
            }
            id::FEATURE => {
                f.features.push((at(0), at(2)));
                match at(0) {
                    hfi::FEATURE_IFPC => f.collapse = Some(at(2)),
                    hfi::FEATURE_MINBW => f.min_bandwidth = true,
                    _ => {}
                }
                // These come behind it.
                let late = [hfi::FEATURE_PREEMPTION, hfi::FEATURE_FENCES];
                f.core_start != late.contains(&at(0))
            }
            id::SET_VALUE if at(0) == hfi::VALUE_BIN_TIME => !f.core_start || at(2) & 0xf != 0xf,
            id::ACD_TABLE | id::CLX_TABLE | id::SET_VALUE => f.core_start,
            id::SIGNAL | id::QUESTION => !f.sched.fences,
            id::REGISTER if f.sched.on => !self.sched_registers(body),
            id::POINTERS if f.sched.on => !self.sched_points(cx, body),
            id::PACKETS if f.sched.on => {
                self.sched_packets(cx, body);
                false
            }
            id::CORE_START => {
                f.core_start = true;
                f.levels.is_none() || !f.bus
            }
            id::GET_VALUE => {
                let known = at(0) == hfi::VALUE_AB_VOTE && self.cfg.averages;
                return if known { (1, 0) } else { (1, 8) };
            }
            id::VOTE => {
                let count = f.levels.unwrap_or(0);
                // Bit 8 says that the average counts.
                let (core, bus) = (at(1), at(2) & 0xff);
                if core != hfi::KEEP && core >= count {
                    return (2, 2);
                }
                if core != hfi::KEEP {
                    f.level.0 = core;
                }
                if bus != hfi::KEEP {
                    f.level.1 = bus;
                }
                if at(2) & 1 << 8 != 0 {
                    f.level.2 = at(2) >> 16;
                }
                f.votes = true;
                !f.core_start || f.sched.on && !f.started
            }
            id::START => {
                f.started = true;
                !f.core_start || !self.gx
            }
            id::SLUMBER => {
                f.slumbering = true;
                let early = !f.votes || self.cp.busy();
                self.lose_core(now);
                self.set(g(regs::GMUCX_RPMH_POWER_STATE), regs::IDLE_SLUMBER);
                early
            }
            _ => return (1, 8),
        };
        if early {
            self.complain(Violation::Early(which));
        }
        (0, 0)
    }

    pub(crate) fn rscc_request(&mut self, now: Instant, value: u32) {
        self.set(g(regs::GMUAO_RSCC_CONTROL_REQ), value);
        if value == 0 {
            self.set(g(regs::GMUAO_RSCC_CONTROL_ACK), 0);
        }
        if self.active(Injection::RsccStuck) {
            return;
        }
        debug_assert!(r(regs::RSCC_SEQ_BUSY_DRV0) > 0);
        if value & 1 != 0 {
            self.later(now, us(30), Event::RsccSleep);
        }
        if value & 2 != 0 {
            self.gmu.rscc_busy = true;
            self.later(now, us(30), Event::RsccWake);
        }
    }
}
