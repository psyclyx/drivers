//! The command processor: fetches the ring, follows indirect buffers and
//! executes packets, one per [`packet`](crate::ModelConfig::packet) of
//! time.
//!
//! A packet either completes or leaves nothing behind but translations. If
//! a fault holds one of its requests, the whole packet runs again later;
//! what the translator already answered for it is remembered, so that every
//! request is presented once.

use crate::{
    Injection, Model, SecureExit,
    config::knows_where_am_i,
    pm4::{Header, event, op},
    translate::{Access, Client, Refused, Request, Translate},
    violation::Violation,
};
use adreno::regs::{
    CP_ADDR_MODE_CNTL, CP_MISC_CNTL, CP_PROTECT_CNTL, CP_PROTECT_REG, CP_RB_BASE, CP_RB_CNTL,
    CP_RB_RPTR_ADDR_LO, CP_SQE_INSTR_BASE_LO, CpInt, CpProtect, CpProtectCntl, CpProtectStatus,
    CpRbCntl, GRAS_ADDR_MODE_CNTL, HLSQ_ADDR_MODE_CNTL, PC_ADDR_MODE_CNTL, RB_ADDR_MODE_CNTL,
    RBBM_SECVID_TSB_ADDR_MODE_CNTL, RBBM_SECVID_TSB_TRUSTED_BASE_LO, RBBM_SECVID_TSB_TRUSTED_SIZE,
    RbbmInt0, SP_ADDR_MODE_CNTL, TPL1_ADDR_MODE_CNTL, UCHE_ADDR_MODE_CNTL, UCHE_GMEM_RANGE_MAX_LO,
    UCHE_GMEM_RANGE_MIN_LO, UCHE_TRAP_BASE_LO, VFD_ADDR_MODE_CNTL, VPC_ADDR_MODE_CNTL,
    VSC_ADDR_MODE_CNTL, number,
};
use hw::{BusAddr, Instant, Reg};
use sim::Ctx;

const PAGE: u64 = 4096;
/// Packet times between two looks at something that is not there yet.
const POLL: u32 = 10;

/// `RB_A2D_DEST_BUFFER_BASE`, `RB_A2D_CLEAR_COLOR_DW0`,
/// `TPL1_A2D_SRC_TEXTURE_BASE` and `GRAS_A2D_DEST_BR`: the arguments of a
/// blit, and of the one built-in compute shader.
pub(crate) mod a2d {
    pub(crate) const DEST: u32 = 0x8c18;
    pub(crate) const COLOR: u32 = 0x8c2c;
    pub(crate) const SOURCE: u32 = 0xb4c2;
    pub(crate) const EXTENT: u32 = 0x8406;
}

/// What the microcode engine is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Engine {
    /// Never started since reset.
    Reset,
    /// Started; the microcode is not fetched yet.
    Booting,
    Running,
    /// Stopped by `CP_SQE_CNTL`.
    Halted,
    /// Spinning on something that will never happen.
    Dead,
}

/// An indirect buffer being executed.
#[derive(Clone, Copy, Debug)]
struct Buffer {
    base: u64,
    dwords: u32,
    at: u32,
    privileged: bool,
}

/// Why a packet did not complete.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Stop {
    /// The bus or a fault holds a request.
    Held,
    /// A condition is not met yet.
    Waiting,
    /// It never will.
    Dead,
}
type Step<T = ()> = Result<T, Stop>;

/// What follows a completed packet.
#[derive(Clone, Copy)]
enum Next {
    Packet,
    Call(Buffer),
    Chain(Buffer),
}

/// Command processor state. All of it is lost with GX or a reset.
#[derive(Debug)]
pub(crate) struct Cp {
    pub(crate) engine: Engine,
    pub(crate) initialized: bool,
    pub(crate) secure: bool,
    protected: bool,
    where_am_i: bool,
    pub(crate) rptr: u32,
    pub(crate) wptr: u32,
    buffers: Vec<Buffer>,
    /// Base and remaining size of the last buffer at each level.
    pub(crate) last: [(u64, u32); 2],
    last_op: Option<u8>,
    ring_checked: bool,
    /// Data of another table may still be cached.
    foreign_data: bool,
    pub(crate) next: Instant,
    pub(crate) progress: Instant,
    pub(crate) hang_seen: bool,
    pub(crate) bad_header: u32,
    /// The header being executed.
    header: u32,
    answers: Vec<(Request, Option<BusAddr>)>,
}

impl Cp {
    pub(crate) const fn new(now: Instant) -> Self {
        Self {
            engine: Engine::Reset,
            initialized: false,
            secure: true,
            protected: false,
            where_am_i: false,
            rptr: 0,
            wptr: 0,
            buffers: Vec::new(),
            last: [(0, 0); 2],
            last_op: None,
            ring_checked: false,
            foreign_data: false,
            next: now,
            progress: now,
            hang_seen: false,
            bad_header: 0,
            header: 0,
            answers: Vec::new(),
        }
    }
    /// Is there work, finished or not, that has not completed?
    pub(crate) fn busy(&self) -> bool {
        match self.engine {
            Engine::Reset => false,
            Engine::Booting | Engine::Dead => true,
            Engine::Running | Engine::Halted => self.rptr != self.wptr || !self.buffers.is_empty(),
        }
    }
    fn in_ring(&self) -> bool {
        self.buffers.is_empty()
    }
    fn privileged(&self) -> bool {
        self.buffers.last().is_some_and(|b| b.privileged)
    }
}

impl<T: Translate> Model<T> {
    fn pair(&self, low: Reg<u32>) -> u64 {
        self.pair_at(number(low))
    }
    fn pair_at(&self, low: u32) -> u64 {
        u64::from(self.core(low)) | u64::from(self.core(low + 1)) << 32
    }
    pub(crate) fn ring_dwords(&self) -> u32 {
        // BUFSZ is log2 of quadwords.
        2 << CpRbCntl(self.core(number(CP_RB_CNTL)))
            .get(CpRbCntl::BUFSZ)
            .min(20)
    }

    // ---- memory ----------------------------------------------------------

    /// Translate one request. `None`: it was aborted.
    fn reach(&mut self, cx: &mut Ctx, request: Request) -> Step<Option<BusAddr>> {
        let offset = request.iova & (PAGE - 1);
        let page = Request {
            iova: request.iova - offset,
            ..request
        };
        if let Some((_, answer)) = self.cp.answers.iter().find(|(r, _)| *r == page) {
            return Ok(answer.map(|pa| pa.offset(offset)));
        }
        if self.halt.blocks() {
            return Err(Stop::Held);
        }
        let system = matches!(
            page.client,
            Client::Microcode | Client::Ring | Client::Shadow
        );
        let answer = if self.cp.secure && !system {
            // Secure traffic goes to a stream nobody mapped.
            self.complain(Violation::StillSecure);
            None
        } else if self.in_trusted_range(page.iova) {
            if page.access == Access::Write {
                self.raise(RbbmInt0::TSBWRITEERROR.mask());
            }
            None
        } else {
            self.traffic = true;
            let answer = self.mmu.translate(cx, page);
            for v in self.mmu.take_violations() {
                self.complain(v);
            }
            match answer {
                Ok(pa) => Some(pa),
                Err(Refused::Stalled) => return Err(Stop::Held),
                Err(Refused::Terminated) => {
                    if system || matches!(page.client, Client::Kernel | Client::Fence) {
                        let Request {
                            client,
                            access,
                            iova,
                            ..
                        } = page;
                        self.complain(Violation::KernelAccessRefused(client, access, iova));
                    }
                    None
                }
            }
        };
        self.cp.answers.push((page, answer));
        Ok(answer.map(|pa| pa.offset(offset)))
    }
    fn in_trusted_range(&self, iova: u64) -> bool {
        let size = u64::from(self.core(number(RBBM_SECVID_TSB_TRUSTED_SIZE)));
        let base = self.pair(RBBM_SECVID_TSB_TRUSTED_BASE_LO);
        size != 0 && (base..base + size).contains(&iova)
    }
    fn load(&mut self, cx: &mut Ctx, iova: u64, client: Client, privileged: bool) -> Step<u32> {
        let access = Access::Read;
        let request = Request {
            iova,
            access,
            privileged,
            client,
        };
        let Some(pa) = self.reach(cx, request)? else {
            return Ok(0);
        };
        self.check_clean(cx, pa, 4, client, iova);
        let mut raw = [0; 4];
        if cx.try_read(pa, &mut raw).is_err() {
            return Ok(0);
        }
        Ok(u32::from_le_bytes(raw))
    }
    fn check_clean(&mut self, cx: &Ctx, pa: BusAddr, len: usize, client: Client, iova: u64) {
        if cx.unclean(pa, len) {
            self.complain(Violation::Uncleaned(client, iova & !63));
        }
    }
    /// Write dwords to `iova` onwards: translate all, then store all.
    fn store(
        &mut self,
        cx: &mut Ctx,
        words: &[(u64, u32)],
        client: Client,
        privileged: bool,
    ) -> Step {
        let access = Access::Write;
        let mut targets = Vec::with_capacity(words.len());
        for &(iova, value) in words {
            let request = Request {
                iova,
                access,
                privileged,
                client,
            };
            if let Some(pa) = self.reach(cx, request)? {
                targets.push((pa, value));
            }
        }
        for (pa, value) in targets {
            // Nothing decodes a physical address without memory behind it.
            let _ = cx.try_write(pa, &value.to_le_bytes());
        }
        Ok(())
    }

    // ---- the shader core's view -------------------------------------------

    fn in_gmem(&self, iova: u64) -> bool {
        let (min, max) = (
            self.pair(UCHE_GMEM_RANGE_MIN_LO),
            self.pair(UCHE_GMEM_RANGE_MAX_LO),
        );
        max != 0 && (min..=max).contains(&iova)
    }
    fn sample(&mut self, cx: &mut Ctx, iova: u64) -> Step<u32> {
        if self.in_gmem(iova) {
            return Ok(self.gmem.get(&iova).copied().unwrap_or(0));
        }
        match self.uche.get(iova) {
            Some(value) => Ok(value),
            None => self.load(cx, iova, Client::Uche, false),
        }
    }
    /// Run the blitter (through the colour cache) or the built-in compute
    /// shader (through the shader cache) over `count` dwords.
    fn draw(&mut self, cx: &mut Ctx, count: u32, shader: bool) -> Step {
        if !self.power.sptprac_on(cx.now()) || !self.power.sp_clock {
            self.complain(Violation::StartedWithoutSptprac);
            return Err(Stop::Dead);
        }
        let (dest, source) = (self.pair_at(a2d::DEST), self.pair_at(a2d::SOURCE));
        let color = self.core(a2d::COLOR);
        let mut read = Vec::new();
        for i in 0..u64::from(count) {
            let from = source.wrapping_add(i * 4);
            let value = if source == 0 {
                color
            } else {
                self.sample(cx, from)?
            };
            read.push((from, dest.wrapping_add(i * 4), value));
        }
        let trap = self.pair(UCHE_TRAP_BASE_LO);
        for (from, to, value) in read {
            if source != 0 && !self.in_gmem(from) {
                self.uche.fill(from, value);
            }
            if self.in_gmem(to) {
                self.gmem.insert(to, value);
            } else if trap != 0 && to >= trap {
                self.raise(RbbmInt0::UCHE_TRAP_INTR.mask());
            } else if shader {
                self.uche.store(to, value);
            } else {
                self.ccu.store(to, value);
            }
        }
        Ok(())
    }

    // ---- errors ------------------------------------------------------------

    fn cp_error(&mut self, bit: u32) {
        if bit == CpInt::CP_OPCODE_ERROR.mask() {
            self.cp.bad_header = self.cp.header;
        }
        self.cp_int |= bit;
        self.raise(RbbmInt0::CP_HW_ERROR.mask());
    }
    /// May the current packet touch `reg`? Raises the error if not.
    fn permitted(&mut self, reg: u32, write: bool) -> bool {
        let protection = self.protection();
        let watched = self.cp.protected && !self.cp.privileged();
        if !watched || !protection.refuses(reg, write) {
            return true;
        }
        if self.cp.in_ring() {
            self.complain(Violation::ProtectedAccess(reg));
        }
        self.protect_status = CpProtectStatus(0)
            .with(CpProtectStatus::ADDR, reg)
            .with(CpProtectStatus::READ, u32::from(!write))
            .with(CpProtectStatus::ACCESS_VIOLATION, 1)
            .0;
        if protection
            .cntl
            .is_set(CpProtectCntl::ACCESS_FAULT_ON_VIOL_EN)
        {
            self.cp_error(CpInt::CP_REGISTER_PROTECTION_ERROR.mask());
        }
        false
    }
    fn protection(&self) -> crate::protect::Protection {
        crate::protect::Protection {
            cntl: CpProtectCntl(self.core(number(CP_PROTECT_CNTL))),
            spans: std::array::from_fn(|i| CpProtect(self.core(number(CP_PROTECT_REG) + i as u32))),
        }
    }

    // ---- running -----------------------------------------------------------

    /// Run what the time up to now allows.
    pub(crate) fn run(&mut self, cx: &mut Ctx) {
        while self.runnable() && self.cp.next <= cx.now() {
            let at = self.cp.next;
            self.step(cx, at);
        }
    }
    /// Would the engine do something, given time?
    pub(crate) fn runnable(&self) -> bool {
        let working = match self.cp.engine {
            Engine::Booting => true,
            Engine::Running => self.cp.busy(),
            _ => false,
        };
        working && self.power.gx_alive() && !self.in_reset() && !self.halt.blocks()
    }
    /// One packet, or the start of the engine, at time `at`.
    pub(crate) fn step(&mut self, cx: &mut Ctx, at: Instant) {
        self.cp.next = at + self.cfg.packet;
        self.account(at);
        let outcome = if self.cp.engine == Engine::Booting {
            self.boot(cx)
        } else {
            self.packet(cx)
        };
        match outcome {
            Ok(()) => {
                self.cp.answers.clear();
                self.cp.progress = at;
                self.cp.hang_seen = false;
            }
            Err(Stop::Held) => self.cp.next = at + self.cfg.packet * POLL,
            Err(Stop::Waiting) => {
                self.cp.next = at + self.cfg.packet * POLL;
                self.cp.answers.clear();
            }
            Err(Stop::Dead) => {
                self.cp.answers.clear();
                self.cp.engine = Engine::Dead;
            }
        }
    }

    /// Fetch the microcode and look at how the driver set the chip up.
    fn boot(&mut self, cx: &mut Ctx) -> Step {
        let base = self.pair(CP_SQE_INSTR_BASE_LO);
        let file = std::mem::take(&mut self.cfg.microcode);
        let found = self.fetch_microcode(cx, base, &file);
        self.cfg.microcode = file;
        found?;
        self.cp.engine = Engine::Running;
        Ok(())
    }
    fn fetch_microcode(&mut self, cx: &mut Ctx, base: u64, file: &[u32]) -> Step {
        let body = &file[1..];
        let mut words: Vec<u32> = Vec::with_capacity(body.len());
        while words.len() < body.len() {
            let iova = base + words.len() as u64 * 4;
            let here = (body.len() - words.len()).min((PAGE - iova % PAGE) as usize / 4);
            let request = Request {
                iova,
                access: Access::Execute,
                privileged: false,
                client: Client::Microcode,
            };
            let Some(pa) = self.reach(cx, request)? else {
                // The engine hangs without a word.
                return Err(Stop::Dead);
            };
            self.check_clean(cx, pa, here * 4, Client::Microcode, iova);
            let mut raw = vec![0; here * 4];
            if cx.try_read(pa, &mut raw).is_err() {
                return Err(Stop::Dead);
            }
            let dwords = raw.as_chunks().0.iter();
            words.extend(dwords.map(|c| u32::from_le_bytes(*c)));
        }
        if self.mmu.user_writable(cx, base) {
            self.complain(Violation::UserWritable(Client::Microcode));
        }
        if words != body {
            let shifted = words[..] == file[..file.len() - 1];
            self.complain(if shifted {
                Violation::MicrocodeLeadingDword
            } else {
                Violation::MicrocodeWrong
            });
            return Err(Stop::Dead);
        }
        self.cp.where_am_i = knows_where_am_i(body);
        if !self.cp.where_am_i {
            self.complain(Violation::MicrocodeTooOld);
        }
        Ok(())
    }
    /// Complain about what is wrong at the moment the engine starts.
    pub(crate) fn check_start(&mut self, now: Instant) {
        for reg in [
            CP_ADDR_MODE_CNTL,
            VSC_ADDR_MODE_CNTL,
            GRAS_ADDR_MODE_CNTL,
            RB_ADDR_MODE_CNTL,
            PC_ADDR_MODE_CNTL,
            HLSQ_ADDR_MODE_CNTL,
            VFD_ADDR_MODE_CNTL,
            VPC_ADDR_MODE_CNTL,
            UCHE_ADDR_MODE_CNTL,
            SP_ADDR_MODE_CNTL,
            TPL1_ADDR_MODE_CNTL,
            RBBM_SECVID_TSB_ADDR_MODE_CNTL,
        ] {
            if self.core(number(reg)) & 1 == 0 {
                self.complain(Violation::AddressMode(number(reg)));
            }
        }
        if !CpRbCntl(self.core(number(CP_RB_CNTL))).is_set(CpRbCntl::NO_UPDATE) {
            self.complain(Violation::RptrUpdateWithoutApriv);
        }
        if self.halt.blocks() {
            self.complain(Violation::StartedWhileHalted);
        }
        if !self.power.sptprac_on(now) {
            self.complain(Violation::StartedWithoutSptprac);
        }
    }

    /// The dword `i` places after the current position, if it is there.
    fn fetch(&mut self, cx: &mut Ctx, i: u32) -> Step<Option<u32>> {
        if let Some(b) = self.cp.buffers.last().copied() {
            if b.at + i >= b.dwords {
                return Ok(None);
            }
            let iova = b.base + u64::from(b.at + i) * 4;
            return self.load(cx, iova, Client::Stream, b.privileged).map(Some);
        }
        let size = self.ring_dwords();
        if i >= self.cp.wptr.wrapping_sub(self.cp.rptr) & (size - 1) {
            return Ok(None);
        }
        let base = self.pair(CP_RB_BASE);
        let iova = base + u64::from((self.cp.rptr + i) & (size - 1)) * 4;
        if !self.cp.ring_checked {
            self.cp.ring_checked = true;
            if self.mmu.user_writable(cx, base) {
                self.complain(Violation::UserWritable(Client::Ring));
            }
        }
        self.load(cx, iova, Client::Ring, false).map(Some)
    }

    fn packet(&mut self, cx: &mut Ctx) -> Step {
        let Some(word) = self.fetch(cx, 0)? else {
            return Err(Stop::Waiting);
        };
        self.cp.header = word;
        let Ok(header) = Header::decode(word) else {
            if self.cp.in_ring() {
                self.complain(Violation::BadRingPacket(word));
            }
            self.cp_error(CpInt::CP_OPCODE_ERROR.mask());
            return Err(Stop::Dead);
        };
        let count = header.count();
        let nop = matches!(header, Header::Operation { op: op::NOP, .. });
        let mut payload = Vec::new();
        for i in 1..=count {
            // Padding is skipped, not read, but must have been committed.
            if nop && i < count {
                continue;
            }
            match self.fetch(cx, i)? {
                Some(dword) => payload.push(dword),
                None if self.cp.in_ring() => return Err(Stop::Waiting),
                None => {
                    self.cp_error(CpInt::CP_OPCODE_ERROR.mask());
                    return Err(Stop::Dead);
                }
            }
        }
        let size = self.ring_dwords();
        let end = (self.cp.rptr + 1 + count) & (size - 1);
        let next = match header {
            Header::Registers { reg, .. } => {
                self.usable(reg)?;
                for (i, value) in payload.iter().enumerate() {
                    self.poke(cx, reg + i as u32, *value);
                }
                self.cp.last_op = None;
                Next::Packet
            }
            Header::Operation { op, .. } => {
                let next = self.operation(cx, op, &payload, end)?;
                if op != op::NOP {
                    self.cp.last_op = Some(op);
                }
                next
            }
        };
        self.advance(end, 1 + count, next);
        self.advance_rptr(cx)
    }
    /// Without `NO_UPDATE` the CP itself reports every step, unprivileged.
    fn advance_rptr(&mut self, cx: &mut Ctx) -> Step {
        let cntl = CpRbCntl(self.core(number(CP_RB_CNTL)));
        if cntl.is_set(CpRbCntl::NO_UPDATE) || !self.cp.in_ring() {
            return Ok(());
        }
        let shadow = self.pair(CP_RB_RPTR_ADDR_LO);
        let rptr = self.cp.rptr;
        self.store(cx, &[(shadow, rptr)], Client::Shadow, false)
    }
    fn advance(&mut self, ring_end: u32, dwords: u32, next: Next) {
        match self.cp.buffers.last_mut() {
            Some(b) => b.at += dwords,
            None => self.cp.rptr = ring_end,
        }
        match next {
            Next::Packet => {}
            Next::Call(b) => self.cp.buffers.push(b),
            Next::Chain(b) => {
                self.cp.buffers.pop();
                self.cp.buffers.push(b);
            }
        }
        for (level, b) in self.cp.buffers.iter().enumerate() {
            self.cp.last[level] = (b.base, b.dwords - b.at);
        }
        while self.cp.buffers.last().is_some_and(|b| b.at >= b.dwords) {
            self.cp.buffers.pop();
            self.cp.last[self.cp.buffers.len()].1 = 0;
        }
    }
    /// Nothing but padding may come before `CP_ME_INIT`.
    fn usable(&mut self, op: u32) -> Step {
        if self.cp.initialized {
            return Ok(());
        }
        self.complain(Violation::BeforeInit(op));
        Err(Stop::Dead)
    }
    fn poke(&mut self, cx: &mut Ctx, reg: u32, value: u32) {
        if self.permitted(reg, true) {
            self.core_write(cx, reg, value);
        }
    }
    fn peek(&mut self, cx: &mut Ctx, reg: u32) -> u32 {
        if self.permitted(reg, false) {
            self.core_read(cx, reg)
        } else {
            0
        }
    }

    /// Operations only the kernel's own ring may use.
    fn kernel_only(op: u8) -> bool {
        matches!(
            op,
            op::ME_INIT
                | op::SET_PROTECTED_MODE
                | op::SET_SECURE_MODE
                | op::SMMU_TABLE_UPDATE
                | op::SET_PSEUDO_REG
                | op::SET_AMBLE
                | op::CONTEXT_SWITCH_YIELD
        )
    }

    fn operation(&mut self, cx: &mut Ctx, op: u8, p: &[u32], ring_end: u32) -> Step<Next> {
        if op != op::NOP && op != op::ME_INIT {
            self.usable(u32::from(op))?;
        }
        if Self::kernel_only(op) && !self.cp.in_ring() && !self.cp.privileged() {
            self.cp_error(CpInt::CP_ILLEGAL_INSTR_ERROR.mask());
            return Ok(Next::Packet);
        }
        let address = |i: usize| u64::from(p[i]) | u64::from(p[i + 1]) << 32;
        // Memory accesses of ring packets carry no privilege of their own.
        let elevated = self.core(number(CP_MISC_CNTL)) & 1 != 0 || self.cp.privileged();
        let client = if self.cp.in_ring() {
            Client::Kernel
        } else {
            Client::User
        };
        match (op, p.len()) {
            (op::NOP | op::SET_MARKER, _)
            | (op::WAIT_MEM_WRITES | op::WAIT_FOR_ME | op::WAIT_FOR_IDLE, 0) => {}
            (op::ME_INIT, n) => {
                if self.active(Injection::MicrocodeDead) {
                    return Err(Stop::Dead);
                }
                if !matches!(n, 8 | 11) || p[1] != 3 {
                    self.complain(Violation::MeInit);
                    return Err(Stop::Dead);
                }
                self.cp.initialized = true;
                self.cp.protected = true;
            }
            (op::SET_PROTECTED_MODE, 1) => self.cp.protected = p[0] & 1 != 0,
            (op::SET_SECURE_MODE, 1) => self.set_secure_mode(p[0]),
            (op::SMMU_TABLE_UPDATE, 4) => self.switch_table(cx, p)?,
            (op::INDIRECT_BUFFER | op::INDIRECT_BUFFER_CHAIN, 3) => {
                return self.enter(op, address(0), p[2]);
            }
            (op::MEM_WRITE, 3..) => {
                let words = p[2..].iter().enumerate();
                let words: Vec<_> = words
                    .map(|(i, v)| (address(0) + i as u64 * 4, *v))
                    .collect();
                self.store(cx, &words, client, elevated)?;
            }
            (op::MEM_TO_MEM, 5 | 7 | 9) => {
                let dwords = if p[0] & 1 << 29 != 0 { 2 } else { 1 };
                let mut sum = 0_u64;
                for (n, at) in (3..p.len()).step_by(2).enumerate() {
                    let mut value = 0;
                    for i in 0..dwords {
                        let word = self.load(cx, address(at) + i * 4, client, elevated)?;
                        value |= u64::from(word) << (32 * i);
                    }
                    let negate = p[0] & 1 << n != 0;
                    sum = sum.wrapping_add(if negate { value.wrapping_neg() } else { value });
                }
                let words = [
                    (address(1), sum as u32),
                    (address(1) + 4, (sum >> 32) as u32),
                ];
                self.store(cx, &words[..dwords as usize], client, elevated)?;
            }
            (op::REG_TO_MEM, 3) => {
                let wide = p[0] & 1 << 30 != 0;
                let count = ((p[0] >> 18) & 0xfff).max(1);
                let count = if wide {
                    count.next_multiple_of(2)
                } else {
                    count
                };
                let mut words = Vec::new();
                for i in 0..count {
                    let value = self.peek(cx, (p[0] & 0x3_ffff) + i);
                    words.push((address(1) + u64::from(i) * 4, value));
                }
                self.store(cx, &words, client, elevated)?;
            }
            (op::REG_RMW, 3) => {
                let reg = p[0] & 0x3_ffff;
                let value = self.peek(cx, reg);
                self.poke(cx, reg, (value & p[1]) | p[2]);
            }
            (op::WAIT_REG_MEM, 6) => {
                let value = match (p[0] >> 4) & 3 {
                    0 => self.peek(cx, p[1] & 0x3_ffff),
                    _ => self.load(cx, address(1), client, elevated)?,
                };
                let (value, wanted) = (value & p[4], p[3]);
                let met = match p[0] & 7 {
                    0 => true,
                    1 => value < wanted,
                    2 => value <= wanted,
                    3 => value == wanted,
                    4 => value != wanted,
                    5 => value >= wanted,
                    6 => value > wanted,
                    _ => false,
                };
                if !met {
                    return Err(Stop::Waiting);
                }
            }
            (op::EVENT_WRITE, 1 | 4) => self.event(cx, p, client, elevated)?,
            (op::WHERE_AM_I, 2) if self.cp.where_am_i => {
                self.where_am_i(cx, address(0), ring_end)?;
            }
            (op::INTERRUPT, _) => {
                let level = [RbbmInt0::CP_RB, RbbmInt0::CP_IB1, RbbmInt0::CP_IB2];
                self.raise(level[self.cp.buffers.len()].mask());
            }
            (op::BLIT, 1) => {
                let count = (self.core(a2d::EXTENT) & 0xffff) + 1;
                self.draw(cx, count, false)?;
            }
            (op::EXEC_CS, 4) => self.draw(cx, p[1], true)?,
            (op::SET_PSEUDO_REG | op::SET_AMBLE | op::CONTEXT_SWITCH_YIELD, _) => {
                self.complain(Violation::Unsupported(op));
            }
            _ => {
                if self.cp.in_ring() {
                    self.complain(Violation::UnknownRingOperation(op));
                }
                self.cp_error(CpInt::CP_OPCODE_ERROR.mask());
            }
        }
        Ok(Next::Packet)
    }

    fn set_secure_mode(&mut self, mode: u32) {
        if mode != 0 {
            self.complain(Violation::Unsupported(op::SET_SECURE_MODE));
        } else if self.cfg.secure_exit != SecureExit::Zap || !self.zap {
            self.complain(Violation::SecureExitWithoutZap);
        } else if !self.active(Injection::SecureStuck) {
            self.cp.secure = false;
        }
    }
    fn switch_table(&mut self, cx: &mut Ctx, p: &[u32]) -> Step {
        if !self.aperture {
            self.complain(Violation::ApertureClosed);
            return Err(Stop::Dead);
        }
        // Not a complaint about the colour cache: only the stream can flush
        // that. The microcode writes it back before it changes the table.
        if self.uche.dirty() {
            self.complain(Violation::DirtyCacheAtSwitch);
        }
        let color = self.ccu.unwritten();
        self.store(cx, &color, Client::Ccu, false)?;
        self.ccu.clean();
        let ttbr0 = u64::from(p[0]) | u64::from(p[1]) << 32;
        if !self.mmu.switch_table(cx, p[3], ttbr0, p[2]) {
            return Err(Stop::Dead);
        }
        self.cp.answers.clear();
        self.cp.foreign_data = !self.uche.is_empty();
        // The engine refills its instruction cache whenever it likes, so
        // the microcode has to be reachable in every table.
        let request = Request {
            iova: self.pair(CP_SQE_INSTR_BASE_LO),
            access: Access::Execute,
            privileged: false,
            client: Client::Microcode,
        };
        self.reach(cx, request)?.map(|_| ()).ok_or(Stop::Dead)
    }
    fn enter(&mut self, op: u8, base: u64, size: u32) -> Step<Next> {
        let depth = self.cp.buffers.len();
        let chain = op == op::INDIRECT_BUFFER_CHAIN;
        if (chain && depth == 0) || (!chain && depth == 2) {
            self.cp_error(CpInt::CP_ILLEGAL_INSTR_ERROR.mask());
            return Err(Stop::Dead);
        }
        // IB_PRIV works only from the ring: a stream cannot elevate itself.
        let asked = size & 1 << 20 != 0;
        let privileged = self.cp.privileged() || (asked && depth == 0);
        if depth == 0 {
            if privileged || self.core(number(CP_MISC_CNTL)) & 1 != 0 {
                self.complain(Violation::PrivilegedUser);
            }
            if !self.cp.protected {
                self.complain(Violation::UserUnprotected);
            }
            if !self.protection().enabled() {
                self.complain(Violation::ProtectionNotProgrammed);
            }
            if self.cp.foreign_data {
                self.complain(Violation::CacheNotInvalidated);
            }
        }
        let buffer = Buffer {
            base,
            dwords: size & 0xf_ffff,
            at: 0,
            privileged,
        };
        Ok(if chain {
            Next::Chain(buffer)
        } else {
            Next::Call(buffer)
        })
    }
    fn where_am_i(&mut self, cx: &mut Ctx, shadow: u64, rptr: u32) -> Step {
        if self.cp.last_op == Some(op::CONTEXT_SWITCH_YIELD) {
            self.complain(Violation::YieldThenWhereAmI);
            self.cp_error(CpInt::CP_UCODE_ERROR.mask());
            return Ok(());
        }
        if !self.cp.in_ring() {
            // From a stream the write has the stream's own rights, so a
            // privileged shadow is out of its reach.
            let elevated = self.cp.privileged();
            return self.store(cx, &[(shadow, self.cp.rptr)], Client::User, elevated);
        }
        if self.mmu.user_writable(cx, shadow) {
            self.complain(Violation::ShadowNotPrivileged);
        }
        if self.active(Injection::ShadowLost) {
            return Ok(());
        }
        self.store(cx, &[(shadow, rptr)], Client::Shadow, true)
    }
    fn event(&mut self, cx: &mut Ctx, p: &[u32], client: Client, elevated: bool) -> Step {
        let kind = p[0] & 0xff;
        let from_ring = self.cp.in_ring();
        // Write back first: the timestamp says that the data is there.
        let shader = if kind == event::CACHE_FLUSH_TS {
            self.uche.unwritten()
        } else {
            Vec::new()
        };
        let color = if kind == event::CCU_FLUSH_COLOR_TS {
            self.ccu.unwritten()
        } else {
            Vec::new()
        };
        self.store(cx, &shader, Client::Uche, false)?;
        self.store(cx, &color, Client::Ccu, false)?;
        if let [_, lo, hi, value] = *p {
            let at = u64::from(lo) | u64::from(hi) << 32;
            let writer = if from_ring { Client::Fence } else { client };
            self.store(cx, &[(at, value)], writer, elevated)?;
        }
        let done = match kind {
            event::CACHE_FLUSH_TS => {
                self.uche.clean();
                RbbmInt0::CP_CACHE_FLUSH_TS
            }
            event::CCU_FLUSH_COLOR_TS => {
                self.ccu.clean();
                RbbmInt0::CP_CCU_FLUSH_COLOR_TS
            }
            event::CCU_FLUSH_DEPTH_TS => RbbmInt0::CP_CCU_FLUSH_DEPTH_TS,
            event::CCU_RESOLVE_TS => RbbmInt0::CP_CCU_RESOLVE_TS,
            event::RB_DONE_TS => RbbmInt0::CP_RB_DONE_TS,
            event::WT_DONE_TS => RbbmInt0::CP_WT_DONE_TS,
            event::CCU_INVALIDATE_COLOR => {
                self.ccu.clear();
                return Ok(());
            }
            event::CACHE_INVALIDATE => {
                self.uche.clear();
                self.cp.foreign_data = false;
                return Ok(());
            }
            _ => return Ok(()),
        };
        if p[0] & 1 << 31 != 0 {
            if from_ring && self.uche.dirty() {
                self.complain(Violation::FenceBeforeFlush);
            }
            self.raise(done.mask());
        }
        Ok(())
    }
}
