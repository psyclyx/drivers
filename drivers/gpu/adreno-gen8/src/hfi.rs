//! Messages between the host and the GMU firmware (`adreno_hfi.h`,
//! `adreno_gen8_hfi.c`): three rings in memory both sides see, and the
//! messages the bring-up sends.
//!
//! The headers of the rings share cache lines, and the host writes one word
//! of a line while the GMU writes its neighbour. So this memory has to be
//! coherent, or mapped uncached: maintenance cannot replace that.
use crate::{Fault, Invalid, Result};
use hw::{Barrier, DmaBuffer, Fence};

/// Bytes the queues need, in whole pages (`HFIMEM_SIZE`).
pub const BYTES: usize = (QUEUES + HEADERS * QUEUE_BYTES).next_multiple_of(0x1000);

/// Words of the table's header, and of each queue's.
const TABLE_WORDS: usize = 6;
const HEADER_WORDS: usize = 12;
/// `HFI_QUEUE_HDR_MAX`: room for the hardware scheduler's queues.
const HEADERS: usize = 17;
/// `HFI_QUEUE_OFFSET(0)`: after the headers, 16-byte aligned.
const QUEUES: usize = ((TABLE_WORDS + HEADERS * HEADER_WORDS) * 4).next_multiple_of(16);
const QUEUE_BYTES: usize = 4096;
/// Words in a queue.
const DEPTH: u32 = QUEUE_BYTES as u32 / 4;

/// Host to GMU.
const COMMANDS: usize = 0;
/// GMU to host: acknowledgements and errors.
const MESSAGES: usize = 1;
/// GMU to host: for the log.
const TRACE: usize = 2;

/// Words of a queue's header.
const START: usize = 1;
const TYPE: usize = 2;
const SIZE: usize = 3;
const READ: usize = 10;
const WRITE: usize = 11;

/// `HFI_MAX_MSG_SIZE`, in words, as far as this driver uses it.
pub const LONGEST: usize = 160;
/// `MAX_RCVD_SIZE`, in words.
const LONGEST_REPLY: usize = 35;
/// `0xFAFAFAFA`: fills messages up to four words.
pub(crate) const PADDING: u32 = 0xfafa_fafa;

/// Message numbers (`enum hfi_msg_type`).
pub mod id {
    /// `H2F_MSG_BW_VOTE_TBL`.
    pub const BUS_TABLE: u8 = 3;
    /// `H2F_MSG_ACD_TBL`.
    pub const ACD_TABLE: u8 = 7;
    /// `H2F_MSG_CLX_TBL`.
    pub const CLX_TABLE: u8 = 8;
    /// `H2F_MSG_START`.
    pub const START: u8 = 10;
    /// `H2F_MSG_FEATURE_CTRL`.
    pub const FEATURE: u8 = 11;
    /// `H2F_MSG_GET_VALUE`.
    pub const GET_VALUE: u8 = 12;
    /// `H2F_MSG_SET_VALUE`.
    pub const SET_VALUE: u8 = 13;
    /// `H2F_MSG_CORE_FW_START`.
    pub const CORE_START: u8 = 14;
    /// `H2F_MSG_TABLE`.
    pub const TABLE: u8 = 15;
    /// `F2H_MSG_MEM_ALLOC`.
    pub const MEMORY: u8 = 20;
    /// `H2F_MSG_GX_BW_PERF_VOTE`.
    pub const VOTE: u8 = 30;
    /// `H2F_MSG_PREPARE_SLUMBER`.
    pub const SLUMBER: u8 = 33;
    /// `F2H_MSG_ERR`.
    pub const ERROR: u8 = 100;
    /// `F2H_MSG_DEBUG`.
    pub const DEBUG: u8 = 101;
    /// `F2H_MSG_GMU_CNTR_REGISTER`.
    pub const COUNTER: u8 = 110;
    /// `F2H_MSG_GMU_CNTR_RELEASE`.
    pub const COUNTER_FREE: u8 = 111;
    /// `H2F_MSG_REGISTER_CONTEXT`.
    pub const REGISTER: u8 = 128;
    /// `H2F_MSG_UNREGISTER_CONTEXT`.
    pub const UNREGISTER: u8 = 129;
    /// `H2F_MSG_ISSUE_CMD`.
    pub const SUBMIT: u8 = 130;
    /// `H2F_MSG_ISSUE_CMD_RAW`.
    pub const PACKETS: u8 = 131;
    /// `F2H_MSG_TS_RETIRE`.
    pub const RETIRED: u8 = 133;
    /// `H2F_MSG_CONTEXT_POINTERS`.
    pub const POINTERS: u8 = 134;
    /// `F2H_MSG_CONTEXT_BAD`.
    pub const BAD: u8 = 150;
    /// `H2F_MSG_HW_FENCE_INFO`.
    pub const SIGNAL: u8 = 151;
    /// `H2F_MSG_ISSUE_SYNCOBJ`.
    pub const WAIT: u8 = 152;
    /// `F2H_MSG_SYNCOBJ_QUERY`.
    pub const QUESTION: u8 = 153;
    /// `F2H_MSG_PROCESS_TRACE`.
    pub const PROCESS_TRACE: u8 = 155;
    /// `F2H_MSG_PLATFORM_LA`.
    pub const PLATFORM: u8 = 200;
}

/// `HFI_FEATURE_ACD`.
pub const FEATURE_ACD: u32 = 12;
/// `HFI_FEATURE_BCL`.
pub const FEATURE_BCL: u32 = 11;
/// `HFI_FEATURE_IFPC`.
pub const FEATURE_IFPC: u32 = 9;
/// `HFI_FEATURE_MINBW`.
pub const FEATURE_MINBW: u32 = 20;
/// `HFI_FEATURE_CLX`.
pub const FEATURE_CLX: u32 = 21;
/// `HFI_FEATURE_IFF_PCLX`.
pub const FEATURE_IFF_PCLX: u32 = 32;
/// `HFI_FEATURE_HWSCHED`.
pub const FEATURE_SCHEDULER: u32 = 1;
/// `HFI_FEATURE_PREEMPTION`.
pub const FEATURE_PREEMPTION: u32 = 2;
/// `HFI_FEATURE_BAIL_OUT_TIMER`.
pub const FEATURE_LONG_STREAMS: u32 = 17;
/// `HFI_FEATURE_HW_FENCE`.
pub const FEATURE_FENCES: u32 = 25;
/// `HFI_VALUE_BIN_TIME`.
pub const VALUE_BIN_TIME: u32 = 117;
/// `HFI_VALUE_LOG_EVENT_ON`.
pub const VALUE_LOG_EVENT_ON: u32 = 112;
/// `HFI_VALUE_GMU_AB_VOTE`.
pub const VALUE_AB_VOTE: u32 = 122;
/// `HFI_TABLE_GPU_PERF`.
pub const TABLE_PERF: u32 = 1;
/// `HFI_TABLE_LIMITS_MITIGATION`.
pub const TABLE_LIMITS: u32 = 10;
/// `INVALID_DCVS_IDX`: leave a level as it is.
pub const KEEP: u32 = 0xff;
/// `INVALID_AB_VALUE`.
pub const KEEP_AVERAGE: u32 = 0xffff << 16;

/// A request, without its header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message {
    id: u8,
    /// It answers one of the firmware's.
    reply: bool,
    len: u8,
    words: [u32; LONGEST],
}

impl Message {
    /// An empty one.
    #[must_use]
    pub const fn new(id: u8) -> Self {
        Self {
            id,
            reply: false,
            // The header.
            len: 1,
            words: [0; LONGEST],
        }
    }

    /// With these words.
    ///
    /// # Panics
    ///
    /// If they are too many.
    #[must_use]
    pub fn with(mut self, words: &[u32]) -> Self {
        let at = usize::from(self.len);
        self.words[at..at + words.len()].copy_from_slice(words);
        self.len += words.len() as u8;
        self
    }

    /// Which message.
    #[must_use]
    pub const fn id(&self) -> u8 {
        self.id
    }

    /// What follows the header.
    #[must_use]
    pub fn body(&self) -> &[u32] {
        &self.words[1..usize::from(self.len)]
    }

    /// `struct hfi_feature_ctrl_cmd`.
    #[must_use]
    pub fn feature(feature: u32, data: u32) -> Self {
        Self::new(id::FEATURE).with(&[feature, 1, data])
    }

    /// `struct hfi_get_value_cmd`.
    #[must_use]
    pub fn get_value(kind: u32) -> Self {
        Self::new(id::GET_VALUE).with(&[kind, 0])
    }

    /// `struct hfi_set_value_cmd`.
    #[must_use]
    pub fn set_value(kind: u32, subtype: u32, data: u32) -> Self {
        Self::new(id::SET_VALUE).with(&[kind, subtype, data])
    }

    /// `struct hfi_clx_table_v2_cmd`.
    #[must_use]
    pub fn current_limits(domains: &[ClxDomain; 2]) -> Self {
        let table = Self::new(id::CLX_TABLE).with(&[2 << 16 | 1]);
        domains.iter().fold(table, |t, d| t.with(&d.0))
    }

    /// `struct hfi_table_cmd` with `struct hfi_limits_mit_tbl` rows.
    #[must_use]
    pub fn mitigations(rows: &[Mitigation]) -> Self {
        let table = Self::new(id::TABLE).with(&[0, TABLE_LIMITS, rows.len() as u32, 8]);
        rows.iter().fold(table, |t, r| t.with(&r.0))
    }

    /// `struct hfi_gx_bw_perf_vote_cmd`: change levels and wait until it is
    /// so. `bus` carries the average bandwidth in its upper half.
    #[must_use]
    pub fn vote(level: u32, bus: u32) -> Self {
        Self::new(id::VOTE).with(&[1, level, bus])
    }

    /// `struct hfi_prep_slumber_cmd`.
    #[must_use]
    pub fn slumber(level: u32, bus: u32) -> Self {
        Self::new(id::SLUMBER).with(&[bus, level])
    }

    /// `struct hfi_register_ctxt_cmd`: a context, by its number, in the
    /// space `ttbr0`. The SMMU reports `tag` with a fault.
    #[must_use]
    pub fn register(context: u32, flags: u32, ttbr0: u64, tag: u32) -> Self {
        let [lo, hi] = halves(ttbr0);
        Self::new(id::REGISTER).with(&[context, flags, lo, hi, tag, 0])
    }

    /// `struct hfi_context_pointers_cmd`: where the numbers of started and
    /// ended work go, and where the context's own queue is.
    #[must_use]
    pub fn pointers(context: u32, started: u64, ended: u64, queue: u32) -> Self {
        let ([s, s_hi], [e, e_hi]) = (halves(started), halves(ended));
        // No record of the user's, no profile.
        Self::new(id::POINTERS).with(&[context, s, s_hi, e, e_hi, 0, 0, 1, queue, 0])
    }

    /// `struct hfi_unregister_ctxt_cmd`: once the work numbered `last` has
    /// ended.
    #[must_use]
    pub fn unregister(context: u32, last: u32) -> Self {
        Self::new(id::UNREGISTER).with(&[context, last])
    }

    /// `struct hfi_hw_fence_info`: signal the fence `handle` when the work
    /// numbered `ts` of a context has ended. `owner` is the context the
    /// fence was made with.
    #[must_use]
    pub fn signal(context: u32, owner: u64, ts: u32, handle: u32) -> Self {
        let [lo, hi] = halves(owner);
        // No error, no flags.
        Self::new(id::SIGNAL).with(&[0, context, 0, lo, hi, ts, 0, 0, 0, handle, 0])
    }

    /// `struct hfi_syncobj_query_cmd`: of what the context waits for under
    /// this number, these are signalled.
    #[must_use]
    pub fn signalled(context: u32, wait: u32, which: u32) -> Self {
        Self::new(id::QUESTION).with(&[0, context, wait, which, 0, 0, 0])
    }

    /// `struct hfi_mem_alloc_reply_cmd`.
    #[must_use]
    pub fn memory(request: &MemoryRequest, gmu: u32, gpu: u64) -> Self {
        let r = request;
        let [lo, hi] = halves(gpu);
        // The handle that comes back says that it worked.
        let mut m = Self::new(id::MEMORY).with(&[
            r.header, lo, hi, r.flags, r.kind, r.handle, r.handle, gmu, r.bytes, r.align,
        ]);
        m.reply = true;
        m
    }

    /// `struct hfi_gmu_cntr_register_reply_cmd` that says there is none.
    #[must_use]
    pub fn no_counter(header: u32, group: u32, countable: u32) -> Self {
        let mut m = Self::new(id::COUNTER).with(&[header, group, countable, 0, 0]);
        m.reply = true;
        m
    }
}

/// The current limit of one rail (`struct clx_domain_v2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClxDomain([u32; 6]);

impl ClxDomain {
    /// `CLX_DATA(60, phases, 1, 1)`, urgent mode 1, `budget`.
    #[must_use]
    pub const fn new(phases: u32, budget: u32) -> Self {
        let data0 = 1 << 29 | 1 << 28 | phases << 22 | 60 << 16;
        Self([data0, 0, 0, 1, 0, budget])
    }
}

/// What to do about a current limit (`struct hfi_limits_mit_tbl`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mitigation([u32; 8]);

impl Mitigation {
    /// `GMU_MIT_IFF`.
    pub const IFF: u32 = 0;
    /// `GMU_MIT_PCLX`.
    pub const PCLX: u32 = 1;
    /// `GMU_GX_DOMAIN`.
    pub const GX: u32 = 0;
    /// `GMU_MX_DOMAIN`.
    pub const MX: u32 = 1;

    /// One row.
    #[must_use]
    pub const fn new(feature: u32, rail: u32, on: bool, sid: u32, time: u32, limit: u32) -> Self {
        Self([feature | rail << 8, on as u32, 0, 0, 0, sid, time, limit])
    }
}

const fn halves(v: u64) -> [u32; 2] {
    [v as u32, (v >> 32) as u32]
}

/// `struct hfi_mem_alloc_cmd`: the firmware wants memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MemoryRequest {
    /// Its header, which the answer names.
    pub header: u32,
    /// `HFI_MEMFLAG_*`.
    pub flags: u32,
    /// `enum hfi_mem_kind`.
    pub kind: u32,
    /// The firmware's name for it. With `kind` it names the memory for good.
    pub handle: u32,
    /// Bytes.
    pub bytes: u32,
    /// Powers of two: of the address in bits 0 to 7, of the size in 8 to 15.
    pub align: u32,
}

/// Work the firmware names: a context and a number (`struct fault_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Culprit {
    /// The context's number. 0 is nobody.
    pub context: u32,
    /// `policy`.
    pub policy: u32,
    /// The work's number.
    pub ts: u32,
}

/// `struct hfi_context_bad_cmd`: something went wrong with a context.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Bad {
    /// Its header.
    pub header: u32,
    /// What ran on the graphics queue.
    pub graphics: Culprit,
    /// What ran on the compute queue.
    pub compute: Culprit,
    /// `GMU_GPU_*` and `GMU_CP_*`, from 600.
    pub error: u32,
    /// `PAYLOAD_FAULT_REGS`: refused opcode, refused register and hardware
    /// status of BR, BV and the compute queue. 0 where nothing was said.
    pub registers: [u32; 9],
    /// `KEY_GPU_RESET_POLICY`. 0 if nothing was said.
    pub reset: u32,
}

impl Bad {
    /// `GMU_GPU_SW_HANG`: a stream ran for longer than it may.
    pub const TOO_LONG: u32 = 603;
    /// `GMU_GPU_SW_FUSE_VIOLATION`.
    pub const FUSE: u32 = 621;
    /// `GMU_SYNCOBJ_TIMEOUT_ERROR`: a wait for others does not end. The
    /// number is that of the wait.
    pub const WAIT: u32 = 630;

    pub(crate) const fn is_wait(&self) -> bool {
        self.error == Self::WAIT
    }

    /// Does the GPU need a reset? The others are for the log
    /// (`adreno_hwsched_log_nonfatal_gpu_fault()`).
    #[must_use]
    pub const fn is_fatal(&self) -> bool {
        !matches!(self.error, 650 | 651 | 652 | 654 | 655)
    }

    /// Would Linux refuse the context's work from here on
    /// (`adreno_drawctxt_set_guilty()`)?
    #[must_use]
    pub const fn condemns(&self) -> bool {
        matches!(self.error, Self::TOO_LONG | Self::FUSE)
    }

    /// Take the sections of `payload`, each a type and a length in words
    /// followed by pairs.
    fn read(mut self, len: u32, word: impl Fn(u32) -> u32) -> Self {
        let mut at = 9;
        while at < len {
            let head = word(at);
            let (kind, words) = (head & 0xffff, head >> 16);
            at += 1;
            let end = (at + words).min(len);
            while at + 1 < end {
                let (key, value) = (word(at), word(at + 1));
                match (kind, key) {
                    (1, 1..=9) => self.registers[key as usize - 1] = value,
                    (4, 1) => self.reset = value,
                    _ => {}
                }
                at += 2;
            }
            at = end;
        }
        self
    }
}

/// Something the GMU sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Incoming {
    /// The answer to a request.
    Ack(Ack),
    /// `F2H_MSG_ERR`: the firmware gives up.
    Error {
        /// `error_code`.
        code: u32,
    },
    /// `F2H_MSG_DEBUG`.
    Debug {
        /// What it is about.
        kind: u32,
        /// When.
        time: u32,
        /// What it says.
        data: u32,
    },
    /// `F2H_MSG_MEM_ALLOC`.
    Memory(MemoryRequest),
    /// `F2H_MSG_GMU_CNTR_REGISTER`: it wants a performance counter.
    Counter {
        /// Its header, which the answer names.
        header: u32,
        /// Which group.
        group: u32,
        /// What to count.
        countable: u32,
    },
    /// `F2H_MSG_TS_RETIRE`: work has ended. Memory says so too, and it is
    /// memory that counts.
    Retired {
        /// The context's number.
        context: u32,
        /// The work's.
        ts: u32,
    },
    /// `F2H_MSG_CONTEXT_BAD`.
    Bad(Bad),
    /// `F2H_MSG_SYNCOBJ_QUERY`: have these been signalled?
    Question {
        /// The context's number.
        context: u32,
        /// The wait's.
        wait: u32,
        /// A bit for each fence of it. No wait here has more than 32.
        asked: u32,
    },
    /// `F2H_MSG_PLATFORM_LA`.
    Platform {
        /// 0 asks for another clock of the GMU's.
        subtype: u32,
        /// Which: 1 is the slowest.
        value: u32,
    },
    /// A message this driver does not know.
    Other {
        /// Its number.
        id: u8,
    },
}

/// `struct pending_cmd::results`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ack {
    /// Header of the request.
    pub request: u32,
    /// The result, or a value.
    pub result: u32,
    /// An error code, from protocols newer than 4.
    pub error: u32,
}

pub(crate) const fn header(id: u8, len: u8, seq: u32) -> u32 {
    id as u32 | (len as u32) << 8 | (seq & 0xfff) << 20
}

/// The part of a header that names a request: the firmware may set the
/// record bit in what it returns (`CMP_HFI_ACK_HDR()`).
const fn name(header: u32) -> u32 {
    header & !(1 << 19)
}

/// The three rings.
#[derive(Debug)]
pub struct Queues<D> {
    mem: D,
    seq: u32,
    /// The index this side moves, per queue. What memory says of it is not
    /// read back.
    mine: [u32; 3],
    /// Messages for the scheduler that came while an answer was awaited.
    late: [Option<Incoming>; LATE],
}

/// The most contexts that can be closing.
pub(crate) const CLOSING: usize = 8;
/// The most requests whose answers nobody waits for, one message about a
/// bad context, and some questions.
const LATE: usize = CLOSING + crate::sched::SIGNALS + 8;

const fn field(queue: usize, word: usize) -> usize {
    (TABLE_WORDS + queue * HEADER_WORDS + word) * 4
}
const fn slot(queue: usize, index: u32) -> usize {
    QUEUES + queue * QUEUE_BYTES + (index % DEPTH) as usize * 4
}

impl<D: DmaBuffer> Queues<D> {
    /// Lay the rings out (`init_queues()`). The GMU will see `mem` at `va`.
    pub fn new(mut mem: D, va: u32) -> core::result::Result<Self, (crate::Error, D)> {
        if mem.len() < BYTES || !mem.bus_addr().is_aligned(0x1000) {
            let have = mem.len();
            return Err((Invalid::Buffer { need: BYTES, have }.into(), mem));
        }
        mem.zero(0, BYTES);
        let table = [
            0,
            (TABLE_WORDS + HEADERS * HEADER_WORDS) as u32,
            TABLE_WORDS as u32,
            HEADER_WORDS as u32,
            3,
            3,
        ];
        for (i, w) in table.into_iter().enumerate() {
            mem.write_u32_le(i * 4, w);
        }
        // `HFI_CMD_PRI`, `HFI_MSG_PRI`, `HFI_DBG_PRI`.
        for (q, priority) in [10u32, 10, 40].into_iter().enumerate() {
            mem.write_u32_le(field(q, 0), 1);
            mem.write_u32_le(field(q, START), va + slot(q, 0) as u32);
            mem.write_u32_le(field(q, TYPE), q as u32 | priority << 8);
            mem.write_u32_le(field(q, SIZE), DEPTH);
        }
        mem.sync_for_device(0, BYTES);
        Ok(Self {
            mem,
            seq: 0,
            mine: [0; 3],
            late: [None; LATE],
        })
    }

    /// Empty the rings. The GMU must be in reset (`a6xx_hfi_stop()`).
    pub fn reset(&mut self) {
        self.mine = [0; 3];
        self.late = [None; LATE];
        for q in 0..3 {
            self.mem.write_u32_le(field(q, READ), 0);
            self.mem.write_u32_le(field(q, WRITE), 0);
            self.mem.sync_for_device(field(q, READ), 8);
        }
    }

    /// Where they are.
    #[must_use]
    pub fn memory(&self) -> &D {
        &self.mem
    }

    /// Give the memory back.
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.mem
    }

    /// The other side's index.
    fn theirs(&self, queue: usize, word: usize) -> Result<u32> {
        let at = field(queue, word);
        self.mem.sync_for_cpu(at, 4);
        let index = self.mem.read_u32_le(at);
        // Messages start at multiples of four.
        if index >= DEPTH || !index.is_multiple_of(4) {
            return Err(Fault::MessageQueue { index }.into());
        }
        Ok(index)
    }

    /// Put a request in the ring and return its header, by which its answer
    /// names it. The GMU does not know of it before the doorbell.
    pub fn send<B: Barrier + ?Sized>(&mut self, b: &B, message: &Message) -> Result<u32> {
        let read = self.theirs(COMMANDS, READ)?;
        let write = self.mine[COMMANDS];
        let need = u32::from(message.len).next_multiple_of(4);
        let free = DEPTH - (write + DEPTH - read) % DEPTH;
        if free <= need {
            return Err(Fault::MessageQueue { index: read }.into());
        }
        self.seq = self.seq.wrapping_add(1);
        let kind = u32::from(message.reply) << 16;
        let header = header(message.id, message.len, self.seq) | kind;
        for i in 0..need {
            let word = match i {
                0 => header,
                i if i < u32::from(message.len) => message.words[i as usize],
                _ => PADDING,
            };
            let at = slot(COMMANDS, write + i);
            self.mem.write_u32_le(at, word);
            self.mem.sync_for_device(at, 4);
        }
        // The message before the index that announces it.
        b.fence(Fence::DmaWrite);
        let next = (write + need) % DEPTH;
        self.mine[COMMANDS] = next;
        self.mem.write_u32_le(field(COMMANDS, WRITE), next);
        self.mem.sync_for_device(field(COMMANDS, WRITE), 4);
        // And that before the doorbell.
        b.fence(Fence::DmaWrite);
        Ok(header)
    }

    /// The next message for the caller of a request.
    pub fn receive<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Incoming>> {
        self.take(b, MESSAGES)
    }

    /// Put a message aside for [`next`](Self::next). Of bad contexts the first
    /// one counts, as the others may follow from it.
    pub(crate) fn keep(&mut self, m: Incoming) {
        let bad = |m: &Incoming| matches!(m, Incoming::Bad(b) if b.is_fatal());
        if bad(&m) && self.late.iter().flatten().any(bad) {
            return;
        }
        if let Some(free) = self.late.iter_mut().find(|l| l.is_none()) {
            *free = Some(m);
        }
    }

    /// The next message for the scheduler: one put aside, or a new one.
    pub(crate) fn next<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Incoming>> {
        if let Some(m) = self.late.iter_mut().find_map(Option::take) {
            return Ok(Some(m));
        }
        self.receive(b)
    }

    /// The next message for the log.
    pub fn trace<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Incoming>> {
        self.take(b, TRACE)
    }

    /// `gen8_hfi_queue_read()`.
    fn take<B: Barrier + ?Sized>(&mut self, b: &B, queue: usize) -> Result<Option<Incoming>> {
        let write = self.theirs(queue, WRITE)?;
        let read = self.mine[queue];
        if read == write {
            return Ok(None);
        }
        // The index before the message it announces.
        b.fence(Fence::DmaRead);
        let word = |i: u32| {
            let at = slot(queue, read + i);
            self.mem.sync_for_cpu(at, 4);
            self.mem.read_u32_le(at)
        };
        let header = word(0);
        let len = header >> 8 & 0xff;
        let there = (write + DEPTH - read) % DEPTH;
        let aligned = len.next_multiple_of(4);
        // `HFI_MAX_MSG_SIZE` for this one.
        let longest = if header as u8 == id::BAD {
            255
        } else {
            LONGEST_REPLY
        };
        if len == 0 || len as usize > longest || aligned > there {
            return Err(Fault::MessageQueue { index: read }.into());
        }
        // A word that the message does not have reads as 0.
        let word = |i: u32| if i < len { word(i) } else { 0 };
        let incoming = match (header >> 16 & 7, header as u8) {
            (1, _) => Incoming::Ack(Ack {
                request: word(1),
                result: word(2),
                error: word(3),
            }),
            (_, id::ERROR) => Incoming::Error { code: word(1) },
            (_, id::DEBUG) => Incoming::Debug {
                kind: word(1),
                time: word(2),
                data: word(3),
            },
            (_, id::MEMORY) => Incoming::Memory(MemoryRequest {
                header,
                flags: word(4),
                kind: word(5),
                handle: word(7),
                bytes: word(9),
                // The old layout has no such word.
                align: if word(1) == 0 { 0 } else { word(10) },
            }),
            (_, id::COUNTER) => Incoming::Counter {
                header,
                group: word(1),
                countable: word(2),
            },
            (_, id::RETIRED) => Incoming::Retired {
                context: word(1),
                ts: word(2),
            },
            (_, id::BAD) => {
                let culprit = |i| Culprit {
                    context: word(i),
                    policy: word(i + 1),
                    ts: word(i + 2),
                };
                let bad = Bad {
                    header,
                    graphics: culprit(2),
                    compute: culprit(5),
                    error: word(8),
                    ..Bad::default()
                };
                Incoming::Bad(bad.read(len, word))
            }
            (_, id::QUESTION) => Incoming::Question {
                context: word(2),
                wait: word(3),
                asked: word(4),
            },
            (_, id::PLATFORM) => Incoming::Platform {
                subtype: word(1),
                value: word(2),
            },
            (_, id) => Incoming::Other { id },
        };
        // The message has been read before its place is given away.
        b.fence(Fence::Full);
        let next = (read + aligned) % DEPTH;
        self.mine[queue] = next;
        self.mem.write_u32_le(field(queue, READ), next);
        self.mem.sync_for_device(field(queue, READ), 4);
        // The GMU learns of the room before it is asked for anything else.
        b.fence(Fence::DmaWrite);
        Ok(Some(incoming))
    }
}

impl Ack {
    /// Does it answer the request with this header?
    #[must_use]
    pub const fn answers(&self, header: u32) -> bool {
        name(self.request) == name(header)
    }

    /// Success, for messages whose result is an error code
    /// (`gen8_hfi_send_generic_req()`).
    pub fn done(&self) -> Result<u32> {
        if self.result == 0 {
            Ok(0)
        } else {
            Err(self.refused())
        }
    }

    /// Success, for messages whose answer has an error code of its own if
    /// the protocol is new enough (`gen8_hfi_send_generic_req_v5()`).
    pub fn value(&self, minor: u32) -> Result<u32> {
        if minor <= 4 {
            return self.done();
        }
        match self.error {
            0 => Ok(self.result),
            // `GMU_ERROR_NO_ENTRY`.
            8 => Err(crate::Unsupported::Message {
                id: self.request as u8,
            }
            .into()),
            _ => Err(self.refused()),
        }
    }

    fn refused(&self) -> crate::Error {
        Fault::Refused {
            id: self.request as u8,
            result: self.result,
            error: self.error,
        }
        .into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{BusAddr, NopHal};
    use proptest::prelude::*;
    extern crate std;
    use std::vec::Vec;

    fn queues() -> Queues<HostDma<Vec<u8>>> {
        Queues::new(
            HostDma::new(std::vec![0; BYTES], BusAddr(0x1000)),
            0x6000_4000,
        )
        .unwrap()
    }

    /// The GMU's side of a queue.
    fn put(q: &mut Queues<HostDma<Vec<u8>>>, queue: usize, words: &[u32]) {
        let mut at = q.mem.read_u32_le(field(queue, WRITE));
        for i in 0..words.len().next_multiple_of(4) {
            let w = words.get(i).copied().unwrap_or(PADDING);
            q.mem.write_u32_le(slot(queue, at), w);
            at = (at + 1) % DEPTH;
        }
        q.mem.write_u32_le(field(queue, WRITE), at);
    }

    #[test]
    fn the_layout_is_the_vendors() {
        assert_eq!((QUEUES, field(0, 0), field(16, WRITE)), (848, 24, 836));
        let q = queues();
        let words: Vec<_> = (0..18).map(|i| q.mem.read_u32_le(i * 4)).collect();
        assert_eq!(words[..6], [0, 210, 6, 12, 3, 3]);
        assert_eq!(words[6..10], [1, 0x6000_4350, 0xa00, 1024]);
        assert_eq!(q.mem.read_u32_le(field(2, START)), 0x6000_6350);
        assert_eq!(q.mem.read_u32_le(field(2, TYPE)), 0x2802);
    }

    #[test]
    fn a_request_and_its_answer() {
        let (mut q, b) = (queues(), NopHal);
        let h = q.send(&b, &Message::feature(9, 0x1680)).unwrap();
        assert_eq!(h, 0x0010_040b);
        let sent: Vec<_> = (0..4).map(|i| q.mem.read_u32_le(slot(0, i))).collect();
        assert_eq!(sent, [h, 9, 1, 0x1680]);
        assert_eq!(q.receive(&b).unwrap(), None);
        put(&mut q, MESSAGES, &[0x0001_0400, h | 1 << 19, 7, 0]);
        let Some(Incoming::Ack(a)) = q.receive(&b).unwrap() else {
            panic!()
        };
        assert!(a.answers(h) && !a.answers(h + (1 << 20)));
        assert_eq!(a.value(5), Ok(7));
        assert!(a.value(4).is_err());
        put(&mut q, MESSAGES, &[0x0000_0264, 0xdead]);
        assert_eq!(
            q.receive(&b).unwrap(),
            Some(Incoming::Error { code: 0xdead })
        );
        assert_eq!(q.receive(&b).unwrap(), None);
    }

    #[test]
    fn a_bad_context() {
        let (mut q, b) = (queues(), NopHal);
        let mut words = [0; 40];
        words[..9].copy_from_slice(&[0x2896, 1, 3, 0, 77, 9, 0, 5, 604]);
        // An opcode, a key that nobody knows, then the reset policy, and a
        // section that claims more than is there.
        words[9..14].copy_from_slice(&[4 << 16 | 1, 1, 0x48, 99, 1]);
        words[14..17].copy_from_slice(&[2 << 16 | 4, 1, 2]);
        words[17..20].copy_from_slice(&[0xffff << 16 | 1, 9, 6]);
        put(&mut q, MESSAGES, &words);
        let Some(Incoming::Bad(bad)) = q.receive(&b).unwrap() else {
            panic!()
        };
        let who = |context, ts| Culprit {
            context,
            policy: 0,
            ts,
        };
        assert_eq!((bad.graphics, bad.compute), (who(3, 77), who(9, 5)));
        assert_eq!((bad.error, bad.reset), (604, 2));
        assert_eq!(bad.registers, [0x48, 0, 0, 0, 0, 0, 0, 0, 6]);
        assert!(bad.is_fatal() && !bad.condemns());
        // The first fatal one counts, and what is put aside comes first.
        q.keep(Incoming::Bad(bad));
        q.keep(Incoming::Bad(Bad { error: 601, ..bad }));
        q.keep(Incoming::Bad(Bad { error: 650, ..bad }));
        put(&mut q, MESSAGES, &[0x385, 1, 2]);
        assert_eq!(q.next(&b), Ok(Some(Incoming::Bad(bad))));
        let last = q.next(&b).unwrap();
        assert!(matches!(last, Some(Incoming::Bad(b)) if b.error == 650));
        let end = Incoming::Retired { context: 1, ts: 2 };
        assert_eq!(q.next(&b), Ok(Some(end)));
        assert_eq!(q.next(&b), Ok(None));
    }

    #[test]
    fn a_wish_for_memory() {
        let (mut q, b) = (queues(), NopHal);
        let asked = [0x0010_0b14, 1, 0, 0, 0x209, 1, 2, 3, 4, 0x1000, 20];
        put(&mut q, MESSAGES, &asked);
        let Some(Incoming::Memory(r)) = q.receive(&b).unwrap() else {
            panic!()
        };
        assert_eq!((r.flags, r.kind, r.handle), (0x209, 1, 3));
        assert_eq!((r.bytes, r.align), (0x1000, 20));
        let m = Message::memory(&r, 0x6000_0000, 0x1_2345_6000);
        assert_eq!(q.send(&b, &m).unwrap(), 0x0011_0b14);
        let sent: Vec<_> = (1..11).map(|i| q.mem.read_u32_le(slot(0, i))).collect();
        let want = [
            asked[0],
            0x2345_6000,
            1,
            0x209,
            1,
            3,
            3,
            0x6000_0000,
            0x1000,
            20,
        ];
        assert_eq!(sent, want);
        // The layout before this one has no alignment.
        put(
            &mut q,
            MESSAGES,
            &[0x0a14, 0, 0, 0, 1, 1, 2, 3, 4, 0x1000, 9, 9],
        );
        let old = q.receive(&b).unwrap();
        assert!(matches!(old, Some(Incoming::Memory(r)) if r.align == 0));
    }

    #[test]
    fn a_broken_ring_is_a_fault() {
        let b = NopHal;
        for (write, header) in [(1024, 0), (3, 0), (4, 0), (4, 0x0500), (64, 0x2400)] {
            let mut q = queues();
            q.mem.write_u32_le(slot(MESSAGES, 0), header);
            q.mem.write_u32_le(field(MESSAGES, WRITE), write);
            assert!(q.receive(&b).is_err(), "{write} {header:#x}");
        }
        // A GMU that does not read.
        let mut q = queues();
        let m = Message::new(id::BUS_TABLE).with(&[0; 159]);
        for _ in 0..6 {
            q.send(&b, &m).unwrap();
        }
        assert!(q.send(&b, &m).is_err());
    }

    proptest! {
        /// Whatever is in the memory: no panic, and the reader ends.
        #[test]
        fn any_memory(words in proptest::collection::vec((0..(BYTES / 4), any::<u32>()), 0..64), w in 0..1024u32) {
            let (mut q, b) = (queues(), NopHal);
            for (at, v) in words {
                q.mem.write_u32_le(at * 4, v);
            }
            q.mem.write_u32_le(field(MESSAGES, WRITE), w);
            for _ in 0..DEPTH {
                if !matches!(q.receive(&b), Ok(Some(_))) {
                    break;
                }
            }
            prop_assert!(!matches!(q.receive(&b), Ok(Some(_))));
        }

        #[test]
        fn messages_arrive_whole(sizes in proptest::collection::vec(0usize..159, 1..40)) {
            let (mut q, b) = (queues(), NopHal);
            for n in sizes {
                let body: Vec<u32> = (0..n as u32).collect();
                let at = q.mine[0];
                let h = q.send(&b, &Message::new(3).with(&body)).unwrap();
                prop_assert_eq!(q.mem.read_u32_le(slot(0, at)), h);
                for (i, w) in body.iter().enumerate() {
                    prop_assert_eq!(q.mem.read_u32_le(slot(0, at + 1 + i as u32)), *w);
                }
                let write = q.mem.read_u32_le(field(0, WRITE));
                q.mem.write_u32_le(field(0, READ), write);
            }
        }
    }
}
