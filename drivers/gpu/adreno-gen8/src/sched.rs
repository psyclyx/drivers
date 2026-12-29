//! The other way to submit: contexts the GMU knows, each with a queue of its
//! own, and the firmware decides what runs when
//! (`adreno_gen8_hwsched_hfi.c`, `adreno_hwsched.c`).
//!
//! The firmware writes the ring, switches address spaces, preempts, watches
//! for hangs and takes the core's interrupts. The host hands work over as a
//! message in memory and one doorbell.
//!
//! # When work is done
//!
//! Each context numbers its work. When a piece starts and when it ends, the
//! ring stores its number in a page that streams cannot write. As with
//! [`Queue`](crate::Queue) that word is the witness, and the message
//! that the firmware sends beside it is only a reason to look.
//!
//! # After a failure
//!
//! The firmware names the context and the number. It loses its contexts with
//! its power, so [`settle`](Scheduler::settle) sorts out what had ended, and
//! [`Controller::resume`](crate::Controller::resume) registers the contexts
//! again and hands the rest over in the old order.
//!
//! # Memory the firmware asks for
//!
//! At its first start it asks for rings, scratch pages and preemption
//! records. [`Provider`] finds and maps them. At later starts it asks again
//! and gets the same ones.
mod fences;

#[cfg(kani)]
pub(crate) use fences::passed;
pub use fences::{AFTER, Dependency, FencePages, Query, SIGNALS, Signal, Signalled};

use crate::chip::{Chip, Pipe};
use crate::fw::{self, Range};
use crate::gmu::{Gmu, Mapping};
use crate::hfi::{self, Bad, CLOSING, Incoming, MemoryRequest, Message, id};
use crate::queue::{self, Completion, Global, Outcome, PAGE, SPAN, Stream, Table};
use crate::regs;
use crate::sqe::{Microcode, Record};
use crate::{Error, Fault as DeviceFault, Invalid, Result};
use core::future::Future;
use core::time::Duration;
use gpu::{Counter, Fault, Point, Timeline};
use hw::time::{Instant, ms};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio};
use iommu::prot::Prot;

/// Bytes of the page with everyone's numbers (`KGSL_MEMSTORE_SIZE`).
pub const MEMSTORE_BYTES: usize = 8 * PAGE;
/// Bytes of the parameters for the firmware, and of its trace buffer behind
/// them (`GMU_VRB_SIZE`, `GMU_TRACE_SIZE`).
pub const PARAMETER_BYTES: usize = PAGE + TRACE_BYTES;
const TRACE_BYTES: usize = 0x4000;
/// The most pieces of memory the firmware may ask for
/// (`adreno_hwsched::mem_alloc_table`).
pub const REQUESTS: usize = 32;

/// `struct kgsl_devmemstore`: bytes per context, and the two words used.
const SLOT: usize = 40;
const STARTED: usize = 0;
const ENDED: usize = 8;
/// Where the pages lie from the globals' base, as [`Queue`](crate::Queue)
/// has them. The numbers take the place of the ring.
const RESTORE: u64 = 0x9000;
const UCODE: u64 = 0x1_0000;

/// `struct gmu_context_queue_header`, in words.
const HEADER: usize = 12;
const START: usize = 1;
const SIZE: usize = 2;
/// `out_fence_ts`: the last fence signalled.
const SIGNALLED: usize = 3;
/// `sync_obj_ts`: the last wait that is over.
const SYNCED: usize = 4;
const READ: usize = 5;
const WRITE: usize = 6;
/// The firmware's memory for the context's fences, and its bytes.
const FENCES: usize = 7;
const FENCES_SIZE: usize = 8;
/// Words of a context's queue.
pub(crate) const DEPTH: u32 = (PAGE / 4 - HEADER) as u32;

/// `enum gmu_vrb_idx`.
const PARAMETERS: usize = 0;
const TRACE: usize = 2;
const FENCE_ENTRIES: usize = 3;
const LONG_COMPUTE: usize = 4;
/// Preemptions: all, and those at the end of a submission, a bin and a draw.
const PREEMPTIONS: usize = 5;
const RECORD: usize = 10;
const RECORD_AQE: usize = 11;
const RECORD_GMEM: usize = 12;

/// `HFI_MEMKIND_MMIO_IPC_CORE`: a [`Want`] of [`Source::Ipc`].
pub const KIND_IPC: u32 = 19;
/// `HFI_MEMKIND_MEMSTORE`: a [`Want`] of [`Source::Own`].
pub const KIND_MEMSTORE: u32 = 22;
/// `HFI_MEMKIND_HW_FENCE`: a [`Want`] of [`Source::Fences`].
pub const KIND_FENCES: u32 = 23;
/// `HFI_MEMKIND_MAX`.
const KINDS: u32 = 30;

/// `HFI_MEMFLAG_*`.
mod flag {
    pub(super) const GPU: u32 = 1 << 0;
    pub(super) const GPU_PRIV: u32 = 1 << 1;
    pub(super) const GPU_WRITE: u32 = 1 << 2;
    pub(super) const GMU: u32 = 1 << 3;
    pub(super) const GMU_PRIV: u32 = 1 << 4;
    pub(super) const GMU_WRITE: u32 = 1 << 5;
    pub(super) const GMU_CACHED: u32 = 1 << 7;
    pub(super) const CLEARED: u32 = 1 << 9;
    pub(super) const SECURE: u32 = 1 << 12;
}

/// `HFI_CTXT_FLAG_NOTIFY`: tell the host when work has ended.
const NOTIFY: u32 = 1 << 5;
/// `CMDBATCH_EOF`.
const FRAME_END: u32 = 1 << 8;

/// The memory a [`Scheduler`] lives in. Page aligned, whole pages. As with
/// [`GmuPages`](crate::GmuPages), both sides write words of the last two next
/// to each other: uncached on the host, or coherent.
#[derive(Debug)]
pub struct SchedulerPages<D, const C: usize> {
    /// [`MEMSTORE_BYTES`]: numbers of started and ended work.
    pub memstore: D,
    /// One page: registers the microcode restores.
    pub restore: D,
    /// The microcode, rounded up to pages.
    pub microcode: D,
    /// [`PARAMETER_BYTES`].
    pub parameters: D,
    /// One page for each context.
    pub contexts: [D; C],
    /// For hardware fences, if the fence driver has registered the GPU.
    pub fences: Option<FencePages<D>>,
}

/// What the firmware asks the host to find.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Want {
    /// `enum hfi_mem_kind`. For the log.
    pub kind: u32,
    /// Bytes, in whole pages.
    pub bytes: usize,
    /// Where it comes from.
    pub source: Source,
    /// Map it for the GMU here.
    pub gmu: Option<GmuPlace>,
    /// Map it in every address space here, next to the globals.
    pub gpu: Option<GpuPlace>,
}

/// Where the memory of a [`Want`] comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// New memory, for the driver to clear and keep.
    New,
    /// New memory that only secure work reaches
    /// (`KGSL_MEMFLAGS_SECURE`). The driver does not touch it.
    Protected,
    /// Pages the driver has already.
    Own(BusAddr),
    /// The fence driver's memory, [`FencePages::at`].
    Fences(BusAddr),
    /// The registers of the interprocessor interrupt controller, `qcom,ipc-core`
    /// in the device tree.
    Ipc,
}

/// Where the GMU looks for something.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GmuPlace {
    /// Its address there.
    pub va: u32,
    /// Who may do what.
    pub prot: Prot,
}

/// Where the GPU looks for something.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GpuPlace {
    /// Its address in every space.
    pub va: u64,
    /// Who may do what.
    pub prot: Prot,
}

/// Memory for the firmware.
pub trait Provider<D> {
    /// Find what `want` describes and map it. `Some` for [`Source::New`],
    /// and `None` for everything else.
    ///
    /// It stays mapped until [`Scheduler::into_buffers`]. Address spaces made
    /// later have to map what has a [`gpu`](Want::gpu) place too:
    /// [`Scheduler::globals`] has it, unless it is protected.
    fn provide(
        &mut self,
        want: &Want,
    ) -> impl Future<Output = core::result::Result<Option<D>, crate::Refused>>;
}

/// A piece of memory the firmware has.
#[derive(Debug)]
pub struct Grant<D> {
    /// What it is.
    pub want: Want,
    /// The memory, if the driver keeps it.
    pub mem: Option<D>,
    handle: u32,
    /// The firmware wants it cleared before each start.
    cleared: bool,
}

/// How a context wants to be run (`HFI_CTXT_FLAG_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Options {
    /// 0 to 15, 0 first. Four each share a ring, and work preempts only the
    /// work of another ring.
    pub priority: u8,
    /// Let its work run for as long as it wants
    /// (`HFI_CTXT_FLAG_NO_FAULT_TOLERANCE`).
    pub patient: bool,
    /// Which library it is for.
    pub kind: Kind,
}

/// `HFI_CTXT_FLAG_TYPE_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Not said.
    Any = 0,
    /// OpenGL.
    Gl = 1,
    /// OpenCL.
    Cl = 2,
    /// Vulkan.
    Vulkan = 5,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            // KGSL_CONTEXT_PRIORITY_MED
            priority: 8,
            patient: false,
            kind: Kind::Any,
        }
    }
}

impl Options {
    pub(crate) const fn flags(self) -> u32 {
        NOTIFY
            | (self.priority as u32) << 12
            | (self.kind as u32) << 20
            | if self.patient { 1 << 9 } else { 0 }
    }
    /// `KGSL_CTX_PRI_TO_RB_LEVEL()`.
    pub(crate) const fn level(self) -> u8 {
        self.priority / 4
    }
}

/// A context the caller has opened. Good until
/// [`Event::Closed`] names it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Context {
    slot: u16,
    /// So that an old handle does not name the slot's next user.
    turn: u32,
}

/// What [`Scheduler::service`] found. Only
/// [`Failed`](Self::Failed) and [`Asked`](Self::Asked) need an answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// The context is gone. Its space may go too, if no other uses it.
    Closed(Context),
    /// The GPU has stopped, and this is why. Recover.
    Failed(Bad),
    /// A stream did something that was refused, and the GPU goes on.
    Refused(Bad),
    /// The firmware wonders whether it has missed a fence. Give it an
    /// [`answer`](Scheduler::answer).
    Asked(Query),
    /// The firmware wants this clock for itself, counted from 0, the
    /// slowest. Set it if you can (`F2H_ST_MSG_SCALE_GMU`).
    Clock(u32),
}

#[derive(Debug)]
struct Slot<D> {
    mem: D,
    turn: u32,
    open: Option<Open>,
}

#[derive(Debug)]
struct Open {
    table: Table,
    options: Options,
    timeline: Timeline<u32>,
    /// The highest number the ring has reached.
    reached: u64,
    /// The index this side moves.
    write: u32,
    /// The number of its last wait for others.
    waits: u32,
    /// The last number with a fence.
    signalled: u64,
    /// The firmware knows it.
    registered: bool,
    /// The request to forget it, and when that is overdue.
    closing: Option<(u32, Instant)>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Stage {
    /// Waiting for `resume`.
    Queued,
    Sent,
    Settled(Outcome),
}

#[derive(Debug, Clone, Copy)]
struct Piece<const S: usize> {
    /// Its place among the work of all contexts.
    serial: u64,
    slot: u16,
    /// Its context's timeline, which it may outlive.
    timeline: u32,
    seqno: u64,
    streams: [Stream; S],
    count: u8,
    frame_end: bool,
    /// What it waits for, and the number of that wait. `None` when that is
    /// over, or there is nothing.
    after: [Option<Dependency>; AFTER],
    wait: Option<u32>,
    stage: Stage,
}

impl<const S: usize> Piece<S> {
    /// Words in the queue.
    const fn words(&self) -> usize {
        let wait = if self.wait.is_some() { WAIT_WORDS } else { 0 };
        message_words(self.count as usize) + wait
    }
}

/// The most words of a wait: `struct hfi_submit_syncobj` and what it waits for.
const WAIT_WORDS: usize = (5 + 8 * AFTER).next_multiple_of(4);

/// The registers the context that submits needs.
#[derive(Debug, Clone)]
pub struct Bell<M> {
    pub(crate) gmu: M,
}

impl<M: Mmio> Bell<M> {
    /// Something is in the command queue.
    fn message(&self) {
        self.gmu.write(regs::GMUCX_HOST2GMU_INTR_SET, 1);
    }
    /// Something is in the queue of a context of this level, which `waits`
    /// for others (`DISPQ_IRQ_BIT`, `DISPQ_SYNC_IRQ_BIT`).
    #[inline(always)]
    fn work(&self, level: u8, waits: bool) {
        let bit = if waits { 7 } else { 2 } + level;
        self.gmu.write(regs::GMUCX_HOST2GMU_INTR_SET, 1 << bit);
    }
}

/// Up to `C` contexts with up to `N` submissions of up to `S` streams among
/// them.
#[derive(Debug)]
pub struct Scheduler<D, const C: usize, const N: usize, const S: usize = 4> {
    chip: &'static Chip,
    base: u64,
    memstore: D,
    restore: D,
    microcode: D,
    microcode_len: u64,
    parameters: D,
    /// Where the GMU finds the parameters. The contexts follow.
    parameters_va: u32,
    /// The size of a context record.
    record: Record,
    slots: [Slot<D>; C],
    records: [Option<Piece<S>>; N],
    len: usize,
    serial: u64,
    /// The header's sequence number.
    seq: u32,
    grants: [Option<Grant<D>>; REQUESTS],
    /// Where the next piece goes: in the GMU's two ranges, and next to the
    /// globals.
    next: [u32; 2],
    next_gpu: u64,
    end_gpu: u64,
    fences: Option<FencePages<D>>,
    signals: [Option<fences::Pending>; SIGNALS],
    /// The firmware knows about fences.
    pub(crate) fences_on: bool,
    /// The first failure since the last start.
    pub(crate) blame: Option<Bad>,
    /// Four rings instead of one.
    pub(crate) preempts: bool,
    /// The controller has it running.
    pub(crate) live: bool,
}

/// Words a submission of `streams` takes in its context's queue.
#[must_use]
pub const fn message_words(streams: usize) -> usize {
    (8 + 3 * streams).next_multiple_of(4)
}

/// How long the firmware may take to forget a context
/// (`adreno_hwsched_ctxt_unregister_wait_completion()`).
const CLOSE: Duration = ms(30_000);

impl<D: DmaBuffer, const C: usize, const N: usize, const S: usize> Scheduler<D, C, N, S> {
    /// All `N` submissions fit in the queue of one context, so only `N`
    /// limits them, unless they wait for others.
    const FITS: () = assert!(
        C > 0
            && (C + 1) * SLOT <= MEMSTORE_BYTES
            && N > 0
            && S > 0
            && message_words(S) < 256
            && N * message_words(S) < DEPTH as usize,
        "too many contexts, or too many submissions of too many streams"
    );

    /// Lay the memory out, with the globals at `base` in every space and
    /// `room` bytes behind them for what the firmware asks for. `gmu` is the
    /// one it will run on: the pages go behind those of its own.
    ///
    /// With preemption the records of four rings need about 80 MiB of room.
    pub fn new<E: DmaBuffer, const R: usize>(
        chip: &'static Chip,
        gmu: &Gmu<'_, E, R>,
        pages: SchedulerPages<D, C>,
        microcode: &Microcode<'_>,
        base: u64,
        room: u64,
    ) -> core::result::Result<Self, (Error, SchedulerPages<D, C>)> {
        const { Self::FITS };
        let body = microcode.body();
        let code_len = body.len().next_multiple_of(PAGE);
        let first = gmu.free_va();
        let fenced = pages.fences.as_ref().map_or(0, |_| fences::bytes(C));
        let own = (PARAMETER_BYTES + C * PAGE + fenced) as u32;
        let check = || {
            let fits = |buf: &D, need: usize| {
                if buf.len() < need || !buf.bus_addr().is_aligned(PAGE as u64) {
                    let have = buf.len();
                    return Err(Invalid::Buffer { need, have });
                }
                Ok(())
            };
            fits(&pages.memstore, MEMSTORE_BYTES)?;
            fits(&pages.restore, PAGE)?;
            fits(&pages.microcode, code_len)?;
            fits(&pages.parameters, PARAMETER_BYTES)?;
            pages.contexts.iter().try_for_each(|c| fits(c, PAGE))?;
            if let Some(f) = &pages.fences {
                fits(&f.contexts, fences::bytes(C))?;
                let whole = f.bytes > 0 && f.bytes.is_multiple_of(PAGE);
                if !whole || !f.at.is_aligned(PAGE as u64) {
                    let (need, have) = (PAGE, f.bytes);
                    return Err(Invalid::Buffer { need, have });
                }
            }
            if code_len as u64 > SPAN - UCODE {
                return Err(Invalid::Image);
            }
            let span = SPAN.checked_add(room);
            queue::check_globals(chip, base, span.ok_or(Invalid::Globals { base })?)?;
            if !fw::UNCACHED.contains(Range::new(first, own)) {
                return Err(Invalid::Region {
                    va: first,
                    len: own,
                });
            }
            Ok(())
        };
        if let Err(e) = check() {
            return Err((e.into(), pages));
        }
        let SchedulerPages {
            mut memstore,
            mut restore,
            microcode: mut code,
            mut parameters,
            contexts,
            mut fences,
        } = pages;
        memstore.zero(0, MEMSTORE_BYTES);
        memstore.sync_for_device(0, MEMSTORE_BYTES);
        restore.zero(0, PAGE);
        restore.sync_for_device(0, PAGE);
        code.zero(0, code_len);
        code.write_bytes(0, body);
        code.sync_for_device(0, code_len);
        parameters.zero(0, PARAMETER_BYTES);
        let trace_va = first + PAGE as u32;
        for (i, v) in [
            (PARAMETERS, PAGE as u32 / 4),
            (TRACE, trace_va),
            (FENCE_ENTRIES, fences.as_ref().map_or(0, |f| f.entries)),
            // cl_no_ft_timeout_ms
            (LONG_COMPUTE, chip.long_compute_ms),
        ] {
            parameters.write_u32_le(i * 4, v);
        }
        // `struct gmu_trace_header`: nobody reads it, so when it is full the
        // firmware drops what comes. At 80 percent it says so.
        let trace = [0, 1 << 30 | 1, 80, TRACE_BYTES as u32, 0, 0, 0, 0];
        for (i, v) in trace.into_iter().chain([trace_va, 0, 5, 1]).enumerate() {
            parameters.write_u32_le(PAGE + i * 4, v);
        }
        parameters.sync_for_device(0, PARAMETER_BYTES);
        let mut va = first + PARAMETER_BYTES as u32;
        let mut buffer = va + (C * PAGE) as u32;
        if let Some(f) = &mut fences {
            f.contexts.zero(0, fences::bytes(C));
            f.contexts.sync_for_device(0, fences::bytes(C));
        }
        let slots = contexts.map(|mut mem| {
            mem.zero(0, PAGE);
            mem.write_u32_le(START * 4, va + (HEADER * 4) as u32);
            mem.write_u32_le(SIZE * 4, DEPTH);
            // linux: init_gmu_context_queue()
            if fences.is_some() {
                mem.write_u32_le(FENCES * 4, buffer);
                mem.write_u32_le(FENCES_SIZE * 4, PAGE as u32);
                buffer += PAGE as u32;
            }
            mem.sync_for_device(0, PAGE);
            va += PAGE as u32;
            Slot {
                mem,
                turn: 0,
                open: None,
            }
        });
        Ok(Self {
            chip,
            base,
            memstore,
            restore,
            microcode: code,
            microcode_len: code_len as u64,
            parameters,
            parameters_va: first,
            record: microcode.record(chip.gmu_revision).unwrap_or(chip.record),
            slots,
            records: [None; N],
            len: 0,
            serial: 0,
            seq: 0,
            grants: [const { None }; REQUESTS],
            next: [first + own, gmu.free_cached_va()],
            next_gpu: base + SPAN,
            end_gpu: base + SPAN + room,
            fences,
            signals: [None; SIGNALS],
            fences_on: false,
            blame: None,
            preempts: false,
            live: false,
        })
    }

    /// What the GMU's context bank has to map before the start, beside
    /// [`Gmu::mappings`]. What the firmware asked for at an earlier start is
    /// not here: it has to be still mapped.
    pub fn mappings(&self) -> impl Iterator<Item = Mapping> + '_ {
        const KERNEL: Prot = Prot::RW.with(Prot::PRIV);
        let map = |va, mem: &D, len| Mapping {
            va,
            pa: mem.bus_addr(),
            len,
            prot: KERNEL,
        };
        let contexts = self.slots.iter().enumerate();
        let contexts = contexts.map(move |(i, s)| map(self.queue_va(i), &s.mem, PAGE));
        let fences = self.fences.as_ref();
        let fences = fences.map(move |f| map(self.queue_va(C), &f.contexts, fences::bytes(C)));
        let parameters = map(self.parameters_va, &self.parameters, PARAMETER_BYTES);
        contexts.chain([parameters]).chain(fences)
    }

    /// What every address space has to map, the kernel's own too. After the
    /// first start there is more of it, so ask again then.
    pub fn globals(&self) -> impl Iterator<Item = Global> + '_ {
        const DATA: Prot = Prot::RW.with(Prot::PRIV).with(Prot::NOEXEC);
        let own = [
            (0, &self.memstore, MEMSTORE_BYTES as u64, DATA),
            (RESTORE, &self.restore, PAGE as u64, DATA),
            (
                UCODE,
                &self.microcode,
                self.microcode_len,
                Prot::READ.with(Prot::PRIV),
            ),
        ];
        let own = own.map(|(at, mem, len, prot)| Global {
            va: self.base + at,
            pa: mem.bus_addr(),
            len,
            prot,
        });
        let theirs = self.grants.iter().flatten().filter_map(|g| {
            let (mem, place) = (g.mem.as_ref()?, g.want.gpu?);
            Some(Global {
                va: place.va,
                pa: mem.bus_addr(),
                len: g.want.bytes as u64,
                prot: place.prot,
            })
        });
        own.into_iter().chain(theirs)
    }

    /// Give the memory back, and with it what the firmware was granted. The
    /// GMU must be powered down.
    #[must_use]
    pub fn into_buffers(self) -> (SchedulerPages<D, C>, [Option<Grant<D>>; REQUESTS]) {
        let pages = SchedulerPages {
            memstore: self.memstore,
            restore: self.restore,
            microcode: self.microcode,
            parameters: self.parameters,
            contexts: self.slots.map(|s| s.mem),
            fences: self.fences,
        };
        (pages, self.grants)
    }

    pub(crate) const fn microcode_va(&self) -> u64 {
        self.base + UCODE
    }
    pub(crate) const fn restore_va(&self) -> u64 {
        self.base + RESTORE
    }
    pub(crate) const fn parameters_va(&self) -> u32 {
        self.parameters_va
    }
    const fn queue_va(&self, slot: usize) -> u32 {
        self.parameters_va + (PARAMETER_BYTES + slot * PAGE) as u32
    }

    // ---- memory for the firmware -------------------------------------------

    /// How much of memory a record takes, once the slices are known: on-chip
    /// memory is part of it (`gen8_hwsched_set_ctxt_record_vrb()`).
    pub(crate) fn prepare(&mut self, gmem: u32) {
        let (gmem, page) = (gmem >> 10, PAGE as u32 >> 10);
        let Record { total, aqe, whole } = self.record;
        let total = total + if whole { 0 } else { gmem };
        let total = total.next_multiple_of(page);
        for (i, v) in [
            (RECORD, total),
            (RECORD_AQE, aqe.next_multiple_of(page)),
            (RECORD_GMEM, gmem),
        ] {
            self.parameters.write_u32_le(i * 4, v);
            self.parameters.sync_for_device(i * 4, 4);
        }
        // Nothing to restore before the list is made.
        self.restore.zero(0, PAGE);
        self.restore.sync_for_device(0, PAGE);
    }

    /// Answer a request for memory (`adreno_hwsched_process_mem_alloc()`).
    pub(crate) async fn grant<P: Provider<D>>(
        &mut self,
        request: &MemoryRequest,
        provider: &mut P,
    ) -> Result<Message> {
        let refused = DeviceFault::Memory { kind: request.kind };
        let same = |g: &&Grant<D>| g.want.kind == request.kind && g.handle == request.handle;
        if self.grants.iter().flatten().find(same).is_none() {
            let free = self.grants.iter().position(Option::is_none);
            let (Some(free), Some(want)) = (free, self.place(request)) else {
                return Err(refused.into());
            };
            let mut mem = provider.provide(&want).await.map_err(|_| refused)?;
            let kept = want.source == Source::New;
            if let Some(mem) = mem.as_mut().filter(|_| kept) {
                if mem.len() < want.bytes || !mem.bus_addr().is_aligned(PAGE as u64) {
                    return Err(refused.into());
                }
                mem.zero(0, want.bytes);
                mem.sync_for_device(0, want.bytes);
            } else if kept {
                return Err(refused.into());
            }
            self.advance(&want);
            self.grants[free] = Some(Grant {
                want,
                mem: mem.filter(|_| kept),
                handle: request.handle,
                cleared: request.flags & flag::CLEARED != 0,
            });
        }
        let g = self.grants.iter().flatten().find(same).ok_or(refused)?;
        let gmu = g.want.gmu.map_or(0, |p| p.va);
        let gpu = g.want.gpu.map_or(0, |p| p.va);
        Ok(Message::memory(request, gmu, gpu))
    }

    /// Where something goes that the firmware asks for. `None` if it does
    /// not fit, or makes no sense.
    fn place(&self, r: &MemoryRequest) -> Option<Want> {
        let has = |f: u32| r.flags & f != 0;
        let own = r.kind == KIND_MEMSTORE;
        let asked = match (r.kind, &self.fences) {
            (KIND_MEMSTORE, _) => MEMSTORE_BYTES as u32,
            (KIND_FENCES, Some(f)) => f.bytes as u32,
            // Nothing that the fence driver knows of.
            (KIND_FENCES, None) => return None,
            _ => r.bytes,
        };
        let (va_align, bytes) = sized(asked, r.align)?;
        if r.kind >= KINDS || !(has(flag::GPU) || has(flag::GMU)) {
            return None;
        }
        // Without the GPU's part the GMU always gets it, and may write it.
        let gmu = if has(flag::GMU) || !has(flag::GPU) {
            let cached = usize::from(has(flag::GMU_CACHED));
            let va = self.next[cached].checked_next_multiple_of(va_align)?;
            let range = [fw::UNCACHED, fw::CACHED][cached];
            if !range.contains(Range::new(va, bytes)) {
                return None;
            }
            let prot = access(has(flag::GMU_WRITE), has(flag::GMU_PRIV));
            Some(GmuPlace { va, prot })
        } else {
            None
        };
        let gpu = if own {
            let prot = Prot::RW.with(Prot::PRIV).with(Prot::NOEXEC);
            Some(GpuPlace {
                va: self.base,
                prot,
            })
        } else if has(flag::GPU) {
            let va = self.next_gpu.next_multiple_of(u64::from(va_align));
            if va.checked_add(u64::from(bytes))? > self.end_gpu {
                return None;
            }
            let prot = access(has(flag::GPU_WRITE), has(flag::GPU_PRIV));
            Some(GpuPlace { va, prot })
        } else {
            None
        };
        let source = match r.kind {
            KIND_MEMSTORE => Source::Own(self.memstore.bus_addr()),
            KIND_IPC => Source::Ipc,
            KIND_FENCES => Source::Fences(self.fences.as_ref()?.at),
            _ if has(flag::SECURE) => Source::Protected,
            _ => Source::New,
        };
        Some(Want {
            kind: r.kind,
            bytes: bytes as usize,
            source,
            gmu,
            gpu,
        })
    }

    fn advance(&mut self, want: &Want) {
        if let Some(p) = want.gmu {
            let cached = usize::from(fw::CACHED.contains(Range::new(p.va, 1)));
            self.next[cached] = p.va + want.bytes as u32;
        }
        if let Some(p) = want.gpu.filter(|p| p.va != self.base) {
            self.next_gpu = p.va + want.bytes as u64;
        }
    }

    // ---- contexts ----------------------------------------------------------

    /// Take a free place for a context in the space `table`. `timeline` names
    /// its points: use a number once.
    ///
    /// Then [`Controller::register`](crate::Controller::register) it.
    pub fn open(&mut self, table: Table, options: Options, timeline: u32) -> Result<Context> {
        if options.priority > 15 {
            return Err(Invalid::Priority(options.priority).into());
        }
        let free = |i: &usize| self.slots[*i].open.is_none() && !self.is_awaited(*i);
        let i = (0..C).find(free).ok_or(Invalid::Contexts)?;
        let s = &mut self.slots[i];
        s.turn = s.turn.wrapping_add(1);
        let turn = s.turn;
        s.open = Some(Open {
            table,
            options,
            timeline: Timeline::new(timeline, 0),
            reached: 0,
            write: 0,
            waits: 0,
            signalled: 0,
            registered: false,
            closing: None,
        });
        self.empty(i);
        let mem = &mut self.slots[i].mem;
        for word in [SIGNALLED, SYNCED] {
            mem.write_u32_le(word * 4, 0);
            mem.sync_for_device(word * 4, 4);
        }
        self.store(i, 0);
        Ok(Context {
            slot: i as u16,
            turn,
        })
    }

    /// Both numbers of a context.
    fn store(&mut self, slot: usize, value: u32) {
        for word in [STARTED, ENDED] {
            let at = (slot + 1) * SLOT + word;
            self.memstore.write_u32_le(at, value);
            self.memstore.sync_for_device(at, 4);
        }
    }

    /// Nothing is in the queue of a context. Its firmware must not have it.
    fn empty(&mut self, slot: usize) {
        let s = &mut self.slots[slot];
        for word in [READ, WRITE] {
            s.mem.write_u32_le(word * 4, 0);
            s.mem.sync_for_device(word * 4, 4);
        }
        if let Some(o) = &mut s.open {
            o.write = 0;
        }
    }

    fn at(&self, context: Context) -> Result<usize> {
        let i = usize::from(context.slot);
        match self.slots.get(i) {
            Some(s) if s.turn == context.turn && s.open.is_some() => Ok(i),
            _ => Err(Invalid::Context.into()),
        }
    }
    fn opened(&self, slot: usize) -> &Open {
        self.slots[slot].open.as_ref().expect("an open context")
    }
    fn opened_mut(&mut self, slot: usize) -> &mut Open {
        self.slots[slot].open.as_mut().expect("an open context")
    }

    /// Does the firmware know it? It forgets all contexts when it loses its
    /// power.
    #[must_use]
    pub fn is_registered(&self, context: Context) -> bool {
        self.at(context).is_ok_and(|i| self.opened(i).registered)
    }

    /// The two messages that make a context known
    /// (`hfi_context_register()`). `None` if it is.
    pub(crate) fn introduce(&self, context: Context) -> Result<Option<[Message; 2]>> {
        let i = self.at(context)?;
        let o = self.opened(i);
        if o.closing.is_some() {
            return Err(Invalid::Context.into());
        }
        if o.registered {
            return Ok(None);
        }
        let number = i as u32 + 1;
        let words = self.base + ((i + 1) * SLOT) as u64;
        let (started, ended) = (words + STARTED as u64, words + ENDED as u64);
        Ok(Some([
            Message::register(number, o.options.flags(), o.table.ttbr0, o.table.tag),
            Message::pointers(number, started, ended, self.queue_va(i)),
        ]))
    }
    pub(crate) fn introduced(&mut self, context: Context) {
        if let Ok(i) = self.at(context) {
            self.opened_mut(i).registered = true;
        }
    }

    /// Close a context: no more work is accepted, and once what it has ended
    /// the firmware forgets it (`gen8_hwsched_context_detach()`).
    /// [`Event::Closed`] says when that has happened. Until then its space
    /// and streams stay mapped.
    ///
    /// At most eight can be closing at a time.
    pub fn close<B, M, E, const R: usize>(
        &mut self,
        b: &B,
        gmu: &mut Gmu<'_, E, R>,
        bell: &Bell<M>,
        context: Context,
        now: Instant,
    ) -> Result<()>
    where
        B: Barrier + ?Sized,
        M: Mmio,
        E: DmaBuffer,
    {
        let i = self.at(context)?;
        let closing = self.slots.iter().flat_map(|s| &s.open);
        let closing = closing.filter(|o| o.closing.is_some()).count();
        if self.opened(i).closing.is_some() {
            return Ok(());
        }
        if closing >= CLOSING {
            return Err(Invalid::Busy.into());
        }
        let last = <u32 as Counter>::truncate(self.opened(i).timeline.issued());
        let mut request = 0;
        if self.live && self.opened(i).registered {
            let m = Message::unregister(i as u32 + 1, last);
            request = gmu.queues.send(b, &m)?;
            bell.message();
        }
        self.opened_mut(i).closing = Some((request, now + CLOSE));
        Ok(())
    }

    /// Has the firmware taken too long to forget a context, or to take a
    /// fence? Then it is stuck: recover.
    #[must_use]
    pub fn is_overdue(&self, now: Instant) -> bool {
        let closing = self.slots.iter().flat_map(|s| &s.open);
        let mut closing = closing.filter_map(|o| o.closing);
        let closing = closing.any(|(request, end)| request != 0 && now >= end);
        self.live && (closing || self.is_silent(now))
    }

    /// The firmware has forgotten the context in `slot`, or never knew it.
    fn forget(&mut self, slot: usize) -> Context {
        for r in self.records.iter_mut().flatten() {
            if usize::from(r.slot) == slot && !matches!(r.stage, Stage::Settled(_)) {
                r.stage = Stage::Settled(Outcome::Dropped);
            }
        }
        self.leave_signals(slot);
        let s = &mut self.slots[slot];
        s.open = None;
        Context {
            slot: slot as u16,
            turn: s.turn,
        }
    }

    /// May the GPU walk this table, now or later?
    #[must_use]
    pub fn holds(&self, table: Table) -> bool {
        let mut open = self.slots.iter().flat_map(|s| &s.open);
        open.any(|o| o.table.ttbr0 == table.ttbr0)
    }

    // ---- submission --------------------------------------------------------

    /// Submissions not yet returned by [`poll`](Self::poll).
    #[must_use]
    pub const fn outstanding(&self) -> usize {
        self.len
    }

    /// Run `streams` in order in the context. `frame_end` tells the firmware
    /// that a frame ends here. With no streams this only signals.
    ///
    /// The memory of the streams, and all they use, must stay mapped until
    /// the point is done. A device that has left shows in
    /// [`service`](Self::service).
    #[inline]
    pub fn submit<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: &Bell<M>,
        context: Context,
        streams: &[Stream],
        frame_end: bool,
    ) -> Result<Point> {
        self.submit_after(b, bell, context, streams, frame_end, &[])
    }

    /// The same, but it and all that the context gets later wait until
    /// every one of `after` is done. The GPU goes on with other contexts.
    ///
    /// A context's queue has less room for these: with 40 words for each more
    /// than its message this can say [`Invalid::Full`] before `N` are
    /// outstanding.
    pub fn submit_after<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        bell: &Bell<M>,
        context: Context,
        streams: &[Stream],
        frame_end: bool,
        after: &[Dependency],
    ) -> Result<Point> {
        if !self.live {
            return Err(Invalid::Asleep.into());
        }
        let i = self.at(context)?;
        let open = self.opened(i);
        if !open.registered || open.closing.is_some() {
            return Err(Invalid::Unregistered.into());
        }
        if streams.len() > S {
            let have = streams.len();
            return Err(Invalid::Streams { have, max: S }.into());
        }
        streams.iter().try_for_each(|s| s.check(self.chip))?;
        self.check_after(after)?;
        let mut waiting = self.records.iter().flatten();
        if waiting.any(|r| r.stage == Stage::Queued) {
            return Err(Invalid::Replay.into());
        }
        let free = self.records.iter().position(Option::is_none);
        let free = free.ok_or(Invalid::Full)?;
        let mut kept_after = [None; AFTER];
        for (to, from) in kept_after.iter_mut().zip(after) {
            *to = Some(*from);
        }
        // All of them have to fit at once when they are handed over again.
        let here = self
            .records
            .iter()
            .flatten()
            .filter(|r| r.slot == context.slot);
        let used: usize = here.map(Piece::words).sum();
        let need = message_words(S) + if after.is_empty() { 0 } else { WAIT_WORDS };
        if used + need >= DEPTH as usize {
            return Err(Invalid::Full.into());
        }
        let point = self.opened_mut(i).timeline.issue().ok_or(Invalid::Full)?;
        let wait = (!after.is_empty()).then(|| self.opened_mut(i).next_wait());
        let mut kept = [Stream { va: 0, dwords: 0 }; S];
        kept[..streams.len()].copy_from_slice(streams);
        self.serial += 1;
        self.records[free] = Some(Piece {
            serial: self.serial,
            slot: context.slot,
            timeline: point.timeline,
            seqno: point.seqno,
            streams: kept,
            count: streams.len() as u8,
            frame_end,
            after: kept_after,
            wait,
            stage: Stage::Queued,
        });
        self.len += 1;
        self.send(b, bell, free);
        Ok(point)
    }

    /// Hand record `at` over (`gen8_hwsched_submit_drawobj()`,
    /// `adreno_gmu_context_queue_write()`).
    #[inline]
    fn send<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, bell: &Bell<M>, at: usize) {
        let r = self.records[at].as_mut().expect("a record");
        r.stage = Stage::Sent;
        let r = *r;
        let slot = usize::from(r.slot);
        let count = usize::from(r.count);
        let len = 8 + 3 * count;
        let mut wait = [[0; 8]; AFTER];
        if r.wait.is_some() {
            for (to, d) in wait.iter_mut().zip(r.dependencies()) {
                *to = self.describe(d);
            }
        }
        let waits = self.waits(slot);
        let first = self.seq.wrapping_add(1);
        self.seq = first.wrapping_add(u32::from(r.wait.is_some()));
        let head = [
            hfi::header(id::SUBMIT, len as u8, self.seq),
            u32::from(r.slot) + 1,
            NOTIFY | if r.frame_end { FRAME_END } else { 0 },
            <u32 as Counter>::truncate(r.seqno),
            // No profile.
            0,
            0,
            count as u32,
            // No list in memory of its own.
            0,
        ];
        let s = &mut self.slots[slot];
        let open = s.open.as_mut().expect("an open context");
        let mut write = open.write;
        let mut put = |word: u32| {
            let at = (HEADER + write as usize) * 4;
            s.mem.write_u32_le(at, word);
            s.mem.sync_for_device(at, 4);
            write = (write + 1) % DEPTH;
        };
        if let Some(number) = r.wait {
            // linux: _submit_hw_fence()
            let n = r.dependencies().count();
            let len = 5 + 8 * n;
            put(hfi::header(id::WAIT, len as u8, first));
            [0, 0, number, n as u32].into_iter().for_each(&mut put);
            wait[..n].iter().flatten().for_each(|w| put(*w));
            (len..len.next_multiple_of(4)).for_each(|_| put(hfi::PADDING));
        }
        head.into_iter().for_each(&mut put);
        for s in &r.streams[..count] {
            put(s.va as u32);
            put((s.va >> 32) as u32);
            // Bytes here.
            put(s.dwords * 4);
        }
        (len..message_words(count)).for_each(|_| put(hfi::PADDING));
        // The message before the index that announces it, and that before the
        // doorbell.
        b.fence(Fence::DmaWrite);
        open.write = write;
        s.mem.write_u32_le(WRITE * 4, write);
        s.mem.sync_for_device(WRITE * 4, 4);
        b.fence(Fence::DmaWrite);
        let level = if self.preempts {
            open.options.level()
        } else {
            0
        };
        bell.work(level, waits);
    }

    // ---- completion --------------------------------------------------------

    fn word(&self, slot: usize, word: usize) -> u32 {
        let at = (slot + 1) * SLOT + word;
        self.memstore.sync_for_cpu(at, 4);
        self.memstore.read_u32_le(at)
    }

    /// Look at the numbers of every context.
    #[inline]
    fn observe<B: Barrier + ?Sized>(&mut self, b: &B) {
        for i in 0..C {
            if self.slots[i].open.is_none() {
                continue;
            }
            let raw = self.word(i, ENDED);
            let o = self.opened_mut(i);
            let ahead = <u32 as Counter>::ahead(raw, o.reached);
            // A number that was never given out is left alone.
            if ahead <= o.timeline.issued() - o.reached {
                o.reached += ahead;
            }
        }
        // What they vouch for is read after them.
        b.fence(Fence::DmaRead);
    }

    /// A submission that has finished, in the order of each context. Call
    /// until `None`. After that everything it wrote may be read.
    #[inline]
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Completion> {
        if self.len == 0 {
            return None;
        }
        if self.live {
            self.observe(b);
        }
        let ended = |r: &Piece<S>| match r.stage {
            Stage::Settled(outcome) => Some(outcome),
            Stage::Sent if self.live => {
                let o = self.slots[usize::from(r.slot)].open.as_ref()?;
                (r.seqno <= o.reached).then_some(Outcome::Done)
            }
            _ => None,
        };
        let all = self.records.iter().enumerate();
        let ready = all.filter_map(|(i, r)| {
            let r = r.as_ref()?;
            Some((r.serial, i, ended(r)?))
        });
        let (_, i, outcome) = ready.min_by_key(|r| r.0)?;
        let r = self.records[i].take()?;
        self.len -= 1;
        let timeline = r.timeline;
        if let Some(o) = &mut self.slots[usize::from(r.slot)].open {
            o.timeline.observe(<u32 as Counter>::truncate(r.seqno));
        }
        Some(Completion {
            point: Point {
                timeline,
                seqno: r.seqno,
            },
            outcome,
        })
    }

    /// The next thing the firmware has to say. Call until `None` after an
    /// interrupt of the GMU's, then [`poll`](Self::poll). Do both as well
    /// after every call of the controller's that waits for the firmware:
    /// it may have taken the interrupt's cause.
    pub fn service<B, E, const R: usize>(
        &mut self,
        b: &B,
        gmu: &mut Gmu<'_, E, R>,
    ) -> Result<Option<Event>>
    where
        B: Barrier + ?Sized,
        E: DmaBuffer,
    {
        if !self.live {
            // Who has nothing to settle need not wait for the next start.
            let left = |i: usize| {
                let mut all = self.records.iter().flatten();
                all.any(|r| usize::from(r.slot) == i && !matches!(r.stage, Stage::Settled(_)))
            };
            let gone = |i: &usize| {
                let o = self.slots[*i].open.as_ref();
                o.is_some_and(|o| o.closing.is_some()) && !left(*i)
            };
            let gone = (0..C).find(gone);
            return Ok(gone.map(|i| Event::Closed(self.forget(i))));
        }
        // Closed without ever having been registered.
        let never = |s: &Slot<D>| {
            let closing = s.open.as_ref().and_then(|o| o.closing);
            closing.is_some_and(|c| c.0 == 0)
        };
        if let Some(i) = self.slots.iter().position(never) {
            return Ok(Some(Event::Closed(self.forget(i))));
        }
        while let Some(m) = gmu.queues.next(b)? {
            match m {
                Incoming::Ack(ack) => {
                    if self.acknowledged(&ack)? {
                        continue;
                    }
                    let answered = |s: &Slot<D>| {
                        let closing = s.open.as_ref().and_then(|o| o.closing);
                        closing.is_some_and(|c| ack.answers(c.0))
                    };
                    let Some(i) = self.slots.iter().position(answered) else {
                        continue;
                    };
                    ack.done()?;
                    // Only what has ended is acknowledged.
                    self.observe(b);
                    let reached = self.opened(i).reached;
                    for r in self.records.iter_mut().flatten() {
                        if usize::from(r.slot) == i && r.stage == Stage::Sent && r.seqno <= reached
                        {
                            r.stage = Stage::Settled(Outcome::Done);
                        }
                    }
                    return Ok(Some(Event::Closed(self.forget(i))));
                }
                Incoming::Bad(bad) if bad.is_fatal() => {
                    let _first = self.blame.get_or_insert(bad);
                    return Ok(Some(Event::Failed(bad)));
                }
                Incoming::Bad(bad) => return Ok(Some(Event::Refused(bad))),
                Incoming::Question {
                    context,
                    wait,
                    asked,
                } if context > 0 && context as usize <= C => {
                    return Ok(Some(Event::Asked(Query {
                        slot: context as u16 - 1,
                        wait,
                        asked,
                    })));
                }
                Incoming::Platform { subtype: 0, value } if value > 0 => {
                    return Ok(Some(Event::Clock(value - 1)));
                }
                Incoming::Error { code } => return Err(DeviceFault::GmuError { code }.into()),
                _ => {}
            }
        }
        Ok(None)
    }

    /// The submission the GPU is on: of those that have started and not
    /// ended the most urgent, then the oldest. A number of its own for the
    /// [`Watchdog`](crate::Watchdog), if you want one behind the
    /// firmware's; give it more patience than the firmware has.
    #[must_use]
    pub fn running<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<u64> {
        if !self.live {
            return None;
        }
        self.observe(b);
        let i = self.on_the_gpu(None)?;
        self.records[i].map(|r| r.serial)
    }

    /// `adreno_hwsched_lookup_drawobj()` for a fault nobody is named for.
    fn on_the_gpu(&self, ttbr0: Option<u64>) -> Option<usize> {
        let all = self.records.iter().enumerate();
        let started = all.filter_map(|(i, r)| {
            let r = r.as_ref().filter(|r| r.stage == Stage::Sent)?;
            let slot = usize::from(r.slot);
            let o = self.slots[slot].open.as_ref()?;
            let begun = <u32 as Counter>::ahead(self.word(slot, STARTED), o.reached);
            let sane = begun <= o.timeline.issued() - o.reached;
            let on = sane && r.seqno > o.reached && r.seqno <= o.reached + begun;
            let here = ttbr0.is_none_or(|t| t == o.table.ttbr0);
            (on && here).then_some((o.options.level(), r.serial, i))
        });
        started.min().map(|s| s.2)
    }

    /// Preemptions so far: all, and those at the end of a submission, of a
    /// bin, and of a draw (`gen8_hwsched_preempt_info_get()`).
    #[must_use]
    pub fn preemptions(&self) -> [u32; 4] {
        [0, 1, 2, 3].map(|i| {
            let at = (PREEMPTIONS + i) * 4;
            self.parameters.sync_for_cpu(at, 4);
            self.parameters.read_u32_le(at)
        })
    }

    // ---- recovery ------------------------------------------------------------

    /// Decide what becomes of everything outstanding. The GPU must have been
    /// aborted, or have lost its power. Returns the submission that failed.
    ///
    /// The firmware's own word, if it left one, names it. Without that, give
    /// `ttbr0` for a page fault that
    /// [stalled](crate::SmmuFault::is_stalled): then it is the submission in
    /// that space which had started and not ended. `Ok(None)` means nobody is
    /// to blame, and all that had not ended runs again. Give up after a few
    /// of those in a row.
    ///
    /// Calling it again changes nothing.
    pub fn settle<B, E, const R: usize>(
        &mut self,
        b: &B,
        gmu: &mut Gmu<'_, E, R>,
        fault: Fault,
        ttbr0: Option<u64>,
    ) -> Result<Option<Settled>>
    where
        B: Barrier + ?Sized,
        E: DmaBuffer,
    {
        if self.live {
            return Err(Invalid::State.into());
        }
        // What nobody has read yet. A broken queue has nothing to say.
        while let Ok(Some(m)) = gmu.queues.next(b) {
            if let Incoming::Bad(bad) = m
                && bad.is_fatal()
            {
                let _first = self.blame.get_or_insert(bad);
            }
        }
        self.observe(b);
        let bad = self.blame.take();
        let named = bad.and_then(|bad| {
            let sent = |c: hfi::Culprit| {
                self.records.iter().position(|r| {
                    let r = r.as_ref().filter(|r| r.stage == Stage::Sent);
                    r.is_some_and(|r| {
                        // It counts waits apart from work.
                        let number = if bad.is_wait() {
                            r.wait
                        } else {
                            Some(<u32 as Counter>::truncate(r.seqno))
                        };
                        u32::from(r.slot) + 1 == c.context && number == Some(c.ts)
                    })
                })
            };
            sent(bad.graphics).or_else(|| sent(bad.compute))
        });
        // If it has ended all the same, it is done: see below.
        let guilty = named.or_else(|| self.on_the_gpu(Some(ttbr0?)));
        let mut settled = None;
        for i in 0..N {
            let Some(mut r) = self.records[i].filter(|r| r.stage == Stage::Sent) else {
                continue;
            };
            let slot = usize::from(r.slot);
            r.stage = if r.seqno <= self.opened(slot).reached {
                Stage::Settled(Outcome::Done)
            } else if guilty == Some(i) {
                let s = &self.slots[slot];
                settled = Some(Settled {
                    context: Context {
                        slot: r.slot,
                        turn: s.turn,
                    },
                    point: Point {
                        timeline: r.timeline,
                        seqno: r.seqno,
                    },
                    condemned: bad.is_some_and(|b| b.condemns()),
                });
                Stage::Settled(Outcome::Failed(fault))
            } else {
                Stage::Queued
            };
            // What it waited for need not be there any more.
            if r.wait.is_some_and(|w| self.over(slot, w)) {
                r.wait = None;
            }
            self.records[i] = Some(r);
        }
        self.sort_signals();
        Ok(settled)
    }

    /// Which contexts have work to hand over again, and is that wanted?
    /// Drops what `keep` refuses and what is closing.
    pub(crate) fn sort_out(&mut self, mut keep: impl FnMut(Context, Point) -> bool) {
        for i in 0..N {
            let Some(mut r) = self.records[i].filter(|r| r.stage == Stage::Queued) else {
                continue;
            };
            let slot = usize::from(r.slot);
            let context = Context {
                slot: r.slot,
                turn: self.slots[slot].turn,
            };
            let point = Point {
                timeline: r.timeline,
                seqno: r.seqno,
            };
            if self.opened(slot).closing.is_some() || !keep(context, point) {
                r.stage = Stage::Settled(Outcome::Dropped);
                self.records[i] = Some(r);
            }
        }
        // The numbers go on from the last one that will not run any more
        // (`force_retire_timestamp()`).
        for i in 0..C {
            if self.slots[i].open.is_none() {
                continue;
            }
            let queued = self.records.iter().flatten();
            let queued = queued.filter(|r| usize::from(r.slot) == i && r.stage == Stage::Queued);
            let o = self.opened(i);
            let last = queued.map(|r| r.seqno - 1).min();
            let last = last.unwrap_or(o.timeline.issued());
            self.opened_mut(i).reached = last;
            self.store(i, <u32 as Counter>::truncate(last));
        }
        self.sort_signals();
    }
    /// The next context with work to hand over that is not registered.
    pub(crate) fn unregistered(&self) -> Option<Context> {
        let queued = self.records.iter().flatten();
        let mut queued = queued.filter(|r| r.stage == Stage::Queued);
        let r = queued.find(|r| !self.opened(usize::from(r.slot)).registered)?;
        Some(Context {
            slot: r.slot,
            turn: self.slots[usize::from(r.slot)].turn,
        })
    }
    /// Hand over what is left, in the old order.
    pub(crate) fn hand_over<B: Barrier + ?Sized, M: Mmio>(&mut self, b: &B, bell: &Bell<M>) {
        loop {
            let all = self.records.iter().enumerate();
            let queued = all.filter_map(|(i, r)| {
                let r = r.as_ref().filter(|r| r.stage == Stage::Queued)?;
                Some((r.serial, i))
            });
            let Some((_, i)) = queued.min() else {
                return;
            };
            self.send(b, bell, i);
        }
    }

    // ---- for the controller --------------------------------------------------

    /// The power has gone, and with it all the firmware knew
    /// (`adreno_hwsched_unregister_contexts()`,
    /// `adreno_hwsched_reset_hfi_mem()`).
    pub(crate) fn power_lost(&mut self) {
        self.live = false;
        self.sort_signals();
        for i in 0..C {
            if let Some(o) = &mut self.slots[i].open {
                o.registered = false;
                if let Some(closing) = &mut o.closing {
                    closing.0 = 0;
                }
                self.empty(i);
            }
        }
        for g in self.grants.iter_mut().flatten().filter(|g| g.cleared) {
            if let Some(mem) = &mut g.mem {
                mem.zero(0, g.want.bytes);
                mem.sync_for_device(0, g.want.bytes);
            }
        }
    }
    /// Contexts that are open or closing for the firmware.
    pub(crate) fn is_closing(&self) -> bool {
        let mut open = self.slots.iter().flat_map(|s| &s.open);
        open.any(|o| o.closing.is_some())
    }
    pub(crate) fn remember(&mut self, read: impl FnMut(Pipe, u32) -> u32) {
        queue::remember(self.chip, &mut self.restore, read);
    }
}

/// The alignment of an address, and a size as that of a mapping, from what
/// [`MemoryRequest::align`] says. At least a page (`hfi_get_gmu_va_alignment()`).
pub(crate) fn sized(bytes: u32, align: u32) -> Option<(u32, u32)> {
    let of = |bits: u32| 1u32.checked_shl(bits & 0xff).map(|a| a.max(PAGE as u32));
    let bytes = bytes.checked_next_multiple_of(of(align >> 8)?)?;
    let at = of(align)?;
    (bytes > 0).then_some((at, bytes))
}

const fn access(write: bool, privileged: bool) -> Prot {
    let prot = if write { Prot::RW } else { Prot::READ };
    if privileged {
        prot.with(Prot::PRIV)
    } else {
        prot
    }
}

/// The submission that [`Scheduler::settle`] found guilty.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Settled {
    /// Whose it was.
    pub context: Context,
    /// Which.
    pub point: Point,
    /// It ran for too long or used a unit that is fused off. Linux refuses
    /// the context's work from here on; close it.
    pub condemned: bool,
}
