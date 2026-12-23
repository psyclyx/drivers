//! Layout of the memory shared with the firmware: the global (GLB), queue
//! group (CSG) and queue (CS) blocks, and the queues' own pages.
//!
//! linux: panthor_fw.h, structures `panthor_fw_*_iface`. Offsets carry
//! kbase's names (mali_kbase_csf_registers.h), because upstream names
//! structure members instead. `reg.offset` of a constant here is an offset
//! into its block. Where a block starts is read at run time: the control
//! block at [`CSF_MCU_SHARED_REGION_START`] holds MCU virtual addresses.
//!
//! A `REQ` word and its `ACK` share one bit layout, and so does the
//! `ACK_IRQ_MASK` beside them.

/// First MCU address shared with the host. The control block is here.
pub const CSF_MCU_SHARED_REGION_START: u32 = 0x0400_0000;
/// Bytes of address space the MCU may share with the host.
pub const CSF_MCU_SHARED_REGION_SIZE: u32 = 0x0400_0000;
/// Group 0's control block, from the global one.
pub const CSF_GROUP_CONTROL_OFFSET: usize = 0x1000;
/// Queue 0's control block, from its group's.
pub const CSF_STREAM_CONTROL_OFFSET: usize = 0x40;
/// Most groups an interface may declare.
pub const MAX_CSGS: usize = 31;
/// Fewest groups upstream accepts.
pub const MIN_CSGS: usize = 3;
/// Most queues per group.
pub const MAX_CS_PER_CSG: usize = 32;
/// Fewest queues per group upstream accepts.
pub const MIN_CS_PER_CSG: usize = 8;
/// Work registers the kernel's own instructions overwrite, from the top.
pub const CSF_UNPRESERVED_REG_COUNT: u8 = 4;
/// Distance from a queue's input page to its output page.
pub const CS_USER_OUTPUT_PAGE: usize = 0x1000;

hw::bitfield! {
    /// `GLB_VERSION`. Zero until the firmware runs.
    pub struct GlbVersion(u32) {
        /// Patch.
        PATCH: [0..16],
        /// Minor.
        MINOR: [16..24],
        /// Major.
        MAJOR: [24..32],
    }
}

hw::bitfield! {
    /// `GLB_FEATURES`.
    pub struct GlbFeatures(u32) {
        /// Iterator trace.
        ITER_TRACE_SUPPORTED: [4],
    }
}

hw::bitfield! {
    /// `GLB_PRFCNT_SIZE`, in units of 256 bytes.
    pub struct GlbPrfcntSize(u32) {
        /// Hardware counters.
        HARDWARE_SIZE: [0..16],
        /// Firmware counters.
        FIRMWARE_SIZE: [16..32],
    }
}

hw::bitfield! {
    /// `GLB_INSTR_FEATURES`.
    pub struct GlbInstrFeatures(u32) {
        /// How often the write offset is published.
        OFFSET_UPDATE_RATE: [0..4],
        /// Largest event.
        EVENT_SIZE_MAX: [4..8],
    }
}

hw::regs! {
    /// `GLB_CONTROL_BLOCK`, written by the firmware image and the firmware.
    pub map GLB_CONTROL {
        /// Interface version.
        GLB_VERSION: GlbVersion = 0x00;
        /// Features.
        GLB_FEATURES: GlbFeatures = 0x04;
        /// MCU address of the input block.
        GLB_INPUT_VA: u32 = 0x08;
        /// MCU address of the output block.
        GLB_OUTPUT_VA: u32 = 0x0c;
        /// Group slots.
        GLB_GROUP_NUM: u32 = 0x10;
        /// Bytes between group control blocks.
        GLB_GROUP_STRIDE: u32 = 0x14;
        /// Performance counter sizes.
        GLB_PRFCNT_SIZE: GlbPrfcntSize = 0x18;
        /// Instrumentation. Interface 1.1 and later.
        GLB_INSTR_FEATURES: GlbInstrFeatures = 0x1c;
    }
}

hw::regs! {
    /// `GROUP_CONTROL_BLOCK` of one group.
    pub map GROUP_CONTROL {
        /// Features.
        GROUP_FEATURES: u32 = 0x00;
        /// MCU address of the input block.
        GROUP_INPUT_VA: u32 = 0x04;
        /// MCU address of the output block.
        GROUP_OUTPUT_VA: u32 = 0x08;
        /// Bytes of a suspend buffer. Zero until the firmware runs.
        GROUP_SUSPEND_SIZE: u32 = 0x0c;
        /// Bytes of a protected suspend buffer.
        GROUP_PROTM_SUSPEND_SIZE: u32 = 0x10;
        /// Queues.
        GROUP_STREAM_NUM: u32 = 0x14;
        /// Bytes between queue control blocks.
        GROUP_STREAM_STRIDE: u32 = 0x18;
    }
}

hw::bitfield! {
    /// `STREAM_FEATURES`.
    pub struct StreamFeatures(u32) {
        /// Work registers minus one.
        WORK_REGISTERS: [0..8],
        /// Scoreboard entries.
        SCOREBOARDS: [8..16],
        /// Runs compute work.
        COMPUTE: [16],
        /// Runs fragment work.
        FRAGMENT: [17],
        /// Runs tiler work.
        TILER: [18],
        /// Runs neural work.
        NEURAL: [19],
    }
}

hw::regs! {
    /// `STREAM_CONTROL_BLOCK` of one queue.
    pub map STREAM_CONTROL {
        /// Capabilities.
        STREAM_FEATURES: StreamFeatures = 0x0;
        /// MCU address of the input block.
        STREAM_INPUT_VA: u32 = 0x4;
        /// MCU address of the output block.
        STREAM_OUTPUT_VA: u32 = 0x8;
    }
}

hw::bitfield! {
    /// `GLB_REQ`, `GLB_ACK`, `GLB_ACK_IRQ_MASK`.
    pub struct GlbReq(u32) {
        /// Halt the MCU. Never acknowledged: `MCU_STATUS` tells.
        HALT: [0],
        /// Take over `GLB_PROGRESS_TIMER`.
        CFG_PROGRESS_TIMER: [1],
        /// Take over `GLB_ALLOC_EN`.
        CFG_ALLOC_EN: [2],
        /// Take over `GLB_PWROFF_TIMER`.
        CFG_PWROFF_TIMER: [3],
        /// Enter protected mode.
        PROTM_ENTER: [4],
        /// Performance counters on.
        PRFCNT_ENABLE: [5],
        /// Sample them.
        PRFCNT_SAMPLE: [6],
        /// GPU counters on.
        COUNTER_ENABLE: [7],
        /// Prove to be alive.
        PING: [8],
        /// Take over configuration entries.
        FIRMWARE_CONFIG_UPDATE: [9],
        /// A level: report idleness. `GLB_IDLE_TIMER` is read when it rises.
        IDLE_ENABLE: [10],
        /// Iterator trace on.
        ITER_TRACE_ENABLE: [11],
        /// Sleep.
        SLEEP: [12],
        /// Take over `GLB_EVICTION_TIMER`.
        CFG_EVICTION_TIMER: [16],
        /// Compute endpoints idle.
        INACTIVE_COMPUTE: [20],
        /// Fragment endpoints idle.
        INACTIVE_FRAGMENT: [21],
        /// Tiler idle.
        INACTIVE_TILER: [22],
        /// Event: protected mode ended.
        PROTM_EXIT: [23],
        /// Event: counter buffer half full.
        PRFCNT_THRESHOLD: [24],
        /// Event: counter buffer overflowed.
        PRFCNT_OVERFLOW: [25],
        /// Event: every group on a slot is idle.
        IDLE_EVENT: [26],
        /// The firmware died. In `GLB_ACK` only.
        FATAL: [27],
        /// Debug event from the firmware.
        DEBUG_CSF_REQ: [30],
        /// Debug request from the host.
        DEBUG_HOST_REQ: [31],
    }
}

hw::bitfield! {
    /// `GLB_PWROFF_TIMER`, `GLB_IDLE_TIMER`, `GLB_EVICTION_TIMER`.
    pub struct GlbTimer(u32) {
        /// Ticks, or units of 1024 ticks: see [`GlbTimerConfig`].
        TIMEOUT: [0..31],
        /// Set: GPU cycles. Clear: system timestamp.
        TIMER_SOURCE: [31],
    }
}

hw::bitfield! {
    /// `GLB_PWROFF_TIMER_CONFIG`, `GLB_IDLE_TIMER_CONFIG`,
    /// `GLB_EVICTION_TIMER_CONFIG`.
    pub struct GlbTimerConfig(u32) {
        /// Set: the timer counts ticks. Clear: units of 1024 ticks.
        NO_MODIFIER: [0],
        /// Idle timer only: the firmware sleeps by itself.
        SLEEP_ON_IDLE: [9],
    }
}

hw::bitfield! {
    /// `GLB_PRFCNT_CONFIG`.
    pub struct GlbPrfcntConfig(u32) {
        /// log2-coded number of buffer entries.
        SIZE: [0..8],
        /// Counter set.
        SET_SELECT: [8..10],
        /// Metadata in each sample.
        METADATA_ENABLE: [10],
    }
}

hw::bitfield! {
    /// `GLB_DEBUG_REQ` and `GLB_DEBUG_ACK`.
    pub struct GlbDebugReq(u32) {
        /// Unit test: write through an address space.
        FW_AS_WRITE: [4],
        /// Unit test: read through an address space.
        FW_AS_READ: [5],
        /// Run the mode below.
        DEBUG_RUN: [23],
        /// 1 dumps the firmware's memory.
        RUN_MODE: [24..32],
    }
}

hw::regs! {
    /// `GLB_INPUT_BLOCK`, written by the host.
    pub map GLB_INPUT {
        /// Requests.
        GLB_REQ: GlbReq = 0x000;
        /// Acknowledgements that interrupt.
        GLB_ACK_IRQ_MASK: GlbReq = 0x004;
        /// Bit per group whose requests changed. A toggle against
        /// `GLB_DB_ACK`.
        GLB_DB_REQ: u32 = 0x008;
        /// GPU cycles / 1024 without progress before a group is reported.
        GLB_PROGRESS_TIMER: u32 = 0x010;
        /// Idle time before the MCU powers a core off. Zero hands core
        /// power to the host.
        GLB_PWROFF_TIMER: GlbTimer = 0x014;
        /// Shader cores the MCU may use.
        GLB_ALLOC_EN: u64 = 0x018;
        /// Address space of the counter buffer.
        GLB_PRFCNT_JASID: u32 = 0x024;
        /// Counter buffer.
        GLB_PRFCNT_BASE: u64 = 0x028;
        /// Samples consumed.
        GLB_PRFCNT_EXTRACT: u32 = 0x030;
        /// Buffer size and counter set.
        GLB_PRFCNT_CONFIG: GlbPrfcntConfig = 0x040;
        /// Groups counted.
        GLB_PRFCNT_CSG_SELECT: u32 = 0x044;
        /// Firmware counters.
        GLB_PRFCNT_FW_EN: u32 = 0x048;
        /// Group counters.
        GLB_PRFCNT_CSG_EN: u32 = 0x04c;
        /// Frontend counters.
        GLB_PRFCNT_CSF_EN: u32 = 0x050;
        /// Shader core counters.
        GLB_PRFCNT_SHADER_EN: u32 = 0x054;
        /// Tiler counters.
        GLB_PRFCNT_TILER_EN: u32 = 0x058;
        /// MMU and L2 counters.
        GLB_PRFCNT_MMU_L2_EN: u32 = 0x05c;
        /// Idle time before `IDLE_EVENT`.
        GLB_IDLE_TIMER: GlbTimer = 0x080;
        /// Unit of the idle timer.
        GLB_IDLE_TIMER_CONFIG: GlbTimerConfig = 0x084;
        /// Unit of the power-off timer.
        GLB_PWROFF_TIMER_CONFIG: GlbTimerConfig = 0x088;
        /// Time to take resources from a group.
        GLB_EVICTION_TIMER: GlbTimer = 0x090;
        /// Unit of the eviction timer.
        GLB_EVICTION_TIMER_CONFIG: GlbTimerConfig = 0x094;
        /// Debug arguments.
        GLB_DEBUG_ARG_IN: u32 = 0xfe0, array(4, 4);
        /// Debug acknowledgements that interrupt.
        GLB_DEBUG_ACK_IRQ_MASK: GlbDebugReq = 0xff8;
        /// Debug requests.
        GLB_DEBUG_REQ: GlbDebugReq = 0xffc;
    }
}

hw::regs! {
    /// `GLB_OUTPUT_BLOCK`, written by the firmware.
    pub map GLB_OUTPUT {
        /// Acknowledgements and events.
        GLB_ACK: GlbReq = 0x000;
        /// Group doorbells seen.
        GLB_DB_ACK: u32 = 0x008;
        /// Why the firmware died: one of [`halt_status`]. Upstream calls it
        /// `halt_status`.
        GLB_FATAL_STATUS: u32 = 0x010;
        /// Counter state. Upstream only.
        GLB_PRFCNT_STATUS: u32 = 0x014;
        /// Samples produced.
        GLB_PRFCNT_INSERT: u32 = 0x018;
        /// Detail.
        GLB_FATAL_INFO: u64 = 0x020;
        /// Debug results.
        GLB_DEBUG_ARG_OUT: u32 = 0xfe0, array(4, 4);
        /// Debug acknowledgements.
        GLB_DEBUG_ACK: GlbDebugReq = 0xffc;
    }
}

/// Values of `GLB_FATAL_STATUS`.
///
/// linux: enum panthor_fw_halt_status
pub mod halt_status {
    /// Halted as requested.
    pub const OK: u32 = 0;
    /// The firmware hit an assertion.
    pub const ON_PANIC: u32 = 0x4e;
    /// Its watchdog expired.
    pub const ON_WATCHDOG_EXPIRATION: u32 = 0x4f;
}

hw::bitfield! {
    /// `CSG_REQ`, `CSG_ACK`, `CSG_ACK_IRQ_MASK`.
    pub struct CsgReq(u32) {
        /// A level, one of the `STATE_` constants.
        STATE: [0..3],
        /// Take over `CSG_EP_REQ`.
        EP_CFG: [4],
        /// Refresh the status words.
        STATUS_UPDATE: [5],
        /// Event: some sync object changed.
        SYNC_UPDATE: [28],
        /// Event: the group went idle.
        IDLE: [29],
        /// Mask only: a queue doorbell was seen.
        DOORBELL: [30],
        /// Event: no progress within `GLB_PROGRESS_TIMER`.
        PROGRESS_TIMER_EVENT: [31],
    }
}
impl CsgReq {
    /// Stop and forget.
    pub const STATE_TERMINATE: u32 = 0;
    /// Start afresh.
    pub const STATE_START: u32 = 1;
    /// Stop and save to the suspend buffer.
    pub const STATE_SUSPEND: u32 = 2;
    /// Continue from the suspend buffer.
    pub const STATE_RESUME: u32 = 3;
}

hw::bitfield! {
    /// `CSG_EP_REQ`: the most endpoints a group may use, and its priority.
    pub struct CsgEpReq(u32) {
        /// Compute endpoints.
        COMPUTE_EP: [0..8],
        /// Fragment endpoints.
        FRAGMENT_EP: [8..16],
        /// Tiler endpoints, one at most.
        TILER_EP: [16..20],
        /// Compute endpoints are not shared.
        EXCLUSIVE_COMPUTE: [20],
        /// Fragment endpoints are not shared.
        EXCLUSIVE_FRAGMENT: [21],
        /// 15 is the highest. Must differ between groups on slots.
        PRIORITY: [28..32],
    }
}

hw::regs! {
    /// `CSG_INPUT_BLOCK`, written by the host.
    pub map CSG_INPUT {
        /// Requests.
        CSG_REQ: CsgReq = 0x00;
        /// Acknowledgements that interrupt.
        CSG_ACK_IRQ_MASK: CsgReq = 0x04;
        /// Bit per queue whose requests changed. A toggle against
        /// `CSG_DB_ACK`.
        CSG_DB_REQ: u32 = 0x08;
        /// Queue interrupts seen. A copy of `CSG_IRQ_REQ`.
        CSG_IRQ_ACK: u32 = 0x0c;
        /// Shader cores allowed for compute.
        CSG_ALLOW_COMPUTE: u64 = 0x20;
        /// Shader cores allowed for fragment work.
        CSG_ALLOW_FRAGMENT: u64 = 0x28;
        /// Tilers allowed.
        CSG_ALLOW_OTHER: u32 = 0x30;
        /// Endpoints and priority. Read at start, at resume and on `EP_CFG`.
        CSG_EP_REQ: CsgEpReq = 0x34;
        /// Its successor from interface 4.0. Unused here.
        CSG_EP_REQ2: u64 = 0x38;
        /// MCU address of the suspend buffer.
        CSG_SUSPEND_BUF: u64 = 0x40;
        /// MCU address of the protected suspend buffer.
        CSG_PROTM_SUSPEND_BUF: u64 = 0x48;
        /// Address space slot in the low four bits.
        CSG_CONFIG: u32 = 0x50;
        /// Iterator trace.
        CSG_ITER_TRACE_CONFIG: u32 = 0x54;
        /// Tasks per endpoint. Architecture 14.8.
        CSG_ENDPOINT_TASK_LIMIT: u32 = 0x58;
        /// Deferred vertex shading buffer.
        CSG_DVS_BUF: u64 = 0x60;
    }
}

hw::bitfield! {
    /// `CSG_STATUS_EP_CURRENT`.
    pub struct CsgStatusEpCurrent(u32) {
        /// Compute endpoints held.
        COMPUTE_EP: [0..8],
        /// Fragment endpoints held.
        FRAGMENT_EP: [8..16],
        /// Tiler endpoints held.
        TILER_EP: [16..20],
    }
}

hw::bitfield! {
    /// `CSG_STATUS_EP_REQ`.
    pub struct CsgStatusEpReq(u32) {
        /// Compute endpoints wanted.
        COMPUTE_EP: [0..8],
        /// Fragment endpoints wanted.
        FRAGMENT_EP: [8..16],
        /// Tiler endpoints wanted.
        TILER_EP: [16..20],
        /// Compute endpoints wanted exclusively.
        EXCLUSIVE_COMPUTE: [20],
        /// Fragment endpoints wanted exclusively.
        EXCLUSIVE_FRAGMENT: [21],
    }
}

hw::bitfield! {
    /// `CSG_STATUS_STATE`.
    pub struct CsgStatusState(u32) {
        /// Nothing to do.
        IDLE: [0],
    }
}

hw::regs! {
    /// `CSG_OUTPUT_BLOCK`, written by the firmware.
    pub map CSG_OUTPUT {
        /// Acknowledgements and events.
        CSG_ACK: CsgReq = 0x00;
        /// Queue doorbells seen.
        CSG_DB_ACK: u32 = 0x08;
        /// Bit per queue with an interrupt. A toggle against `CSG_IRQ_ACK`.
        CSG_IRQ_REQ: u32 = 0x0c;
        /// Endpoints held.
        CSG_STATUS_EP_CURRENT: CsgStatusEpCurrent = 0x10;
        /// Endpoints wanted.
        CSG_STATUS_EP_REQ: CsgStatusEpReq = 0x14;
        /// Idleness.
        CSG_STATUS_STATE: CsgStatusState = 0x18;
        /// Queues that wait for resources (`CSG_RESOURCE_DEP`,
        /// `resource_dep`). After a progress timeout, kbase reads the
        /// stalled resource class here (`CSG_PROGRESS_TIMER_STATE`).
        CSG_RESOURCE_DEP: u32 = 0x1c;
    }
}

hw::bitfield! {
    /// `CS_REQ`, `CS_ACK`, `CS_ACK_IRQ_MASK`.
    pub struct CsReq(u32) {
        /// A level, one of the `STATE_` constants.
        STATE: [0..3],
        /// Report progress of the ring.
        EXTRACT_EVENT: [4],
        /// A level: waiting on a sync object counts as idle.
        IDLE_SYNC_WAIT: [8],
        /// A level: waiting for protected mode counts as idle.
        IDLE_PROTM_PEND: [9],
        /// A level: an empty ring counts as idle.
        IDLE_EMPTY: [10],
        /// A level: waiting for resources counts as idle.
        IDLE_RESOURCE_REQ: [11],
        /// A level: waiting on a shared scoreboard counts as idle.
        IDLE_SHARED_SB_DEC: [12],
        /// Event: the tiler heap is full.
        TILER_OOM: [26],
        /// Event: the stream wants protected mode.
        PROTM_PEND: [27],
        /// Event: the queue stopped for good.
        FATAL: [30],
        /// Event: a job failed. The queue goes on after its error barrier.
        FAULT: [31],
    }
}
impl CsReq {
    /// Stop.
    pub const STATE_STOP: u32 = 0;
    /// Run.
    pub const STATE_START: u32 = 1;
}

hw::bitfield! {
    /// `CS_CONFIG`.
    pub struct CsConfig(u32) {
        /// Priority within the group.
        PRIORITY: [0..4],
        /// Doorbell page that announces new work.
        USER_DOORBELL: [8..16],
    }
}

hw::bitfield! {
    /// `CS_INSTR_CONFIG`.
    pub struct CsInstrConfig(u32) {
        /// Address space of the buffer.
        JASID: [0..4],
        /// Bytes per event, log2.
        EVENT_SIZE: [4..8],
        /// Bit per event kind.
        EVENT_STATE: [16..24],
    }
}

hw::regs! {
    /// `CS_KERNEL_INPUT_BLOCK`, written by the host.
    pub map CS_KERNEL_INPUT {
        /// Requests.
        CS_REQ: CsReq = 0x00;
        /// Priority and doorbell.
        CS_CONFIG: CsConfig = 0x04;
        /// Acknowledgements that interrupt.
        CS_ACK_IRQ_MASK: CsReq = 0x0c;
        /// Ring, in the group's address space.
        CS_BASE: u64 = 0x10;
        /// Its size, a power of two.
        CS_SIZE: u32 = 0x18;
        /// First new heap chunk, or zero.
        CS_TILER_HEAP_START: u64 = 0x20;
        /// Last new heap chunk, or zero.
        CS_TILER_HEAP_END: u64 = 0x28;
        /// MCU address of the input page ([`CS_USER_INPUT_BLOCK`]).
        CS_USER_INPUT: u64 = 0x30;
        /// MCU address of the output page ([`CS_USER_OUTPUT_BLOCK`]).
        CS_USER_OUTPUT: u64 = 0x38;
        /// Instrumentation.
        CS_INSTR_CONFIG: CsInstrConfig = 0x40;
        /// Instrumentation buffer size.
        CS_INSTR_BUFFER_SIZE: u32 = 0x44;
        /// Instrumentation buffer.
        CS_INSTR_BUFFER_BASE: u64 = 0x48;
        /// Where its write offset is published.
        CS_INSTR_BUFFER_OFFSET_POINTER: u64 = 0x50;
    }
}

hw::bitfield! {
    /// `CS_STATUS_WAIT`.
    pub struct CsStatusWait(u32) {
        /// Scoreboard entries waited for.
        SB_MASK: [0..16],
        /// Which kind of instruction waits on them: 0 none, 8 `WAIT`.
        SB_SOURCE: [16..20],
        /// One of the `CONDITION_` constants.
        SYNC_WAIT_CONDITION: [24..28],
        /// Waits for a progress event.
        PROGRESS_WAIT: [28],
        /// Waits for protected mode.
        PROTM_PEND: [29],
        /// The sync object is 64 bits wide.
        SYNC_WAIT_SIZE: [30],
        /// Waits on a sync object.
        SYNC_WAIT: [31],
    }
}
impl CsStatusWait {
    /// Until the object is at most the value.
    pub const CONDITION_LE: u32 = 0;
    /// Until the object is above the value.
    pub const CONDITION_GT: u32 = 1;
    /// Until the object is at least the value.
    pub const CONDITION_GE: u32 = 5;
}

hw::bitfield! {
    /// `CS_STATUS_BLOCKED_REASON`.
    pub struct CsStatusBlockedReason(u32) {
        /// One of [`blocked_reason`].
        REASON: [0..4],
    }
}

/// Values of [`CsStatusBlockedReason::REASON`].
pub mod blocked_reason {
    /// Not blocked.
    pub const UNBLOCKED: u32 = 0;
    /// Scoreboard.
    pub const SB_WAIT: u32 = 1;
    /// Progress event.
    pub const PROGRESS_WAIT: u32 = 2;
    /// Sync object.
    pub const SYNC_WAIT: u32 = 3;
    /// A deferred instruction.
    pub const DEFERRED: u32 = 4;
    /// Endpoints.
    pub const RESOURCE: u32 = 5;
    /// Cache flush.
    pub const FLUSH: u32 = 6;
}

hw::bitfield! {
    /// `CS_FAULT` and `CS_FATAL`.
    pub struct CsException(u32) {
        /// One of [`crate::regs::exception`].
        EXCEPTION_TYPE: [0..8],
        /// Depends on the type.
        EXCEPTION_DATA: [8..32],
    }
}

hw::regs! {
    /// `CS_KERNEL_OUTPUT_BLOCK`, written by the firmware.
    pub map CS_KERNEL_OUTPUT {
        /// Acknowledgements and events.
        CS_ACK: CsReq = 0x00;
        /// Instruction the queue is at.
        CS_STATUS_CMD_PTR: u64 = 0x40;
        /// What it waits for.
        CS_STATUS_WAIT: CsStatusWait = 0x48;
        /// Resource classes requested.
        CS_STATUS_REQ_RESOURCE: u32 = 0x4c;
        /// Sync object waited on.
        CS_STATUS_WAIT_SYNC_POINTER: u64 = 0x50;
        /// Value compared with.
        CS_STATUS_WAIT_SYNC_VALUE: u32 = 0x58;
        /// Scoreboard entries in use, a bit each.
        CS_STATUS_SCOREBOARDS: u32 = 0x5c;
        /// Why the queue does not run.
        CS_STATUS_BLOCKED_REASON: CsStatusBlockedReason = 0x60;
        /// High half of the value.
        CS_STATUS_WAIT_SYNC_VALUE_HI: u32 = 0x64;
        /// Cause of `CsReq::FAULT`.
        CS_FAULT: CsException = 0x80;
        /// Cause of `CsReq::FATAL`.
        CS_FATAL: CsException = 0x84;
        /// Detail, often an address.
        CS_FAULT_INFO: u64 = 0x88;
        /// Detail, often an address.
        CS_FATAL_INFO: u64 = 0x90;
        /// Tiler jobs started.
        CS_HEAP_VT_START: u32 = 0xc0;
        /// Tiler jobs finished.
        CS_HEAP_VT_END: u32 = 0xc4;
        /// Fragment jobs finished.
        CS_HEAP_FRAG_END: u32 = 0xcc;
        /// Heap context that ran out.
        CS_HEAP_ADDRESS: u64 = 0xd0;
    }
}

hw::regs! {
    /// `CS_USER_INPUT_BLOCK`: a queue's input page, written by whoever
    /// fills the ring. Offsets count bytes and never wrap.
    pub map CS_USER_INPUT_BLOCK {
        /// End of the valid instructions.
        CS_INSERT: u64 = 0x0;
        /// Where to begin when the queue starts.
        CS_EXTRACT_INIT: u64 = 0x8;
    }
}

hw::regs! {
    /// `CS_USER_OUTPUT_BLOCK`: a queue's output page, written by the
    /// firmware.
    pub map CS_USER_OUTPUT_BLOCK {
        /// Instructions consumed.
        CS_EXTRACT: u64 = 0x0;
        /// Bit 0: the queue is in hardware.
        CS_ACTIVE: u32 = 0x8;
    }
}
