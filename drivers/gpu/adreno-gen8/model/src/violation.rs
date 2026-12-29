//! Mistakes of the driver or its embedder, and misbehaviour on request.

/// Something the hardware would not forgive. A user stream alone never
/// causes one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Violation {
    /// An access to a register without power, at this offset.
    Unpowered(usize),
    /// An offset where no register is.
    NoDevice(usize),
    /// The GMU left reset while the resource controller slept.
    StartedAsleep,
    /// The GMU left reset with this setting wrong.
    GmuSetup(&'static str),
    /// The queues' table is not what the firmware expects.
    QueueTable,
    /// The host overwrote messages, or left an index out of range.
    CommandQueue,
    /// A message at the wrong time, by number.
    Early(u8),
    /// The scheduler's parameters or its trace buffer are not what the
    /// firmware expects.
    Parameters,
    /// Memory of this kind that the firmware asked for is not there, not
    /// clear, or not the same as last time.
    Memory(u32),
    /// A context's queue holds something else than work of that context.
    ContextQueue,
    /// Fences without the feature, out of order, or of a context that the
    /// firmware does not have.
    Fences,
    /// The ring was started with the bus halted.
    StartedWhileHalted,
    /// The GPU was started before this was set.
    CoreSetup(&'static str),
    /// A ring packet, or the fetch of one, was refused at this address.
    KernelAccessRefused(u64),
    /// The kernel used a table while its context bank was closed.
    ApertureClosed,
    /// The table changed while the other thread ran a stream.
    SwitchWhileBinning,
    /// The host asked for a change of rings while the firmware was still
    /// waking the core.
    SwitchWhileWaking,
    /// It touched the ring, or asked for another change, before one was done.
    SwitchWhileChanging,
    /// A ring's record is not what the microcode expects.
    Record(&'static str),
    /// The counters of one ring's work were left for the next.
    CountersKept,
    /// A stream ran while the GPU was in secure mode.
    StillSecure,
    /// Secure mode was to be left without a zap image.
    SecureExitWithoutZap,
    /// The register that leaves it is not the host's here.
    TrustRegisterBlocked,
    /// The zap image was loaded before the microcode ran.
    ZapTooEarly,
    /// A stream got the kernel's rights.
    PrivilegedUser,
    /// A stream ran while its on-chip memory was open to all, because the
    /// register that guards it was lost in secure mode.
    MemoryUnguarded,
    /// The host used this register while nothing kept the core from
    /// collapsing.
    Exposed(usize),
    /// A write pointer outside the ring.
    WptrOutOfRange(u32),
    /// More work than the ring has room for.
    RingOverrun,
    /// The core collapsed and what is to be restored is not listed.
    RestoreList,
    /// The interrupt lines were taken away with work running.
    CutWithTraffic,
    /// CX went off with GX on.
    CoreLeftOn,
    /// CX went off with the GMU's votes in force.
    VotesLeftOn,
    /// The bus was halted while the SMMU held a transaction.
    HaltWhileStalled,
    /// A packet the model does not have, from the kernel.
    UnknownPacket(u32),
    /// A clock gating register was written while gating was on.
    GatingInUse,
}

/// Misbehaviour. Persistent until [`Model::repair`](crate::Model::repair),
/// unless it says otherwise.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Injection {
    /// The firmware never says that it runs.
    NoBoot,
    /// It never takes the queues.
    NoQueues,
    /// It answers nothing any more.
    Mute,
    /// It fails an assertion, now.
    Assert,
    /// It reports an error in the next message queue, once.
    ReportError(u32),
    /// It refuses this message.
    Refuse(u8),
    /// It answers this message as an unknown one.
    Unknown(u8),
    /// It reports this error of what runs, now (`GMU_GPU_*`).
    Bad(u32),
    /// It puts an answer to nobody in front of the next one, once.
    StaleAnswer,
    /// It writes something for the log, now.
    Trace(u32),
    /// It does not know hardware fences.
    NoFences,
    /// It takes fences and never signals them.
    KeepsFences,
    /// The core does not come on.
    CoreStuck,
    /// The same, but the firmware says that it did.
    CoreLies,
    /// The core never collapses.
    StaysOn,
    /// The core counts as busy for ever.
    Busy,
    /// Votes never arrive.
    VotesStuck,
    /// The resource controller does not answer.
    RsccStuck,
    /// The bus does not halt.
    HaltStuck,
    /// The bus does not drop what the core left.
    ReinitStuck,
    /// Clock gating settings do not arrive.
    GatingStuck,
    /// The command processor reads nothing more.
    CpStuck,
    /// The command processor never leaves its ring.
    ChangeStuck,
    /// This many interrupts are lost.
    DropInterrupts(u32),
    /// These causes, now.
    Raise(u32),
}
