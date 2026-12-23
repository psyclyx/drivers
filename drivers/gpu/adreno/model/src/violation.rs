//! What a driver did that hardware would punish later, or silently.

use crate::translate::{Access, Client};

/// A mistake of the driver or its embedder. A misbehaving user stream never
/// causes one: it shows up as CP errors, translation faults or a hang.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Violation {
    /// A register was touched while its power domain or clock was off.
    /// Reads returned [`GARBAGE`](crate::GARBAGE), writes were lost. The
    /// byte offset is from the GPU base.
    Unpowered(usize),
    /// An SP or TP register was touched with SPTPRAC off.
    SptpracOff(usize),
    /// SPTPRAC was switched on while GX was off.
    SptpracWithoutGx,
    /// GX was cut while SPTPRAC was on.
    SptpracLeftOn,
    /// Power or clocks were cut before the bus halt had drained everything
    /// since the last traffic.
    CutWithTraffic,
    /// The core was soft reset with work or a transaction outstanding.
    ResetWithTraffic,
    /// The core was reset or cut while an SMMU fault held a transaction.
    ResetWhileStalled,
    /// A soft reset lasted less than
    /// [`min_reset`](crate::ModelConfig::min_reset).
    ResetTooShort,
    /// `RBBM_GBIF_HALT`, which this chip never acknowledges.
    WrongHaltRegister,
    /// A halt step was requested before the one ahead of it had finished.
    HaltOutOfOrder,
    /// A bus halt was requested while an SMMU fault held a transaction, so
    /// that it cannot drain.
    HaltWhileStalled,
    /// The microcode engine was started with a bus halt asserted.
    StartedWhileHalted,
    /// The microcode engine was started without SPTPRAC.
    StartedWithoutSptprac,
    /// The clock gating table was written with the SP clock running.
    HwcgWithSpClock,
    /// A register that another driver owns was written.
    ForeignRegister(usize),
    /// A GMU register was used, on a chip without a GMU.
    NoGmu(usize),
    /// Nothing answers at this offset.
    NoDevice(usize),
    /// A block was left with 32-bit addresses when the engine started.
    AddressMode(u32),
    /// `NO_UPDATE` was clear on a chip without APRIV.
    RptrUpdateWithoutApriv,
    /// The ring moved or changed size while the engine was running.
    RingChangedWhileRunning,
    /// `CP_RB_WPTR` was outside the ring.
    WptrOutOfRange(u32),
    /// More was committed than the ring had free: unread commands are gone.
    RingOverrun,
    /// The microcode still starts with the file's leading dword.
    MicrocodeLeadingDword,
    /// What `CP_SQE_INSTR_BASE` points to is not the microcode.
    MicrocodeWrong,
    /// The microcode does not know `CP_WHERE_AM_I`.
    MicrocodeTooOld,
    /// Memory the kernel relies on refused a kernel access: it is not
    /// mapped in the current table, or with the wrong permissions.
    KernelAccessRefused(Client, Access, u64),
    /// Unprivileged commands may write this kernel memory.
    UserWritable(Client),
    /// The read pointer shadow is not privileged.
    ShadowNotPrivileged,
    /// The device read memory (64-byte line) that the CPU had written but
    /// not cleaned.
    Uncleaned(Client, u64),
    /// A packet (its operation, or the register it writes) came before
    /// `CP_ME_INIT`.
    BeforeInit(u32),
    /// `CP_ME_INIT` with a payload this chip does not take.
    MeInit,
    /// The zap image was started before `CP_ME_INIT` had finished.
    ZapTooEarly,
    /// `CP_SET_SECURE_MODE 0` without the zap image.
    SecureExitWithoutZap,
    /// `RBBM_SECVID_TRUST_CNTL` was tried where the secure world blocks it.
    TrustRegisterBlocked,
    /// Ordinary memory was used while the CP was still in secure mode.
    StillSecure,
    /// The CP was told to switch tables, but the secure world has not
    /// routed the context bank to it.
    ApertureClosed,
    /// The table was switched while the shader cache still held unwritten
    /// data of the old one.
    DirtyCacheAtSwitch,
    /// User commands ran with the previous table's data still cached.
    CacheNotInvalidated,
    /// A fence interrupt was raised with data still in the cache.
    FenceBeforeFlush,
    /// `INDIRECT_BUFFER` with the `IB_PRIV` bit, or `CP_MISC_CNTL` left
    /// privileged around it.
    PrivilegedUser,
    /// User commands ran with protected mode off.
    UserUnprotected,
    /// User commands ran with no protection table enabled.
    ProtectionNotProgrammed,
    /// A ring command touched a register it may not.
    ProtectedAccess(u32),
    /// A malformed header in the ring.
    BadRingPacket(u32),
    /// An operation the chip does not know, in the ring.
    UnknownRingOperation(u8),
    /// `CP_WHERE_AM_I` right after `CP_CONTEXT_SWITCH_YIELD`.
    YieldThenWhereAmI,
    /// Preemption and secure contexts are not modelled.
    Unsupported(u8),
}
