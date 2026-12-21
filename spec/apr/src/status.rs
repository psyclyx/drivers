//! ADSP command results. linux: techpack/audio/include/dsp/apr_audio-v2.h.
/// Success.
pub const OK: u32 = 0;
/// General failure.
pub const FAILED: u32 = 1;
/// Invalid parameter.
pub const BAD_PARAM: u32 = 2;
/// Unsupported command.
pub const UNSUPPORTED: u32 = 3;
/// Unsupported version.
pub const VERSION: u32 = 4;
/// Unexpected operation.
pub const UNEXPECTED: u32 = 5;
/// Unrecoverable failure.
pub const PANIC: u32 = 6;
/// Insufficient resources.
pub const NO_RESOURCE: u32 = 7;
/// Invalid handle.
pub const HANDLE: u32 = 8;
/// Already processed.
pub const ALREADY: u32 = 9;
/// Service unavailable.
pub const NOT_READY: u32 = 10;
/// Deferred.
pub const PENDING: u32 = 11;
/// Busy.
pub const BUSY: u32 = 12;
/// Aborted.
pub const ABORTED: u32 = 13;
/// Preempted.
pub const PREEMPTED: u32 = 14;
/// Continue.
pub const CONTINUE: u32 = 15;
/// Immediate.
pub const IMMEDIATE: u32 = 16;
/// Unimplemented.
pub const NOT_IMPLEMENTED: u32 = 17;
/// More input needed.
pub const NEED_MORE: u32 = 18;
/// Out of memory.
pub const NO_MEMORY: u32 = 20;
/// Item absent.
pub const NOT_EXIST: u32 = 21;
/// Terminated.
pub const TERMINATED: u32 = 0x0001_1174;
