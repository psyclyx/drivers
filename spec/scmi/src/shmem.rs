//! Shared memory of one channel, in bytes from its start.
//! linux: struct `scmi_shared_mem` in shmem.c.

/// Channel status.
pub const STATUS: usize = 0x4;
/// Status: the last transfer failed.
pub const STATUS_ERROR: u32 = 1 << 1;
/// Status: the channel belongs to the sender.
pub const STATUS_FREE: u32 = 1 << 0;
/// Flags.
pub const FLAGS: usize = 0x10;
/// Flag: interrupt the sender when the reply is there.
pub const FLAG_INTERRUPT: u32 = 1 << 0;
/// Bytes of header and payload.
pub const LENGTH: usize = 0x14;
/// Message header.
pub const HEADER: usize = 0x18;
/// Payload. A reply has its status word first.
pub const PAYLOAD: usize = 0x1c;

/// Payload words of a channel with `bytes` of memory.
#[must_use]
pub const fn payload_words(bytes: usize) -> usize {
    bytes.saturating_sub(PAYLOAD) / 4
}
/// The value of [`LENGTH`] for a payload.
#[must_use]
pub const fn length(payload_words: usize) -> u32 {
    4 + 4 * payload_words as u32
}
/// Payload words for a value of [`LENGTH`]. Zero if it is too small.
#[must_use]
pub const fn words(length: u32) -> usize {
    (length.saturating_sub(4) / 4) as usize
}
