//! Command stream instructions, as an assembler for tests.
//!
//! An instruction is a `u64` with its opcode in bits 63:56. `reg` arguments
//! are work register numbers. A 64-bit operand takes that register and the
//! next.
//!
//! | Instructions | Encoding from |
//! |---|---|
//! | [`mov32`], [`mov48`], [`wait`], [`call`], [`flush_cache2`], [`store_state`], [`error_barrier`], 64-bit [`sync_add`] | panthor `prepare_job_instrs()` |
//! | [`sync_set`], [`sync_wait`], 32-bit forms | kbase mali_kbase_csf_sync.c |
//! | [`load`], [`store`], [`branch`], [`heap_set`], [`protected_region`] | no kernel source: the layout is a recollection of the public Mesa description, unconfirmed |
//! | [`run_compute`], [`run_idvs`], [`run_fragment`] | real opcodes, operands invented for this model |

/// Scoreboard entry bits, for [`wait`].
pub const ALL_SCOREBOARDS: u16 = 0xff;

/// Conditions of [`sync_wait`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Condition {
    /// Until the object is at most the value.
    Le = 0,
    /// Until it is above.
    Gt = 1,
    /// Until it is at least the value.
    Ge = 5,
}

const fn op(code: u8, hi: u8, a: u8, b: u8, low: u32) -> u64 {
    (code as u64) << 56 | (hi as u64) << 48 | (a as u64) << 40 | (b as u64) << 32 | low as u64
}

/// Nothing.
#[must_use]
pub const fn nop() -> u64 {
    0
}
/// `reg = value`, 48 bits into a pair.
#[must_use]
pub const fn mov48(reg: u8, value: u64) -> u64 {
    assert!(value >> 48 == 0);
    op(1, reg, 0, 0, 0) | value
}
/// `reg = value`.
#[must_use]
pub const fn mov32(reg: u8, value: u32) -> u64 {
    op(2, reg, 0, 0, value)
}
/// Wait until the scoreboard entries in `mask` are clear.
#[must_use]
pub const fn wait(mask: u16) -> u64 {
    op(3, 0, 0, 0, (mask as u32) << 16)
}
/// Shader work: `job` points to a [`Job`]. Holds scoreboard entry `slot`.
#[must_use]
pub const fn run_compute(job: u8, slot: u8) -> u64 {
    op(4, slot, job, 0, 0)
}
/// Tiler work that fills as many heap chunks as `chunks` holds.
#[must_use]
pub const fn run_idvs(chunks: u8, slot: u8) -> u64 {
    op(6, slot, chunks, 0, 0)
}
/// Fragment work: finishes one render pass of the heap.
#[must_use]
pub const fn run_fragment(slot: u8) -> u64 {
    op(7, slot, 0, 0, 0)
}
/// Load the registers `reg + n` for bits n of `mask` from `address`, where
/// they follow each other without gaps.
#[must_use]
pub const fn load(reg: u8, address: u8, mask: u16, offset: i16) -> u64 {
    op(
        20,
        reg,
        address,
        0,
        (mask as u32) << 16 | offset.cast_unsigned() as u32,
    )
}
/// Store them.
#[must_use]
pub const fn store(reg: u8, address: u8, mask: u16, offset: i16) -> u64 {
    op(
        21,
        reg,
        address,
        0,
        (mask as u32) << 16 | offset.cast_unsigned() as u32,
    )
}
/// Jump by `offset` instructions from the next one, always. Only in a
/// called stream, not in the ring.
#[must_use]
pub const fn branch(offset: i16) -> u64 {
    op(22, 0, 0, 0, 6 << 28 | offset.cast_unsigned() as u32)
}
/// Run `size` bytes (a register) of instructions at `address` (a pair).
#[must_use]
pub const fn call(address: u8, size: u8) -> u64 {
    op(32, 0, address, size, 0)
}
/// Flush caches. `mode` is the payload of `GPU_CMD`'s flush, 0x233 for
/// everything. Skipped if `flush_id` is neither zero nor the latest.
#[must_use]
pub const fn flush_cache2(mode: u16, flush_id: u8, slot: u8) -> u64 {
    op(36, slot, flush_id, 0, mode as u32)
}
/// Add to a sync object. `wide`: 64 bits. `propagate`: also store the
/// stream's error state in it.
#[must_use]
pub const fn sync_add(wide: bool, address: u8, value: u8, propagate: bool) -> u64 {
    op(
        if wide { 51 } else { 37 },
        0,
        address,
        value,
        propagate as u32,
    )
}
/// Set a sync object.
#[must_use]
pub const fn sync_set(wide: bool, address: u8, value: u8, propagate: bool) -> u64 {
    op(
        if wide { 52 } else { 38 },
        0,
        address,
        value,
        propagate as u32,
    )
}
/// Wait for a sync object. Unless `reject`, an error in it becomes a fault
/// of this stream (the meaning of the bit is this model's assumption).
#[must_use]
pub const fn sync_wait(
    wide: bool,
    address: u8,
    value: u8,
    condition: Condition,
    reject: bool,
) -> u64 {
    let code = if wide { 53 } else { 39 };
    op(
        code,
        0,
        address,
        value,
        (condition as u32) << 28 | reject as u32,
    )
}
/// Store the timestamp (`kind` 0) or the cycle count (1).
#[must_use]
pub const fn store_state(address: u8, kind: u8) -> u64 {
    op(40, 0, address, kind, 0)
}
/// Ask for protected mode and wait for it.
#[must_use]
pub const fn protected_region() -> u64 {
    op(41, 0, 0, 0, 0)
}
/// End the error state.
#[must_use]
pub const fn error_barrier() -> u64 {
    op(47, 0, 0, 0, 0)
}
/// Use the heap context at `address`. In this model its first word is the
/// encoded pointer to the first chunk.
#[must_use]
pub const fn heap_set(address: u8) -> u64 {
    op(48, 0, address, 0, 0)
}
/// Call the stream at `address`, as long as `size` says, when the host has no
/// heap chunk. Mesa: v11.xml `CS SET_EXCEPTION_HANDLER`, type `TILER_OOM`
#[must_use]
pub const fn on_no_chunk(address: u8, size: u8) -> u64 {
    op(25, 0, address, size, 2)
}
/// Give the chunks of the pass back. `last`: it is over, and is counted.
/// Mesa: v11.xml `CS FINISH_FRAGMENT`
#[must_use]
pub const fn finish_fragment(first: u8, end: u8, last: bool) -> u64 {
    op(11, 0, first, end, last as u32)
}
/// An opcode that does not exist.
#[must_use]
pub const fn illegal() -> u64 {
    op(0xff, 0, 0, 0, 0)
}

/// Instructions as memory holds them.
#[must_use]
pub fn bytes(program: &[u64]) -> Vec<u8> {
    program.iter().flat_map(|i| i.to_le_bytes()).collect()
}

/// What [`run_compute`] points to, 24 bytes: a shader that writes a word.
#[derive(Clone, Copy, Debug)]
pub struct Job {
    /// Where, through the shader cores' caches.
    pub address: u64,
    /// What.
    pub value: u32,
    /// Run time in microseconds. [`Job::FOREVER`] hangs.
    pub micros: u32,
    /// Fail with this exception type instead of writing. Zero for none.
    pub fault: u8,
}

impl Job {
    /// Never finishes.
    pub const FOREVER: u32 = u32::MAX;

    /// As memory holds it.
    #[must_use]
    pub fn bytes(self) -> [u8; 24] {
        let mut b = [0; 24];
        b[..8].copy_from_slice(&self.address.to_le_bytes());
        b[8..12].copy_from_slice(&self.value.to_le_bytes());
        b[12..16].copy_from_slice(&self.micros.to_le_bytes());
        b[16] = self.fault;
        b
    }

    pub(crate) fn parse(b: &[u8; 24]) -> Self {
        let word = |at: usize| u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]);
        Self {
            address: u64::from(word(0)) | u64::from(word(4)) << 32,
            value: word(8),
            micros: word(12),
            fault: b[16],
        }
    }
}
