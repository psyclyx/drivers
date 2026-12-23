//! The command stream instructions the kernel job sequence needs.
//!
//! An instruction is a `u64` with the opcode in the top byte. Registers are
//! 32 bits wide, and a 48 or 64-bit operand takes an even register and the
//! one after it.
//!
//! linux: `panthor_sched.c` `prepare_job_instrs()`

/// Do nothing. Also what a ring is padded with.
pub(crate) const NOP: u64 = 0;
/// Instructions in a cache line. The prefetcher wants a job to end on one.
/// linux: `NUM_INSTRS_PER_CACHE_LINE`
pub(crate) const PER_LINE: u32 = 8;

const fn op(code: u8) -> u64 {
    (code as u64) << 56
}

/// Load a 48-bit value into registers `reg` and `reg + 1`.
#[inline]
#[must_use]
pub(crate) const fn mov48(reg: u8, value: u64) -> u64 {
    op(1) | (reg as u64) << 48 | (value & 0xffff_ffff_ffff)
}

/// Load a 32-bit value into register `reg`.
#[inline]
#[must_use]
pub(crate) const fn mov32(reg: u8, value: u32) -> u64 {
    op(2) | (reg as u64) << 48 | value as u64
}

/// Wait for every scoreboard entry in `entries`.
#[inline]
#[must_use]
pub(crate) const fn wait(entries: u16) -> u64 {
    op(3) | (entries as u64) << 16
}

/// Run `length` (register, in bytes) of the stream at `address` (register
/// pair), then come back.
#[inline]
#[must_use]
pub(crate) const fn call(address: u8, length: u8) -> u64 {
    op(32) | (address as u64) << 40 | (length as u64) << 32
}

/// Clean and invalidate L2, load/store and other caches, holding scoreboard
/// entry 0 meanwhile. Skipped if a flush newer than the id in register
/// `flush_id` has already happened.
#[inline]
#[must_use]
pub(crate) const fn flush_all(flush_id: u8) -> u64 {
    op(36) | (flush_id as u64) << 40 | 0x233
}

/// Stop an earlier error from failing what follows.
#[inline]
#[must_use]
pub(crate) const fn error_barrier() -> u64 {
    op(47)
}

/// Add the value in the pair `value` to the 64-bit sync object at the
/// address in the pair `address`, visible to the whole system, storing the
/// error state beside it.
#[inline]
#[must_use]
pub(crate) const fn sync_add64(address: u8, value: u8) -> u64 {
    op(51) | (address as u64) << 40 | (value as u64) << 32 | 1
}

/// Words one job takes, padding included.
pub(crate) const JOB_WORDS: u32 = 16;
/// How many of them have been read when a job has signalled its sync object:
/// everything up to the addition.
pub(crate) const JOB_SIGNALLED: u32 = 10;

/// What one job runs, and what it does when it has finished.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Job {
    /// Address of the stream in the group's space.
    pub stream: u64,
    /// Its length in bytes.
    pub len: u32,
    /// `LATEST_FLUSH` as read after the CPU's last write to memory the job
    /// uses. 0 always flushes.
    pub flush_id: u32,
    /// The sync object to add 1 to.
    pub sync: u64,
}

impl Job {
    /// The instructions, for a stream with `registers` work registers and
    /// `scoreboards` scoreboard entries. The top four registers are used.
    /// `registers` is at least 4 and `scoreboards` at most 16.
    #[must_use]
    pub(crate) const fn encode(&self, registers: u8, scoreboards: u8) -> [u64; JOB_WORDS as usize] {
        let addr = registers - 4;
        let val = addr + 2;
        let all = ((1u32 << scoreboards) - 1) as u16;
        let mut out = [NOP; JOB_WORDS as usize];
        out[0] = mov32(val, self.flush_id);
        out[1] = flush_all(val);
        out[2] = mov48(addr, self.stream);
        out[3] = mov32(val, self.len);
        out[4] = wait(1);
        out[5] = call(addr, val);
        out[6] = mov48(addr, self.sync);
        out[7] = mov48(val, 1);
        out[8] = wait(all);
        out[9] = sync_add64(addr, val);
        out[10] = error_barrier();
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sequence_is_whole_lines_and_uses_only_the_top_registers() {
        let job = Job {
            stream: 0x7f12_3456_7000,
            len: 0x40,
            flush_id: 9,
            sync: 0x1000,
        };
        let w = job.encode(96, 8);
        assert_eq!(JOB_WORDS % PER_LINE, 0);
        assert_eq!(w[0], 0x025e_0000_0000_0009);
        assert_eq!(w[1], 0x2400_5e00_0000_0233);
        assert_eq!(w[2], 0x015c_7f12_3456_7000);
        assert_eq!(w[4], 0x0300_0000_0001_0000);
        assert_eq!(w[5], 0x2000_5c5e_0000_0000);
        assert_eq!(w[8], 0x0300_0000_00ff_0000);
        assert_eq!(JOB_SIGNALLED, 9 + 1);
        assert_eq!(w[9], 0x3300_5c5e_0000_0001);
        assert_eq!(w[10], 0x2f00_0000_0000_0000);
        assert!(w[11..].iter().all(|&x| x == NOP));
    }
}
