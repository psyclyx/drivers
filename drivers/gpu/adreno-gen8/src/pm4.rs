//! The packets the kernel puts in the ring (vendor `adreno_pm4types.h`,
//! `adreno_gen8.c`, `adreno_gen8_ringbuffer.c`, upstream `a7xx_submit()`).
//!
//! Everything here returns words by value, so a packet can be compared with
//! what Linux emits without a ring. Lengths are part of the types.
//!
//! Two threads read the ring: BR renders, BV does visibility ahead of it.
//! `CP_THREAD_CONTROL` says which of them take the packets that follow.
use crate::regs::{self, number};
use hw::Reg;

/// `CP_NOP`.
pub const CP_NOP: u8 = 0x10;
/// `CP_WAIT_TIMESTAMP`.
pub const CP_WAIT_TIMESTAMP: u8 = 0x14;
/// `CP_THREAD_CONTROL`.
pub const CP_THREAD_CONTROL: u8 = 0x17;
/// `CP_RESET_CONTEXT_STATE`.
pub const CP_RESET_CONTEXT_STATE: u8 = 0x1f;
/// `CP_WAIT_REG_MEM`.
pub const CP_WAIT_REG_MEM: u8 = 0x3c;
/// `CP_MEM_WRITE`.
pub const CP_MEM_WRITE: u8 = 0x3d;
/// `CP_INDIRECT_BUFFER_PFE`.
pub const CP_INDIRECT_BUFFER: u8 = 0x3f;
/// `CP_EVENT_WRITE`.
pub const CP_EVENT_WRITE: u8 = 0x46;
/// `CP_SET_AMBLE`.
pub const CP_SET_AMBLE: u8 = 0x55;
/// `CP_SET_PSEUDO_REGISTER`.
pub const CP_SET_PSEUDO_REGISTER: u8 = 0x56;
/// `CP_CONTEXT_SWITCH_YIELD`.
pub const CP_CONTEXT_SWITCH_YIELD: u8 = 0x6b;
/// `CP_ME_INIT`.
pub const CP_ME_INIT: u8 = 0x48;
/// `CP_SMMU_TABLE_UPDATE`.
pub const CP_SMMU_TABLE_UPDATE: u8 = 0x53;
/// `CP_SET_MARKER`.
pub const CP_SET_MARKER: u8 = 0x65;
/// `CP_SET_SECURE_MODE`.
pub const CP_SET_SECURE_MODE: u8 = 0x66;

/// `PC_CCU_INVALIDATE_DEPTH`.
pub const PC_CCU_INVALIDATE_DEPTH: u32 = 0x18;
/// `PC_CCU_INVALIDATE_COLOR`.
pub const PC_CCU_INVALIDATE_COLOR: u32 = 0x19;
/// `LRZ_CACHE_FLUSH`.
pub const LRZ_CACHE_FLUSH: u32 = 0x26;
/// `CACHE_CLEAN`: write the caches back, and store a value after that.
pub const CACHE_CLEAN: u32 = 0x31;
/// `CP_EVENT_WRITE_0_IRQ`.
pub const EVENT_IRQ: u32 = 1 << 31;
/// Unnamed in Linux, set with every value that an event stores.
pub const EVENT_STORE: u32 = 1 << 27;

/// The rendering thread (`CP_SET_THREAD_BR`).
pub const BR: u32 = 1;
/// The visibility thread (`CP_SET_THREAD_BV`).
pub const BV: u32 = 2;
/// Both (`CP_SET_THREAD_BOTH`).
pub const BOTH: u32 = 3;
/// First let them meet (`CP_SYNC_THREADS`).
pub const SYNC: u32 = 1 << 31;
/// Do not run them side by side (`CP_CONCURRENT_BIN_DISABLE`).
pub const SERIAL: u32 = 1 << 27;

/// `CP_SET_MARKER`: do not collapse between frames.
pub const MARK_BUSY: u32 = 0x101;
/// It may collapse.
pub const MARK_IDLE: u32 = 0x100;
/// The user's streams start.
pub const MARK_STREAMS: u32 = 0x00d;
/// They have ended.
pub const MARK_STREAMS_END: u32 = 0x00e;

/// The bits of an indirect buffer's size. Bit 20 is `IB_PRIV`: a stream
/// that carries it runs with the kernel's rights
/// (`gen8_ringbuffer_submitcmd()`, "Double check that IB_PRIV is never
/// set").
pub const IB_SIZE_MASK: u32 = 0xf_ffff;

/// The bit that makes the number of ones in `v` and the bit odd
/// (`pm4_calc_odd_parity_bit()`).
#[inline(always)]
#[must_use]
pub const fn odd_parity(v: u32) -> u32 {
    let v = v ^ (v >> 16);
    let v = v ^ (v >> 8);
    let v = v ^ (v >> 4);
    (0x9669 >> (v & 0xf)) & 1
}

/// The header of an opcode packet with `count` payload words
/// (`cp_type7_packet()`).
#[inline(always)]
#[must_use]
pub const fn type7(opcode: u8, count: u16) -> u32 {
    let (op, n) = (opcode as u32 & 0x7f, count as u32 & 0x3fff);
    7 << 28 | n | odd_parity(n) << 15 | op << 16 | odd_parity(op) << 23
}

/// The header of a write to `count` registers from number `reg`
/// (`cp_type4_packet()`).
#[inline(always)]
#[must_use]
pub const fn type4(reg: u32, count: u8) -> u32 {
    let (r, n) = (reg & 0x3_ffff, count as u32 & 0x7f);
    4 << 28 | n | odd_parity(n) << 7 | r << 8 | odd_parity(r) << 27
}

const fn lo(v: u64) -> u32 {
    v as u32
}
const fn hi(v: u64) -> u32 {
    (v >> 32) as u32
}

/// Write one register.
#[inline]
#[must_use]
pub const fn write<T>(reg: Reg<T>, value: u32) -> [u32; 2] {
    [type4(number(reg), 1), value]
}

/// Which threads take what follows: [`BR`], [`BV`] or [`BOTH`], with
/// [`SYNC`] or [`SERIAL`].
#[inline]
#[must_use]
pub const fn threads(which: u32) -> [u32; 2] {
    [type7(CP_THREAD_CONTROL, 1), which]
}

/// Tell the microcode and the GMU where in a submission the ring is.
#[inline]
#[must_use]
pub const fn marker(mark: u32) -> [u32; 2] {
    [type7(CP_SET_MARKER, 1), mark]
}

/// Start an event that stores nothing.
#[inline]
#[must_use]
pub const fn event(event: u32) -> [u32; 2] {
    [type7(CP_EVENT_WRITE, 1), event]
}

/// Write the caches back, then store `value` at `va`, and raise an
/// interrupt if `irq`.
#[inline]
#[must_use]
pub const fn fence(va: u64, value: u32, irq: bool) -> [u32; 5] {
    let irq = if irq { EVENT_IRQ } else { 0 };
    [
        type7(CP_EVENT_WRITE, 4),
        CACHE_CLEAN | EVENT_STORE | irq,
        lo(va),
        hi(va),
        value,
    ]
}

/// Store a word, now.
#[inline]
#[must_use]
pub const fn store(va: u64, value: u32) -> [u32; 4] {
    [type7(CP_MEM_WRITE, 3), lo(va), hi(va), value]
}

/// Wait until the word at `va` has reached `value`.
#[inline]
#[must_use]
pub const fn wait_timestamp(va: u64, value: u32) -> [u32; 5] {
    [type7(CP_WAIT_TIMESTAMP, 4), 0, lo(va), hi(va), value]
}

/// Store the table that a ring is in, for the host to give back when the GPU
/// returns to the ring (`gen8_rb_pagetable_switch()`).
#[inline]
#[must_use]
pub const fn store_table(va: u64, ttbr0: u64, tag: u32) -> [u32; 6] {
    let header = type7(CP_MEM_WRITE, 5);
    [header, lo(va), hi(va), lo(ttbr0), hi(ttbr0), tag]
}

/// Words of [`save_to`].
pub const SAVE: usize = 13;

/// Where to save this ring when another one takes over
/// (`gen8_preemption_pre_ibsubmit()`, `a6xx_emit_set_pseudo_reg()`). BR
/// takes it.
///
/// Neither the table, which the host keeps, nor a record of the user's nor
/// counters, which [`me_init`] has switched off.
#[inline]
#[must_use]
pub const fn save_to(record: u64) -> [u32; SAVE] {
    let header = type7(CP_SET_PSEUDO_REGISTER, 12);
    let (l, h) = (lo(record), hi(record));
    // SMMU_INFO, PRIV_NON_SECURE_SAVE_ADDR, NON_PRIV_SAVE_ADDR, COUNTER
    [header, 0, 0, 0, 1, l, h, 3, 0, 0, 4, 0, 0]
}

/// Words of [`clear_counters`].
pub const CLEAR: usize = 11;

/// Clear the performance counters: what runs after a change of rings
/// (`gen8_preemption_prepare_postamble()`). Or one address space could read
/// what another did.
#[must_use]
pub const fn clear_counters() -> [u32; CLEAR] {
    let [clear, one] = write(regs::RBBM_PERFCTR_SRAM_INIT_CMD, 1);
    let [slices, _] = write(regs::RBBM_SLICE_PERFCTR_SRAM_INIT_CMD, 1);
    let status = number(regs::RBBM_PERFCTR_SRAM_INIT_STATUS);
    let wait = type7(CP_WAIT_REG_MEM, 6);
    [clear, one, slices, one, wait, 3, status, 0, 1, 1, 0]
}

/// The kernel's packets to run after each change of rings: `CLEAR` words at
/// `va` (`adreno_prepare_preib_postamble_scratch()`).
#[inline]
#[must_use]
pub const fn amble(va: u64) -> [u32; 4] {
    // CP_KMD_AMBLE_TYPE
    let what = 3 << 20 | CLEAR as u32;
    [type7(CP_SET_AMBLE, 3), lo(va), hi(va), what]
}

/// Another ring may take over here (`gen8_preemption_post_ibsubmit()`). Both
/// threads take it.
#[inline]
#[must_use]
pub const fn give_way() -> [u32; 5] {
    [type7(CP_CONTEXT_SWITCH_YIELD, 4), 0, 0, 1, 0]
}

/// Leave secure mode.
#[inline]
#[must_use]
pub const fn leave_secure() -> [u32; 2] {
    [type7(CP_SET_SECURE_MODE, 1), 0]
}

/// Run `dwords` words at `va` as user commands. Bits above the size field
/// are dropped, whatever the caller checked before.
#[inline]
#[must_use]
pub const fn indirect_buffer(va: u64, dwords: u32) -> [u32; 4] {
    [
        type7(CP_INDIRECT_BUFFER, 3),
        lo(va),
        hi(va),
        dwords & IB_SIZE_MASK,
    ]
}

/// Initialise the microcode (`gen8_cp_init_cmds()`): several hardware
/// contexts, error detection, and the list at `restore` of registers to
/// restore after the core has been off.
#[inline]
#[must_use]
pub const fn me_init(restore: u64) -> [u32; 10] {
    let [control, serial] = threads(SERIAL);
    [
        control,
        serial,
        type7(CP_ME_INIT, 7),
        // Which of the following count: contexts, error detection, the
        // default reset state, no counters saved at a preemption, the list.
        0x14b,
        3,
        0x2000_0000,
        // Operation mode.
        2,
        lo(restore),
        hi(restore),
        // The list has a part with pipes.
        1 << 31,
    ]
}

/// Words of [`switch_table`].
pub const SWITCH: usize = 36;

/// Give the GPU another address space (`gen8_rb_context_switch()`, and the
/// wait of `a6xx_set_pagetable()`). BR takes the packets before and after.
///
/// First the submission before has to have ended: `done` is its number at
/// `fence`. The microcode empties the TLB and the caches with the table.
/// `tag` goes to `CONTEXTIDR`, which the SMMU reports with a fault.
///
/// The performance counters are cleared so that one address space cannot
/// read what another did. The SMMU reports the live table; only
/// preemption needs it [in memory](store_table) too.
#[must_use]
pub const fn switch_table(fence: u64, done: u32, ttbr0: u64, tag: u32) -> [u32; SWITCH] {
    let wait = wait_timestamp(fence, done);
    let control = type7(CP_THREAD_CONTROL, 1);
    let [flush, depth] = event(LRZ_CACHE_FLUSH);
    let [clear, one] = write(regs::RBBM_PERFCTR_SRAM_INIT_CMD, 1);
    let [clear_slice, _] = write(regs::RBBM_SLICE_PERFCTR_SRAM_INIT_CMD, 1);
    let [clean, caches] = event(CACHE_CLEAN);
    [
        wait[0],
        wait[1],
        wait[2],
        wait[3],
        wait[4],
        control,
        SYNC | BOTH,
        type7(CP_RESET_CONTEXT_STATE, 1),
        // Timestamps on the chip, the resource table, the counters both
        // threads share, and the timestamps of local scope.
        0xf,
        control,
        SYNC | BR,
        control,
        BOTH,
        flush,
        depth,
        control,
        SYNC | BR,
        clear,
        one,
        clear_slice,
        one,
        type7(CP_SMMU_TABLE_UPDATE, 3),
        lo(ttbr0),
        // The ASID is in the top half.
        hi(ttbr0),
        tag,
        // Or BV would run ahead in the old one.
        control,
        SYNC | BR,
        type7(CP_WAIT_REG_MEM, 6),
        3, // equal
        number(regs::RBBM_PERFCTR_SRAM_INIT_STATUS),
        0,
        1, // reference
        1, // mask
        0, // delay
        clean,
        caches,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    extern crate std;

    #[test]
    fn headers_match_the_vendor_encoder() {
        for (op, n, want) in [
            (CP_NOP, 1, 0x7010_0001),
            (CP_WAIT_REG_MEM, 6, 0x70bc_8006),
            (CP_INDIRECT_BUFFER, 3, 0x70bf_8003),
            (CP_EVENT_WRITE, 1, 0x7046_0001),
            (CP_EVENT_WRITE, 4, 0x7046_0004),
            (CP_SMMU_TABLE_UPDATE, 3, 0x70d3_8003),
            (CP_SET_SECURE_MODE, 1, 0x70e6_0001),
            (CP_THREAD_CONTROL, 1, 0x7097_0001),
            (CP_SET_MARKER, 1, 0x70e5_0001),
        ] {
            assert_eq!(type7(op, n), want, "{op:#x}");
        }
        assert_eq!(type4(0x50e, 1), 0x4005_0e01);
    }

    /// The wait for the last fence and the first synchronisation each cover
    /// for the other, so taking one out goes unnoticed in the model. Linux
    /// has both.
    #[test]
    fn a_switch_begins_by_waiting() {
        let w = switch_table(0x1_0000_2000, 7, 0x55, 9);
        assert_eq!(w[..5], wait_timestamp(0x1_0000_2000, 7));
        assert_eq!(w[5..7], [type7(CP_THREAD_CONTROL, 1), SYNC | BOTH]);
        assert!(
            w.windows(4)
                .any(|w| w == [type7(CP_SMMU_TABLE_UPDATE, 3), 0x55, 0, 9])
        );
    }

    #[test]
    fn a_privileged_stream_cannot_be_encoded() {
        assert_eq!(indirect_buffer(0, u32::MAX)[3], IB_SIZE_MASK);
        assert_eq!(indirect_buffer(0, 1 << 20 | 5)[3], 5);
    }

    #[test]
    fn packets_are_whole() {
        let s = switch_table(0, 0, 0, 0);
        let mut at = 0;
        while at < s.len() {
            at += 1 + match s[at] >> 28 {
                7 => s[at] & 0x3fff,
                4 => s[at] & 0x7f,
                _ => panic!("not a header"),
            } as usize;
        }
        assert_eq!(at, s.len());
    }

    proptest! {
        #[test]
        fn parity_is_odd(v: u32) {
            prop_assert_eq!((v.count_ones() + odd_parity(v)) % 2, 1);
        }
    }
}
