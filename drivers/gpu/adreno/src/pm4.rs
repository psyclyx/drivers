//! The packets the kernel puts in the ring (vendor `adreno_pm4types.h`,
//! upstream `adreno_pm4.xml` and `a6xx_gpu.c`).
//!
//! Everything here returns words by value, so a packet can be compared with
//! what Linux emits without a ring. Lengths are part of the types.
use crate::regs::{self, number};
use hw::Reg;

/// `CP_NOP`.
pub const CP_NOP: u8 = 0x10;
/// `CP_WAIT_MEM_WRITES`.
pub const CP_WAIT_MEM_WRITES: u8 = 0x12;
/// `CP_WAIT_FOR_IDLE`.
pub const CP_WAIT_FOR_IDLE: u8 = 0x26;
/// `CP_WAIT_REG_MEM`.
pub const CP_WAIT_REG_MEM: u8 = 0x3c;
/// `CP_INDIRECT_BUFFER`.
pub const CP_INDIRECT_BUFFER: u8 = 0x3f;
/// `CP_EVENT_WRITE`.
pub const CP_EVENT_WRITE: u8 = 0x46;
/// `CP_ME_INIT`.
pub const CP_ME_INIT: u8 = 0x48;
/// `CP_SMMU_TABLE_UPDATE`.
pub const CP_SMMU_TABLE_UPDATE: u8 = 0x53;
/// `CP_SET_PROTECTED_MODE`.
pub const CP_SET_PROTECTED_MODE: u8 = 0x5f;
/// `CP_WHERE_AM_I`.
pub const CP_WHERE_AM_I: u8 = 0x62;
/// `CP_SET_SECURE_MODE`.
pub const CP_SET_SECURE_MODE: u8 = 0x66;

/// `CACHE_FLUSH_TS`: flush the caches, then store a value.
pub const CACHE_FLUSH_TS: u32 = 4;
/// `PC_CCU_INVALIDATE_DEPTH`.
pub const PC_CCU_INVALIDATE_DEPTH: u32 = 0x18;
/// `PC_CCU_INVALIDATE_COLOR`.
pub const PC_CCU_INVALIDATE_COLOR: u32 = 0x19;
/// `CACHE_INVALIDATE`.
pub const CACHE_INVALIDATE: u32 = 0x31;
/// `CP_EVENT_WRITE_0_IRQ`.
pub const EVENT_IRQ: u32 = 1 << 31;

/// The bits of an indirect buffer's size. Bit 20 is `IB_PRIV`: a stream
/// that carries it runs with the kernel's rights (vendor
/// `adreno_ringbuffer_submitcmd()`, "Never allow bit 20 (IB_PRIV) to be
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

/// Start an event that stores nothing.
#[inline]
#[must_use]
pub const fn event(event: u32) -> [u32; 2] {
    [type7(CP_EVENT_WRITE, 1), event]
}

/// Flush the caches, then store `value` at `va`, and raise an interrupt if
/// `irq`. First wait until the command processor's own memory writes have
/// landed.
///
/// Without that wait, and with page faults held by the SMMU, the processor
/// may run operations out of order and raise the interrupt over and over
/// (vendor `adreno_ringbuffer_addcmds()`, which leaves the wait out where
/// faults are not held). Here it also puts the interrupt after the ring's
/// read pointer, which is such a write.
#[inline]
#[must_use]
pub const fn fence(va: u64, value: u32, irq: bool) -> [u32; 6] {
    let irq = if irq { EVENT_IRQ } else { 0 };
    [
        type7(CP_WAIT_MEM_WRITES, 0),
        type7(CP_EVENT_WRITE, 4),
        CACHE_FLUSH_TS | irq,
        lo(va),
        hi(va),
        value,
    ]
}

/// Wait until everything before has left the pipeline.
#[inline]
#[must_use]
pub const fn wait_for_idle() -> [u32; 1] {
    [type7(CP_WAIT_FOR_IDLE, 0)]
}

/// Store the ring's read pointer at `va`. The microcode writes with
/// privilege.
#[inline]
#[must_use]
pub const fn where_am_i(va: u64) -> [u32; 3] {
    [type7(CP_WHERE_AM_I, 2), lo(va), hi(va)]
}

/// Turn register protection on or off for what follows in the ring.
#[inline]
#[must_use]
pub const fn protected_mode(on: bool) -> [u32; 2] {
    [type7(CP_SET_PROTECTED_MODE, 1), on as u32]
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

/// Initialise the microcode, upstream's form (`a6xx_cp_init()`): several
/// hardware contexts, error detection, no header dump, no workarounds.
#[inline]
#[must_use]
pub const fn me_init() -> [u32; 9] {
    [type7(CP_ME_INIT, 8), 0x2f, 3, 0x2000_0000, 0, 0, 0, 0, 0]
}

/// Point context bank 0 at `ttbr0` (`a6xx_set_pagetable()`).
///
/// `tag` goes to `CONTEXTIDR`, which AArch64 tables do not use and the SMMU
/// reports with a fault (vendor `_adreno_iommu_set_pt_v2_a6xx()`).
///
/// The counters are cleared so that one address space cannot read what
/// another did, in parallel with the switch. Unlike upstream, the new table
/// is not recorded in memory: the SMMU reports the live one with a fault,
/// and a record the GPU can write is a record a user stream can write.
#[inline]
#[must_use]
pub const fn switch_table(ttbr0: u64, tag: u32) -> [u32; 20] {
    let [off, zero] = protected_mode(false);
    let [clear, one] = write(regs::RBBM_PERFCTR_SRAM_INIT_CMD, 1);
    let [stale, caches] = event(CACHE_INVALIDATE);
    let [on, yes] = protected_mode(true);
    [
        off,
        zero,
        clear,
        one,
        type7(CP_SMMU_TABLE_UPDATE, 4),
        lo(ttbr0),
        // The ASID is in the top half.
        hi(ttbr0),
        tag, // CONTEXTIDR
        0,   // context bank
        stale,
        caches,
        type7(CP_WAIT_REG_MEM, 6),
        3, // equal
        number(regs::RBBM_PERFCTR_SRAM_INIT_STATUS),
        0,
        1, // reference
        1, // mask
        0, // delay
        on,
        yes,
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
            (CP_WAIT_FOR_IDLE, 0, 0x7026_8000),
            (CP_WAIT_MEM_WRITES, 0, 0x7092_8000),
            (CP_WAIT_REG_MEM, 6, 0x70bc_8006),
            (CP_INDIRECT_BUFFER, 3, 0x70bf_8003),
            (CP_EVENT_WRITE, 1, 0x7046_0001),
            (CP_EVENT_WRITE, 4, 0x7046_0004),
            (CP_SMMU_TABLE_UPDATE, 4, 0x70d3_0004),
            (CP_WHERE_AM_I, 2, 0x7062_0002),
            (CP_SET_PROTECTED_MODE, 1, 0x70df_0001),
            (CP_SET_SECURE_MODE, 1, 0x70e6_0001),
            (CP_ME_INIT, 8, 0x70c8_0008),
        ] {
            assert_eq!(type7(op, n), want, "{op:#x}");
        }
        assert_eq!(type4(0x50e, 1), 0x4005_0e01);
        assert_eq!(type4(0x885, 1), 0x4808_8501);
    }

    #[test]
    fn a_privileged_stream_cannot_be_encoded() {
        assert_eq!(indirect_buffer(0, u32::MAX)[3], IB_SIZE_MASK);
        assert_eq!(indirect_buffer(0, 1 << 20 | 5)[3], 5);
    }

    proptest! {
        #[test]
        fn parity_is_odd(v: u32) {
            prop_assert_eq!((v.count_ones() + odd_parity(v)) % 2, 1);
        }
    }
}
