//! BAR0: the initialization segment and the UAR pages (Linux
//! `include/linux/mlx5/device.h` `struct mlx5_init_seg`,
//! `struct health_buffer`; `mlx5_ifc.h` `struct mlx5_ifc_initial_seg_bits`;
//! `include/linux/mlx5/doorbell.h`; `eq.c` `MLX5_EQ_DOORBELL_OFFSET`).
//!
//! Every register of the device is **big-endian** (Linux reads them with
//! `ioread32be()`). [`Be<T>`] is the register type for that: it reads
//! with [`Mmio::read32`] and swaps, so the `bitfield!` types below hold
//! host-order values whose fields are the PRM's. Because a trace records
//! the bus value, a `Be` row in [`MLX5`] declares no fields (they would
//! decode the swapped word).
//!
//! The doorbells that publish memory (the command doorbell, a CQ arm, the
//! send doorbell through the BlueFlame register) are written with a
//! [`Fence::DmaWrite`](hw::Fence) before them; the EQ consumer-index
//! doorbells publish nothing (Linux writes them with `__raw_writel()` and
//! no barrier before) and are `unordered`.

use hw::bits::Register;
use hw::mmio::Access;
use hw::regmap::{FieldInfo, Fields};
use hw::{Mmio, bitfield};

/// A big-endian 32-bit register holding a `T` (a `bitfield!` type or
/// `u32`) in host order: Linux `ioread32be()` / `iowrite32be()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
#[repr(transparent)]
pub struct Be<T>(pub T);

impl<T: Register<Raw = u32>> Access for Be<T> {
    #[inline(always)]
    fn read_from<M: Mmio + ?Sized>(mmio: &M, offset: usize) -> Self {
        Self(T::from_raw(mmio.read32(offset).swap_bytes()))
    }
    #[inline(always)]
    fn write_to<M: Mmio + ?Sized>(mmio: &M, offset: usize, value: Self) {
        mmio.write32(offset, value.0.raw().swap_bytes());
    }
}

impl<T: Register<Raw = u32>> Register for Be<T> {
    type Raw = u32;
    #[inline(always)]
    fn raw(self) -> u32 {
        self.0.raw()
    }
    #[inline(always)]
    fn from_raw(raw: u32) -> Self {
        Self(T::from_raw(raw))
    }
}

impl<T> Fields for Be<T> {
    const INFO: &'static [FieldInfo] = &[];
}

/// The 64-bit bus value whose bytes, in memory order, are `first` then
/// `second` as big-endian words: what Linux `mlx5_write64()` stores with
/// one `__raw_writeq()` of two `cpu_to_be32()` words.
#[inline(always)]
#[must_use]
pub const fn be_pair(first: u32, second: u32) -> u64 {
    ((second.swap_bytes() as u64) << 32) | first.swap_bytes() as u64
}

/// The two big-endian words [`be_pair`] packed, in memory order.
#[inline(always)]
#[must_use]
pub const fn split_be_pair(raw: u64) -> (u32, u32) {
    ((raw as u32).swap_bytes(), ((raw >> 32) as u32).swap_bytes())
}

/// Size of a UAR page and of the device's own page unit
/// (`MLX5_ADAPTER_PAGE_SIZE`).
pub const ADAPTER_PAGE_SIZE: usize = 4096;
/// `MLX5_ADAPTER_PAGE_SHIFT`.
pub const ADAPTER_PAGE_SHIFT: u32 = 12;
/// UAR pages a BAR0 map covers (a 32 MiB BAR).
pub const UAR_PAGES: usize = 0x2000;

hw::regs! {
    /// BAR0: the initialization segment (`struct mlx5_init_seg`) and, per
    /// UAR page `n` at `n * 4096`, the doorbells (`.at(n, 4096)`).
    pub map MLX5 {
        /// Firmware revision: minor (high half), major (low half).
        FW_REV: Be<FwRev> = 0x000, unordered;
        /// Command interface revision (high half), firmware sub-minor.
        CMDIF_REV_FW_SUB: Be<CmdifRev> = 0x004, unordered;
        /// Command queue physical address, bits 63..32.
        CMDQ_ADDR_H: Be<u32> = 0x010;
        /// Command queue address 31..12, NIC interface mode, queue size and stride.
        CMDQ_ADDR_L_SZ: Be<CmdqAddrLSz> = 0x014;
        /// Command doorbell: bit `n` hands command entry `n` to the firmware.
        CMD_DBELL: Be<u32> = 0x018;
        /// Firmware initialisation status (`initializing`).
        INITIALIZING: Be<Initializing> = 0x1fc, unordered;
        /// Health buffer: assertion variables.
        HEALTH_ASSERT_VAR: Be<u32> = 0x200, array(6, 4), unordered;
        /// Health buffer: assertion exit pointer.
        HEALTH_ASSERT_EXIT_PTR: Be<u32> = 0x220, unordered;
        /// Health buffer: assertion caller address.
        HEALTH_ASSERT_CALLRA: Be<u32> = 0x224, unordered;
        /// Health buffer: firmware time.
        HEALTH_TIME: Be<u32> = 0x22c, unordered;
        /// Health buffer: firmware version (all ones: PCI not working).
        HEALTH_FW_VER: Be<u32> = 0x230, unordered;
        /// Health buffer: hardware id.
        HEALTH_HW_ID: Be<u32> = 0x234, unordered;
        /// Health buffer: reset-for-recovery request and severity.
        HEALTH_RFR: Be<HealthRfr> = 0x238, unordered;
        /// Health buffer: iRISC index, syndrome, extended syndrome.
        HEALTH_SYND: Be<HealthSynd> = 0x23c, unordered;
        /// Command execution timeout the firmware advertises (`cmd_exec_to`).
        CMD_EXEC_TO: Be<u32> = 0xff8, unordered;
        /// Command-queue initialisation timeout (`cmd_q_init_to`).
        CMD_Q_INIT_TO: Be<u32> = 0xffc, unordered;
        /// Free-running internal timer, high word.
        INTERNAL_TIMER_H: Be<u32> = 0x1000, unordered;
        /// Free-running internal timer, low word.
        INTERNAL_TIMER_L: Be<u32> = 0x1004, unordered;
        /// Health counter: advances while the firmware is alive.
        HEALTH_COUNTER: Be<u32> = 0x1010, unordered;
        /// CQ doorbell of UAR page `n` (`MLX5_CQ_DOORBELL`): one 64-bit
        /// store of the arm word and the CQ number (`mlx5_cq_arm()`).
        CQ_DOORBELL: u64 = 0x020, array(UAR_PAGES, 0x1000);
        /// EQ consumer index with re-arm (`MLX5_EQ_DOORBELL_OFFSET`).
        EQ_DOORBELL_ARM: Be<u32> = 0x040, array(UAR_PAGES, 0x1000), unordered;
        /// EQ consumer index without re-arm (`eq->doorbell + 2`).
        EQ_DOORBELL: Be<u32> = 0x048, array(UAR_PAGES, 0x1000), unordered;
        /// The send doorbell (`MLX5_BF_OFFSET`): the first 8 bytes of a
        /// WQE's control segment (`mlx5e_notify_hw()`).
        BF: u64 = 0x800, array(UAR_PAGES, 0x1000);
    }
}

bitfield! {
    /// `fw_rev` (offset 0).
    pub struct FwRev(u32) {
        /// `fw_rev_minor`.
        MINOR: [16..32],
        /// `fw_rev_major`.
        MAJOR: [0..16],
    }
}

bitfield! {
    /// `cmdif_rev_fw_sub` (offset 4).
    pub struct CmdifRev(u32) {
        /// `cmd_interface_rev`: [`CMD_IF_REV`] for this driver.
        CMD_INTERFACE_REV: [16..32],
        /// `fw_rev_subminor`.
        FW_REV_SUBMINOR: [0..16],
    }
}

bitfield! {
    /// `cmdq_addr_l_sz` (offset 0x14).
    pub struct CmdqAddrLSz(u32) {
        /// Command queue address bits 31..12.
        ADDR: [12..32],
        /// `nic_interface` (`mlx5_get_nic_state()` reads three bits).
        NIC_INTERFACE: [8..11],
        /// `log_cmdq_size`: the queue has `1 << n` entries.
        LOG_CMDQ_SIZE: [4..8],
        /// `log_cmdq_stride`: entries are `1 << n` bytes apart.
        LOG_CMDQ_STRIDE: [0..4],
    }
}

bitfield! {
    /// `initializing` (offset 0x1fc).
    pub struct Initializing(u32) {
        /// Set while the firmware initialises (`wait_fw_init()`: `>> 31`).
        INITIALIZING: [31],
        /// The firmware can be reset through `nic_interface`
        /// (`MLX5_FW_RESET_SUPPORTED_OFFSET`).
        FW_RESET_SUPPORTED: [30],
        /// `nic_interface_supported`.
        NIC_INTERFACE_SUPPORTED: [24..27],
        /// `embedded_cpu` (`mlx5_read_embedded_cpu()`).
        EMBEDDED_CPU: [23],
    }
}

bitfield! {
    /// Health buffer `rfr_severity` byte (offset 0x238, the high byte).
    pub struct HealthRfr(u32) {
        /// Reset for recovery requested (`MLX5_RFR_BIT_OFFSET`).
        RFR: [31],
        /// Crash dump recovery requested (`MLX5_CRR_BIT_OFFSET`).
        CRR: [30],
        /// `severity` is valid (`MLX5_SEVERITY_VALID_MASK`).
        VALID: [27],
        /// Severity, a log level (`MLX5_SEVERITY_MASK`).
        SEVERITY: [24..27],
    }
}

bitfield! {
    /// Health buffer syndrome word (offset 0x23c).
    pub struct HealthSynd(u32) {
        /// `irisc_index`.
        IRISC_INDEX: [24..32],
        /// `synd`: an `MLX5_INITIAL_SEG_HEALTH_SYNDROME_*`, zero when healthy.
        SYND: [16..24],
        /// `ext_synd`.
        EXT_SYND: [0..16],
    }
}

/// The command interface revision this driver speaks (`CMD_IF_REV`, cmd.c).
pub const CMD_IF_REV: u32 = 5;
/// The most command queue entries Linux uses (`MLX5_MAX_COMMANDS`).
pub const MAX_COMMANDS: u32 = 32;

/// `nic_interface` values (`MLX5_INITIAL_SEG_NIC_INTERFACE_*`).
pub mod nic_interface {
    /// A full driver owns the function.
    pub const FULL_DRIVER: u32 = 0x0;
    /// The NIC interface is disabled (after a firmware reset).
    pub const DISABLED: u32 = 0x1;
    /// No-DRAM NIC mode.
    pub const NO_DRAM_NIC: u32 = 0x2;
    /// A software reset is requested or in progress (also what PCI all
    /// ones reads as).
    pub const SW_RESET: u32 = 0x7;
}

/// Health syndromes (`MLX5_INITIAL_SEG_HEALTH_SYNDROME_*`).
pub mod health_synd {
    /// Firmware internal error.
    pub const FW_INTERNAL_ERR: u8 = 0x1;
    /// Dead iRISC.
    pub const DEAD_IRISC: u8 = 0x7;
    /// Hardware fatal error.
    pub const HW_FATAL_ERR: u8 = 0x8;
    /// Firmware CRC error.
    pub const FW_CRC_ERR: u8 = 0x9;
    /// ICM fetch PCI error.
    pub const ICM_FETCH_PCI_ERR: u8 = 0xa;
    /// ICM page error.
    pub const ICM_PAGE_ERR: u8 = 0xb;
    /// Asynchronous EQ buffer overrun.
    pub const ASYNCHRONOUS_EQ_BUF_OVERRUN: u8 = 0xc;
    /// EQ in error.
    pub const EQ_IN_ERR: u8 = 0xd;
    /// EQ invalid.
    pub const EQ_INV: u8 = 0xe;
    /// FFSER error.
    pub const FFSER_ERR: u8 = 0xf;
    /// High temperature.
    pub const HIGH_TEMP_ERR: u8 = 0x10;
    /// ICM PCI poisoned.
    pub const ICM_PCI_POISONED_ERR: u8 = 0x12;
    /// Trust lockdown error.
    pub const TRUST_LOCKDOWN_ERR: u8 = 0x13;

    /// Linux `hsynd_str()`.
    #[must_use]
    pub const fn describe(synd: u8) -> &'static str {
        match synd {
            FW_INTERNAL_ERR => "firmware internal error",
            DEAD_IRISC => "irisc not responding",
            HW_FATAL_ERR => "unrecoverable hardware error",
            FW_CRC_ERR => "firmware CRC error",
            ICM_FETCH_PCI_ERR => "ICM fetch PCI error",
            ICM_PAGE_ERR => "HW fatal error",
            ASYNCHRONOUS_EQ_BUF_OVERRUN => "async EQ buffer overrun",
            EQ_IN_ERR => "EQ error",
            EQ_INV => "Invalid EQ referenced",
            FFSER_ERR => "FFSER error",
            HIGH_TEMP_ERR => "High temperature",
            ICM_PCI_POISONED_ERR => "ICM fetch PCI data poisoned error",
            TRUST_LOCKDOWN_ERR => "Trust lockdown error",
            _ => "unrecognized error",
        }
    }
}

/// Offsets within a UAR page (`doorbell.h`, `eq.c`).
pub mod uar {
    /// `MLX5_CQ_DOORBELL`.
    pub const CQ_DOORBELL: usize = 0x20;
    /// `MLX5_EQ_DOORBELL_OFFSET` (arm).
    pub const EQ_DOORBELL_ARM: usize = 0x40;
    /// `MLX5_EQ_DOORBELL_OFFSET + 8` (update without arming).
    pub const EQ_DOORBELL: usize = 0x48;
    /// `MLX5_BF_OFFSET`.
    pub const BF: usize = 0x800;

    /// Byte offset of UAR page `index` in BAR0 (`log_uar_page_sz = 0`).
    #[inline(always)]
    #[must_use]
    pub const fn page(index: u32) -> usize {
        (index as usize) << super::ADAPTER_PAGE_SHIFT
    }
}

/// Convert an init-segment or DTOR timeout word to milliseconds: the top
/// three bits are the unit (ms, s, min, h; only the low two count), the
/// low 20 the value (Linux `tout_convert_iseg_to_ms()`,
/// `tout_convert_reg_field_to_ms()`).
#[must_use]
pub const fn iseg_timeout_ms(word: u32) -> u64 {
    let mul = (word >> 29) & 0x3;
    let val = (word & 0xf_ffff) as u64;
    match mul {
        0 => val,
        1 => val * 1000,
        2 => val * 60_000,
        _ => val * 3_600_000,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;
    use hw::regmap::lookup;

    #[test]
    fn offsets_match_struct_mlx5_init_seg() {
        assert_eq!(CMDQ_ADDR_L_SZ.offset, 0x14);
        assert_eq!(INITIALIZING.offset, 0x1fc);
        assert_eq!(HEALTH_SYND.offset, 0x200 + 0x3c);
        assert_eq!(CMD_EXEC_TO.offset, 0xff8);
        assert_eq!(HEALTH_COUNTER.offset, 0x1010);
        assert_eq!(EQ_DOORBELL_ARM.at(9, 0x1000).offset, 0x9040);
    }

    #[test]
    fn be_registers_swap() {
        let m = ArrayMmio::<64>::new();
        m.write32(0x1c, 0x8100_0000u32.swap_bytes());
        let v: Be<Initializing> = m.read(Reg::new(0x1c));
        assert!(v.0.is_set(Initializing::INITIALIZING));
        assert_eq!(v.0.get(Initializing::NIC_INTERFACE_SUPPORTED), 1);
        m.write(Reg::<Be<u32>>::new(0x20), Be(0x1234_5678));
        assert_eq!(m.read32(0x20), 0x7856_3412);
    }

    #[test]
    fn be_pair_is_two_big_endian_words_in_memory_order() {
        let v = be_pair(0x0102_0304, 0x0506_0708);
        assert_eq!(v.to_le_bytes(), [1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(split_be_pair(v), (0x0102_0304, 0x0506_0708));
    }

    #[test]
    fn map_resolves_uar_rows() {
        assert_eq!(lookup(MLX5, 0x9048).unwrap().reg.name, "EQ_DOORBELL");
        assert!(!lookup(MLX5, 0x9048).unwrap().reg.ordered);
        assert!(lookup(MLX5, 0x9800).unwrap().reg.ordered);
        assert_eq!(lookup(MLX5, 0x18).unwrap().reg.name, "CMD_DBELL");
    }

    #[test]
    fn timeouts_convert_like_linux() {
        assert_eq!(iseg_timeout_ms(60_000), 60_000);
        assert_eq!(iseg_timeout_ms((1 << 29) | 2), 2000);
        assert_eq!(iseg_timeout_ms((2 << 29) | 1), 60_000);
        assert_eq!(iseg_timeout_ms((3 << 29) | 1), 3_600_000);
        // the third unit bit is ignored (to_mul &= 0x3)
        assert_eq!(iseg_timeout_ms((5 << 29) | 1), 1000);
    }

    use hw::Reg;
}
