//! The MFI register set (`struct megasas_register_set` in
//! `megaraid_sas.h`, "register set for both 1068 and 1078 controllers"),
//! its fields and the doorbell, interrupt and firmware-state constants.
//!
//! Register names are the struct members' in upper case; constants keep
//! their Linux `#define` names. Which register carries what differs per
//! chip (xscale reads its state from `OUTBOUND_MSG_0`, the others from
//! `OUTBOUND_SCRATCH_PAD_0`; skinny posts frames through the 64-bit port
//! pair): that is [`crate::quirks::ChipInfo`]'s table.

use hw::bitfield;

hw::regs! {
    /// One MFI controller's register BAR (the first memory BAR, mapped
    /// 8 KiB in `megasas_init_fw()`).
    pub map MEGASAS {
        /// `doorbell`: the inbound doorbell of skinny (and Fusion) chips.
        // linux: megasas_transition_to_ready() writes the MFI_INIT_* flags; no memory published.
        DOORBELL: u32 = 0x00, unordered;
        /// `fusion_seq_offset`: the diagnostic write sequence on skinny.
        FUSION_SEQ_OFFSET: u32 = 0x04, unordered;
        /// `fusion_host_diag`: the host diagnostic register on skinny.
        FUSION_HOST_DIAG: HostDiag = 0x08, unordered;
        /// `inbound_msg_0`.
        INBOUND_MSG_0: u32 = 0x10;
        /// `inbound_msg_1`.
        INBOUND_MSG_1: u32 = 0x14;
        /// `outbound_msg_0`: the firmware status on xscale (1064R, PERC5).
        OUTBOUND_MSG_0: FwStatus = 0x18;
        /// `outbound_msg_1`.
        OUTBOUND_MSG_1: u32 = 0x1c;
        /// `inbound_doorbell`: the MFI_INIT_* flags on MFI chips.
        INBOUND_DOORBELL: u32 = 0x20, unordered;
        /// `inbound_intr_status`.
        INBOUND_INTR_STATUS: u32 = 0x24;
        /// `inbound_intr_mask`.
        INBOUND_INTR_MASK: u32 = 0x28;
        /// `outbound_doorbell`.
        OUTBOUND_DOORBELL: u32 = 0x2c;
        /// `outbound_intr_status`: which interrupt the chip raised; xscale
        /// and skinny acknowledge by writing it back.
        OUTBOUND_INTR_STATUS: u32 = 0x30, unordered;
        /// `outbound_intr_mask`: set bits mask.
        // linux: megasas_{enable,disable}_intr_*(): an interrupt mask publishes nothing.
        OUTBOUND_INTR_MASK: u32 = 0x34, unordered;
        /// `inbound_queue_port`: a frame's bus address and extra frame
        /// count; the write hands the frame to the firmware.
        INBOUND_QUEUE_PORT: u32 = 0x40;
        /// `outbound_queue_port`.
        OUTBOUND_QUEUE_PORT: u32 = 0x44;
        /// `reply_post_host_index` (Fusion).
        REPLY_POST_HOST_INDEX: u32 = 0x6c;
        /// `outbound_doorbell_clear`: ppc and gen2 acknowledge here.
        OUTBOUND_DOORBELL_CLEAR: u32 = 0xa0, unordered;
        /// `outbound_scratch_pad_0`: the firmware status on ppc, gen2 and skinny.
        OUTBOUND_SCRATCH_PAD_0: FwStatus = 0xb0;
        /// `outbound_scratch_pad_1`: Fusion's queue capabilities
        /// ([`ScratchPad1`]).
        OUTBOUND_SCRATCH_PAD_1: ScratchPad1 = 0xb4;
        /// `outbound_scratch_pad_2`: Invader's current queue depth, Ventura's
        /// RAID map size.
        OUTBOUND_SCRATCH_PAD_2: u32 = 0xb8;
        /// `outbound_scratch_pad_3`: Ventura's NVMe page size.
        OUTBOUND_SCRATCH_PAD_3: u32 = 0xbc;
        /// `inbound_low_queue_port`: skinny's frame port (low half, posts).
        INBOUND_LOW_QUEUE_PORT: u32 = 0xc0;
        /// `inbound_high_queue_port`: the upper 32 bits of the next frame
        /// address; the low half's write is the one that posts.
        INBOUND_HIGH_QUEUE_PORT: u32 = 0xc4, unordered;
        /// `inbound_single_queue_port`.
        INBOUND_SINGLE_QUEUE_PORT: u32 = 0xc8;
        /// `host_diag` (`HOST_DIAGNOSTIC_OFFSET`): gen2's diagnostic register.
        HOST_DIAG: HostDiag = 0xf8, unordered;
        /// `seq_offset` (`WRITE_SEQUENCE_OFFSET`): gen2's write sequence.
        SEQ_OFFSET: u32 = 0xfc, unordered;
        /// `MPI2_SUP_REPLY_POST_HOST_INDEX_OFFSET` + `n * 0x10`: the reply
        /// post host index of reply queues `8n..8n + 8` in combined mode
        /// (`reply_post_host_index_addr[]`).
        SUP_REPLY_POST_HOST_INDEX: u32 = 0x30c, array(16, 0x10);
    }
}

/// The register window Linux maps (`ioremap(base_addr, 8192)`).
pub const REG_WINDOW: usize = 8192;

bitfield! {
    /// The firmware status word (`read_fw_status_reg()`): state in the top
    /// nibble, and while READY the operational parameters
    /// `megasas_init_adapter_mfi()` reads.
    pub struct FwStatus(u32) {
        /// Commands the firmware takes (`& 0x00FFFF`).
        MAX_CMDS: [0..16],
        /// Scatter/gather entries per command (`& 0xFF0000) >> 0x10`).
        MAX_SGE: [16..24],
        /// The firmware takes IEEE (skinny) SGLs (`fw_support_ieee`,
        /// `& 0x04000000`); Fusion reads the same bit as MSI-X support.
        IEEE: [26],
        /// `MFI_STATE_MASK >> 28`.
        STATE: [28..32],
    }
}

impl FwStatus {
    /// The firmware state.
    #[inline]
    #[must_use]
    pub const fn state(self) -> FwState {
        FwState::from_nibble(self.get(Self::STATE) as u8)
    }
    /// `MFI_STATE_FAULT_CODE >> 16`.
    #[inline]
    #[must_use]
    pub const fn fault_code(self) -> u16 {
        ((self.0 & MFI_STATE_FAULT_CODE) >> 16) as u16
    }
    /// `MFI_STATE_FAULT_SUBCODE >> 8`.
    #[inline]
    #[must_use]
    pub const fn fault_subcode(self) -> u8 {
        ((self.0 & MFI_STATE_FAULT_SUBCODE) >> 8) as u8
    }
}

/// `MFI_STATE_*`, the top nibble of the firmware status.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FwState {
    /// `MFI_STATE_UNDEFINED`.
    Undefined,
    /// `MFI_STATE_BB_INIT`.
    BbInit,
    /// `MFI_STATE_FW_INIT`.
    FwInit,
    /// `MFI_STATE_WAIT_HANDSHAKE`.
    WaitHandshake,
    /// `MFI_STATE_FW_INIT_2`.
    FwInit2,
    /// `MFI_STATE_DEVICE_SCAN`.
    DeviceScan,
    /// `MFI_STATE_BOOT_MESSAGE_PENDING`.
    BootMessagePending,
    /// `MFI_STATE_FLUSH_CACHE`.
    FlushCache,
    /// `MFI_STATE_READY`: takes an INIT frame.
    Ready,
    /// `MFI_STATE_OPERATIONAL`: initialised, taking commands.
    Operational,
    /// `MFI_STATE_FAULT`.
    Fault,
    /// A nibble Linux has no name for (`2`, `3`, `5`, `0xD`, `0xE`).
    Unknown(u8),
}

impl FwState {
    /// Decode the top nibble.
    #[inline]
    #[must_use]
    pub const fn from_nibble(n: u8) -> Self {
        match n & 0xf {
            0x0 => Self::Undefined,
            0x1 => Self::BbInit,
            0x4 => Self::FwInit,
            0x6 => Self::WaitHandshake,
            0x7 => Self::FwInit2,
            0x8 => Self::DeviceScan,
            0x9 => Self::BootMessagePending,
            0xa => Self::FlushCache,
            0xb => Self::Ready,
            0xc => Self::Operational,
            0xf => Self::Fault,
            n => Self::Unknown(n),
        }
    }
    /// The nibble.
    #[inline]
    #[must_use]
    pub const fn nibble(self) -> u8 {
        match self {
            Self::Undefined => 0x0,
            Self::BbInit => 0x1,
            Self::FwInit => 0x4,
            Self::WaitHandshake => 0x6,
            Self::FwInit2 => 0x7,
            Self::DeviceScan => 0x8,
            Self::BootMessagePending => 0x9,
            Self::FlushCache => 0xa,
            Self::Ready => 0xb,
            Self::Operational => 0xc,
            Self::Fault => 0xf,
            Self::Unknown(n) => n & 0xf,
        }
    }
}

/// `MFI_STATE_MASK`.
pub const MFI_STATE_MASK: u32 = 0xF000_0000;
/// `MFI_STATE_READY`.
pub const MFI_STATE_READY: u32 = 0xB000_0000;
/// `MFI_STATE_OPERATIONAL`.
pub const MFI_STATE_OPERATIONAL: u32 = 0xC000_0000;
/// `MFI_STATE_FAULT`.
pub const MFI_STATE_FAULT: u32 = 0xF000_0000;
/// `MFI_STATE_FAULT_CODE`.
pub const MFI_STATE_FAULT_CODE: u32 = 0x0FFF_0000;
/// `MFI_STATE_FAULT_SUBCODE`.
pub const MFI_STATE_FAULT_SUBCODE: u32 = 0x0000_FF00;

/// `MFI_INIT_ABORT`: abort all pending commands.
pub const MFI_INIT_ABORT: u32 = 0x0000_0001;
/// `MFI_INIT_READY`: move from OPERATIONAL to READY, discarding queue info.
pub const MFI_INIT_READY: u32 = 0x0000_0002;
/// `MFI_INIT_MFIMODE`.
pub const MFI_INIT_MFIMODE: u32 = 0x0000_0004;
/// `MFI_INIT_CLEAR_HANDSHAKE`.
pub const MFI_INIT_CLEAR_HANDSHAKE: u32 = 0x0000_0008;
/// `MFI_INIT_HOTPLUG`.
pub const MFI_INIT_HOTPLUG: u32 = 0x0000_0010;
/// `MFI_STOP_ADP`: stop processing (`megaraid_sas_kill_hba()`).
pub const MFI_STOP_ADP: u32 = 0x0000_0020;
/// `MFI_ADP_RESET` (xscale's adapter reset doorbell).
pub const MFI_ADP_RESET: u32 = 0x0000_0040;
/// `MFI_RESET_FLAGS`: READY | MFIMODE | ABORT.
pub const MFI_RESET_FLAGS: u32 = MFI_INIT_READY | MFI_INIT_MFIMODE | MFI_INIT_ABORT;

/// `MFI_INTR_FLAG_REPLY_MESSAGE`.
pub const MFI_INTR_FLAG_REPLY_MESSAGE: u32 = 0x1;
/// `MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE`.
pub const MFI_INTR_FLAG_FIRMWARE_STATE_CHANGE: u32 = 0x2;
/// `MFI_XSCALE_OMR0_CHANGE_INTERRUPT`.
pub const MFI_XSCALE_OMR0_CHANGE_INTERRUPT: u32 = 0x1;
/// `MFI_OB_INTR_STATUS_MASK` (xscale reply).
pub const MFI_OB_INTR_STATUS_MASK: u32 = 0x2;
/// `MFI_G2_OUTBOUND_DOORBELL_CHANGE_INTERRUPT`.
pub const MFI_G2_OUTBOUND_DOORBELL_CHANGE_INTERRUPT: u32 = 0x4;
/// `MFI_REPLY_1078_MESSAGE_INTERRUPT` (ppc reply).
pub const MFI_REPLY_1078_MESSAGE_INTERRUPT: u32 = 0x8000_0000;
/// `MFI_REPLY_GEN2_MESSAGE_INTERRUPT`.
pub const MFI_REPLY_GEN2_MESSAGE_INTERRUPT: u32 = 0x1;
/// `MFI_GEN2_ENABLE_INTERRUPT_MASK`.
pub const MFI_GEN2_ENABLE_INTERRUPT_MASK: u32 = 0x1 | 0x4;
/// `MFI_REPLY_SKINNY_MESSAGE_INTERRUPT`.
pub const MFI_REPLY_SKINNY_MESSAGE_INTERRUPT: u32 = 0x4000_0000;
/// `MFI_SKINNY_ENABLE_INTERRUPT_MASK`.
pub const MFI_SKINNY_ENABLE_INTERRUPT_MASK: u32 = 0x1;

bitfield! {
    /// `host_diag` (`HOST_DIAGNOSTIC_OFFSET`).
    pub struct HostDiag(u32) {
        /// `DIAG_RESET_ADAPTER`: set to reset; clears when done.
        RESET_ADAPTER: [2],
        /// `DIAG_WRITE_ENABLE`: the write sequence was accepted.
        WRITE_ENABLE: [7],
    }
}

/// `DIAG_WRITE_ENABLE`.
pub const DIAG_WRITE_ENABLE: u32 = 0x80;
/// `DIAG_RESET_ADAPTER`.
pub const DIAG_RESET_ADAPTER: u32 = 0x4;
/// The diagnostic unlock sequence written to the sequence register
/// (`megasas_adp_reset_gen2()`).
pub const DIAG_WRITE_SEQUENCE: [u32; 6] = [0x0, 0x4, 0xb, 0x2, 0x7, 0xd];

/// `MEGASAS_ADPRESET_INPROG_SIGN`: written to the consumer index during
/// an adapter reset of 1064R / PERC5 / VERDE_ZCR.
pub const MEGASAS_ADPRESET_INPROG_SIGN: u32 = 0xDEAD_DEAD;

// ---------------------------------------------------------------------------
// Fusion (megaraid_sas_fusion.h, megaraid_sas.h's Fusion block)
// ---------------------------------------------------------------------------

bitfield! {
    /// `outbound_scratch_pad_1` on Fusion controllers, read while READY
    /// (`megasas_init_fw()`, `megasas_init_adapter_fusion()`,
    /// `megasas_ioc_init_fusion()`).
    pub struct ScratchPad1(u32) {
        /// `MR_MAX_REPLY_QUEUES_OFFSET`: reply queues - 1 (Thunderbolt).
        MAX_REPLY_QUEUES: [0..5],
        /// `MEGASAS_MAX_CHAIN_SIZE_MASK >> MEGASAS_MAX_CHAIN_SHIFT`: the
        /// chain frame size in units of [`MEGASAS_256K_IO`] or
        /// [`MEGASAS_1MB_IO`] bytes.
        MAX_CHAIN_SIZE: [5..10],
        /// `MR_MAX_REPLY_QUEUES_EXT_OFFSET >> 14`: reply queues - 1
        /// (Invader and later).
        MAX_REPLY_QUEUES_EXT: [14..22],
        /// `MEGASAS_MAX_CHAIN_SIZE_UNITS_MASK`: the chain size is in 1 MiB
        /// I/O units.
        CHAIN_SIZE_UNITS_1MB: [22],
        /// `MR_RDPQ_MODE_OFFSET`: the firmware takes an RDPQ array (one
        /// address per reply queue).
        RDPQ_MODE: [23],
        /// `MR_CAN_HANDLE_SYNC_CACHE_OFFSET` before IOC INIT;
        /// `MR_ATOMIC_DESCRIPTOR_SUPPORT_OFFSET` after it (Aero).
        SYNC_CACHE_OR_ATOMIC: [24],
        /// `MR_CAN_HANDLE_64_BIT_DMA_OFFSET`.
        DMA_64BIT: [25],
        /// `MR_INTR_COALESCING_SUPPORT_OFFSET`.
        INTR_COALESCING: [26],
    }
}

/// `MFI_RESET_ADAPTER`: in a FAULT status word, the firmware may be reset
/// (`megasas_init_fw()`, `megasas_reset_fusion()`).
pub const MFI_RESET_ADAPTER: u32 = 0x0000_0002;
/// `MFI_FUSION_ENABLE_INTERRUPT_MASK`: the reply (bit 0) and doorbell
/// (bit 3) interrupts.
pub const MFI_FUSION_ENABLE_INTERRUPT_MASK: u32 = 0x0000_0009;
/// `MEGASAS_256K_IO`: chain size unit of legacy firmware.
pub const MEGASAS_256K_IO: u32 = 128;
/// `MEGASAS_1MB_IO`: chain size unit of 1 MiB I/O firmware.
pub const MEGASAS_1MB_IO: u32 = MEGASAS_256K_IO * 4;
/// `MR_MAX_RAID_MAP_SIZE_OFFSET_SHIFT` (scratch pad 2, Ventura).
pub const MR_MAX_RAID_MAP_SIZE_OFFSET_SHIFT: u32 = 16;
/// `MR_MAX_RAID_MAP_SIZE_MASK`.
pub const MR_MAX_RAID_MAP_SIZE_MASK: u32 = 0x1FF;
/// `MR_NVME_PAGE_SIZE_MASK` (scratch pad 3, Ventura).
pub const MR_NVME_PAGE_SIZE_MASK: u32 = 0xFF;
/// The doorbell bit the firmware holds while it digests a doorbell write
/// (`megasas_transition_to_ready()`, `megasas_ioc_init_fusion()`:
/// `readl(&reg_set->doorbell) & 1`).
pub const FUSION_DOORBELL_BUSY: u32 = 0x1;

/// `MPI2_WRSEQ_*_KEY_VALUE`: the diagnostic unlock sequence of
/// `megasas_adp_reset_fusion()` (flush key, then six keys).
pub const MPI2_WRITE_SEQUENCE: [u32; 7] = [0x0, 0xF, 0x4, 0xB, 0x2, 0x7, 0xD];

impl FwStatus {
    /// `MFI_RESET_ADAPTER`: a FAULT the host may reset out of.
    #[inline]
    #[must_use]
    pub const fn reset_adapter(self) -> bool {
        self.0 & MFI_RESET_ADAPTER != 0
    }
}

impl ScratchPad1 {
    /// `instance->max_chain_frame_sz` (`megasas_init_adapter_fusion()`):
    /// the chain frame the firmware reads, at least
    /// `MEGASAS_CHAIN_FRAME_SZ_MIN` (1024).
    #[inline]
    #[must_use]
    pub const fn max_chain_frame(self) -> u32 {
        let units = self.get(Self::MAX_CHAIN_SIZE);
        let sz = if self.is_set(Self::CHAIN_SIZE_UNITS_1MB) {
            units * MEGASAS_1MB_IO
        } else {
            units * MEGASAS_256K_IO
        };
        if sz < 1024 { 1024 } else { sz }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_match_the_linux_struct() {
        assert_eq!(INBOUND_DOORBELL.offset, 0x20);
        assert_eq!(OUTBOUND_INTR_MASK.offset, 0x34);
        assert_eq!(INBOUND_QUEUE_PORT.offset, 0x40);
        assert_eq!(REPLY_POST_HOST_INDEX.offset, 0x6c);
        assert_eq!(OUTBOUND_DOORBELL_CLEAR.offset, 0xa0);
        assert_eq!(OUTBOUND_SCRATCH_PAD_0.offset, 0xb0);
        assert_eq!(INBOUND_LOW_QUEUE_PORT.offset, 0xc0);
        // res_6[11] after inbound_single_queue_port at 0xc8.
        assert_eq!(HOST_DIAG.offset, 0xc8 + 4 + 11 * 4);
        assert_eq!(SEQ_OFFSET.offset, HOST_DIAG.offset + 4);
        assert_eq!(MFI_RESET_FLAGS, 0x7);
    }

    #[test]
    fn status_fields() {
        let s = FwStatus(0xB450_03F0 | 0x0400_0000);
        assert_eq!(s.state(), FwState::Ready);
        assert_eq!(s.get(FwStatus::MAX_CMDS), 0x03F0);
        assert_eq!(s.get(FwStatus::MAX_SGE), 0x50);
        assert!(s.is_set(FwStatus::IEEE));
        assert_eq!(s.0 & MFI_STATE_MASK, MFI_STATE_READY);
        let f = FwStatus(0xF123_4500);
        assert_eq!(f.state(), FwState::Fault);
        assert_eq!(f.fault_code(), 0x123);
        assert_eq!(f.fault_subcode(), 0x45);
        for n in 0..16u8 {
            assert_eq!(FwState::from_nibble(n).nibble(), n);
        }
    }
}
