//! The MPI 2.x system interface registers (`MPI2_SYSTEM_INTERFACE_REGS`
//! in `mpi/mpi2.h`), their fields and the doorbell, write-sequence and
//! IOC-state constants.
//!
//! Register names are the struct members' in upper snake case, which are
//! also the stems of Linux's `MPI2_*_OFFSET` defines; field names are the
//! `MPI2_DOORBELL_*`, `MPI2_DIAG_*`, `MPI2_HIS_*`, `MPI2_HIM_*` defines
//! without their prefix.

use hw::bitfield;

hw::regs! {
    /// One IOC's system interface (the first memory BAR,
    /// `mpt3sas_base_map_resources()`).
    pub map MPI2 {
        /// `Doorbell`: the IOC state and the handshake data path. A write
        /// starts a doorbell function or carries a handshake dword; the
        /// IOC Init request it carries names host memory the host has
        /// written, so it is ordered.
        DOORBELL: Doorbell = 0x00;
        /// `WriteSequence`: the diagnostic unlock keys.
        WRITE_SEQUENCE: u32 = 0x04, unordered;
        /// `HostDiagnostic`.
        HOST_DIAGNOSTIC: HostDiagnostic = 0x08, unordered;
        /// `DiagRWData`.
        DIAG_RW_DATA: u32 = 0x10, unordered;
        /// `DiagRWAddressLow`.
        DIAG_RW_ADDRESS_LOW: u32 = 0x14, unordered;
        /// `DiagRWAddressHigh`.
        DIAG_RW_ADDRESS_HIGH: u32 = 0x18, unordered;
        /// `HostInterruptStatus`: a write clears the doorbell interrupt.
        // linux: _base_handshake_req_reply_wait(): writel(0, HostInterruptStatus) publishes nothing.
        HOST_INTERRUPT_STATUS: HostInterruptStatus = 0x30, unordered;
        /// `HostInterruptMask`.
        // linux: mpt3sas_base_{mask,unmask}_interrupts(): an interrupt mask publishes nothing.
        HOST_INTERRUPT_MASK: HostInterruptMask = 0x34, unordered;
        /// `DCRData`.
        DCR_DATA: u32 = 0x38, unordered;
        /// `DCRAddress`.
        DCR_ADDRESS: u32 = 0x3c, unordered;
        /// `ReplyFreeHostIndex`: hands reply frames (written into the
        /// reply free queue) to the IOC.
        REPLY_FREE_HOST_INDEX: u32 = 0x48;
        /// `ReplyPostHostIndex`: hands consumed (all-ones) reply
        /// descriptors back to the IOC.
        REPLY_POST_HOST_INDEX: ReplyPostHostIndex = 0x6c;
        /// `HCBSize`.
        HCB_SIZE: u32 = 0x74, unordered;
        /// `HCBAddressLow`.
        HCB_ADDRESS_LOW: u32 = 0x78, unordered;
        /// `HCBAddressHigh`.
        HCB_ADDRESS_HIGH: u32 = 0x7c, unordered;
        /// `Scratchpad[4]` (`MPI26_SCRATCHPAD0_OFFSET`..).
        SCRATCHPAD: u32 = 0xb0, array(4, 4), unordered;
        /// `RequestDescriptorPostLow`: the low half of a request
        /// descriptor; a 64-bit store here posts the message frame it
        /// names.
        REQUEST_DESCRIPTOR_POST_LOW: u32 = 0xc0;
        /// `RequestDescriptorPostHigh`: the high half (the write that
        /// posts, when the two halves are separate stores).
        REQUEST_DESCRIPTOR_POST_HIGH: u32 = 0xc4;
        /// `AtomicRequestDescriptorPost` (MPI 2.6).
        ATOMIC_REQUEST_DESCRIPTOR_POST: u32 = 0xc8;
        /// The supplemental reply post host index registers of a
        /// combined reply queue (`MPI25_SUP_REPLY_POST_HOST_INDEX_OFFSET`,
        /// `MPT3_SUP_REPLY_POST_HOST_INDEX_REG_OFFSET` apart).
        SUP_REPLY_POST_HOST_INDEX: ReplyPostHostIndex = 0x30c, array(16, 0x10);
    }
}

/// The register window Linux maps at the least (`MPI2_SYSTEM_INTERFACE_REGS`
/// plus the supplemental reply post host index registers).
pub const REG_WINDOW: usize = 0x400;

/// Supplemental reply post host index registers on gen3 IOCs
/// (`MPT3_SUP_REPLY_POST_HOST_INDEX_REG_COUNT_G3`).
pub const SUP_REPLY_POST_HOST_INDEX_COUNT_G3: usize = 12;
/// On gen3.5 IOCs (`MPT3_SUP_REPLY_POST_HOST_INDEX_REG_COUNT_G35`).
pub const SUP_REPLY_POST_HOST_INDEX_COUNT_G35: usize = 16;

bitfield! {
    /// `Doorbell` as the IOC presents it (`MPI2_DOORBELL_*`,
    /// `MPI2_IOC_STATE_*`).
    pub struct Doorbell(u32) {
        /// `MPI2_DOORBELL_DATA_MASK` / `MPI2_DOORBELL_FAULT_CODE_MASK`:
        /// a handshake reply word, or the fault code.
        DATA: [0..16],
        /// `MPI2_DOORBELL_WHO_INIT_MASK`.
        WHO_INIT: [24..27],
        /// `MPI2_DOORBELL_USED`: a doorbell function is in progress.
        USED: [27],
        /// `MPI2_IOC_STATE_MASK >> MPI2_IOC_STATE_SHIFT`.
        STATE: [28..32],
    }
}

impl Doorbell {
    /// The IOC state.
    #[inline]
    #[must_use]
    pub const fn state(self) -> IocState {
        IocState::from_nibble(self.get(Self::STATE) as u8)
    }
    /// The fault code (meaningful in FAULT and COREDUMP).
    #[inline]
    #[must_use]
    pub const fn fault_code(self) -> u16 {
        self.get(Self::DATA) as u16
    }
    /// A handshake reply word.
    #[inline]
    #[must_use]
    pub const fn data(self) -> u16 {
        self.get(Self::DATA) as u16
    }
    /// A doorbell function is in progress.
    #[inline]
    #[must_use]
    pub const fn used(self) -> bool {
        self.is_set(Self::USED)
    }
}

/// A doorbell write that starts `function` (`MPI2_FUNCTION_HANDSHAKE`,
/// `MPI2_FUNCTION_IOC_MESSAGE_UNIT_RESET`) with `dwords` request dwords to
/// follow (`MPI2_DOORBELL_FUNCTION_SHIFT`, `MPI2_DOORBELL_ADD_DWORDS_SHIFT`).
#[inline]
#[must_use]
pub const fn doorbell_function(function: u8, dwords: u8) -> u32 {
    ((function as u32) << MPI2_DOORBELL_FUNCTION_SHIFT)
        | ((dwords as u32) << MPI2_DOORBELL_ADD_DWORDS_SHIFT)
}

/// `MPI2_DOORBELL_FUNCTION_SHIFT`.
pub const MPI2_DOORBELL_FUNCTION_SHIFT: u32 = 24;
/// `MPI2_DOORBELL_ADD_DWORDS_SHIFT`.
pub const MPI2_DOORBELL_ADD_DWORDS_SHIFT: u32 = 16;
/// `MPI2_DOORBELL_USED`.
pub const MPI2_DOORBELL_USED: u32 = 0x0800_0000;
/// `MPI2_IOC_STATE_MASK`.
pub const MPI2_IOC_STATE_MASK: u32 = 0xF000_0000;
/// `MPI2_IOC_STATE_SHIFT`.
pub const MPI2_IOC_STATE_SHIFT: u32 = 28;
/// `MPI2_IOC_STATE_RESET`.
pub const MPI2_IOC_STATE_RESET: u32 = 0x0000_0000;
/// `MPI2_IOC_STATE_READY`.
pub const MPI2_IOC_STATE_READY: u32 = 0x1000_0000;
/// `MPI2_IOC_STATE_OPERATIONAL`.
pub const MPI2_IOC_STATE_OPERATIONAL: u32 = 0x2000_0000;
/// `MPI2_IOC_STATE_FAULT`.
pub const MPI2_IOC_STATE_FAULT: u32 = 0x4000_0000;
/// `MPI2_IOC_STATE_COREDUMP`.
pub const MPI2_IOC_STATE_COREDUMP: u32 = 0x5000_0000;

/// `MPI2_IOC_STATE_*`, the top nibble of the doorbell.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IocState {
    /// `MPI2_IOC_STATE_RESET`: coming out of reset.
    Reset,
    /// `MPI2_IOC_STATE_READY`: takes IOC Facts and IOC Init.
    Ready,
    /// `MPI2_IOC_STATE_OPERATIONAL`: initialised, taking requests.
    Operational,
    /// `MPI2_IOC_STATE_FAULT`.
    Fault,
    /// `MPI2_IOC_STATE_COREDUMP` (MPI 2.6): the firmware is saving its log.
    Coredump,
    /// A nibble MPI does not define.
    Unknown(u8),
}

impl IocState {
    /// From the state nibble.
    #[inline]
    #[must_use]
    pub const fn from_nibble(n: u8) -> Self {
        match n & 0xf {
            0x0 => Self::Reset,
            0x1 => Self::Ready,
            0x2 => Self::Operational,
            0x4 => Self::Fault,
            0x5 => Self::Coredump,
            n => Self::Unknown(n),
        }
    }
    /// The state nibble.
    #[inline]
    #[must_use]
    pub const fn nibble(self) -> u8 {
        match self {
            Self::Reset => 0x0,
            Self::Ready => 0x1,
            Self::Operational => 0x2,
            Self::Fault => 0x4,
            Self::Coredump => 0x5,
            Self::Unknown(n) => n & 0xf,
        }
    }
    /// The doorbell bits of this state.
    #[inline]
    #[must_use]
    pub const fn doorbell(self) -> u32 {
        (self.nibble() as u32) << MPI2_IOC_STATE_SHIFT
    }
}

/// The diagnostic unlock sequence written to `WriteSequence`
/// (`mpt3sas_base_unlock_and_get_host_diagnostic()`: `MPI2_WRSEQ_FLUSH_KEY_VALUE`,
/// then `MPI2_WRSEQ_1ST_KEY_VALUE` .. `MPI2_WRSEQ_6TH_KEY_VALUE`).
pub const WRITE_SEQUENCE_KEYS: [u32; 7] =
    [MPI2_WRSEQ_FLUSH_KEY_VALUE, 0xF, 0x4, 0xB, 0x2, 0x7, 0xD];
/// `MPI2_WRSEQ_FLUSH_KEY_VALUE`: also locks the diagnostic register again.
pub const MPI2_WRSEQ_FLUSH_KEY_VALUE: u32 = 0x0;

bitfield! {
    /// `HostDiagnostic` (`MPI2_DIAG_*`).
    pub struct HostDiagnostic(u32) {
        /// `MPI2_DIAG_HOLD_IOC_RESET`.
        HOLD_IOC_RESET: [1],
        /// `MPI2_DIAG_RESET_ADAPTER`.
        RESET_ADAPTER: [2],
        /// `MPI2_DIAG_DIAG_RW_ENABLE`.
        DIAG_RW_ENABLE: [4],
        /// `MPI2_DIAG_RESET_HISTORY`.
        RESET_HISTORY: [5],
        /// `MPI2_DIAG_FLASH_BAD_SIG`.
        FLASH_BAD_SIG: [6],
        /// `MPI2_DIAG_DIAG_WRITE_ENABLE`: the unlock sequence took.
        DIAG_WRITE_ENABLE: [7],
        /// `MPI2_DIAG_HCB_MODE`.
        HCB_MODE: [8],
        /// `MPI2_DIAG_FORCE_HCB_ON_RESET`.
        FORCE_HCB_ON_RESET: [9],
        /// `MPI2_DIAG_CLEAR_FLASH_BAD_SIG`.
        CLEAR_FLASH_BAD_SIG: [10],
        /// `MPI2_DIAG_BOOT_DEVICE_SELECT_MASK`.
        BOOT_DEVICE_SELECT: [11..13],
        /// `MPI2_DIAG_SBR_RELOAD`.
        SBR_RELOAD: [13],
        /// `MPI26_DIAG_SECURE_BOOT`.
        SECURE_BOOT: [31],
    }
}

/// `MPI2_DIAG_BOOT_DEVICE_SELECT_HCDW >> 11`.
pub const BOOT_DEVICE_SELECT_HCDW: u32 = 1;
/// `MPI2_HCB_SIZE_HCB_ENABLE`.
pub const MPI2_HCB_SIZE_HCB_ENABLE: u32 = 0x1;

bitfield! {
    /// `HostInterruptStatus` (`MPI2_HIS_*`).
    pub struct HostInterruptStatus(u32) {
        /// `MPI2_HIS_IOC2SYS_DB_STATUS`: the IOC wrote the doorbell (a
        /// handshake word or acknowledgement is there).
        IOC2SYS_DB_STATUS: [0],
        /// `MPI2_HIS_REPLY_DESCRIPTOR_INTERRUPT`.
        REPLY_DESCRIPTOR_INTERRUPT: [3],
        /// `MPI2_HIS_RESET_IRQ_STATUS`.
        RESET_IRQ_STATUS: [30],
        /// `MPI2_HIS_SYS2IOC_DB_STATUS`: the host's doorbell write has not
        /// been read by the IOC yet.
        SYS2IOC_DB_STATUS: [31],
    }
}

bitfield! {
    /// `HostInterruptMask` (`MPI2_HIM_*`): a set bit masks.
    pub struct HostInterruptMask(u32) {
        /// `MPI2_HIM_DIM`: the doorbell interrupt.
        DIM: [0],
        /// `MPI2_HIM_RIM`: the reply interrupt.
        RIM: [3],
        /// `MPI2_HIM_RESET_IRQ_MASK`.
        RESET_IRQ_MASK: [30],
    }
}

bitfield! {
    /// `ReplyPostHostIndex` and its supplemental copies.
    pub struct ReplyPostHostIndex(u32) {
        /// `MPI2_REPLY_POST_HOST_INDEX_MASK`.
        INDEX: [0..24],
        /// `MPI2_RPHI_MSIX_INDEX_MASK`.
        MSIX_INDEX: [24..32],
    }
}

/// `MPI2_HARD_RESET_PCIE_FIRST_READ_DELAY_MICRO_SEC`.
pub const HARD_RESET_FIRST_READ_DELAY_US: u64 = 50_000;
/// `MPI2_HARD_RESET_PCIE_SECOND_READ_DELAY_MICRO_SEC`.
pub const HARD_RESET_SECOND_READ_DELAY_US: u64 = 256_000;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_match_mpi2_h() {
        assert_eq!(DOORBELL.offset, 0x00);
        assert_eq!(WRITE_SEQUENCE.offset, 0x04);
        assert_eq!(HOST_DIAGNOSTIC.offset, 0x08);
        assert_eq!(HOST_INTERRUPT_STATUS.offset, 0x30);
        assert_eq!(HOST_INTERRUPT_MASK.offset, 0x34);
        assert_eq!(REPLY_FREE_HOST_INDEX.offset, 0x48);
        assert_eq!(REPLY_POST_HOST_INDEX.offset, 0x6c);
        assert_eq!(HCB_SIZE.offset, 0x74);
        assert_eq!(SCRATCHPAD.at(3, 4).offset, 0xbc);
        assert_eq!(REQUEST_DESCRIPTOR_POST_LOW.offset, 0xc0);
        assert_eq!(REQUEST_DESCRIPTOR_POST_HIGH.offset, 0xc4);
        assert_eq!(SUP_REPLY_POST_HOST_INDEX.at(1, 0x10).offset, 0x31c);
        assert!(SUP_REPLY_POST_HOST_INDEX.at(15, 0x10).offset + 4 <= REG_WINDOW);
    }

    #[test]
    fn doorbell_fields() {
        let d = Doorbell(MPI2_IOC_STATE_FAULT | MPI2_DOORBELL_USED | 0x1234);
        assert_eq!(d.state(), IocState::Fault);
        assert!(d.used());
        assert_eq!(d.fault_code(), 0x1234);
        assert_eq!(doorbell_function(0x42, 3), 0x4203_0000);
        for n in 0..16u8 {
            assert_eq!(IocState::from_nibble(n).nibble(), n);
        }
        assert_eq!(IocState::Ready.doorbell(), MPI2_IOC_STATE_READY);
        assert_eq!(IocState::Coredump.doorbell(), MPI2_IOC_STATE_COREDUMP);
    }

    #[test]
    fn bits_match_defines() {
        assert_eq!(
            HostDiagnostic(0)
                .with(HostDiagnostic::DIAG_WRITE_ENABLE, 1)
                .0,
            0x80
        );
        assert_eq!(
            HostDiagnostic(0).with(HostDiagnostic::RESET_ADAPTER, 1).0,
            0x4
        );
        assert_eq!(
            HostDiagnostic(0).with(HostDiagnostic::HOLD_IOC_RESET, 1).0,
            0x2
        );
        assert_eq!(HostDiagnostic(0).with(HostDiagnostic::HCB_MODE, 1).0, 0x100);
        assert_eq!(
            HostDiagnostic(0)
                .with(HostDiagnostic::BOOT_DEVICE_SELECT, BOOT_DEVICE_SELECT_HCDW)
                .0,
            0x800
        );
        assert_eq!(
            HostInterruptStatus(0)
                .with(HostInterruptStatus::SYS2IOC_DB_STATUS, 1)
                .0,
            0x8000_0000
        );
        assert_eq!(
            HostInterruptStatus(0)
                .with(HostInterruptStatus::REPLY_DESCRIPTOR_INTERRUPT, 1)
                .0,
            0x8
        );
        assert_eq!(
            HostInterruptMask(0)
                .with(HostInterruptMask::RESET_IRQ_MASK, 1)
                .0,
            0x4000_0000
        );
        assert_eq!(
            ReplyPostHostIndex(0)
                .with(ReplyPostHostIndex::MSIX_INDEX, 3)
                .0,
            0x0300_0000
        );
    }
}
