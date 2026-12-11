//! Register maps: the TIS/FIFO interface (TCG PC Client Platform TPM
//! Profile §6.3, TIS 1.3 §10; Linux `include/linux/tpm_ptp.h`) and the
//! CRB interface (PTP §6.5; Linux `tpm_crb.c` `struct crb_regs_head` /
//! `crb_regs_tail`).
//!
//! TIS registers repeat once per locality, 4 KiB apart (`TPM_ACCESS(l) =
//! 0x0000 | (l << 12)`); the functions here take the locality and return
//! the `Reg`. Names and bit positions are Linux's.

use hw::{Reg, bitfield};

// ---------------------------------------------------------------------------
// TIS / FIFO
// ---------------------------------------------------------------------------

/// `TIS_MEM_LEN`: the FIFO register region (five localities).
pub const TIS_MEM_LEN: usize = 0x5000;
/// `TIS_MEM_X86_LPC_BASE`: where the LPC bus maps it on x86.
pub const TIS_MEM_X86_LPC_BASE: u64 = 0xFED4_0000;
/// `TPM_MAX_LOCALITY`: localities are 0..=4.
pub const MAX_LOCALITY: u8 = 4;
/// Bytes between one locality's registers and the next.
pub const LOCALITY_STRIDE: usize = 0x1000;

hw::regs! {
    /// The TIS/FIFO registers of locality 0; each repeats for localities
    /// 0..=4, [`LOCALITY_STRIDE`] apart (the accessor functions below pick
    /// the locality). The TPM does no DMA: nothing here publishes memory.
    pub map TIS {
        /// `TPM_ACCESS(l)`: locality request/relinquish and `tpmRegValidSts`.
        TPM_ACCESS: Access = 0x0000, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_INT_ENABLE(l)`.
        TPM_INT_ENABLE: IntEnable = 0x0008, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_INT_VECTOR(l)`: the interrupt vector byte.
        TPM_INT_VECTOR: u8 = 0x000C, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_INT_STATUS(l)`: write-one-to-clear interrupt status.
        TPM_INT_STATUS: u32 = 0x0010, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_INTF_CAPS(l)`: interface capabilities.
        TPM_INTF_CAPS: IntfCaps = 0x0014, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_STS(l)` as the 32-bit word Linux's `get_burstcount` reads:
        /// the status byte, the 16-bit burst count, `TPM_STS3`.
        TPM_STS: Sts = 0x0018, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_STS(l)` as the status byte Linux's `tpm_tis_status` reads
        /// and `tpm_tis_ready` writes.
        TPM_STS8: Sts8 = 0x0018, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_STS3(l)`: the fourth status byte (TPM family bits).
        TPM_STS3: u8 = 0x001b, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_DATA_FIFO(l)`: the byte FIFO.
        TPM_DATA_FIFO: u8 = 0x0024, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_INTF_ID(l)`: interface identifier (PTP, TPM 2.0).
        TPM_INTF_ID: IntfId = 0x0030, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_DID_VID(l)`: vendor id in the low half, device id in the high.
        TPM_DID_VID: u32 = 0x0F00, array(5, LOCALITY_STRIDE), unordered;
        /// `TPM_RID(l)`: revision id.
        TPM_RID: u8 = 0x0F04, array(5, LOCALITY_STRIDE), unordered;
    }
}

/// `TPM_ACCESS(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_access(l: u8) -> Reg<Access> {
    TPM_ACCESS.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_INT_ENABLE(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_int_enable(l: u8) -> Reg<IntEnable> {
    TPM_INT_ENABLE.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_INT_VECTOR(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_int_vector(l: u8) -> Reg<u8> {
    TPM_INT_VECTOR.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_INT_STATUS(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_int_status(l: u8) -> Reg<u32> {
    TPM_INT_STATUS.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_INTF_CAPS(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_intf_caps(l: u8) -> Reg<IntfCaps> {
    TPM_INTF_CAPS.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_STS(l)`, 32 bits.
#[inline(always)]
#[must_use]
pub const fn tpm_sts(l: u8) -> Reg<Sts> {
    TPM_STS.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_STS(l)`, the status byte.
#[inline(always)]
#[must_use]
pub const fn tpm_sts8(l: u8) -> Reg<Sts8> {
    TPM_STS8.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_STS3(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_sts3(l: u8) -> Reg<u8> {
    TPM_STS3.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_DATA_FIFO(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_data_fifo(l: u8) -> Reg<u8> {
    TPM_DATA_FIFO.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_INTF_ID(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_intf_id(l: u8) -> Reg<IntfId> {
    TPM_INTF_ID.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_DID_VID(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_did_vid(l: u8) -> Reg<u32> {
    TPM_DID_VID.at(l as usize, LOCALITY_STRIDE)
}
/// `TPM_RID(l)`.
#[inline(always)]
#[must_use]
pub const fn tpm_rid(l: u8) -> Reg<u8> {
    TPM_RID.at(l as usize, LOCALITY_STRIDE)
}

bitfield! {
    /// `TPM_ACCESS` (Linux `enum tis_access`). Read and write meanings
    /// differ for bit 5: `activeLocality` on read, `relinquish` on write.
    pub struct Access(u8) {
        /// `TPM_ACCESS_ESTABLISHMENT` (read).
        ESTABLISHMENT: [0],
        /// `TPM_ACCESS_REQUEST_USE` (read: pending; write: request).
        REQUEST_USE: [1],
        /// `TPM_ACCESS_REQUEST_PENDING` (read).
        REQUEST_PENDING: [2],
        /// `TPM_ACCESS_SEIZE` (write).
        SEIZE: [3],
        /// `beenSeized` (read, write one to clear).
        BEEN_SEIZED: [4],
        /// `TPM_ACCESS_ACTIVE_LOCALITY` (read) / `TPM_ACCESS_RELINQUISH_LOCALITY` (write).
        ACTIVE_LOCALITY: [5],
        /// `TPM_ACCESS_VALID`: the other bits are valid.
        VALID: [7],
    }
}

impl Access {
    /// `check_locality`: valid, active, and no request pending.
    #[inline(always)]
    #[must_use]
    pub const fn is_active(self) -> bool {
        self.0 & (0x80 | 0x20 | 0x02) == (0x80 | 0x20)
    }
}

bitfield! {
    /// The status byte of `TPM_STS` (Linux `enum tis_status`).
    pub struct Sts8(u8) {
        /// `TPM_STS_RESPONSE_RETRY` (write): resend the response.
        RESPONSE_RETRY: [1],
        /// `selfTestDone` (read, TPM 1.2) / reserved.
        SELF_TEST_DONE: [2],
        /// `TPM_STS_DATA_EXPECT` (read): the TPM wants more command bytes.
        DATA_EXPECT: [3],
        /// `TPM_STS_DATA_AVAIL` (read): response bytes are waiting.
        DATA_AVAIL: [4],
        /// `TPM_STS_GO` (write): execute the command.
        GO: [5],
        /// `TPM_STS_COMMAND_READY` (read: idle and ready; write: abort/ready).
        COMMAND_READY: [6],
        /// `TPM_STS_VALID` (read): `DATA_EXPECT`/`DATA_AVAIL` are valid.
        VALID: [7],
    }
}

impl Sts8 {
    /// `TPM_STS_READ_ZERO`: bits that must read zero (`GO`, `RESPONSE_RETRY`,
    /// bit 0). A status with any set is invalid (`tpm_tis_status`: "invalid
    /// TPM_STS.x", returned as zero).
    pub const READ_ZERO: u8 = 0x23;
    /// `tpm_tis_status`: the byte, or zero if the read-zero bits are set.
    #[inline(always)]
    #[must_use]
    pub const fn filtered(self) -> u8 {
        if self.0 & Self::READ_ZERO != 0 {
            0
        } else {
            self.0
        }
    }
    /// `req_complete_mask`/`req_complete_val` for TIS: data available and valid.
    pub const REQ_COMPLETE: u8 = 0x90;
}

bitfield! {
    /// `TPM_STS` as a 32-bit word: the status byte, the burst count, `STS3`.
    pub struct Sts(u32) {
        /// The status byte ([`Sts8`]).
        STATUS: [0..8],
        /// `burstCount`: bytes the FIFO accepts (sending) or holds (receiving)
        /// without waiting (`(value >> 8) & 0xFFFF`).
        BURST_COUNT: [8..24],
        /// `commandCancel` (write, TPM 2.0).
        COMMAND_CANCEL: [24],
        /// `resetEstablishmentBit` (write).
        RESET_ESTABLISHMENT: [25],
        /// `tpmFamily`: 0 = TPM 1.2, 1 = TPM 2.0 (PTP `TPM_STS_x.tpmFamily`).
        TPM_FAMILY: [26..28],
    }
}

impl Sts {
    /// The status byte.
    #[inline(always)]
    #[must_use]
    pub const fn status(self) -> Sts8 {
        Sts8(self.0 as u8)
    }
    /// `get_burstcount`'s decode.
    #[inline(always)]
    #[must_use]
    pub const fn burst_count(self) -> u16 {
        ((self.0 >> 8) & 0xFFFF) as u16
    }
}

bitfield! {
    /// `TPM_INT_ENABLE` / `TPM_INT_STATUS` bits (Linux `enum tis_int_flags`).
    pub struct IntEnable(u32) {
        /// `TPM_INTF_DATA_AVAIL_INT`.
        DATA_AVAIL_INT: [0],
        /// `TPM_INTF_STS_VALID_INT`.
        STS_VALID_INT: [1],
        /// `TPM_INTF_LOCALITY_CHANGE_INT`.
        LOCALITY_CHANGE_INT: [2],
        /// `typePolarity` (`TPM_INTF_INT_LEVEL_HIGH` .. `EDGE_FALLING` as a 2-bit field).
        TYPE_POLARITY: [3..5],
        /// `TPM_INTF_CMD_READY_INT`.
        CMD_READY_INT: [7],
        /// `TPM_GLOBAL_INT_ENABLE`.
        GLOBAL_INT_ENABLE: [31],
    }
}

bitfield! {
    /// `TPM_INTF_CAPS` (Linux `TPM_INTF_*_SUPPORT`).
    pub struct IntfCaps(u32) {
        /// `TPM_INTF_DATA_AVAIL_INT_SUPPORT`.
        DATA_AVAIL_INT: [0],
        /// `TPM_INTF_STS_VALID_INT_SUPPORT`.
        STS_VALID_INT: [1],
        /// `TPM_INTF_LOCALITY_CHANGE_INT_SUPPORT`.
        LOCALITY_CHANGE_INT: [2],
        /// `TPM_INTF_INTERRUPT_LEVEL_HIGH`.
        INT_LEVEL_HIGH: [3],
        /// `TPM_INTF_INTERRUPT_LEVEL_LOW`.
        INT_LEVEL_LOW: [4],
        /// `TPM_INTF_INTERRUPT_EDGE_RISING`.
        INT_EDGE_RISING: [5],
        /// `TPM_INTF_INTERRUPT_EDGE_FALLING`.
        INT_EDGE_FALLING: [6],
        /// `TPM_INTF_COMMAND_READY_INT_SUPPORT`.
        CMD_READY_INT: [7],
        /// `TPM_INTF_BURST_COUNT_STATIC`.
        BURST_COUNT_STATIC: [8],
        /// `TPM_INTF_DATA_TRANSFER_SIZE_SUPPORT`: 0 legacy, 1 8 B, 2 32 B, 3 64 B.
        DATA_TRANSFER_SIZE: [9..11],
        /// `TPM_INTF_INTERFACE_VERSION`: 0 = TIS 1.21, 2 = TIS 1.3, 3 = PTP FIFO (TPM 2.0).
        INTERFACE_VERSION: [28..31],
    }
}

/// `TPM_INTF_CAPS.InterfaceVersion` values (Linux `TPM_TIS_INTF_12`,
/// `TPM_TIS_INTF_13`, `TPM2_TIS_INTF_13`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum InterfaceVersion {
    /// TIS 1.21 or earlier (`TPM_TIS_INTF_12` = 0).
    Tis12,
    /// TIS 1.3 (`TPM_TIS_INTF_13` = 2).
    Tis13,
    /// PTP FIFO for TPM 2.0 (`TPM2_TIS_INTF_13` = 3).
    PtpFifo,
    /// Reserved encoding.
    Reserved(u8),
}

impl IntfCaps {
    /// Decode `INTERFACE_VERSION`.
    #[inline]
    #[must_use]
    pub fn interface_version(self) -> InterfaceVersion {
        match self.get(Self::INTERFACE_VERSION) {
            0 => InterfaceVersion::Tis12,
            2 => InterfaceVersion::Tis13,
            3 => InterfaceVersion::PtpFifo,
            v => InterfaceVersion::Reserved(v as u8),
        }
    }
    /// `tpm_tis_core_init`'s interrupt mask: the supported `*_INT` bits
    /// (`CMD_READY`, `LOCALITY_CHANGE`, `STS_VALID`, `DATA_AVAIL`), without
    /// `GLOBAL_INT_ENABLE`.
    #[inline]
    #[must_use]
    pub fn int_mask(self) -> IntEnable {
        let mut m = IntEnable(0);
        if self.is_set(Self::CMD_READY_INT) {
            m = m.with(IntEnable::CMD_READY_INT, 1);
        }
        if self.is_set(Self::LOCALITY_CHANGE_INT) {
            m = m.with(IntEnable::LOCALITY_CHANGE_INT, 1);
        }
        if self.is_set(Self::STS_VALID_INT) {
            m = m.with(IntEnable::STS_VALID_INT, 1);
        }
        if self.is_set(Self::DATA_AVAIL_INT) {
            m = m.with(IntEnable::DATA_AVAIL_INT, 1);
        }
        m
    }
}

bitfield! {
    /// `TPM_INTF_ID` low dword (PTP §6.4.2; Linux `TPM_INTID_*`).
    pub struct IntfId(u32) {
        /// `TPM_INTID_INTERFACE_TYPE`: 0 FIFO (`TPM_TIS_INTF_ACTIVE`), 1 CRB (`TPM_CRB_INTF_ACTIVE`), 0xF TIS 1.3 only.
        INTERFACE_TYPE: [0..4],
        /// `TPM_INTID_INTERFACE_VERSION`.
        INTERFACE_VERSION: [4..8],
        /// `TPM_INTID_CAP_LOCALITY`: locality 0..4 supported (else 0 only).
        CAP_LOCALITY: [8],
        /// `TPM_INTID_CAP_TIS`: FIFO interface available.
        CAP_TIS: [13],
        /// `TPM_INTID_CAP_CRB`: CRB interface available.
        CAP_CRB: [14],
        /// `TPM_INTID_CAP_IF_RES`.
        CAP_IF_RES: [15..17],
        /// `TPM_INTID_INTERFACE_SELECTOR`: 0 FIFO, 1 CRB (write to switch).
        INTERFACE_SELECTOR: [17..19],
        /// `TPM_INTID_INTF_SEL_LOCK`.
        INTF_SEL_LOCK: [19],
    }
}

/// `TPM_TIS_INTF_ACTIVE` in `IntfId::INTERFACE_TYPE`.
pub const INTF_TYPE_FIFO: u32 = 0x0;
/// `TPM_CRB_INTF_ACTIVE`.
pub const INTF_TYPE_CRB: u32 = 0x1;
/// A TIS 1.3 device (no PTP `TPM_INTF_ID`): the field reads all ones.
pub const INTF_TYPE_TIS13: u32 = 0xF;

/// Vendor ids in the low half of `TPM_DID_VID` (Linux `TPM_VID_*`).
pub mod vid {
    /// `TPM_VID_INTEL`.
    pub const INTEL: u16 = 0x8086;
    /// `TPM_VID_WINBOND`.
    pub const WINBOND: u16 = 0x1050;
    /// `TPM_VID_STM`.
    pub const STM: u16 = 0x104A;
    /// `TPM_VID_ATML`.
    pub const ATML: u16 = 0x1114;
    /// `TPM_VID_IFX`.
    pub const IFX: u16 = 0x15D1;
}

// ---------------------------------------------------------------------------
// CRB
// ---------------------------------------------------------------------------

/// The CRB register block: `struct crb_regs_head` at the start of the
/// region and `struct crb_regs_tail` at the ACPI `control_address`, which
/// on a sane layout is `CRB_TAIL` bytes in (`crb_map_io`: "the ACPI IO
/// region starts at the head area and continues to include the control
/// area").
pub mod crb {
    use hw::bitfield;

    /// `sizeof(struct crb_regs_head)`: where the control area starts in
    /// the canonical layout.
    pub const TAIL: usize = 0x40;
    /// `sizeof(struct crb_regs_tail)`.
    pub const TAIL_LEN: usize = 0x30;

    hw::regs! {
        /// `struct crb_regs_head`, at the start of the region.
        pub map CRB_HEAD {
            /// `TPM_LOC_STATE_x`.
            LOC_STATE: LocState = 0x00, unordered;
            /// `TPM_LOC_CTRL_x`.
            LOC_CTRL: u32 = 0x08, unordered;
            /// `TPM_LOC_STS_x`.
            LOC_STS: u32 = 0x0C, unordered;
            /// `TPM_CRB_INTF_ID_x`, 64 bits.
            INTF_ID: u64 = 0x30, unordered;
            /// `TPM_CRB_CTRL_EXT_x`, 64 bits.
            CTRL_EXT: u64 = 0x38, unordered;
        }
    }

    hw::regs! {
        /// `struct crb_regs_tail`, at the ACPI `control_address` ([`TAIL`]
        /// on the canonical layout). Offsets are from the tail.
        pub map CRB_TAIL {
            /// `TPM_CRB_CTRL_REQ_x`.
            CTRL_REQ: u32 = 0x00, unordered;
            /// `TPM_CRB_CTRL_STS_x`.
            CTRL_STS: u32 = 0x04, unordered;
            /// `TPM_CRB_CTRL_CANCEL_x`.
            CTRL_CANCEL: u32 = 0x08, unordered;
            /// `TPM_CRB_CTRL_START_x`: publishes the command buffer (the
            /// driver's `wmb()` comes first).
            CTRL_START: u32 = 0x0C;
            /// `TPM_CRB_INT_ENABLE_x`.
            CTRL_INT_ENABLE: u32 = 0x10, unordered;
            /// `TPM_CRB_INT_STS_x`.
            CTRL_INT_STS: u32 = 0x14, unordered;
            /// `TPM_CRB_CTRL_CMD_SIZE_x`.
            CTRL_CMD_SIZE: u32 = 0x18, unordered;
            /// `TPM_CRB_CTRL_CMD_LADDR_x`.
            CTRL_CMD_PA_LOW: u32 = 0x1C, unordered;
            /// `TPM_CRB_CTRL_CMD_HADDR_x`.
            CTRL_CMD_PA_HIGH: u32 = 0x20, unordered;
            /// `TPM_CRB_CTRL_RSP_SIZE_x`.
            CTRL_RSP_SIZE: u32 = 0x24, unordered;
            /// `TPM_CRB_CTRL_RSP_ADDR_x`, 64 bits (Linux reads it with an
            /// 8-byte `memcpy_fromio`).
            CTRL_RSP_PA: u64 = 0x28, unordered;
        }
    }

    /// `CRB_LOC_CTRL_REQUEST_ACCESS`.
    pub const LOC_CTRL_REQUEST_ACCESS: u32 = 1 << 0;
    /// `CRB_LOC_CTRL_RELINQUISH`.
    pub const LOC_CTRL_RELINQUISH: u32 = 1 << 1;
    /// `CRB_CTRL_REQ_CMD_READY`.
    pub const CTRL_REQ_CMD_READY: u32 = 1 << 0;
    /// `CRB_CTRL_REQ_GO_IDLE`.
    pub const CTRL_REQ_GO_IDLE: u32 = 1 << 1;
    /// `CRB_CTRL_STS_ERROR`: "the TPM is in unrecoverable condition".
    pub const CTRL_STS_ERROR: u32 = 1 << 0;
    /// `CRB_CTRL_STS_TPM_IDLE`.
    pub const CTRL_STS_TPM_IDLE: u32 = 1 << 1;
    /// `CRB_START_INVOKE`.
    pub const START_INVOKE: u32 = 1 << 0;
    /// `CRB_CANCEL_INVOKE`.
    pub const CANCEL_INVOKE: u32 = 1 << 0;
    /// `CRB_DRV_STS_COMPLETE`: the status bit `crb_status` synthesises when
    /// `CTRL_START.INVOKE` has cleared.
    pub const DRV_STS_COMPLETE: u8 = 1 << 0;

    bitfield! {
        /// `TPM_LOC_STATE_x` (Linux `enum crb_loc_state`).
        pub struct LocState(u32) {
            /// `tpmEstablished`.
            TPM_ESTABLISHED: [0],
            /// `CRB_LOC_STATE_LOC_ASSIGNED`.
            LOC_ASSIGNED: [1],
            /// `activeLocality`.
            ACTIVE_LOCALITY: [2..5],
            /// `CRB_LOC_STATE_TPM_REG_VALID_STS`.
            TPM_REG_VALID_STS: [7],
        }
    }

    impl LocState {
        /// `__crb_request_locality`'s wanted value: assigned and valid.
        pub const ASSIGNED_VALID: u32 = 0x82;
        /// Its mask.
        pub const ASSIGNED_MASK: u32 = 0x82;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_offsets() {
        assert_eq!(tpm_access(0).offset, 0x0000);
        assert_eq!(tpm_access(3).offset, 0x3000);
        assert_eq!(tpm_int_enable(1).offset, 0x1008);
        assert_eq!(tpm_int_vector(0).offset, 0x000C);
        assert_eq!(tpm_int_status(0).offset, 0x0010);
        assert_eq!(tpm_intf_caps(0).offset, 0x0014);
        assert_eq!(tpm_sts(2).offset, 0x2018);
        assert_eq!(tpm_sts8(2).offset, 0x2018);
        assert_eq!(tpm_sts3(0).offset, 0x001b);
        assert_eq!(tpm_data_fifo(4).offset, 0x4024);
        assert_eq!(tpm_intf_id(0).offset, 0x0030);
        assert_eq!(tpm_did_vid(0).offset, 0x0F00);
        assert_eq!(tpm_rid(0).offset, 0x0F04);
        assert_eq!(crb::TAIL, 0x40);
        assert_eq!(crb::CTRL_RSP_PA.offset + 8, crb::TAIL_LEN);
    }

    #[test]
    fn bits_match_linux() {
        assert_eq!(Access::VALID.mask(), 0x80);
        assert_eq!(Access::ACTIVE_LOCALITY.mask(), 0x20);
        assert_eq!(Access::REQUEST_USE.mask(), 0x02);
        assert_eq!(Access::REQUEST_PENDING.mask(), 0x04);
        assert!(Access(0xa0).is_active());
        assert!(!Access(0xa2).is_active() && !Access(0x20).is_active());
        assert_eq!(Sts8::VALID.mask(), 0x80);
        assert_eq!(Sts8::COMMAND_READY.mask(), 0x40);
        assert_eq!(Sts8::GO.mask(), 0x20);
        assert_eq!(Sts8::DATA_AVAIL.mask(), 0x10);
        assert_eq!(Sts8::DATA_EXPECT.mask(), 0x08);
        assert_eq!(Sts8::RESPONSE_RETRY.mask(), 0x02);
        assert_eq!(Sts8(0xc0).filtered(), 0xc0);
        assert_eq!(Sts8(0xff).filtered(), 0);
        assert_eq!(Sts(0x0012_3480).burst_count(), 0x1234);
        assert_eq!(Sts(0x0012_3480).status(), Sts8(0x80));
        assert_eq!(IntEnable::GLOBAL_INT_ENABLE.mask(), 0x8000_0000);
        assert_eq!(IntEnable::CMD_READY_INT.mask(), 0x080);
        assert_eq!(IntfCaps::BURST_COUNT_STATIC.mask(), 0x100);
        assert_eq!(
            IntfCaps(0x3000_0000).interface_version(),
            InterfaceVersion::PtpFifo
        );
        assert_eq!(
            IntfCaps(0x2000_0000).interface_version(),
            InterfaceVersion::Tis13
        );
        assert_eq!(IntfCaps(0).interface_version(), InterfaceVersion::Tis12);
        assert_eq!(
            IntfCaps(0x1000_0000).interface_version(),
            InterfaceVersion::Reserved(1)
        );
        // tpm_tis_core_init: every supported interrupt goes in the mask.
        assert_eq!(IntfCaps(0x87).int_mask(), IntEnable(0x87));
        assert_eq!(IntfCaps(0x178).int_mask(), IntEnable(0));
        assert_eq!(IntfId::CAP_TIS.mask(), 1 << 13);
        assert_eq!(IntfId::CAP_CRB.mask(), 1 << 14);
        assert_eq!(crb::LocState::ASSIGNED_VALID, 0x82);
    }
}
