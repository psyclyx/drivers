//! Completion status decoding (NVMe base spec §4.6.1, Figure 125; Linux
//! `NVME_SC_*`, `NVME_SCT_*`, `NVME_STATUS_*`).
//!
//! The 16-bit status field of a CQE carries the phase tag in bit 0. Linux
//! stores `status >> 1` in `nvme_request.status` and defines every
//! `NVME_SC_*` constant in that shifted space, with the type in bits 10:8.
//! [`Status`] is that same 15-bit value so the constants here are
//! numerically identical to Linux's.

/// A 15-bit completion status: `SC` in bits 7:0, `SCT` in bits 10:8,
/// `CRD` in bits 12:11, `M` (more) in bit 13, `DNR` in bit 14.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Status(pub u16);

/// Status Code Type (`SCT`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum StatusCodeType {
    /// Generic command status (`NVME_SCT_GENERIC`).
    Generic = 0,
    /// Command specific status (`NVME_SCT_COMMAND_SPECIFIC`).
    CommandSpecific = 1,
    /// Media and data integrity errors (`NVME_SCT_MEDIA_ERROR`).
    MediaError = 2,
    /// Path related status (`NVME_SCT_PATH`), fabrics.
    Path = 3,
    /// Reserved types 4..=6.
    Reserved = 4,
    /// Vendor specific.
    VendorSpecific = 7,
}

/// Mask of the status code within a [`Status`] (`NVME_SC_MASK`).
pub const SC_MASK: u16 = 0x00ff;
/// Mask of the status code type (`NVME_SCT_MASK`).
pub const SCT_MASK: u16 = 0x0700;
/// Mask of type and code together (`NVME_SCT_SC_MASK`).
pub const SCT_SC_MASK: u16 = SCT_MASK | SC_MASK;
/// Command Retry Delay index (`NVME_STATUS_CRD`).
pub const CRD_MASK: u16 = 0x1800;
/// More status available in the error log (`NVME_STATUS_MORE`).
pub const MORE: u16 = 0x2000;
/// Do Not Retry (`NVME_STATUS_DNR`).
pub const DNR: u16 = 0x4000;

macro_rules! status_codes {
    ($( $(#[$m:meta])* $name:ident = $val:expr, $str:literal; )*) => {
        impl Status {
            $( $(#[$m])* pub const $name: Status = Status($val); )*

            /// The specification's name for this status, ignoring CRD/M/DNR.
            #[must_use]
            pub fn name(self) -> &'static str {
                match self.0 & SCT_SC_MASK {
                    $( $val => $str, )*
                    _ => "unknown status",
                }
            }
        }
    };
}

status_codes! {
    // Generic command status (SCT 0).
    /// Successful completion.
    SUCCESS = 0x0, "success";
    /// Invalid command opcode.
    INVALID_OPCODE = 0x1, "invalid command opcode";
    /// Invalid field in command.
    INVALID_FIELD = 0x2, "invalid field in command";
    /// Command id conflict.
    CMDID_CONFLICT = 0x3, "command id conflict";
    /// Data transfer error.
    DATA_XFER_ERROR = 0x4, "data transfer error";
    /// Commands aborted due to power loss notification.
    POWER_LOSS = 0x5, "aborted due to power loss notification";
    /// Internal error.
    INTERNAL = 0x6, "internal error";
    /// Command abort requested.
    ABORT_REQ = 0x7, "command abort requested";
    /// Command aborted due to SQ deletion.
    ABORT_QUEUE = 0x8, "command aborted due to sq deletion";
    /// Command aborted due to failed fused command.
    FUSED_FAIL = 0x9, "aborted due to failed fused command";
    /// Command aborted due to missing fused command.
    FUSED_MISSING = 0xa, "aborted due to missing fused command";
    /// Invalid namespace or format.
    INVALID_NS = 0xb, "invalid namespace or format";
    /// Command sequence error.
    CMD_SEQ_ERROR = 0xc, "command sequence error";
    /// Invalid SGL segment descriptor.
    SGL_INVALID_LAST = 0xd, "invalid sgl segment descriptor";
    /// Invalid number of SGL descriptors.
    SGL_INVALID_COUNT = 0xe, "invalid number of sgl descriptors";
    /// Data SGL length invalid.
    SGL_INVALID_DATA = 0xf, "data sgl length invalid";
    /// Metadata SGL length invalid.
    SGL_INVALID_METADATA = 0x10, "metadata sgl length invalid";
    /// SGL descriptor type invalid.
    SGL_INVALID_TYPE = 0x11, "sgl descriptor type invalid";
    /// Invalid use of controller memory buffer.
    CMB_INVALID_USE = 0x12, "invalid use of controller memory buffer";
    /// PRP offset invalid.
    PRP_INVALID_OFFSET = 0x13, "prp offset invalid";
    /// Atomic write unit exceeded.
    ATOMIC_WU_EXCEEDED = 0x14, "atomic write unit exceeded";
    /// Operation denied.
    OP_DENIED = 0x15, "operation denied";
    /// SGL offset invalid.
    SGL_INVALID_OFFSET = 0x16, "sgl offset invalid";
    /// Host identifier inconsistent format.
    HOST_ID_INCONSIST = 0x18, "host identifier inconsistent format";
    /// Keep alive timeout expired.
    KA_TIMEOUT_EXPIRED = 0x19, "keep alive timeout expired";
    /// Keep alive timeout invalid.
    KA_TIMEOUT_INVALID = 0x1a, "keep alive timeout invalid";
    /// Command aborted due to preempt and abort.
    ABORTED_PREEMPT_ABORT = 0x1b, "aborted due to preempt and abort";
    /// Sanitize failed.
    SANITIZE_FAILED = 0x1c, "sanitize failed";
    /// Sanitize in progress.
    SANITIZE_IN_PROGRESS = 0x1d, "sanitize in progress";
    /// SGL data block granularity invalid.
    SGL_INVALID_GRANULARITY = 0x1e, "sgl data block granularity invalid";
    /// Command not supported for queue in CMB.
    CMD_NOT_SUP_CMB_QUEUE = 0x1f, "command not supported for queue in cmb";
    /// Namespace is write protected.
    NS_WRITE_PROTECTED = 0x20, "namespace is write protected";
    /// Command interrupted.
    CMD_INTERRUPTED = 0x21, "command interrupted";
    /// Transient transport error.
    TRANSIENT_TR_ERR = 0x22, "transient transport error";
    /// Admin command media not ready.
    ADMIN_COMMAND_MEDIA_NOT_READY = 0x24, "admin command media not ready";
    /// Invalid I/O command set.
    INVALID_IO_CMD_SET = 0x2c, "invalid io command set";
    /// LBA out of range.
    LBA_RANGE = 0x80, "lba out of range";
    /// Capacity exceeded.
    CAP_EXCEEDED = 0x81, "capacity exceeded";
    /// Namespace not ready.
    NS_NOT_READY = 0x82, "namespace not ready";
    /// Reservation conflict.
    RESERVATION_CONFLICT = 0x83, "reservation conflict";
    /// Format in progress.
    FORMAT_IN_PROGRESS = 0x84, "format in progress";

    // Command specific status (SCT 1).
    /// Completion queue invalid.
    CQ_INVALID = 0x100, "completion queue invalid";
    /// Invalid queue identifier.
    QID_INVALID = 0x101, "invalid queue identifier";
    /// Invalid queue size.
    QUEUE_SIZE = 0x102, "invalid queue size";
    /// Abort command limit exceeded.
    ABORT_LIMIT = 0x103, "abort command limit exceeded";
    /// Reserved (was "abort command missing").
    ABORT_MISSING = 0x104, "abort command missing";
    /// Asynchronous event request limit exceeded.
    ASYNC_LIMIT = 0x105, "asynchronous event request limit exceeded";
    /// Invalid firmware slot.
    FIRMWARE_SLOT = 0x106, "invalid firmware slot";
    /// Invalid firmware image.
    FIRMWARE_IMAGE = 0x107, "invalid firmware image";
    /// Invalid interrupt vector.
    INVALID_VECTOR = 0x108, "invalid interrupt vector";
    /// Invalid log page.
    INVALID_LOG_PAGE = 0x109, "invalid log page";
    /// Invalid format.
    INVALID_FORMAT = 0x10a, "invalid format";
    /// Firmware activation requires conventional reset.
    FW_NEEDS_CONV_RESET = 0x10b, "firmware activation requires conventional reset";
    /// Invalid queue deletion.
    INVALID_QUEUE = 0x10c, "invalid queue deletion";
    /// Feature identifier not saveable.
    FEATURE_NOT_SAVEABLE = 0x10d, "feature identifier not saveable";
    /// Feature not changeable.
    FEATURE_NOT_CHANGEABLE = 0x10e, "feature not changeable";
    /// Feature not namespace specific.
    FEATURE_NOT_PER_NS = 0x10f, "feature not namespace specific";
    /// Firmware activation requires NVM subsystem reset.
    FW_NEEDS_SUBSYS_RESET = 0x110, "firmware activation requires nvm subsystem reset";
    /// Firmware activation requires controller level reset.
    FW_NEEDS_RESET = 0x111, "firmware activation requires controller level reset";
    /// Firmware activation requires maximum time violation.
    FW_NEEDS_MAX_TIME = 0x112, "firmware activation requires maximum time violation";
    /// Firmware activation prohibited.
    FW_ACTIVATE_PROHIBITED = 0x113, "firmware activation prohibited";
    /// Overlapping range.
    OVERLAPPING_RANGE = 0x114, "overlapping range";
    /// Namespace insufficient capacity.
    NS_INSUFFICIENT_CAP = 0x115, "namespace insufficient capacity";
    /// Namespace identifier unavailable.
    NS_ID_UNAVAILABLE = 0x116, "namespace identifier unavailable";
    /// Namespace already attached.
    NS_ALREADY_ATTACHED = 0x118, "namespace already attached";
    /// Namespace is private.
    NS_IS_PRIVATE = 0x119, "namespace is private";
    /// Namespace not attached.
    NS_NOT_ATTACHED = 0x11a, "namespace not attached";
    /// Thin provisioning not supported.
    THIN_PROV_NOT_SUPP = 0x11b, "thin provisioning not supported";
    /// Controller list invalid.
    CTRL_LIST_INVALID = 0x11c, "controller list invalid";
    /// Device self-test in progress.
    SELF_TEST_IN_PROGRESS = 0x11d, "device self-test in progress";
    /// Boot partition write prohibited.
    BP_WRITE_PROHIBITED = 0x11e, "boot partition write prohibited";
    /// Invalid controller identifier.
    CTRL_ID_INVALID = 0x11f, "invalid controller identifier";
    /// Invalid secondary controller state.
    SEC_CTRL_STATE_INVALID = 0x120, "invalid secondary controller state";
    /// Invalid number of controller resources.
    CTRL_RES_NUM_INVALID = 0x121, "invalid number of controller resources";
    /// Invalid resource identifier.
    RES_ID_INVALID = 0x122, "invalid resource identifier";
    /// Sanitize prohibited while PMR enabled.
    PMR_SAN_PROHIBITED = 0x123, "sanitize prohibited while persistent memory region enabled";
    /// ANA group identifier invalid.
    ANA_GROUP_ID_INVALID = 0x124, "ana group identifier invalid";
    /// ANA attach failed.
    ANA_ATTACH_FAILED = 0x125, "ana attach failed";
    /// Conflicting attributes (NVM command set).
    BAD_ATTRIBUTES = 0x180, "conflicting attributes";
    /// Invalid protection information.
    INVALID_PI = 0x181, "invalid protection information";
    /// Attempted write to read only range.
    READ_ONLY = 0x182, "attempted write to read only range";
    /// Command size limit exceeded.
    CMD_SIZE_LIM_EXCEEDED = 0x183, "command size limit exceeded";
    /// Zone boundary error.
    ZONE_BOUNDARY_ERROR = 0x1b8, "zone boundary error";
    /// Zone is full.
    ZONE_FULL = 0x1b9, "zone is full";
    /// Zone is read only.
    ZONE_READ_ONLY = 0x1ba, "zone is read only";
    /// Zone is offline.
    ZONE_OFFLINE = 0x1bb, "zone is offline";
    /// Zone invalid write.
    ZONE_INVALID_WRITE = 0x1bc, "zone invalid write";
    /// Too many active zones.
    ZONE_TOO_MANY_ACTIVE = 0x1bd, "too many active zones";
    /// Too many open zones.
    ZONE_TOO_MANY_OPEN = 0x1be, "too many open zones";
    /// Invalid zone state transition.
    ZONE_INVALID_TRANSITION = 0x1bf, "invalid zone state transition";

    // Media and data integrity errors (SCT 2).
    /// Write fault.
    WRITE_FAULT = 0x280, "write fault";
    /// Unrecovered read error.
    READ_ERROR = 0x281, "unrecovered read error";
    /// End-to-end guard check error.
    GUARD_CHECK = 0x282, "end-to-end guard check error";
    /// End-to-end application tag check error.
    APPTAG_CHECK = 0x283, "end-to-end application tag check error";
    /// End-to-end reference tag check error.
    REFTAG_CHECK = 0x284, "end-to-end reference tag check error";
    /// Compare failure.
    COMPARE_FAILED = 0x285, "compare failure";
    /// Access denied.
    ACCESS_DENIED = 0x286, "access denied";
    /// Deallocated or unwritten logical block.
    UNWRITTEN_BLOCK = 0x287, "deallocated or unwritten logical block";

    // Path related status (SCT 3).
    /// Internal path error.
    INTERNAL_PATH_ERROR = 0x300, "internal path error";
    /// Asymmetric access persistent loss.
    ANA_PERSISTENT_LOSS = 0x301, "asymmetric access persistent loss";
    /// Asymmetric access inaccessible.
    ANA_INACCESSIBLE = 0x302, "asymmetric access inaccessible";
    /// Asymmetric access transition.
    ANA_TRANSITION = 0x303, "asymmetric access transition";
    /// Controller pathing error.
    CTRL_PATH_ERROR = 0x360, "controller pathing error";
    /// Host pathing error.
    HOST_PATH_ERROR = 0x370, "host pathing error";
    /// Command aborted by host.
    HOST_ABORTED_CMD = 0x371, "command aborted by host";
}

impl Status {
    /// Decode from the 16-bit status field of a CQE (bit 0 is the phase
    /// tag and is dropped). Linux: `le16_to_cpu(cqe->status) >> 1`.
    #[inline(always)]
    #[must_use]
    pub const fn from_cqe_word(word: u16) -> Self {
        Self(word >> 1)
    }
    /// Encode as the 16-bit CQE status field with the given phase tag.
    #[inline(always)]
    #[must_use]
    pub const fn to_cqe_word(self, phase: bool) -> u16 {
        (self.0 << 1) | (phase as u16)
    }
    /// Is this a successful completion (SCT 0, SC 0)? CRD/M/DNR are
    /// ignored, as `nvme_req(req)->status == 0` would not be, but a success
    /// never carries them.
    #[inline(always)]
    #[must_use]
    pub const fn is_success(self) -> bool {
        self.0 & SCT_SC_MASK == 0
    }
    /// Status code (`SC`), bits 7:0.
    #[inline]
    #[must_use]
    pub const fn sc(self) -> u8 {
        (self.0 & SC_MASK) as u8
    }
    /// Status code type as a raw number, bits 10:8 (`NVME_SCT(status)`).
    #[inline]
    #[must_use]
    pub const fn sct_raw(self) -> u8 {
        ((self.0 & SCT_MASK) >> 8) as u8
    }
    /// Status code type.
    #[inline]
    #[must_use]
    pub const fn sct(self) -> StatusCodeType {
        match self.sct_raw() {
            0 => StatusCodeType::Generic,
            1 => StatusCodeType::CommandSpecific,
            2 => StatusCodeType::MediaError,
            3 => StatusCodeType::Path,
            7 => StatusCodeType::VendorSpecific,
            _ => StatusCodeType::Reserved,
        }
    }
    /// Command Retry Delay index, 0 for none, 1..=3 selects Identify
    /// `CRDT1..3` (Linux `nvme_retry_req()`).
    #[inline]
    #[must_use]
    pub const fn crd(self) -> u8 {
        ((self.0 & CRD_MASK) >> 11) as u8
    }
    /// More: an error log entry has additional information.
    #[inline]
    #[must_use]
    pub const fn more(self) -> bool {
        self.0 & MORE != 0
    }
    /// Do Not Retry.
    #[inline]
    #[must_use]
    pub const fn dnr(self) -> bool {
        self.0 & DNR != 0
    }
    /// With the DNR bit set.
    #[inline]
    #[must_use]
    pub const fn with_dnr(self) -> Self {
        Self(self.0 | DNR)
    }
    /// With the given CRD index (0..=3).
    #[inline]
    #[must_use]
    pub const fn with_crd(self, crd: u8) -> Self {
        Self((self.0 & !CRD_MASK) | (((crd & 3) as u16) << 11))
    }
    /// Build from type and code (for models and tests).
    #[inline]
    #[must_use]
    pub const fn new(sct: StatusCodeType, sc: u8) -> Self {
        Self(((sct as u16) << 8) | sc as u16)
    }
    /// Should the host retry? Linux `nvme_decide_disposition()`: a failure
    /// is retried unless DNR is set (the retry budget and path logic are the
    /// caller's).
    #[inline]
    #[must_use]
    pub const fn is_retryable(self) -> bool {
        !self.is_success() && !self.dnr()
    }
}

/// Fabrics command status codes (NVMe over Fabrics §2.2; Linux
/// `NVME_SC_CONNECT_*`, `NVME_SC_DISCOVERY_RESTART`, `NVME_SC_AUTH_REQUIRED`).
///
/// They are command specific (SCT 1) and share their values with the NVM
/// command set's (`0x180` is also [`Status::BAD_ATTRIBUTES`]): which one a
/// completion means depends on the command, so [`Status::name`] gives the
/// NVM name and [`fabrics_name`](Status::fabrics_name) the fabrics one.
impl Status {
    /// Incompatible Connect format (`NVME_SC_CONNECT_FORMAT`).
    pub const CONNECT_FORMAT: Status = Status(0x180);
    /// Controller busy (`NVME_SC_CONNECT_CTRL_BUSY`).
    pub const CONNECT_CTRL_BUSY: Status = Status(0x181);
    /// Connect Invalid Parameters (`NVME_SC_CONNECT_INVALID_PARAM`); the
    /// completion's DW0 says which field.
    pub const CONNECT_INVALID_PARAM: Status = Status(0x182);
    /// Restart Discovery (`NVME_SC_CONNECT_RESTART_DISC`).
    pub const CONNECT_RESTART_DISC: Status = Status(0x183);
    /// Connect Invalid Host (`NVME_SC_CONNECT_INVALID_HOST`).
    pub const CONNECT_INVALID_HOST: Status = Status(0x184);
    /// Discovery Restart (`NVME_SC_DISCOVERY_RESTART`).
    pub const DISCOVERY_RESTART: Status = Status(0x190);
    /// Authentication Required (`NVME_SC_AUTH_REQUIRED`).
    pub const AUTH_REQUIRED: Status = Status(0x191);

    /// The name of a fabrics command status (Linux
    /// `nvmf_log_connect_error()`), ignoring CRD/M/DNR; `None` for any other
    /// code.
    #[must_use]
    pub const fn fabrics_name(self) -> Option<&'static str> {
        Some(match self.0 & SCT_SC_MASK {
            0x180 => "incompatible connect format",
            0x181 => "controller busy or not available",
            0x182 => "connect invalid parameters",
            0x183 => "restart discovery",
            0x184 => "connect invalid host",
            0x190 => "discovery restart",
            0x191 => "authentication required",
            _ => return None,
        })
    }
}

impl core::fmt::Debug for Status {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Status({:#x}: {}", self.0, self.name())?;
        if self.dnr() {
            f.write_str(" DNR")?;
        }
        if self.more() {
            f.write_str(" MORE")?;
        }
        if self.crd() != 0 {
            write!(f, " CRD{}", self.crd())?;
        }
        f.write_str(")")
    }
}

/// The status's name (`"Invalid Field in Command"`), as Linux
/// `nvme_get_error_status_str()` prints it.
impl core::fmt::Display for Status {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(self.name())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        assert_eq!(Status::QID_INVALID.0, 0x101);
        assert_eq!(Status::QID_INVALID.sct(), StatusCodeType::CommandSpecific);
        assert_eq!(Status::QID_INVALID.sc(), 1);
        assert_eq!(Status::WRITE_FAULT.sct(), StatusCodeType::MediaError);
        assert_eq!(
            Status::new(StatusCodeType::MediaError, 0x80),
            Status::WRITE_FAULT
        );
        assert!(Status::SUCCESS.is_success());
        assert!(!Status::INVALID_OPCODE.is_success());
        assert!(Status::INVALID_OPCODE.is_retryable());
        assert!(!Status::INVALID_OPCODE.with_dnr().is_retryable());
        assert_eq!(Status::LBA_RANGE.name(), "lba out of range");
        assert_eq!(Status(0x7ff).name(), "unknown status");
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn cqe_word_roundtrip(s in 0u16..0x8000, phase: bool) {
            let st = Status(s);
            let w = st.to_cqe_word(phase);
            prop_assert_eq!(w & 1 == 1, phase);
            prop_assert_eq!(Status::from_cqe_word(w), st);
            prop_assert_eq!(st.sct_raw(), ((s >> 8) & 7) as u8);
            prop_assert_eq!(st.sc(), (s & 0xff) as u8);
            prop_assert_eq!(st.with_crd(st.crd()), st);
        }
    }
}
