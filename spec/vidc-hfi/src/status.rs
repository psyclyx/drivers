//! Firmware return codes.

/// HFI error status. Keep unknown firmware codes intact.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct Status(pub u32);
impl Status {
    /// `HFI_ERR_NONE`.
    pub const NONE: Self = Self(0x0);
    /// `HFI_ERR_SYS_FATAL`.
    pub const SYS_FATAL: Self = Self(0x1);
    /// `HFI_ERR_SYS_INVALID_PARAMETER`.
    pub const SYS_INVALID_PARAMETER: Self = Self(0x2);
    /// `HFI_ERR_SYS_VERSION_MISMATCH`.
    pub const SYS_VERSION_MISMATCH: Self = Self(0x3);
    /// `HFI_ERR_SYS_INSUFFICIENT_RESOURCES`.
    pub const SYS_INSUFFICIENT_RESOURCES: Self = Self(0x4);
    /// `HFI_ERR_SYS_MAX_SESSIONS_REACHED`.
    pub const SYS_MAX_SESSIONS_REACHED: Self = Self(0x5);
    /// `HFI_ERR_SYS_UNSUPPORTED_CODEC`.
    pub const SYS_UNSUPPORTED_CODEC: Self = Self(0x6);
    /// `HFI_ERR_SYS_SESSION_IN_USE`.
    pub const SYS_SESSION_IN_USE: Self = Self(0x7);
    /// `HFI_ERR_SYS_SESSION_ID_OUT_OF_RANGE`.
    pub const SYS_SESSION_ID_OUT_OF_RANGE: Self = Self(0x8);
    /// `HFI_ERR_SYS_UNSUPPORTED_DOMAIN`.
    pub const SYS_UNSUPPORTED_DOMAIN: Self = Self(0x9);
    /// `HFI_ERR_SYS_NOC_ERROR`.
    pub const SYS_NOC_ERROR: Self = Self(0x11);
    /// `HFI_ERR_SESSION_FATAL`.
    pub const SESSION_FATAL: Self = Self(0x1001);
    /// `HFI_ERR_SESSION_INVALID_PARAMETER`.
    pub const SESSION_INVALID_PARAMETER: Self = Self(0x1002);
    /// `HFI_ERR_SESSION_BAD_POINTER`.
    pub const SESSION_BAD_POINTER: Self = Self(0x1003);
    /// `HFI_ERR_SESSION_INVALID_SESSION_ID`.
    pub const SESSION_INVALID_SESSION_ID: Self = Self(0x1004);
    /// `HFI_ERR_SESSION_INVALID_STREAM_ID`.
    pub const SESSION_INVALID_STREAM_ID: Self = Self(0x1005);
    /// `HFI_ERR_SESSION_INCORRECT_STATE_OPERATION`.
    pub const SESSION_INCORRECT_STATE_OPERATION: Self = Self(0x1006);
    /// `HFI_ERR_SESSION_UNSUPPORTED_PROPERTY`.
    pub const SESSION_UNSUPPORTED_PROPERTY: Self = Self(0x1007);
    /// `HFI_ERR_SESSION_UNSUPPORTED_SETTING`.
    pub const SESSION_UNSUPPORTED_SETTING: Self = Self(0x1008);
    /// `HFI_ERR_SESSION_INSUFFICIENT_RESOURCES`.
    pub const SESSION_INSUFFICIENT_RESOURCES: Self = Self(0x1009);
    /// `HFI_ERR_SESSION_STREAM_CORRUPT_OUTPUT_STALLED`.
    pub const SESSION_STREAM_CORRUPT_OUTPUT_STALLED: Self = Self(0x100a);
    /// `HFI_ERR_SESSION_STREAM_CORRUPT`.
    pub const SESSION_STREAM_CORRUPT: Self = Self(0x100b);
    /// `HFI_ERR_SESSION_ENC_OVERFLOW`.
    pub const SESSION_ENC_OVERFLOW: Self = Self(0x100c);
    /// `HFI_ERR_SESSION_UNSUPPORTED_STREAM`.
    pub const SESSION_UNSUPPORTED_STREAM: Self = Self(0x100d);
    /// `HFI_ERR_SESSION_CMDSIZE`.
    pub const SESSION_CMDSIZE: Self = Self(0x100e);
    /// `HFI_ERR_SESSION_UNSUPPORT_CMD`.
    pub const SESSION_UNSUPPORT_CMD: Self = Self(0x100f);
    /// `HFI_ERR_SESSION_UNSUPPORT_BUFFERTYPE`.
    pub const SESSION_UNSUPPORT_BUFFERTYPE: Self = Self(0x1010);
    /// `HFI_ERR_SESSION_BUFFERCOUNT_TOOSMALL`.
    pub const SESSION_BUFFERCOUNT_TOOSMALL: Self = Self(0x1011);
    /// `HFI_ERR_SESSION_INVALID_SCALE_FACTOR`.
    pub const SESSION_INVALID_SCALE_FACTOR: Self = Self(0x1012);
    /// `HFI_ERR_SESSION_UPSCALE_NOT_SUPPORTED`.
    pub const SESSION_UPSCALE_NOT_SUPPORTED: Self = Self(0x1013);
    /// `HFI_ERR_SESSION_EMPTY_BUFFER_DONE_OUTPUT_PENDING`.
    pub const SESSION_EMPTY_BUFFER_DONE_OUTPUT_PENDING: Self = Self(0x100_1001);
    /// `HFI_ERR_SESSION_SAME_STATE_OPERATION`.
    pub const SESSION_SAME_STATE_OPERATION: Self = Self(0x100_1002);
    /// `HFI_ERR_SESSION_SYNC_FRAME_NOT_DETECTED`.
    pub const SESSION_SYNC_FRAME_NOT_DETECTED: Self = Self(0x100_1003);
    /// `HFI_ERR_SESSION_START_CODE_NOT_FOUND`.
    pub const SESSION_START_CODE_NOT_FOUND: Self = Self(0x100_1004);

    /// Successful completion.
    pub const fn ok(self) -> bool {
        self.0 == 0
    }
    /// This status is a system failure outside any session.
    pub const fn system(self) -> bool {
        self.0 > 0 && self.0 < 0x1000
    }
}
