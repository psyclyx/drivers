//! Everything that can go wrong, as data.
//!
//! Linux's TPM stack returns `-ETIME`, `-EIO`, `-ECANCELED`, `-EFAULT`,
//! `-E2BIG`, `-ENODEV` and positive TPM response codes; each has a variant
//! here that also says what the driver was doing.

use pure_hw::{Timeout, WaitError};

use crate::wire::buf::BufError;
use crate::wire::rc::Rc;
use crate::wire::resp::AllocationError;

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait on the interface elapsed (`-ETIME`, `-EBUSY` from
    /// `get_burstcount`, `-1` from `__tpm_tis_request_locality`).
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register read as all ones: the TPM is no longer answering on the
    /// bus (`TPM_DID_VID` of 0xffffffff).
    ControllerGone,
    /// The TPM answered with a non-zero response code
    /// (`tpm_transmit_cmd`: "A TPM error (%d) occurred").
    Rc(Rc),
    /// The command was cancelled while waiting for completion
    /// (`tpm_try_transmit`: "Operation Canceled", `-ECANCELED`).
    Canceled,
    /// The interface misbehaved during a transfer (`-EIO`).
    Io(Io),
    /// The response is not a TPM response the driver can use (`-EFAULT`,
    /// `-EIO` in `recv`).
    BadResponse(BadResponse),
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The device or request is outside what this driver implements.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `TPM_ACCESS.tpmRegValidSts` to set after power-on (`wait_startup`, timeout A).
    AccessValid,
    /// A locality to become active after `requestUse` (`__tpm_tis_request_locality`, timeout A).
    Locality {
        /// The locality.
        locality: u8,
    },
    /// `TPM_STS.commandReady` after writing it (`tpm_tis_send_data`, timeout B).
    CommandReady,
    /// `TPM_STS.stsValid` after a FIFO write (`tpm_tis_send_data`, timeout C).
    StsValid,
    /// `TPM_STS.dataAvail | stsValid` while receiving (`recv_data`, timeout C).
    DataAvail,
    /// A non-zero burst count (`get_burstcount`, timeout A on TPM 2.0, D on 1.2).
    BurstCount,
    /// The command to complete (`tpm_try_transmit`: "Operation Timed out",
    /// `tpm_calc_ordinal_duration`).
    Response {
        /// The command code.
        command: u32,
    },
    /// `TPM_CRB_CTRL_REQ.goIdle` to clear (`__crb_go_idle`: "goIdle timed out", `TPM2_TIMEOUT_C`).
    CrbGoIdle,
    /// `TPM_CRB_CTRL_REQ.cmdReady` to clear (`__crb_cmd_ready`: "cmdReady timed out").
    CrbCmdReady,
    /// `TPM_LOC_STATE.locAssigned` to set (`__crb_request_locality`: "requestAccess timed out").
    CrbLocality,
    /// `TPM_LOC_STATE.locAssigned` to clear (`__crb_relinquish_locality`: "Relinquish timed out").
    CrbRelinquish,
}

/// Interface-level transfer faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Io {
    /// `TPM_STS.dataExpect` was clear with command bytes still to send
    /// (`tpm_tis_send_data`: "TPM_STS_DATA_EXPECT should be set").
    DataExpectClear,
    /// `TPM_STS.dataExpect` was still set after the last command byte
    /// ("TPM_STS_DATA_EXPECT should be unset").
    DataExpectSet,
    /// `TPM_STS.dataAvail` was still set after the whole response
    /// (`tpm_tis_try_recv`: "Error left over data").
    LeftoverData,
    /// `TPM_RETRY` sends or receives all failed
    /// (`tpm_tis_send_main`: "Exhausted %d tpm_tis_send_data retries").
    RetriesExhausted,
    /// `TPM_CRB_CTRL_STS.tpmSts` (error) set (`crb_recv`).
    CrbError,
    /// `tpm_transmit`'s `TPM2_RC_RETRY`/`TESTING` back-off passed
    /// `TPM2_DURATION_LONG` ("in retry loop" / "self test is still running").
    RetryLoop(Rc),
}

/// Why a response was rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BadResponse {
    /// Fewer than `TPM_HEADER_SIZE` bytes (`tpm_tis_try_recv`: "Unable to
    /// read header").
    ShortHeader,
    /// The header's length is below the header size or above the caller's
    /// buffer (`expected > count || expected < TPM_HEADER_SIZE`, `-EIO`).
    BadLength {
        /// What the header claims.
        claimed: u32,
        /// What the buffer holds.
        have: usize,
    },
    /// Fewer bytes arrived than the header announced (`tpm_try_transmit`:
    /// `len != be32_to_cpu(header->length)`, `-EFAULT`).
    Truncated {
        /// Bytes received.
        got: usize,
        /// Bytes announced.
        want: u32,
    },
    /// A field is missing from the body (`-EFAULT` in `tpm2_*`).
    Field(BufError),
    /// The TPM answered with a TPM 1.2 tag (`tpm2_probe` found no 2.0 chip).
    NotTpm2 {
        /// The tag.
        tag: u16,
    },
    /// A digest size the bank cannot have (`tpm2_pcr_read`: `-EINVAL`).
    DigestSize(u16),
    /// `TPM2_CAP_PCRS` did not parse (`tpm2_get_pcr_allocation`).
    Allocation(AllocationError),
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A buffer is too short for its purpose (`-E2BIG`, `tpm_buf` overflow).
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A buffer's bus address is not aligned as the spec requires.
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// The command header's length is zero (`-ENODATA`) or above the
    /// buffer (`-E2BIG`: "invalid count value").
    CommandLength(u32),
    /// A locality above `TPM_MAX_LOCALITY`.
    Locality(u8),
    /// A PCR index at or above `TPM2_PLATFORM_PCR`.
    Pcr(u32),
    /// A bank the TPM has not allocated (`tpm2_pcr_read`: `-EINVAL`).
    Bank(crate::wire::alg::Alg),
    /// A random request of zero or more than `TPM_MAX_RNG_DATA` bytes.
    RandomLength(usize),
    /// A command sent without the locality held (`tpm_try_get_ops` not
    /// called; Linux logs "invalid TPM_STS.x").
    NotStarted,
}

/// What this driver does not implement or the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// The chip answers with TPM 1.2 framing.
    Tpm1,
    /// A CRB start method this driver cannot drive (ACPI, SMC, FF-A,
    /// Pluton need the caller's firmware interface).
    StartMethod(u32),
    /// The response does not fit the caller's buffer.
    ResponseTooLarge(u32),
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}
impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
    }
}
impl From<BadResponse> for Error {
    fn from(e: BadResponse) -> Self {
        Error::BadResponse(e)
    }
}
impl From<Io> for Error {
    fn from(e: Io) -> Self {
        Error::Io(e)
    }
}
impl From<BufError> for Error {
    /// An encoder overflow is the caller's buffer; a decoder truncation is
    /// the TPM's response.
    fn from(e: BufError) -> Self {
        match e {
            BufError::Overflow { need, have } => {
                Error::Invalid(Invalid::BufferTooSmall { need, have })
            }
            BufError::Truncated { .. } => Error::BadResponse(BadResponse::Field(e)),
        }
    }
}

impl Error {
    /// Map a `wait_bit`/`wait_field` failure: all ones is the device gone,
    /// a timeout names what was polled.
    #[inline]
    #[must_use]
    pub const fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Gone => Error::ControllerGone,
            WaitError::Timeout(t) => Error::Timeout {
                waiting_for: what,
                timeout: t,
            },
        }
    }
    /// A timeout error for `what`.
    #[inline]
    #[must_use]
    pub const fn timed_out(what: Wait, timeout: Timeout) -> Self {
        Error::Timeout {
            waiting_for: what,
            timeout,
        }
    }
    /// The response code, if this is a TPM error.
    #[inline]
    #[must_use]
    pub const fn rc(self) -> Option<Rc> {
        match self {
            Error::Rc(rc) => Some(rc),
            _ => None,
        }
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => f.write_str("TPM not responding (register reads all ones)"),
            Error::Rc(rc) => write!(f, "TPM error {rc}"),
            Error::Canceled => f.write_str("operation canceled"),
            Error::Io(io) => write!(f, "transfer error: {io}"),
            Error::BadResponse(b) => write!(f, "bad response: {b}"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::AccessValid => f.write_str("TPM_ACCESS.tpmRegValidSts"),
            Wait::Locality { locality } => write!(f, "locality {locality} to become active"),
            Wait::CommandReady => f.write_str("TPM_STS.commandReady"),
            Wait::StsValid => f.write_str("TPM_STS.stsValid"),
            Wait::DataAvail => f.write_str("TPM_STS.dataAvail"),
            Wait::BurstCount => f.write_str("a non-zero burst count"),
            Wait::Response { command } => write!(f, "command {command:#x} to complete"),
            Wait::CrbGoIdle => f.write_str("TPM_CRB_CTRL_REQ.goIdle to clear"),
            Wait::CrbCmdReady => f.write_str("TPM_CRB_CTRL_REQ.cmdReady to clear"),
            Wait::CrbLocality => f.write_str("TPM_LOC_STATE.locAssigned to set"),
            Wait::CrbRelinquish => f.write_str("TPM_LOC_STATE.locAssigned to clear"),
        }
    }
}

impl core::fmt::Display for Io {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Io::DataExpectClear => f.write_str("TPM_STS_DATA_EXPECT should be set"),
            Io::DataExpectSet => f.write_str("TPM_STS_DATA_EXPECT should be unset"),
            Io::LeftoverData => f.write_str("left over data after the response"),
            Io::RetriesExhausted => f.write_str("transfer retries exhausted"),
            Io::CrbError => f.write_str("TPM_CRB_CTRL_STS error bit set"),
            Io::RetryLoop(rc) => write!(f, "still {rc} after the retry back-off"),
        }
    }
}

impl core::fmt::Display for BadResponse {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            BadResponse::ShortHeader => f.write_str("unable to read header"),
            BadResponse::BadLength { claimed, have } => {
                write!(f, "response length {claimed} not in 10..={have}")
            }
            BadResponse::Truncated { got, want } => {
                write!(f, "received {got} of {want} bytes")
            }
            BadResponse::Field(e) => write!(f, "{e:?}"),
            BadResponse::NotTpm2 { tag } => write!(f, "response tag {tag:#x} is not TPM 2.0"),
            BadResponse::DigestSize(n) => write!(f, "digest size {n} impossible"),
            BadResponse::Allocation(e) => write!(f, "PCR allocation: {e:?}"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::BufferTooSmall { need, have } => {
                write!(f, "buffer too small: need {need} bytes, have {have}")
            }
            Invalid::BufferMisaligned { align } => write!(f, "buffer not {align}-byte aligned"),
            Invalid::CommandLength(n) => write!(f, "command length {n} invalid"),
            Invalid::Locality(l) => write!(f, "locality {l} out of range"),
            Invalid::Pcr(p) => write!(f, "PCR {p} out of range"),
            Invalid::Bank(a) => write!(f, "bank {:#06x} not allocated", a.0),
            Invalid::RandomLength(n) => write!(f, "random request of {n} bytes"),
            Invalid::NotStarted => f.write_str("locality not held (call start first)"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::Tpm1 => f.write_str("TPM 1.2 chip"),
            Unsupported::StartMethod(m) => write!(f, "CRB start method {m}"),
            Unsupported::ResponseTooLarge(n) => write!(f, "response of {n} bytes"),
        }
    }
}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
