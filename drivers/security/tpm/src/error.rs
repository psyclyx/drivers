//! Everything that can go wrong, as data.
//!
//! Linux's TPM stack returns `-ETIME`, `-EIO`, `-ECANCELED`, `-EFAULT`,
//! `-E2BIG`, `-ENODEV` and positive TPM response codes. Here they are the
//! five kinds of [`hw::Error`]: a bounded wait elapsed (`Timeout`, with the
//! [`Wait`] that was polled), the device left the bus (`Gone`: a register
//! of all ones), a rejected argument (`Invalid`), something outside this
//! driver (`Unsupported`), or a fault the TPM reported (`Device`: a
//! response code, a cancellation, a transfer error or a malformed
//! response, see [`Fault`]).

use crate::wire::alg::Alg;
use crate::wire::buf::BufError;
use crate::wire::rc::Rc;
use crate::wire::resp::AllocationError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `TPM_ACCESS.tpmRegValidSts` to set after power-on (`wait_startup`, timeout A).
        AccessValid => "TPM_ACCESS.tpmRegValidSts",
        /// A locality to become active after `requestUse`
        /// (`__tpm_tis_request_locality`, timeout A).
        Locality { locality: u8 } => "locality {locality} to become active",
        /// `TPM_STS.commandReady` after writing it (`tpm_tis_send_data`, timeout B).
        CommandReady => "TPM_STS.commandReady",
        /// `TPM_STS.stsValid` after a FIFO write (`tpm_tis_send_data`, timeout C).
        StsValid => "TPM_STS.stsValid",
        /// `TPM_STS.dataAvail | stsValid` while receiving (`recv_data`, timeout C).
        DataAvail => "TPM_STS.dataAvail",
        /// A non-zero burst count (`get_burstcount`, timeout A on TPM 2.0, D on 1.2).
        BurstCount => "a non-zero burst count",
        /// The command to complete (`tpm_try_transmit`: "Operation Timed
        /// out", `tpm_calc_ordinal_duration`).
        Response { command: u32 } => "command {command:#x} to complete",
        /// `TPM_CRB_CTRL_REQ.goIdle` to clear (`__crb_go_idle`, `TPM2_TIMEOUT_C`).
        CrbGoIdle => "TPM_CRB_CTRL_REQ.goIdle to clear",
        /// `TPM_CRB_CTRL_REQ.cmdReady` to clear (`__crb_cmd_ready`).
        CrbCmdReady => "TPM_CRB_CTRL_REQ.cmdReady to clear",
        /// `TPM_LOC_STATE.locAssigned` to set (`__crb_request_locality`).
        CrbLocality => "TPM_LOC_STATE.locAssigned to set",
        /// `TPM_LOC_STATE.locAssigned` to clear (`__crb_relinquish_locality`).
        CrbRelinquish => "TPM_LOC_STATE.locAssigned to clear",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose (`-E2BIG`, `tpm_buf` overflow).
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A CRB address (the control area or a buffer) outside the region
        /// the caller mapped (`crb_map_io`'s resource checks).
        OutsideRegion { pa: u64 } => "CRB address {pa:#x} outside the mapped region",
        /// The command header's length is zero (`-ENODATA`) or above the
        /// buffer (`-E2BIG`: "invalid count value").
        CommandLength(u32) => "command length {} invalid",
        /// A locality above `TPM_MAX_LOCALITY`.
        Locality(u8) => "locality {} out of range",
        /// A PCR index at or above `TPM2_PLATFORM_PCR`.
        Pcr(u32) => "PCR {} out of range",
        /// A bank the TPM has not allocated (`tpm2_pcr_read`: `-EINVAL`).
        Bank(Alg) => "bank {:?} not allocated",
        /// A random request of zero or more than `TPM_MAX_RNG_DATA` bytes.
        RandomLength(usize) => "random request of {} bytes",
        /// A secret to seal of zero or more than `MAX_SYM_DATA` bytes.
        SecretLength(usize) => "secret of {} bytes",
        /// A command sent without the locality held (`tpm_try_get_ops` not
        /// called; Linux logs "invalid TPM_STS.x").
        NotStarted => "locality not held (call start first)",
    }
    /// What this driver does not implement or the device does not offer.
    pub enum Unsupported {
        /// The chip answers with TPM 1.2 framing.
        Tpm1 => "TPM 1.2 chip",
        /// A CRB start method this driver cannot drive (ACPI, SMC, FF-A,
        /// Pluton need the caller's firmware interface).
        StartMethod(u32) => "CRB start method {}",
        /// The response does not fit the caller's buffer.
        ResponseTooLarge(u32) => "response of {} bytes",
    }
    /// What the TPM reported.
    pub enum Fault {
        /// A non-zero response code (`tpm_transmit_cmd`: "A TPM error (%d)
        /// occurred").
        Rc(Rc) => "TPM error {}",
        /// The command was cancelled while waiting for completion
        /// (`tpm_try_transmit`: "Operation Canceled", `-ECANCELED`).
        Canceled => "operation canceled",
        /// The interface misbehaved during a transfer (`-EIO`).
        Io(Io) => "transfer error: {}",
        /// The response is not a TPM response the driver can use
        /// (`-EFAULT`, `-EIO` in `recv`).
        BadResponse(BadResponse) => "bad response: {}",
    }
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

impl From<Io> for Error {
    #[inline]
    fn from(e: Io) -> Self {
        Fault::Io(e).into()
    }
}
impl From<BadResponse> for Error {
    #[inline]
    fn from(e: BadResponse) -> Self {
        Fault::BadResponse(e).into()
    }
}
impl From<Rc> for Error {
    /// A non-zero response code.
    #[inline]
    fn from(rc: Rc) -> Self {
        Fault::Rc(rc).into()
    }
}
impl From<BufError> for Error {
    /// An encoder overflow is the caller's buffer; a decoder truncation is
    /// the TPM's response.
    fn from(e: BufError) -> Self {
        match e {
            BufError::Overflow { need, have } => Invalid::BufferTooSmall { need, have }.into(),
            BufError::Truncated { .. } => BadResponse::Field(e).into(),
        }
    }
}

/// The response code, if `e` is a TPM error (`Error::Device(Fault::Rc(_))`).
#[inline]
#[must_use]
pub const fn rc(e: &Error) -> Option<Rc> {
    match e {
        Error::Device(Fault::Rc(rc)) => Some(*rc),
        _ => None,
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
