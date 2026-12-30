//! Everything that can go wrong, as data. A register or pointer word
//! reading all ones is [`Error::Gone`]; what the MHI bus reports arrives
//! as [`Fault::Mhi`] with the bus's own classification kept.

use crate::quirks::UnknownSoc;
use crate::wire::board::BoardError;
use crate::wire::htc::HtcError;
use crate::wire::wmi::WmiError;
use qmi::ServiceError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `ath11k_pci_set_link_reg()`: a PCIe PHY register to take its value.
        LinkReg => "a PCIe link register to take its value",
        /// `ath11k_mhi_start()`: MHI to reach mission mode.
        MissionMode => "the firmware to reach MHI mission mode",
        /// The QRTR name service to announce the WLFW server.
        QmiServer => "the WLFW QMI server to appear",
        /// A QMI response (`ATH11K_QMI_WLANFW_TIMEOUT_MS`).
        QmiResponse => "a QMI response",
        /// `QMI_WLFW_REQUEST_MEM_IND_V01` after `HOST_CAP`.
        MemRequest => "the firmware memory request",
        /// `QMI_WLFW_FW_MEM_READY_IND_V01` after `RESPOND_MEM`.
        MemReady => "the firmware memory ready indication",
        /// `QMI_WLFW_FW_READY_IND_V01` (`ATH11K_QMI_EVENT_FW_READY`), or
        /// `FW_INIT_DONE` on chips that restart after calibration.
        FwReady => "the firmware ready indication",
        /// ath12k `PHY_CAP` (`ath12k_qmi_phy_cap_send()`; its failure is ignored).
        PhyCap => "the PHY capability response",
        /// The regulatory database download (ath11k ignores its failure).
        Regdb => "the regulatory database download",
        /// The calibration data download (ath12k ignores its failure).
        Caldata => "the calibration data download",
        /// `ath11k_htc_wait_target()`: the HTC ready message.
        HtcReady => "the HTC ready message",
        /// `ath11k_htc_connect_service()`: the connect response.
        HtcConnect => "an HTC service connect response",
        /// `QMI_WLFW_CAL_DONE_IND_V01` (`WLAN_COLD_BOOT_CAL_TIMEOUT`).
        Calibration => "the calibration to end",
        /// A WMI event (`WMI_SERVICE_READY_TIMEOUT_HZ`, ready).
        WmiEvent => "a WMI event",
        /// HTC credits or a CE slot for a WMI command (`WMI_SEND_TIMEOUT_HZ`).
        WmiSend => "credits to send a WMI command",
    }
    /// Arguments or states the driver rejected.
    pub enum Invalid {
        /// The operation needs another lifecycle state.
        State => "the device is not in a state for this",
        /// A ring buffer is too small.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A ring buffer is not aligned (`CE_DESC_RING_ALIGN`).
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// Entries not a power of two, or out of range.
        Entries(u32) => "{} ring entries",
        /// The pipe has no ring of that kind in the chip's CE table.
        NoSuchPipe(u8) => "no such copy engine pipe {}",
        /// A buffer longer than a CE descriptor holds, or a payload
        /// longer than the pipe's `src_sz_max`.
        TooLong(usize) => "{} bytes do not fit one transfer",
        /// A bus address beyond the 40 bits a CE descriptor holds.
        Address(u64) => "bus address {:#x} beyond 40 bits",
        /// Every slot of the ring is in flight (`-ENOBUFS`/`-ENOSPC`).
        RingFull => "ring full",
        /// No HTC credit for the endpoint (`-EAGAIN`).
        NoCredit => "no HTC credit",
        /// HTC endpoint not connected.
        Endpoint(u8) => "HTC endpoint {} not connected",
        /// The service is not in the chip's service-to-pipe map.
        NoService(u16) => "HTC service {:#06x} has no pipes",
        /// An output buffer is too small for a message.
        NoRoom { need: usize, have: usize } => "message needs {need} bytes, buffer has {have}",
        /// The board data (or regulatory database) the chip needs is not in
        /// the files given (`ath11k_core_fetch_bdf()`).
        Board(BoardError) => "{}",
        /// The chip loads `m3.bin` from the host and none was given.
        NoM3 => "the chip needs m3.bin and none was given",
        /// The chip loads the auxiliary microcode and none was given
        /// ([`FwMem::with_aux_uc`](crate::FwMem::with_aux_uc)).
        NoAuxUc => "the chip needs its auxiliary microcode and none was given",
        /// The chip needs calibration data (`caldata.bin`) and none was given.
        NoCaldata => "the chip needs calibration data and none was given",
    }
    /// What this driver or the chip does not offer.
    pub enum Unsupported {
        /// Not an ath11k/ath12k PCIe function.
        Device(u16) => "PCI device {:#06x} is not an ath11k/ath12k chip",
        /// The SoC version is not in the probe ladder.
        Soc(UnknownSoc) => "unsupported SoC {:?}",
        /// The row's bus is not PCIe.
        Bus => "not a PCIe chip",
        /// No shadow plan for the chip (QCN9274,
        /// or more rings than shadow registers), or a ring register only a
        /// dynamic window reaches.
        ShadowLayout => "shadow register layout not tabled for this chip",
        /// The image is shorter than the SBL the chip boots first.
        Image(usize) => "firmware image of {} bytes too short",
    }
    /// What the device or firmware reported.
    pub enum Fault {
        /// The MHI bus failed (its error, classified).
        Mhi(MhiFault) => "mhi: {}",
        /// A device-written ring pointer is out of range.
        RingPointer { ring: u8, ptr: u32 } => "ring {ring} pointer {ptr:#x} out of range",
        /// A received HTC frame did not parse.
        Htc(HtcError) => "{}",
        /// The HTC ready message carried no credits ("Invalid credit size received").
        HtcCredits => "HTC ready without credits",
        /// The target refused a service connect.
        HtcConnect { service: u16, status: u8 } => "HTC connect of service {service:#06x} refused ({status})",
        /// A WMI message did not parse.
        Wmi(WmiError) => "{}",
        /// A QMI message did not parse.
        Qmi(ServiceError) => "QMI message {:?}",
        /// A QRTR packet did not parse.
        Qrtr(qrtr::Error) => "QRTR packet {:?}",
        /// The firmware kept asking for memory (`REQUEST_MEM_IND`) after
        /// this many answers.
        MemRequests(u32) => "the firmware asked for memory {} times",
        /// A QMI request failed (`resp.result`, `resp.error`).
        QmiResult { msg: u16, result: u16, error: u16 } => "qmi message {msg:#06x} failed: result {result} error {error}",
        /// The firmware stopped (MHI SYS_ERR / RDDM).
        Crashed => "firmware crashed",
        /// A received buffer's length was zero or beyond the buffer
        /// ("unexpected rx length").
        RxLength { len: usize, max: usize } => "received {len} bytes into a {max}-byte buffer",
    }
}

/// The MHI bus's error, carried as its `hw::Kind` and a short label so
/// this crate's error stays `Copy` and independent of the bus's
/// vocabulary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MhiFault {
    /// How the bus classified it.
    pub kind: hw::Kind,
    /// What the bus says comes next (`mhi::escalation`).
    pub escalation: mhi::Escalation,
}

impl core::fmt::Display for MhiFault {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:?}", self.kind)
    }
}

/// Carry an MHI error with what the bus says comes next (`esc`: the
/// host's own [`mhi::Host::escalation`] for it).
#[must_use]
pub fn from_mhi(e: mhi::Error, esc: mhi::Escalation) -> Error {
    match e.kind() {
        hw::Kind::Gone => Error::Gone,
        kind => Fault::Mhi(MhiFault {
            kind,
            escalation: esc,
        })
        .into(),
    }
}

impl From<HtcError> for Error {
    fn from(e: HtcError) -> Self {
        Fault::Htc(e).into()
    }
}

impl From<WmiError> for Error {
    fn from(e: WmiError) -> Self {
        Fault::Wmi(e).into()
    }
}

/// A QMI message that did not parse or fit.
pub(crate) fn from_qmi(e: impl Into<ServiceError>) -> Error {
    Fault::Qmi(e.into()).into()
}

/// A QRTR packet that did not parse or fit.
pub(crate) fn from_qrtr(e: qrtr::Error) -> Error {
    Fault::Qrtr(e).into()
}
