//! Admin command encoders and decoders (NVMe base spec §5; Linux
//! `enum nvme_admin_opcode` and the `struct nvme_create_cq` family).
//!
//! Each builder returns an [`Sqe`] with every field but the command id and
//! (where applicable) the data pointer filled in; the queue layer assigns
//! the id and the PRP builder fills the pointer. Each `decode` is the
//! inverse the device model and tests use.

use super::sqe::Sqe;
use crate::error::Invalid;

/// Admin opcodes (`nvme_admin_*`).
pub mod opcode {
    #![allow(missing_docs)]
    pub const DELETE_SQ: u8 = 0x00;
    pub const CREATE_SQ: u8 = 0x01;
    pub const GET_LOG_PAGE: u8 = 0x02;
    pub const DELETE_CQ: u8 = 0x04;
    pub const CREATE_CQ: u8 = 0x05;
    pub const IDENTIFY: u8 = 0x06;
    pub const ABORT: u8 = 0x08;
    pub const SET_FEATURES: u8 = 0x09;
    pub const GET_FEATURES: u8 = 0x0a;
    pub const ASYNC_EVENT_REQUEST: u8 = 0x0c;
    pub const NS_MGMT: u8 = 0x0d;
    pub const FIRMWARE_COMMIT: u8 = 0x10;
    pub const FIRMWARE_DOWNLOAD: u8 = 0x11;
    pub const DEVICE_SELF_TEST: u8 = 0x14;
    pub const NS_ATTACH: u8 = 0x15;
    pub const KEEP_ALIVE: u8 = 0x18;
    pub const DIRECTIVE_SEND: u8 = 0x19;
    pub const DIRECTIVE_RECV: u8 = 0x1a;
    pub const VIRTUAL_MGMT: u8 = 0x1c;
    pub const MI_SEND: u8 = 0x1d;
    pub const MI_RECV: u8 = 0x1e;
    pub const DBBUF: u8 = 0x7c;
    pub const FORMAT_NVM: u8 = 0x80;
    pub const SECURITY_SEND: u8 = 0x81;
    pub const SECURITY_RECV: u8 = 0x82;
    pub const SANITIZE_NVM: u8 = 0x84;
    pub const GET_LBA_STATUS: u8 = 0x86;
}

/// Name of an admin opcode, for diagnostics (Linux `nvme_admin_opcode_name`).
#[must_use]
pub const fn opcode_name(op: u8) -> &'static str {
    match op {
        opcode::DELETE_SQ => "Delete I/O Submission Queue",
        opcode::CREATE_SQ => "Create I/O Submission Queue",
        opcode::GET_LOG_PAGE => "Get Log Page",
        opcode::DELETE_CQ => "Delete I/O Completion Queue",
        opcode::CREATE_CQ => "Create I/O Completion Queue",
        opcode::IDENTIFY => "Identify",
        opcode::ABORT => "Abort",
        opcode::SET_FEATURES => "Set Features",
        opcode::GET_FEATURES => "Get Features",
        opcode::ASYNC_EVENT_REQUEST => "Asynchronous Event Request",
        opcode::NS_MGMT => "Namespace Management",
        opcode::FIRMWARE_COMMIT => "Firmware Commit",
        opcode::FIRMWARE_DOWNLOAD => "Firmware Image Download",
        opcode::DEVICE_SELF_TEST => "Device Self-test",
        opcode::NS_ATTACH => "Namespace Attachment",
        opcode::KEEP_ALIVE => "Keep Alive",
        opcode::DIRECTIVE_SEND => "Directive Send",
        opcode::DIRECTIVE_RECV => "Directive Receive",
        opcode::VIRTUAL_MGMT => "Virtualization Management",
        opcode::MI_SEND => "NVMe-MI Send",
        opcode::MI_RECV => "NVMe-MI Receive",
        opcode::DBBUF => "Doorbell Buffer Config",
        opcode::FORMAT_NVM => "Format NVM",
        opcode::SECURITY_SEND => "Security Send",
        opcode::SECURITY_RECV => "Security Receive",
        opcode::SANITIZE_NVM => "Sanitize",
        opcode::GET_LBA_STATUS => "Get LBA Status",
        _ => "unknown admin opcode",
    }
}

/// Queue creation flags shared by Create I/O CQ and SQ (CDW11 low bits;
/// Linux `NVME_QUEUE_PHYS_CONTIG`, `NVME_CQ_IRQ_ENABLED`, `NVME_SQ_PRIO_*`).
pub mod queue_flags {
    /// Physically Contiguous (`NVME_QUEUE_PHYS_CONTIG`). Always set by Linux.
    pub const PHYS_CONTIG: u16 = 1 << 0;
    /// Interrupts Enabled, CQ only (`NVME_CQ_IRQ_ENABLED`).
    pub const CQ_IRQ_ENABLED: u16 = 1 << 1;
    /// Queue Priority, SQ only, bits 2:1 (`NVME_SQ_PRIO_*`).
    pub const SQ_PRIO_MASK: u16 = 3 << 1;
}

/// Submission queue priority for weighted round robin (CDW11.QPRIO).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum QueuePriority {
    /// Urgent (`NVME_SQ_PRIO_URGENT`). The default of an all-zero field,
    /// which is why `NVME_QUIRK_MEDIUM_PRIO_SQ` exists.
    #[default]
    Urgent = 0,
    /// High (`NVME_SQ_PRIO_HIGH`).
    High = 1,
    /// Medium (`NVME_SQ_PRIO_MEDIUM`).
    Medium = 2,
    /// Low (`NVME_SQ_PRIO_LOW`).
    Low = 3,
}

impl QueuePriority {
    /// From the 2-bit field value.
    #[must_use]
    pub const fn from_bits(b: u16) -> Self {
        match b & 3 {
            0 => Self::Urgent,
            1 => Self::High,
            2 => Self::Medium,
            _ => Self::Low,
        }
    }
}

/// Identify (§5.17): `cns` selects the structure, `nsid` qualifies it. The
/// 4 KiB destination goes in the data pointer. Linux `nvme_identify_ctrl()`,
/// `nvme_identify_ns()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Identify {
    /// Controller or Namespace Structure; see [`super::identify::cns`].
    pub cns: u8,
    /// Namespace identifier (for CNS 00h, 02h, ...).
    pub nsid: u32,
    /// Controller Identifier (CDW10 bits 31:16).
    pub cntid: u16,
    /// Command Set Identifier (CDW11 bits 31:24).
    pub csi: u8,
}

impl Identify {
    /// Identify Controller.
    #[must_use]
    pub const fn controller() -> Self {
        Self {
            cns: super::identify::cns::CTRL,
            nsid: 0,
            cntid: 0,
            csi: 0,
        }
    }
    /// Identify Namespace `nsid`.
    #[must_use]
    pub const fn namespace(nsid: u32) -> Self {
        Self {
            cns: super::identify::cns::NS,
            nsid,
            cntid: 0,
            csi: 0,
        }
    }
    /// Active Namespace ID list with NSIDs greater than `after`.
    #[must_use]
    pub const fn active_namespaces(after: u32) -> Self {
        Self {
            cns: super::identify::cns::NS_ACTIVE_LIST,
            nsid: after,
            cntid: 0,
            csi: 0,
        }
    }
    /// Encode (data pointer left for the caller).
    #[must_use]
    pub const fn encode(self) -> Sqe {
        Sqe::new(opcode::IDENTIFY)
            .with_nsid(self.nsid)
            .with_cdw10(self.cns as u32 | ((self.cntid as u32) << 16))
            .with_cdw11((self.csi as u32) << 24)
    }
    /// Decode; `None` if the opcode is not Identify.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        if s.opcode() != opcode::IDENTIFY {
            return None;
        }
        Some(Self {
            cns: s.cdw10() as u8,
            nsid: s.nsid(),
            cntid: (s.cdw10() >> 16) as u16,
            csi: (s.cdw11() >> 24) as u8,
        })
    }
}

/// Create I/O Completion Queue (§5.4). Linux `adapter_alloc_cq()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateCq {
    /// Queue identifier, 1..=65535.
    pub qid: u16,
    /// Queue size in entries (1-based; encoded 0's based).
    pub size: u16,
    /// Bus address of the (physically contiguous) queue memory.
    pub addr: u64,
    /// Interrupts Enabled (clear for polled queues).
    pub irq_enabled: bool,
    /// Interrupt vector (MSI-X vector or MSI index) for this queue.
    pub vector: u16,
}

impl CreateCq {
    /// Encode. Always sets Physically Contiguous, as Linux does.
    #[must_use]
    pub const fn encode(self) -> Sqe {
        let mut flags = queue_flags::PHYS_CONTIG;
        if self.irq_enabled {
            flags |= queue_flags::CQ_IRQ_ENABLED;
        }
        Sqe::new(opcode::CREATE_CQ)
            .with_prps(self.addr, 0)
            .with_cdw10(self.qid as u32 | ((self.size.wrapping_sub(1) as u32) << 16))
            .with_cdw11(flags as u32 | ((self.vector as u32) << 16))
    }
    /// Decode; `None` if the opcode is not Create I/O CQ.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        if s.opcode() != opcode::CREATE_CQ {
            return None;
        }
        Some(Self {
            qid: s.cdw10() as u16,
            size: ((s.cdw10() >> 16) as u16).wrapping_add(1),
            addr: s.prp1(),
            irq_enabled: s.cdw11() & queue_flags::CQ_IRQ_ENABLED as u32 != 0,
            vector: (s.cdw11() >> 16) as u16,
        })
    }
    /// Was Physically Contiguous requested?
    #[must_use]
    pub const fn phys_contig(s: &Sqe) -> bool {
        s.cdw11() & queue_flags::PHYS_CONTIG as u32 != 0
    }
}

/// Create I/O Submission Queue (§5.5). Linux `adapter_alloc_sq()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CreateSq {
    /// Queue identifier, 1..=65535.
    pub qid: u16,
    /// Queue size in entries (1-based; encoded 0's based).
    pub size: u16,
    /// Bus address of the queue memory.
    pub addr: u64,
    /// Completion queue the SQ's completions go to.
    pub cqid: u16,
    /// Queue priority for WRR arbitration.
    pub priority: QueuePriority,
}

impl CreateSq {
    /// Encode. Always sets Physically Contiguous.
    #[must_use]
    pub const fn encode(self) -> Sqe {
        let flags = queue_flags::PHYS_CONTIG | ((self.priority as u16) << 1);
        Sqe::new(opcode::CREATE_SQ)
            .with_prps(self.addr, 0)
            .with_cdw10(self.qid as u32 | ((self.size.wrapping_sub(1) as u32) << 16))
            .with_cdw11(flags as u32 | ((self.cqid as u32) << 16))
    }
    /// Decode; `None` if the opcode is not Create I/O SQ.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        if s.opcode() != opcode::CREATE_SQ {
            return None;
        }
        Some(Self {
            qid: s.cdw10() as u16,
            size: ((s.cdw10() >> 16) as u16).wrapping_add(1),
            addr: s.prp1(),
            cqid: (s.cdw11() >> 16) as u16,
            priority: QueuePriority::from_bits((s.cdw11() >> 1) as u16),
        })
    }
}

/// Delete I/O Submission Queue / Completion Queue (§5.6, §5.7). Linux
/// `adapter_delete_queue()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DeleteQueue {
    /// Queue identifier.
    pub qid: u16,
}

impl DeleteQueue {
    /// Delete I/O SQ `qid`.
    #[must_use]
    pub const fn sq(qid: u16) -> Sqe {
        Sqe::new(opcode::DELETE_SQ).with_cdw10(qid as u32)
    }
    /// Delete I/O CQ `qid`.
    #[must_use]
    pub const fn cq(qid: u16) -> Sqe {
        Sqe::new(opcode::DELETE_CQ).with_cdw10(qid as u32)
    }
    /// Decode either delete opcode.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        match s.opcode() {
            opcode::DELETE_SQ | opcode::DELETE_CQ => Some(Self {
                qid: s.cdw10() as u16,
            }),
            _ => None,
        }
    }
}

/// Set Features / Get Features (§5.27, §5.15). Linux `nvme_features()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Features {
    /// Feature identifier.
    pub fid: u8,
    /// Namespace identifier (0 or `NSID_ALL` for controller-scope features).
    pub nsid: u32,
    /// CDW11 value (Set) or ignored (Get).
    pub dword11: u32,
    /// Set Features: Save bit. Get Features: SEL field.
    pub sv_or_sel: u8,
}

/// Namespace identifier meaning "all namespaces" (`NVME_NSID_ALL`).
pub const NSID_ALL: u32 = 0xffff_ffff;

impl Features {
    /// Set Features `fid` to `dword11`, not saved.
    #[must_use]
    pub const fn set(fid: u8, dword11: u32) -> Sqe {
        Sqe::new(opcode::SET_FEATURES)
            .with_cdw10(fid as u32)
            .with_cdw11(dword11)
    }
    /// Get Features `fid` with CDW10.SEL = `sel`.
    #[must_use]
    pub const fn get(fid: u8, sel: u8) -> Sqe {
        Sqe::new(opcode::GET_FEATURES).with_cdw10(fid as u32 | ((sel as u32 & 7) << 8))
    }
    /// Decode either features opcode.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        match s.opcode() {
            opcode::SET_FEATURES => Some(Self {
                fid: s.cdw10() as u8,
                nsid: s.nsid(),
                dword11: s.cdw11(),
                sv_or_sel: (s.cdw10() >> 31) as u8,
            }),
            opcode::GET_FEATURES => Some(Self {
                fid: s.cdw10() as u8,
                nsid: s.nsid(),
                dword11: s.cdw11(),
                sv_or_sel: ((s.cdw10() >> 8) & 7) as u8,
            }),
            _ => None,
        }
    }
}

/// Abort (§5.1): ask the controller to abort command `cid` on queue `sqid`.
/// Linux `nvme_timeout()`. CQE DW0 bit 0 clear means the command was
/// aborted; set means it was not (it may still complete normally).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Abort {
    /// Submission queue the command was issued on.
    pub sqid: u16,
    /// Command identifier of the command to abort.
    pub cid: u16,
}

impl Abort {
    /// Encode.
    #[must_use]
    pub const fn encode(self) -> Sqe {
        Sqe::new(opcode::ABORT).with_cdw10(self.sqid as u32 | ((self.cid as u32) << 16))
    }
    /// Decode; `None` if the opcode is not Abort.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        if s.opcode() != opcode::ABORT {
            return None;
        }
        Some(Self {
            sqid: s.cdw10() as u16,
            cid: (s.cdw10() >> 16) as u16,
        })
    }
    /// Interpret the completion's DW0: `true` if the command was aborted.
    #[must_use]
    pub const fn was_aborted(result: u32) -> bool {
        result & 1 == 0
    }
}

/// Asynchronous Event Request (§5.2). No fields; one is kept outstanding
/// and its completion carries the event. Linux `nvme_pci_submit_async_event()`.
#[must_use]
pub const fn async_event_request() -> Sqe {
    Sqe::new(opcode::ASYNC_EVENT_REQUEST)
}

/// Decoded Asynchronous Event Request completion DW0 (§5.2.1, Figure 146;
/// Linux `nvme_aer_type()`, `nvme_aer_subtype()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AsyncEvent {
    /// Asynchronous Event Type, bits 2:0: see [`aer_type`].
    pub event_type: u8,
    /// Asynchronous Event Information, bits 15:8; meaning depends on type.
    pub info: u8,
    /// Log Page Identifier to read for details, bits 23:16.
    pub log_page: u8,
    /// The raw DW0.
    pub raw: u32,
}

/// Asynchronous Event Type values (`NVME_AER_*`).
pub mod aer_type {
    /// Error status.
    pub const ERROR: u8 = 0;
    /// SMART / Health status.
    pub const SMART: u8 = 1;
    /// Notice.
    pub const NOTICE: u8 = 2;
    /// Immediate (NVMe 2.0).
    pub const IMMEDIATE: u8 = 3;
    /// I/O Command Set specific.
    pub const CSS: u8 = 6;
    /// Vendor specific.
    pub const VENDOR: u8 = 7;
}

/// Asynchronous Event Information for Notice events (`NVME_AER_NOTICE_*`).
pub mod aer_notice {
    /// Namespace Attribute Changed.
    pub const NS_CHANGED: u8 = 0x00;
    /// Firmware Activation Starting.
    pub const FW_ACT_STARTING: u8 = 0x01;
    /// Telemetry Log Changed.
    pub const TELEMETRY: u8 = 0x02;
    /// Asymmetric Namespace Access Change.
    pub const ANA: u8 = 0x03;
    /// Discovery Log Page Change (fabrics).
    pub const DISC_CHANGED: u8 = 0xf0;
}

/// Asynchronous Event Information for Error events.
pub mod aer_error {
    /// Persistent Internal Error (`NVME_AER_ERROR_PERSIST_INT_ERR`): Linux
    /// resets the controller.
    pub const PERSIST_INT_ERR: u8 = 0x03;
}

impl AsyncEvent {
    /// Decode a completion's DW0.
    #[must_use]
    pub const fn from_result(raw: u32) -> Self {
        Self {
            event_type: (raw & 0x7) as u8,
            info: ((raw >> 8) & 0xff) as u8,
            log_page: ((raw >> 16) & 0xff) as u8,
            raw,
        }
    }
    /// Encode (for device models).
    #[must_use]
    pub const fn to_result(event_type: u8, info: u8, log_page: u8) -> u32 {
        (event_type as u32 & 7) | ((info as u32) << 8) | ((log_page as u32) << 16)
    }
    /// Linux `nvme_complete_async_event()`: a persistent internal error
    /// means "reset the controller, do not resubmit the AER".
    #[must_use]
    pub const fn requires_reset(&self) -> bool {
        self.event_type == aer_type::ERROR && self.info == aer_error::PERSIST_INT_ERR
    }
    /// Linux `nvme_handle_aen_notice()`: firmware activation starting means
    /// "do not resubmit the AER until the activation finishes".
    #[must_use]
    pub const fn is_firmware_activation(&self) -> bool {
        self.event_type == aer_type::NOTICE && self.info == aer_notice::FW_ACT_STARTING
    }
    /// Should the host immediately submit another AER? Everything except
    /// the two cases above.
    #[must_use]
    pub const fn should_resubmit(&self) -> bool {
        !self.requires_reset() && !self.is_firmware_activation()
    }
}

/// Log Page Identifiers (§5.16.1).
pub mod log_page {
    /// Supported Log Pages (NVMe 2.0).
    pub const SUPPORTED: u8 = 0x00;
    /// Error Information.
    pub const ERROR: u8 = 0x01;
    /// SMART / Health Information.
    pub const SMART: u8 = 0x02;
    /// Firmware Slot Information.
    pub const FW_SLOT: u8 = 0x03;
    /// Changed Namespace List.
    pub const CHANGED_NS: u8 = 0x04;
    /// Commands Supported and Effects.
    pub const CMD_EFFECTS: u8 = 0x05;
    /// Device Self-test.
    pub const DEVICE_SELF_TEST: u8 = 0x06;
    /// Telemetry Host-Initiated.
    pub const TELEMETRY_HOST: u8 = 0x07;
    /// Telemetry Controller-Initiated.
    pub const TELEMETRY_CTRL: u8 = 0x08;
    /// Asymmetric Namespace Access.
    pub const ANA: u8 = 0x0c;
    /// Persistent Event Log.
    pub const PERSISTENT_EVENT: u8 = 0x0d;
    /// Reservation Notification.
    pub const RESERVATION: u8 = 0x80;
    /// Sanitize Status.
    pub const SANITIZE: u8 = 0x81;
}

/// Get Log Page (§5.16). Linux `nvme_get_log()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GetLogPage {
    /// Log Page Identifier.
    pub lid: u8,
    /// Log Specific Field, 4 bits (7 in 2.0).
    pub lsp: u8,
    /// Retain Asynchronous Event: do not clear the event this log reports.
    pub rae: bool,
    /// Namespace identifier or `NSID_ALL`.
    pub nsid: u32,
    /// Transfer length in bytes; must be a multiple of 4.
    pub len: u32,
    /// Log Page Offset in bytes.
    pub offset: u64,
    /// Log Specific Identifier.
    pub lsi: u16,
    /// Command Set Identifier.
    pub csi: u8,
}

impl GetLogPage {
    /// Encode (data pointer left for the caller). `len` must be a nonzero
    /// multiple of 4 bytes.
    pub const fn encode(self) -> Result<Sqe, Invalid> {
        if self.len == 0 || !self.len.is_multiple_of(4) {
            return Err(Invalid::EmptyTransfer);
        }
        let numd = self.len / 4 - 1;
        Ok(Sqe::new(opcode::GET_LOG_PAGE)
            .with_nsid(self.nsid)
            .with_cdw10(
                self.lid as u32
                    | ((self.lsp as u32 & 0x7f) << 8)
                    | ((self.rae as u32) << 15)
                    | ((numd & 0xffff) << 16),
            )
            .with_cdw11((numd >> 16) | ((self.lsi as u32) << 16))
            .with_cdw12(self.offset as u32)
            .with_cdw13((self.offset >> 32) as u32)
            .with_cdw14((self.csi as u32) << 24))
    }
    /// Decode; `None` if the opcode is not Get Log Page.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        if s.opcode() != opcode::GET_LOG_PAGE {
            return None;
        }
        let numd = (s.cdw10() >> 16) | ((s.cdw11() & 0xffff) << 16);
        Some(Self {
            lid: s.cdw10() as u8,
            lsp: ((s.cdw10() >> 8) & 0x7f) as u8,
            rae: (s.cdw10() >> 15) & 1 != 0,
            nsid: s.nsid(),
            len: (numd + 1) * 4,
            offset: s.cdw12() as u64 | ((s.cdw13() as u64) << 32),
            lsi: (s.cdw11() >> 16) as u16,
            csi: (s.cdw14() >> 24) as u8,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn create_cq_matches_linux() {
        // adapter_alloc_cq(dev, qid=1, depth=1024, vector=1):
        //   cdw10 = 1 | 1023 << 16, cdw11 = PHYS_CONTIG|IRQ_ENABLED | 1 << 16
        let s = CreateCq {
            qid: 1,
            size: 1024,
            addr: 0x7_0000,
            irq_enabled: true,
            vector: 1,
        }
        .encode();
        assert_eq!(s.cdw10(), 1 | (1023 << 16));
        assert_eq!(s.cdw11(), 3 | (1 << 16));
        assert_eq!(s.prp1(), 0x7_0000);
        assert!(CreateCq::phys_contig(&s));
    }

    #[test]
    fn create_sq_medium_prio_quirk() {
        let s = CreateSq {
            qid: 2,
            size: 64,
            addr: 0x8000,
            cqid: 2,
            priority: QueuePriority::Medium,
        }
        .encode();
        // NVME_SQ_PRIO_MEDIUM = 2 << 1
        assert_eq!(s.cdw11(), 1 | (2 << 1) | (2 << 16));
        assert_eq!(
            CreateSq::decode(&s).unwrap().priority,
            QueuePriority::Medium
        );
    }

    #[test]
    fn aer_decoding() {
        let r = AsyncEvent::to_result(aer_type::NOTICE, aer_notice::NS_CHANGED, 0x04);
        let e = AsyncEvent::from_result(r);
        assert_eq!(e.event_type, aer_type::NOTICE);
        assert_eq!(e.log_page, 4);
        assert!(e.should_resubmit());
        let e = AsyncEvent::from_result(AsyncEvent::to_result(aer_type::ERROR, 3, 1));
        assert!(e.requires_reset());
        assert!(!e.should_resubmit());
    }

    #[test]
    fn get_log_page_len_check() {
        let g = GetLogPage {
            lid: log_page::SMART,
            lsp: 0,
            rae: true,
            nsid: NSID_ALL,
            len: 512,
            offset: 0,
            lsi: 0,
            csi: 0,
        };
        let s = g.encode().unwrap();
        assert_eq!(s.cdw10() >> 16, 127);
        assert!(s.cdw10() & (1 << 15) != 0);
        assert_eq!(GetLogPage::decode(&s), Some(g));
        assert!(GetLogPage { len: 3, ..g }.encode().is_err());
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn identify_roundtrip(cns: u8, nsid: u32, cntid: u16, csi: u8) {
            let i = Identify { cns, nsid, cntid, csi };
            prop_assert_eq!(Identify::decode(&i.encode()), Some(i));
        }
        #[test]
        fn create_cq_roundtrip(qid: u16, size in 1u16..=0xffff, addr: u64, ien: bool, vector: u16) {
            let c = CreateCq { qid, size, addr, irq_enabled: ien, vector };
            prop_assert_eq!(CreateCq::decode(&c.encode()), Some(c));
        }
        #[test]
        fn create_sq_roundtrip(qid: u16, size in 1u16..=0xffff, addr: u64, cqid: u16, p in 0u16..4) {
            let c = CreateSq { qid, size, addr, cqid, priority: QueuePriority::from_bits(p) };
            prop_assert_eq!(CreateSq::decode(&c.encode()), Some(c));
        }
        #[test]
        fn delete_abort_features_roundtrip(qid: u16, cid: u16, fid: u8, dw11: u32, sel in 0u8..8) {
            prop_assert_eq!(DeleteQueue::decode(&DeleteQueue::sq(qid)), Some(DeleteQueue { qid }));
            prop_assert_eq!(DeleteQueue::decode(&DeleteQueue::cq(qid)), Some(DeleteQueue { qid }));
            let a = Abort { sqid: qid, cid };
            prop_assert_eq!(Abort::decode(&a.encode()), Some(a));
            let f = Features::decode(&Features::set(fid, dw11)).unwrap();
            prop_assert_eq!((f.fid, f.dword11, f.sv_or_sel), (fid, dw11, 0));
            let f = Features::decode(&Features::get(fid, sel)).unwrap();
            prop_assert_eq!((f.fid, f.sv_or_sel), (fid, sel));
        }
        #[test]
        fn get_log_page_roundtrip(lid: u8, lsp in 0u8..0x80, rae: bool, nsid: u32,
                                  numd in 0u32..(1 << 28), offset: u64, lsi: u16, csi: u8) {
            let g = GetLogPage { lid, lsp, rae, nsid, len: (numd + 1) * 4, offset, lsi, csi };
            prop_assert_eq!(GetLogPage::decode(&g.encode().unwrap()), Some(g));
        }
    }
}
