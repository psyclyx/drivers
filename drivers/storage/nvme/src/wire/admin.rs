//! The admin commands of a memory-based (PCIe) controller: creating and
//! deleting I/O queues (NVMe base spec §5.4–§5.7; Linux
//! `adapter_alloc_cq()`, `adapter_alloc_sq()`, `adapter_delete_queue()`).
//!
//! A fabrics controller creates its I/O queues with a Connect command
//! instead, so these live with the PCIe driver; every other admin command
//! is a [`nvme_spec::admin`] codec. Each builder returns an [`Sqe`] with
//! every field but the command id filled in; each `decode` is the inverse
//! the device model and tests use.

use nvme_spec::Sqe;
use nvme_spec::admin::opcode;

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

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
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
        fn delete_roundtrip(qid: u16) {
            prop_assert_eq!(DeleteQueue::decode(&DeleteQueue::sq(qid)), Some(DeleteQueue { qid }));
            prop_assert_eq!(DeleteQueue::decode(&DeleteQueue::cq(qid)), Some(DeleteQueue { qid }));
        }
    }
}
