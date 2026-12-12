//! The message unit's host memory as arithmetic: SMID partitioning, queue
//! depths (`_base_allocate_memory_pools()`), buffer layouts, and the
//! reply free / reply descriptor post ring indices
//! (`_base_process_reply_queue()`). Pure functions; [`crate::io`] owns
//! the memory.
//!
//! ## SMIDs
//!
//! Linux splits its request frames into SCSI IO SMIDs, high-priority
//! (task management) SMIDs and internal SMIDs. Here: SCSI IO is
//! `1..=slots` (a `TagSet<u64>` tag `t` is SMID `t + 1`), then one task
//! management SMID, one control SMID (config pages, event notification,
//! port enable: the control path runs one at a time) and
//! [`ACK_SLOTS`] event-ack SMIDs. SMID 0 is never used: its frame is
//! the pool's first.
//!
//! ## Memory
//!
//! Two caller buffers. `requests` holds the request frames (SMID `s` at
//! `s * request_bytes`), then the chain segments of each SCSI IO SMID,
//! then their sense buffers (`SENSE_BYTES` each); sense addresses share
//! one upper half (`SenseBufferAddressHigh`), so the buffer may not
//! cross a 4 GiB boundary. `replies` holds the reply frames, the reply
//! free queue (their 32-bit addresses), and the reply descriptor post
//! queues, one after another (Linux's contiguous, non-RDPQ layout); reply
//! frames share `SystemReplyAddressHigh`, so it too stays in one 4 GiB
//! window.

use crate::quirks::{Board, MpiVersion};
use crate::wire::ioc::IocFacts;
use crate::wire::scsi_io::SENSE_BYTES;
use crate::wire::sgl::{DEFAULT_NUM_FWCHAIN_ELEMTS, MAX_CHAIN_ELEMT_SZ, SgeFormat, SglShape};

/// Most SCSI IO slots one message unit has (a `TagSet<u64>`).
pub const MAX_SLOTS: u16 = 64;
/// Event-ack SMIDs (Linux takes them from its internal pool, delaying an
/// ack when none is free).
pub const ACK_SLOTS: u16 = 4;
/// SMIDs besides SCSI IO: task management, control, the acks.
pub const INTERNAL_SMIDS: u16 = 2 + ACK_SLOTS;
/// Most reply descriptor post queues (MSI-X vectors) one message unit
/// serves.
pub const MAX_REPLY_QUEUES: u8 = 32;
/// Extra reply frames for firmware events (`reply_free_queue_depth =
/// hba_queue_depth + 64`).
pub const EVENT_REPLY_FRAMES: u16 = 64;
/// Alignment of every region (`MPT3SAS` pools: 16 bytes).
pub const REGION_ALIGN: u64 = 16;
/// Reply descriptor post queue depth granularity.
pub const POST_DEPTH_ALIGN: u16 = 16;

/// The caller's choices for a message unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Choice {
    /// SCSI IO slots (at most [`MAX_SLOTS`] and what `RequestCredit`
    /// leaves after the internal SMIDs).
    pub slots: u16,
    /// MSI-X vectors (`HostMSIxVectors`); zero runs one reply queue on a
    /// line interrupt (or polled).
    pub msix_vectors: u8,
    /// Chain segments per SCSI IO (at most `MaxChainDepth`).
    pub chains: u8,
}

/// Linux's depth arithmetic for `hba_queue_depth` request frames
/// (`_base_allocate_memory_pools()`): `(reply_free, reply_post,
/// hba_queue_depth)`. The post queue holds every request and every reply
/// frame plus one, rounded up to 16; if the IOC takes less, it is cut to
/// the IOC's maximum (rounded down to 16) and the request depth shrinks
/// to fit.
#[inline]
#[must_use]
pub const fn depths(hba_queue_depth: u16, max_post: u16) -> (u16, u16, u16) {
    let hba = hba_queue_depth as u32;
    let free = hba + EVENT_REPLY_FRAMES as u32;
    let mut post = hba + free + 1;
    if !post.is_multiple_of(POST_DEPTH_ALIGN as u32) {
        post += POST_DEPTH_ALIGN as u32 - post % POST_DEPTH_ALIGN as u32;
    }
    if post > max_post as u32 {
        let post = max_post as u32 - max_post as u32 % POST_DEPTH_ALIGN as u32;
        let hba = if post > 64 + 2 {
            (post - 64) / 2 - 1
        } else {
            0
        };
        return ((hba + 64) as u16, post as u16, hba as u16);
    }
    (free as u16, post as u16, hba as u16)
}

/// Round `x` up to a multiple of `a` (a power of two).
#[inline]
#[must_use]
pub const fn align_up(x: usize, a: usize) -> usize {
    (x + a - 1) & !(a - 1)
}

/// Why a geometry cannot be built from the facts and the choice.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeometryError {
    /// Zero slots, more than [`MAX_SLOTS`], or more than the IOC's credit.
    Slots {
        /// Asked.
        slots: u16,
        /// Allowed.
        max: u16,
    },
    /// More vectors than [`MAX_REPLY_QUEUES`] or `MaxMSIxVectors`.
    Vectors {
        /// Asked.
        vectors: u8,
        /// Allowed.
        max: u8,
    },
    /// More chain segments than `MaxChainDepth`.
    Chains {
        /// Asked.
        chains: u8,
        /// Allowed.
        max: u8,
    },
    /// A request frame too small for a SCSI IO header and one element, a
    /// reply frame smaller than a SCSI IO reply, or a reply post queue
    /// the IOC caps below what the slots need.
    Frames,
}

/// Everything about a message unit's memory and SMIDs, fixed at attach
/// from the IOC's facts and the caller's [`Choice`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// The MPI version class (SGL format, IOC Init `MsgVersion`).
    pub version: MpiVersion,
    /// `request_sz`.
    pub request_bytes: usize,
    /// `reply_sz`.
    pub reply_bytes: usize,
    /// The SCSI IO SGL shape.
    pub sgl: SglShape,
    /// SCSI IO slots.
    pub slots: u16,
    /// `HostMSIxVectors` (zero: one queue without MSI-X).
    pub msix_vectors: u8,
    /// `reply_free_queue_depth`: reply frames.
    pub reply_free_depth: u16,
    /// `reply_post_queue_depth`: descriptors per post queue.
    pub reply_post_depth: u16,
    /// Supplemental reply post host index registers to use (zero: the
    /// plain `ReplyPostHostIndex`).
    pub sup_registers: u8,
}

impl Geometry {
    /// Build the geometry (`_base_allocate_memory_pools()` with a fixed
    /// slot count instead of Linux's `can_queue`).
    pub fn new(facts: &IocFacts, board: &Board, c: Choice) -> Result<Self, GeometryError> {
        let internal = INTERNAL_SMIDS - 1; // the task SMID is high-priority credit
        let max_slots = facts.request_credit.saturating_sub(internal).min(MAX_SLOTS);
        if c.slots == 0 || c.slots > max_slots {
            return Err(GeometryError::Slots {
                slots: c.slots,
                max: max_slots,
            });
        }
        let max_vectors = facts.max_msix_vectors.min(MAX_REPLY_QUEUES);
        if c.msix_vectors > max_vectors {
            return Err(GeometryError::Vectors {
                vectors: c.msix_vectors,
                max: max_vectors,
            });
        }
        if c.chains > facts.max_chain_depth {
            return Err(GeometryError::Chains {
                chains: c.chains,
                max: facts.max_chain_depth,
            });
        }
        let request_bytes = facts.request_bytes();
        let reply_bytes = facts.reply_bytes();
        let format = if board.version.ieee_sgl() {
            SgeFormat::Ieee
        } else {
            SgeFormat::Mpi
        };
        // linux: chain_segment_sz = IOCMaxChainSegmentSize * MAX_CHAIN_ELEMT_SZ
        // (8 elements when zero) on MPI 2.5+, request_sz on MPI 2.0.
        let chain_bytes = if board.version == MpiVersion::Mpi2 {
            request_bytes
        } else {
            let n = if facts.ioc_max_chain_segment_size == 0 {
                DEFAULT_NUM_FWCHAIN_ELEMTS
            } else {
                facts.ioc_max_chain_segment_size as usize
            };
            n * MAX_CHAIN_ELEMT_SZ
        };
        let sgl = SglShape {
            format,
            request_bytes,
            chain_bytes,
            chains: usize::from(c.chains),
        };
        if !sgl.is_valid() || reply_bytes < crate::wire::scsi_io::SCSI_IO_REPLY_BYTES {
            return Err(GeometryError::Frames);
        }
        let hba = c.slots + INTERNAL_SMIDS;
        let (free, post, fitted) = depths(hba, facts.max_reply_descriptor_post_queue_depth);
        if fitted < hba || post < crate::wire::ioc::RDPQ_DEPTH_MIN {
            return Err(GeometryError::Frames);
        }
        let queues = c.msix_vectors.max(1);
        let sup = if board.sup_reply_post_registers() > 0
            && u16::from(queues) > board.max_combined_msix_vectors()
        {
            board.sup_reply_post_registers() as u8
        } else {
            0
        };
        Ok(Self {
            version: board.version,
            request_bytes,
            reply_bytes,
            sgl,
            slots: c.slots,
            msix_vectors: c.msix_vectors,
            reply_free_depth: free,
            reply_post_depth: post,
            sup_registers: sup,
        })
    }

    /// Reply descriptor post queues.
    #[inline]
    #[must_use]
    pub const fn reply_queues(&self) -> u8 {
        if self.msix_vectors == 0 {
            1
        } else {
            self.msix_vectors
        }
    }

    /// Request frames (SMID 0 included).
    #[inline]
    #[must_use]
    pub const fn frames(&self) -> usize {
        1 + self.slots as usize + INTERNAL_SMIDS as usize
    }

    /// The task management SMID.
    #[inline]
    #[must_use]
    pub const fn task_smid(&self) -> u16 {
        self.slots + 1
    }
    /// The control SMID.
    #[inline]
    #[must_use]
    pub const fn control_smid(&self) -> u16 {
        self.slots + 2
    }
    /// Event-ack SMID `i` (`0..ACK_SLOTS`).
    #[inline]
    #[must_use]
    pub const fn ack_smid(&self, i: u16) -> u16 {
        self.slots + 3 + i
    }

    /// Offset of SMID `s`'s frame in the requests buffer.
    #[inline]
    #[must_use]
    pub const fn frame_offset(&self, smid: u16) -> usize {
        smid as usize * self.request_bytes
    }
    /// Offset of the chain area.
    #[inline]
    #[must_use]
    pub const fn chains_offset(&self) -> usize {
        align_up(self.frames() * self.request_bytes, REGION_ALIGN as usize)
    }
    /// Offset of SCSI IO SMID `s`'s chain segments.
    #[inline]
    #[must_use]
    pub const fn chain_offset(&self, smid: u16) -> usize {
        self.chains_offset() + (smid as usize - 1) * self.sgl.chain_area()
    }
    /// Offset of the sense area.
    #[inline]
    #[must_use]
    pub const fn senses_offset(&self) -> usize {
        align_up(
            self.chains_offset() + self.slots as usize * self.sgl.chain_area(),
            REGION_ALIGN as usize,
        )
    }
    /// Offset of SCSI IO SMID `s`'s sense buffer.
    #[inline]
    #[must_use]
    pub const fn sense_offset(&self, smid: u16) -> usize {
        self.senses_offset() + (smid as usize - 1) * SENSE_BYTES
    }
    /// Bytes of the requests buffer.
    #[inline]
    #[must_use]
    pub const fn requests_bytes(&self) -> usize {
        self.senses_offset() + self.slots as usize * SENSE_BYTES
    }

    /// Offset of reply frame `i`.
    #[inline]
    #[must_use]
    pub const fn reply_frame_offset(&self, i: u16) -> usize {
        i as usize * self.reply_bytes
    }
    /// Offset of the reply free queue.
    #[inline]
    #[must_use]
    pub const fn free_queue_offset(&self) -> usize {
        align_up(
            self.reply_free_depth as usize * self.reply_bytes,
            REGION_ALIGN as usize,
        )
    }
    /// Offset of reply post queue `q`.
    #[inline]
    #[must_use]
    pub const fn post_queue_offset(&self, q: u8) -> usize {
        align_up(
            self.free_queue_offset() + self.reply_free_depth as usize * 4,
            REGION_ALIGN as usize,
        ) + q as usize * self.reply_post_depth as usize * 8
    }
    /// Bytes of the replies buffer.
    #[inline]
    #[must_use]
    pub const fn replies_bytes(&self) -> usize {
        self.post_queue_offset(self.reply_queues())
    }

    /// The register and value that tell the IOC queue `q` has been read
    /// up to `index` (`_base_process_reply_queue()`: the supplemental
    /// register `msix / 8` with `msix & 7` on a combined reply queue, else
    /// `ReplyPostHostIndex` with the vector in bits 24..32).
    #[inline]
    #[must_use]
    pub const fn post_host_index(&self, q: u8, index: u16) -> (usize, u32) {
        if self.sup_registers > 0 {
            let reg = crate::regs::SUP_REPLY_POST_HOST_INDEX.offset + (q as usize / 8) * 0x10;
            (reg, index as u32 | ((q as u32 & 7) << 24))
        } else {
            (
                crate::regs::REPLY_POST_HOST_INDEX.offset,
                index as u32 | ((q as u32) << 24),
            )
        }
    }
}

/// The next index of a ring of `depth` (`index == depth - 1 ? 0 : index + 1`).
#[inline]
#[must_use]
pub const fn next(index: u16, depth: u16) -> u16 {
    if index as u32 + 1 >= depth as u32 {
        0
    } else {
        index + 1
    }
}

/// The 4 GiB window a buffer of `len` bytes at `addr` sits in, if it
/// sits in one (`mpt3sas_check_same_4gb_region()`).
#[inline]
#[must_use]
pub const fn same_4gb(addr: u64, len: usize) -> Option<u32> {
    if len == 0 {
        return Some((addr >> 32) as u32);
    }
    let Some(last) = addr.checked_add(len as u64 - 1) else {
        return None;
    };
    if addr >> 32 == last >> 32 {
        Some((addr >> 32) as u32)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::Quirks;
    use proptest::prelude::*;
    use std::vec;

    pub(crate) fn facts() -> IocFacts {
        IocFacts {
            msg_version: 0x0205,
            request_credit: 1000,
            high_priority_credit: 100,
            max_chain_depth: 128,
            max_msix_vectors: 16,
            ioc_request_frame_size: 32,
            reply_frame_size: 32,
            max_reply_descriptor_post_queue_depth: 0xfff0,
            ..IocFacts::default()
        }
    }

    fn sas3() -> Board {
        Board {
            version: MpiVersion::Mpi25,
            quirks: Quirks::COMBINED_REPLY_QUEUE,
        }
    }

    #[test]
    fn linux_depths() {
        // hba 1000: free 1064, post 2065 -> 2080.
        assert_eq!(depths(1000, 0xffff), (1064, 2080, 1000));
        // Capped at 1000 descriptors: post 992, hba (992 - 64) / 2 - 1 = 463.
        assert_eq!(depths(1000, 1000), (527, 992, 463));
    }

    #[test]
    fn layout() {
        let g = Geometry::new(
            &facts(),
            &sas3(),
            Choice {
                slots: 32,
                msix_vectors: 4,
                chains: 2,
            },
        )
        .unwrap();
        assert_eq!(g.sgl.format, SgeFormat::Ieee);
        assert_eq!(g.sgl.chain_bytes, 128);
        assert_eq!(g.frames(), 1 + 32 + 6);
        assert_eq!(g.task_smid(), 33);
        assert_eq!(g.control_smid(), 34);
        assert_eq!(g.ack_smid(3), 38);
        assert_eq!(g.chains_offset(), 39 * 128);
        assert_eq!(g.chain_offset(2), 39 * 128 + 256);
        assert_eq!(g.sense_offset(1), 39 * 128 + 32 * 256);
        assert_eq!(g.requests_bytes(), 39 * 128 + 32 * 256 + 32 * 96);
        let (free, post, _) = depths(38, 0xfff0);
        assert_eq!((g.reply_free_depth, g.reply_post_depth), (free, post));
        assert_eq!(
            g.post_queue_offset(1) - g.post_queue_offset(0),
            usize::from(post) * 8
        );
        assert_eq!(g.reply_queues(), 4);
        // Four vectors fit the plain register.
        assert_eq!(g.sup_registers, 0);
        assert_eq!(g.post_host_index(3, 5), (0x6c, 0x0300_0005));
    }

    #[test]
    fn combined_reply_queue_registers() {
        let g = Geometry::new(
            &facts(),
            &sas3(),
            Choice {
                slots: 8,
                msix_vectors: 12,
                chains: 0,
            },
        )
        .unwrap();
        assert_eq!(g.sup_registers, 12);
        assert_eq!(g.post_host_index(9, 7), (0x30c + 0x10, 0x0100_0007));
    }

    #[test]
    fn refusals() {
        let f = facts();
        let b = sas3();
        let c = |slots, msix_vectors, chains| Choice {
            slots,
            msix_vectors,
            chains,
        };
        assert!(matches!(
            Geometry::new(&f, &b, c(0, 0, 0)),
            Err(GeometryError::Slots { .. })
        ));
        assert!(matches!(
            Geometry::new(&f, &b, c(65, 0, 0)),
            Err(GeometryError::Slots { .. })
        ));
        assert!(matches!(
            Geometry::new(&f, &b, c(8, 17, 0)),
            Err(GeometryError::Vectors { .. })
        ));
        let small = IocFacts {
            request_credit: 10,
            ..f
        };
        assert!(matches!(
            Geometry::new(&small, &b, c(6, 0, 0)),
            Err(GeometryError::Slots { max: 5, .. })
        ));
        let tiny = IocFacts {
            ioc_request_frame_size: 16,
            ..f
        };
        assert_eq!(
            Geometry::new(&tiny, &b, c(8, 0, 0)),
            Err(GeometryError::Frames)
        );
        let capped = IocFacts {
            max_reply_descriptor_post_queue_depth: 64,
            ..f
        };
        assert_eq!(
            Geometry::new(&capped, &b, c(8, 0, 0)),
            Err(GeometryError::Frames)
        );
    }

    #[test]
    fn windows() {
        assert_eq!(same_4gb(0x1_0000_0000, 0x1000), Some(1));
        assert_eq!(same_4gb(0xffff_f000, 0x2000), None);
        assert_eq!(same_4gb(u64::MAX, 2), None);
        assert_eq!(same_4gb(0x1000, 0), Some(0));
    }

    proptest! {
        #[test]
        fn depths_hold_linux_invariants(hba in 1u16..30_000, max in 16u16..u16::MAX) {
            let (free, post, fitted) = depths(hba, max);
            prop_assert_eq!(post % 16, 0);
            prop_assert!(post <= max);
            prop_assert!(fitted <= hba);
            prop_assert_eq!(u32::from(free), u32::from(fitted) + 64);
            if fitted == hba {
                prop_assert!(u32::from(post) > u32::from(hba) + u32::from(free));
            }
        }

        #[test]
        fn regions_never_overlap(slots in 1u16..=64, vec in 0u8..=16, chains in 0u8..=4, req in prop::sample::select(vec![32u16, 64]),
                                 seg in prop::sample::select(vec![0u16, 2, 8, 16, 32]), rep in prop::sample::select(vec![32u8, 64])) {
            let f = IocFacts { ioc_request_frame_size: req, ioc_max_chain_segment_size: seg, reply_frame_size: rep, ..facts() };
            let g = Geometry::new(&f, &sas3(), Choice { slots, msix_vectors: vec, chains }).unwrap();
            prop_assert!(g.frame_offset(g.ack_smid(ACK_SLOTS - 1)) + g.request_bytes <= g.chains_offset());
            prop_assert!(g.chain_offset(slots) + g.sgl.chain_area() <= g.senses_offset());
            prop_assert!(g.sense_offset(slots) + SENSE_BYTES <= g.requests_bytes());
            prop_assert!(g.reply_frame_offset(g.reply_free_depth - 1) + g.reply_bytes <= g.free_queue_offset());
            prop_assert!(g.free_queue_offset() + usize::from(g.reply_free_depth) * 4 <= g.post_queue_offset(0));
            prop_assert_eq!(g.chains_offset() % 16, 0);
            prop_assert_eq!(g.senses_offset() % 16, 0);
            prop_assert_eq!(g.post_queue_offset(0) % 16, 0);
            prop_assert!(g.sgl.max_segments() >= 1);
        }

        #[test]
        fn next_stays_in_ring(depth in 1u16..=u16::MAX, i in any::<u16>()) {
            prop_assume!(i < depth);
            let n = next(i, depth);
            prop_assert!(n < depth);
            prop_assert!(n == i + 1 || (n == 0 && i + 1 == depth));
        }
    }
}
