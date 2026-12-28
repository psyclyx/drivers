//! Messages between the host and the GMU firmware (`adreno_hfi.h`,
//! `adreno_gen8_hfi.c`): three rings in memory both sides see, and the
//! messages the bring-up sends.
//!
//! The headers of the rings share cache lines, and the host writes one word
//! of a line while the GMU writes its neighbour. So this memory has to be
//! coherent, or mapped uncached: maintenance cannot replace that.
use crate::{Fault, Invalid, Result};
use hw::{Barrier, DmaBuffer, Fence};

/// Bytes the queues need, in whole pages (`HFIMEM_SIZE`).
pub const BYTES: usize = (QUEUES + HEADERS * QUEUE_BYTES).next_multiple_of(0x1000);

/// Words of the table's header, and of each queue's.
const TABLE_WORDS: usize = 6;
const HEADER_WORDS: usize = 12;
/// `HFI_QUEUE_HDR_MAX`: room for the hardware scheduler's queues.
const HEADERS: usize = 17;
/// `HFI_QUEUE_OFFSET(0)`: after the headers, 16-byte aligned.
const QUEUES: usize = ((TABLE_WORDS + HEADERS * HEADER_WORDS) * 4).next_multiple_of(16);
const QUEUE_BYTES: usize = 4096;
/// Words in a queue.
const DEPTH: u32 = QUEUE_BYTES as u32 / 4;

/// Host to GMU.
const COMMANDS: usize = 0;
/// GMU to host: acknowledgements and errors.
const MESSAGES: usize = 1;
/// GMU to host: for the log.
const TRACE: usize = 2;

/// Words of a queue's header.
const START: usize = 1;
const TYPE: usize = 2;
const SIZE: usize = 3;
const READ: usize = 10;
const WRITE: usize = 11;

/// `HFI_MAX_MSG_SIZE`, in words, as far as this driver uses it.
pub const LONGEST: usize = 160;
/// `MAX_RCVD_SIZE`, in words.
const LONGEST_REPLY: usize = 35;
/// `0xFAFAFAFA`: fills messages up to four words.
const PADDING: u32 = 0xfafa_fafa;

/// Message numbers (`enum hfi_msg_type`).
pub mod id {
    /// `H2F_MSG_BW_VOTE_TBL`.
    pub const BUS_TABLE: u8 = 3;
    /// `H2F_MSG_ACD_TBL`.
    pub const ACD_TABLE: u8 = 7;
    /// `H2F_MSG_CLX_TBL`.
    pub const CLX_TABLE: u8 = 8;
    /// `H2F_MSG_START`.
    pub const START: u8 = 10;
    /// `H2F_MSG_FEATURE_CTRL`.
    pub const FEATURE: u8 = 11;
    /// `H2F_MSG_GET_VALUE`.
    pub const GET_VALUE: u8 = 12;
    /// `H2F_MSG_SET_VALUE`.
    pub const SET_VALUE: u8 = 13;
    /// `H2F_MSG_CORE_FW_START`.
    pub const CORE_START: u8 = 14;
    /// `H2F_MSG_TABLE`.
    pub const TABLE: u8 = 15;
    /// `H2F_MSG_GX_BW_PERF_VOTE`.
    pub const VOTE: u8 = 30;
    /// `H2F_MSG_PREPARE_SLUMBER`.
    pub const SLUMBER: u8 = 33;
    /// `F2H_MSG_ERR`.
    pub const ERROR: u8 = 100;
    /// `F2H_MSG_DEBUG`.
    pub const DEBUG: u8 = 101;
}

/// `HFI_FEATURE_ACD`.
pub const FEATURE_ACD: u32 = 12;
/// `HFI_FEATURE_BCL`.
pub const FEATURE_BCL: u32 = 11;
/// `HFI_FEATURE_IFPC`.
pub const FEATURE_IFPC: u32 = 9;
/// `HFI_FEATURE_MINBW`.
pub const FEATURE_MINBW: u32 = 20;
/// `HFI_FEATURE_CLX`.
pub const FEATURE_CLX: u32 = 21;
/// `HFI_FEATURE_IFF_PCLX`.
pub const FEATURE_IFF_PCLX: u32 = 32;
/// `HFI_VALUE_LOG_EVENT_ON`.
pub const VALUE_LOG_EVENT_ON: u32 = 112;
/// `HFI_VALUE_GMU_AB_VOTE`.
pub const VALUE_AB_VOTE: u32 = 122;
/// `HFI_TABLE_GPU_PERF`.
pub const TABLE_PERF: u32 = 1;
/// `HFI_TABLE_LIMITS_MITIGATION`.
pub const TABLE_LIMITS: u32 = 10;
/// `INVALID_DCVS_IDX`: leave a level as it is.
pub const KEEP: u32 = 0xff;
/// `INVALID_AB_VALUE`.
pub const KEEP_AVERAGE: u32 = 0xffff << 16;

/// A request, without its header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message {
    id: u8,
    len: u8,
    words: [u32; LONGEST],
}

impl Message {
    /// An empty one.
    #[must_use]
    pub const fn new(id: u8) -> Self {
        Self {
            id,
            // The header.
            len: 1,
            words: [0; LONGEST],
        }
    }

    /// With these words.
    ///
    /// # Panics
    ///
    /// If they are too many.
    #[must_use]
    pub fn with(mut self, words: &[u32]) -> Self {
        let at = usize::from(self.len);
        self.words[at..at + words.len()].copy_from_slice(words);
        self.len += words.len() as u8;
        self
    }

    /// Which message.
    #[must_use]
    pub const fn id(&self) -> u8 {
        self.id
    }

    /// What follows the header.
    #[must_use]
    pub fn body(&self) -> &[u32] {
        &self.words[1..usize::from(self.len)]
    }

    /// `struct hfi_feature_ctrl_cmd`.
    #[must_use]
    pub fn feature(feature: u32, data: u32) -> Self {
        Self::new(id::FEATURE).with(&[feature, 1, data])
    }

    /// `struct hfi_get_value_cmd`.
    #[must_use]
    pub fn get_value(kind: u32) -> Self {
        Self::new(id::GET_VALUE).with(&[kind, 0])
    }

    /// `struct hfi_set_value_cmd`.
    #[must_use]
    pub fn set_value(kind: u32, subtype: u32, data: u32) -> Self {
        Self::new(id::SET_VALUE).with(&[kind, subtype, data])
    }

    /// `struct hfi_clx_table_v2_cmd`.
    #[must_use]
    pub fn current_limits(domains: &[ClxDomain; 2]) -> Self {
        let table = Self::new(id::CLX_TABLE).with(&[2 << 16 | 1]);
        domains.iter().fold(table, |t, d| t.with(&d.0))
    }

    /// `struct hfi_table_cmd` with `struct hfi_limits_mit_tbl` rows.
    #[must_use]
    pub fn mitigations(rows: &[Mitigation]) -> Self {
        let table = Self::new(id::TABLE).with(&[0, TABLE_LIMITS, rows.len() as u32, 8]);
        rows.iter().fold(table, |t, r| t.with(&r.0))
    }

    /// `struct hfi_gx_bw_perf_vote_cmd`: change levels and wait until it is
    /// so. `bus` carries the average bandwidth in its upper half.
    #[must_use]
    pub fn vote(level: u32, bus: u32) -> Self {
        Self::new(id::VOTE).with(&[1, level, bus])
    }

    /// `struct hfi_prep_slumber_cmd`.
    #[must_use]
    pub fn slumber(level: u32, bus: u32) -> Self {
        Self::new(id::SLUMBER).with(&[bus, level])
    }
}

/// The current limit of one rail (`struct clx_domain_v2`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClxDomain([u32; 6]);

impl ClxDomain {
    /// `CLX_DATA(60, phases, 1, 1)`, urgent mode 1, `budget`.
    #[must_use]
    pub const fn new(phases: u32, budget: u32) -> Self {
        let data0 = 1 << 29 | 1 << 28 | phases << 22 | 60 << 16;
        Self([data0, 0, 0, 1, 0, budget])
    }
}

/// What to do about a current limit (`struct hfi_limits_mit_tbl`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mitigation([u32; 8]);

impl Mitigation {
    /// `GMU_MIT_IFF`.
    pub const IFF: u32 = 0;
    /// `GMU_MIT_PCLX`.
    pub const PCLX: u32 = 1;
    /// `GMU_GX_DOMAIN`.
    pub const GX: u32 = 0;
    /// `GMU_MX_DOMAIN`.
    pub const MX: u32 = 1;

    /// One row.
    #[must_use]
    pub const fn new(feature: u32, rail: u32, on: bool, sid: u32, time: u32, limit: u32) -> Self {
        Self([feature | rail << 8, on as u32, 0, 0, 0, sid, time, limit])
    }
}

/// Something the GMU sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Incoming {
    /// The answer to a request.
    Ack(Ack),
    /// `F2H_MSG_ERR`: the firmware gives up.
    Error {
        /// `error_code`.
        code: u32,
    },
    /// `F2H_MSG_DEBUG`.
    Debug {
        /// What it is about.
        kind: u32,
        /// When.
        time: u32,
        /// What it says.
        data: u32,
    },
    /// A message this driver does not know.
    Other {
        /// Its number.
        id: u8,
    },
}

/// `struct pending_cmd::results`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ack {
    /// Header of the request.
    pub request: u32,
    /// The result, or a value.
    pub result: u32,
    /// An error code, from protocols newer than 4.
    pub error: u32,
}

pub(crate) const fn header(id: u8, len: u8, seq: u32) -> u32 {
    id as u32 | (len as u32) << 8 | (seq & 0xfff) << 20
}

/// The part of a header that names a request: the firmware may set the
/// record bit in what it returns (`CMP_HFI_ACK_HDR()`).
const fn name(header: u32) -> u32 {
    header & !(1 << 19)
}

/// The three rings.
#[derive(Debug)]
pub struct Queues<D> {
    mem: D,
    seq: u32,
    /// The index this side moves, per queue. What memory says of it is not
    /// read back.
    mine: [u32; 3],
}

const fn field(queue: usize, word: usize) -> usize {
    (TABLE_WORDS + queue * HEADER_WORDS + word) * 4
}
const fn slot(queue: usize, index: u32) -> usize {
    QUEUES + queue * QUEUE_BYTES + (index % DEPTH) as usize * 4
}

impl<D: DmaBuffer> Queues<D> {
    /// Lay the rings out (`init_queues()`). The GMU will see `mem` at `va`.
    pub fn new(mut mem: D, va: u32) -> core::result::Result<Self, (crate::Error, D)> {
        if mem.len() < BYTES || !mem.bus_addr().is_aligned(0x1000) {
            let have = mem.len();
            return Err((Invalid::Buffer { need: BYTES, have }.into(), mem));
        }
        mem.zero(0, BYTES);
        let table = [
            0,
            (TABLE_WORDS + HEADERS * HEADER_WORDS) as u32,
            TABLE_WORDS as u32,
            HEADER_WORDS as u32,
            3,
            3,
        ];
        for (i, w) in table.into_iter().enumerate() {
            mem.write_u32_le(i * 4, w);
        }
        // `HFI_CMD_PRI`, `HFI_MSG_PRI`, `HFI_DBG_PRI`.
        for (q, priority) in [10u32, 10, 40].into_iter().enumerate() {
            mem.write_u32_le(field(q, 0), 1);
            mem.write_u32_le(field(q, START), va + slot(q, 0) as u32);
            mem.write_u32_le(field(q, TYPE), q as u32 | priority << 8);
            mem.write_u32_le(field(q, SIZE), DEPTH);
        }
        mem.sync_for_device(0, BYTES);
        Ok(Self {
            mem,
            seq: 0,
            mine: [0; 3],
        })
    }

    /// Empty the rings. The GMU must be in reset (`a6xx_hfi_stop()`).
    pub fn reset(&mut self) {
        self.mine = [0; 3];
        for q in 0..3 {
            self.mem.write_u32_le(field(q, READ), 0);
            self.mem.write_u32_le(field(q, WRITE), 0);
            self.mem.sync_for_device(field(q, READ), 8);
        }
    }

    /// Where they are.
    #[must_use]
    pub fn memory(&self) -> &D {
        &self.mem
    }

    /// Give the memory back.
    #[must_use]
    pub fn into_buffer(self) -> D {
        self.mem
    }

    /// The other side's index.
    fn theirs(&self, queue: usize, word: usize) -> Result<u32> {
        let at = field(queue, word);
        self.mem.sync_for_cpu(at, 4);
        let index = self.mem.read_u32_le(at);
        // Messages start at multiples of four.
        if index >= DEPTH || !index.is_multiple_of(4) {
            return Err(Fault::MessageQueue { index }.into());
        }
        Ok(index)
    }

    /// Put a request in the ring and return its header, by which its answer
    /// names it. The GMU does not know of it before the doorbell.
    pub fn send<B: Barrier + ?Sized>(&mut self, b: &B, message: &Message) -> Result<u32> {
        let read = self.theirs(COMMANDS, READ)?;
        let write = self.mine[COMMANDS];
        let need = u32::from(message.len).next_multiple_of(4);
        let free = DEPTH - (write + DEPTH - read) % DEPTH;
        if free <= need {
            return Err(Fault::MessageQueue { index: read }.into());
        }
        self.seq = self.seq.wrapping_add(1);
        let header = header(message.id, message.len, self.seq);
        for i in 0..need {
            let word = match i {
                0 => header,
                i if i < u32::from(message.len) => message.words[i as usize],
                _ => PADDING,
            };
            let at = slot(COMMANDS, write + i);
            self.mem.write_u32_le(at, word);
            self.mem.sync_for_device(at, 4);
        }
        // The message before the index that announces it.
        b.fence(Fence::DmaWrite);
        let next = (write + need) % DEPTH;
        self.mine[COMMANDS] = next;
        self.mem.write_u32_le(field(COMMANDS, WRITE), next);
        self.mem.sync_for_device(field(COMMANDS, WRITE), 4);
        // And that before the doorbell.
        b.fence(Fence::DmaWrite);
        Ok(header)
    }

    /// The next message for the caller of a request.
    pub fn receive<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Incoming>> {
        self.take(b, MESSAGES)
    }

    /// The next message for the log.
    pub fn trace<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Incoming>> {
        self.take(b, TRACE)
    }

    /// `gen8_hfi_queue_read()`.
    fn take<B: Barrier + ?Sized>(&mut self, b: &B, queue: usize) -> Result<Option<Incoming>> {
        let write = self.theirs(queue, WRITE)?;
        let read = self.mine[queue];
        if read == write {
            return Ok(None);
        }
        // The index before the message it announces.
        b.fence(Fence::DmaRead);
        let word = |i: u32| {
            let at = slot(queue, read + i);
            self.mem.sync_for_cpu(at, 4);
            self.mem.read_u32_le(at)
        };
        let header = word(0);
        let len = header >> 8 & 0xff;
        let there = (write + DEPTH - read) % DEPTH;
        let aligned = len.next_multiple_of(4);
        if len == 0 || len as usize > LONGEST_REPLY || aligned > there {
            return Err(Fault::MessageQueue { index: read }.into());
        }
        // A word that the message does not have reads as 0.
        let word = |i: u32| if i < len { word(i) } else { 0 };
        let incoming = match (header >> 16 & 7, header as u8) {
            (1, _) => Incoming::Ack(Ack {
                request: word(1),
                result: word(2),
                error: word(3),
            }),
            (_, id::ERROR) => Incoming::Error { code: word(1) },
            (_, id::DEBUG) => Incoming::Debug {
                kind: word(1),
                time: word(2),
                data: word(3),
            },
            (_, id) => Incoming::Other { id },
        };
        // The message has been read before its place is given away.
        b.fence(Fence::Full);
        let next = (read + aligned) % DEPTH;
        self.mine[queue] = next;
        self.mem.write_u32_le(field(queue, READ), next);
        self.mem.sync_for_device(field(queue, READ), 4);
        // The GMU learns of the room before it is asked for anything else.
        b.fence(Fence::DmaWrite);
        Ok(Some(incoming))
    }
}

impl Ack {
    /// Does it answer the request with this header?
    #[must_use]
    pub const fn answers(&self, header: u32) -> bool {
        name(self.request) == name(header)
    }

    /// Success, for messages whose result is an error code
    /// (`gen8_hfi_send_generic_req()`).
    pub fn done(&self) -> Result<u32> {
        if self.result == 0 {
            Ok(0)
        } else {
            Err(self.refused())
        }
    }

    /// Success, for messages whose answer has an error code of its own if
    /// the protocol is new enough (`gen8_hfi_send_generic_req_v5()`).
    pub fn value(&self, minor: u32) -> Result<u32> {
        if minor <= 4 {
            return self.done();
        }
        match self.error {
            0 => Ok(self.result),
            // `GMU_ERROR_NO_ENTRY`.
            8 => Err(crate::Unsupported::Message {
                id: self.request as u8,
            }
            .into()),
            _ => Err(self.refused()),
        }
    }

    fn refused(&self) -> crate::Error {
        Fault::Refused {
            id: self.request as u8,
            result: self.result,
            error: self.error,
        }
        .into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::dma::HostDma;
    use hw::{BusAddr, NopHal};
    use proptest::prelude::*;
    extern crate std;
    use std::vec::Vec;

    fn queues() -> Queues<HostDma<Vec<u8>>> {
        Queues::new(
            HostDma::new(std::vec![0; BYTES], BusAddr(0x1000)),
            0x6000_4000,
        )
        .unwrap()
    }

    /// The GMU's side of a queue.
    fn put(q: &mut Queues<HostDma<Vec<u8>>>, queue: usize, words: &[u32]) {
        let mut at = q.mem.read_u32_le(field(queue, WRITE));
        for i in 0..words.len().next_multiple_of(4) {
            let w = words.get(i).copied().unwrap_or(PADDING);
            q.mem.write_u32_le(slot(queue, at), w);
            at = (at + 1) % DEPTH;
        }
        q.mem.write_u32_le(field(queue, WRITE), at);
    }

    #[test]
    fn the_layout_is_the_vendors() {
        assert_eq!((QUEUES, field(0, 0), field(16, WRITE)), (848, 24, 836));
        let q = queues();
        let words: Vec<_> = (0..18).map(|i| q.mem.read_u32_le(i * 4)).collect();
        assert_eq!(words[..6], [0, 210, 6, 12, 3, 3]);
        assert_eq!(words[6..10], [1, 0x6000_4350, 0xa00, 1024]);
        assert_eq!(q.mem.read_u32_le(field(2, START)), 0x6000_6350);
        assert_eq!(q.mem.read_u32_le(field(2, TYPE)), 0x2802);
    }

    #[test]
    fn a_request_and_its_answer() {
        let (mut q, b) = (queues(), NopHal);
        let h = q.send(&b, &Message::feature(9, 0x1680)).unwrap();
        assert_eq!(h, 0x0010_040b);
        let sent: Vec<_> = (0..4).map(|i| q.mem.read_u32_le(slot(0, i))).collect();
        assert_eq!(sent, [h, 9, 1, 0x1680]);
        assert_eq!(q.receive(&b).unwrap(), None);
        put(&mut q, MESSAGES, &[0x0001_0400, h | 1 << 19, 7, 0]);
        let Some(Incoming::Ack(a)) = q.receive(&b).unwrap() else {
            panic!()
        };
        assert!(a.answers(h) && !a.answers(h + (1 << 20)));
        assert_eq!(a.value(5), Ok(7));
        assert!(a.value(4).is_err());
        put(&mut q, MESSAGES, &[0x0000_0264, 0xdead]);
        assert_eq!(
            q.receive(&b).unwrap(),
            Some(Incoming::Error { code: 0xdead })
        );
        assert_eq!(q.receive(&b).unwrap(), None);
    }

    #[test]
    fn a_broken_ring_is_a_fault() {
        let b = NopHal;
        for (write, header) in [(1024, 0), (3, 0), (4, 0), (4, 0x0500), (64, 0x2400)] {
            let mut q = queues();
            q.mem.write_u32_le(slot(MESSAGES, 0), header);
            q.mem.write_u32_le(field(MESSAGES, WRITE), write);
            assert!(q.receive(&b).is_err(), "{write} {header:#x}");
        }
        // A GMU that does not read.
        let mut q = queues();
        let m = Message::new(id::BUS_TABLE).with(&[0; 159]);
        for _ in 0..6 {
            q.send(&b, &m).unwrap();
        }
        assert!(q.send(&b, &m).is_err());
    }

    proptest! {
        /// Whatever is in the memory: no panic, and the reader ends.
        #[test]
        fn any_memory(words in proptest::collection::vec((0..(BYTES / 4), any::<u32>()), 0..64), w in 0..1024u32) {
            let (mut q, b) = (queues(), NopHal);
            for (at, v) in words {
                q.mem.write_u32_le(at * 4, v);
            }
            q.mem.write_u32_le(field(MESSAGES, WRITE), w);
            for _ in 0..DEPTH {
                if !matches!(q.receive(&b), Ok(Some(_))) {
                    break;
                }
            }
            prop_assert!(!matches!(q.receive(&b), Ok(Some(_))));
        }

        #[test]
        fn messages_arrive_whole(sizes in proptest::collection::vec(0usize..159, 1..40)) {
            let (mut q, b) = (queues(), NopHal);
            for n in sizes {
                let body: Vec<u32> = (0..n as u32).collect();
                let at = q.mine[0];
                let h = q.send(&b, &Message::new(3).with(&body)).unwrap();
                prop_assert_eq!(q.mem.read_u32_le(slot(0, at)), h);
                for (i, w) in body.iter().enumerate() {
                    prop_assert_eq!(q.mem.read_u32_le(slot(0, at + 1 + i as u32)), *w);
                }
                let write = q.mem.read_u32_le(field(0, WRITE));
                q.mem.write_u32_le(field(0, READ), write);
            }
        }
    }
}
