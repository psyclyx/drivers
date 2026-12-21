//! Little-endian SMQ v1 halves. Each side owns one state block and its
//! descriptor array. The final 32-bit cursor or magic publishes a change.
use super::{BAD, BLOCK, CONFIG, Result};
use hw::{Barrier, DmaBuffer, Fence};

pub(super) const PRODUCER: u32 = 0xff00_ff01;
pub(super) const CONSUMER: u32 = 0xff00_ff02;
const VERSION: u8 = 1;
const HEADER: usize = 8;
const STATE: usize = 16;
const NODE: usize = 4;
pub(super) const SENT: usize = 8;
pub(super) const FREE: usize = 12;

/// One interval of whole payload blocks.
#[derive(Clone, Copy, Debug)]
pub(super) struct Span {
    pub start: usize,
    pub count: usize,
}

impl Span {
    pub(super) fn decode(word: u32, blocks: usize) -> Result<Self> {
        let start = usize::from(word as u16);
        let count = (word >> 16) as usize;
        if count == 0 || start >= blocks || count > blocks - start {
            return Err(BAD);
        }
        Ok(Self { start, count })
    }
    pub(super) const fn encode(self) -> u32 {
        (self.count as u32) << 16 | self.start as u32
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Half {
    pub header: usize,
    pub data: usize,
    pub producer: usize,
    pub consumer: usize,
    pub count: usize,
}

impl Half {
    pub(super) fn pair(bytes: usize) -> Result<[Self; 2]> {
        if !bytes.is_multiple_of(16) {
            return Err(CONFIG);
        }
        let size = bytes / 2;
        let count = size.saturating_sub(HEADER + 2 * STATE) / (BLOCK + 2 * NODE);
        if !(2..usize::from(u16::MAX)).contains(&count) {
            return Err(CONFIG);
        }
        Ok([0, size].map(|header| {
            let data = header + HEADER;
            let producer = data + count * BLOCK;
            let consumer = producer + STATE + count * NODE;
            Self {
                header,
                data,
                producer,
                consumer,
                count,
            }
        }))
    }

    pub(super) fn next(self, index: usize) -> usize {
        if index + 1 == self.count {
            0
        } else {
            index + 1
        }
    }

    pub(super) fn cursor(self, mem: &impl DmaBuffer, at: usize) -> Result<usize> {
        let index = read(mem, at) as usize;
        if index >= self.count {
            return Err(BAD);
        }
        Ok(index)
    }
    pub(super) fn ready(
        self,
        mem: &impl DmaBuffer,
        h: &(impl Barrier + ?Sized),
        producer: bool,
    ) -> Result<Option<u32>> {
        let (owner, tag, version) = if producer {
            (self.producer, PRODUCER, self.header)
        } else {
            (self.consumer, CONSUMER, self.header + 1)
        };
        let init = read(mem, owner);
        if init == 0 {
            return Ok(None);
        }
        h.fence(Fence::DmaRead);
        mem.sync_for_cpu(version, 1);
        if init != tag || mem.read_u8(version) != VERSION {
            return Err(BAD);
        }
        Ok(Some(read(mem, owner + 4)))
    }

    pub(super) fn initialize(
        self,
        mem: &mut impl DmaBuffer,
        h: &(impl Barrier + ?Sized),
        producer: bool,
        epoch: u32,
    ) {
        let (owner, tag, version) = if producer {
            (self.producer, PRODUCER, self.header)
        } else {
            (self.consumer, CONSUMER, self.header + 1)
        };
        publish(mem, h, owner, 0);
        h.fence(Fence::DmaWrite);
        mem.write_u8(version, VERSION);
        mem.sync_for_device(version, 1);
        mem.write_u32_le(owner + 4, epoch);
        mem.zero(owner + SENT, 8);
        for i in 0..self.count {
            mem.write_u32_le(node(owner, i), u32::from(u16::MAX));
        }
        mem.sync_for_device(owner + 4, STATE - 4 + NODE * self.count);
        publish(mem, h, owner, tag);
    }
}

pub(super) const fn node(base: usize, i: usize) -> usize {
    base + STATE + NODE * i
}

pub(super) fn read(mem: &impl DmaBuffer, addr: usize) -> u32 {
    mem.sync_for_cpu(addr, 4);
    mem.read_u32_le(addr)
}

pub(super) fn write(mem: &mut impl DmaBuffer, addr: usize, value: u32) {
    mem.write_u32_le(addr, value);
    mem.sync_for_device(addr, 4);
}

pub(super) fn publish(
    mem: &mut impl DmaBuffer,
    h: &(impl Barrier + ?Sized),
    addr: usize,
    value: u32,
) {
    h.fence(Fence::DmaWrite);
    write(mem, addr, value);
}

#[cfg(kani)]
#[kani::proof]
fn bounded_halves() {
    let bytes = kani::any();
    if let Ok([tx, rx]) = Half::pair(bytes) {
        assert!(tx.count == rx.count && tx.count >= 2);
        assert!(tx.data + tx.count * BLOCK == tx.producer);
        assert!(node(tx.consumer, tx.count) <= rx.header);
        assert!(node(rx.consumer, rx.count) <= bytes);
        assert!(rx.header % 8 == 0);
    }
}

#[cfg(kani)]
#[kani::proof]
fn spans_stay_in_payload() {
    let blocks = usize::from(kani::any::<u16>());
    let word = kani::any();
    if let Ok(span) = Span::decode(word, blocks) {
        assert!(span.encode() == word);
        assert!(span.count > 0 && span.start + span.count <= blocks);
    }
}
