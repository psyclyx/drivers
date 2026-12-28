//! Modem side of the SMEM mailbox.
//!
//! It lays out the item like a booting modem and uses its ends of the rings
//! byte by byte. The metadata lock is the TCSR model of `qcom-smem`.
#![forbid(unsafe_code)]
use hw::BusAddr;
pub use qcom_smem_model::{Fault, Model, ModelConfig, firmware};
use sim::Bus;
/// Bytes of the client map.
const MAP: usize = 80;
/// SMEM item of the mailbox.
const ITEM: u16 = 655;
/// A client number and the sizes of both rings, first the one from the modem.
#[derive(Clone, Copy, Debug)]
pub struct Client {
    /// Client number.
    pub id: u32,
    /// Bytes from the modem.
    pub read: u32,
    /// Bytes to the modem.
    pub write: u32,
}
/// Which ring of a client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    /// From the modem.
    In,
    /// To the modem.
    Out,
}
/// A record as the modem sees it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Record {
    /// Record type.
    pub kind: u16,
    /// Data bytes.
    pub data: Vec<u8>,
}
/// Modem ends of all rings.
#[derive(Clone, Debug)]
pub struct Peer {
    base: BusAddr,
    clients: Vec<Client>,
}
/// Bytes of an item for these clients.
pub fn image(clients: &[Client]) -> Vec<u8> {
    let mut words = vec![0xbeef_cafe, 1, clients.len() as u32];
    let mut at = MAP as u32;
    for c in clients {
        words.extend([c.id, at, c.read, c.write]);
        at += 16 + c.read + c.write;
    }
    words.resize(19, 0);
    words.push(0x0fed_0fed);
    let mut bytes: Vec<u8> = words.into_iter().flat_map(u32::to_le_bytes).collect();
    bytes.resize(at as usize, 0);
    bytes
}
impl Peer {
    /// Add the item to the partition at `partition` of the shared memory at
    /// `memory`. All rings start empty.
    pub fn boot(b: &mut Bus, memory: BusAddr, partition: usize, clients: &[Client]) -> Self {
        let bytes = image(clients);
        let at = firmware::uncached(b.region_mut(memory), partition, ITEM, &bytes, 0);
        Self {
            base: memory.offset(at as u64),
            clients: clients.to_vec(),
        }
    }
    /// Bus address of the item.
    pub const fn base(&self) -> BusAddr {
        self.base
    }
    /// Offset of the head index and size of one ring.
    fn ring(&self, client: usize, way: Way) -> (u64, u32) {
        let before: u32 = self.clients[..client]
            .iter()
            .map(|c| 16 + c.read + c.write)
            .sum();
        let c = self.clients[client];
        let at = MAP as u32 + before;
        match way {
            Way::In => (u64::from(at), c.read),
            Way::Out => (u64::from(at + 8 + c.read), c.write),
        }
    }
    /// Head and tail as stored.
    pub fn indices(&self, b: &Bus, client: usize, way: Way) -> (u32, u32) {
        let at = self.base.offset(self.ring(client, way).0);
        (b.read_u32_le(at), b.read_u32_le(at.offset(4)))
    }
    /// Overwrite head and tail.
    pub fn set_indices(&self, b: &mut Bus, client: usize, way: Way, head: u32, tail: u32) {
        let at = self.base.offset(self.ring(client, way).0);
        b.write_u32_le(at, head);
        b.write_u32_le(at.offset(4), tail);
    }
    /// Append raw bytes to a ring from the modem, without a space check.
    pub fn push(&self, b: &mut Bus, client: usize, bytes: &[u8]) {
        let (at, size) = self.ring(client, Way::In);
        let data = self.base.offset(at + 8);
        let (mut head, tail) = self.indices(b, client, Way::In);
        for v in bytes {
            b.write(data.offset(u64::from(head % size)), &[*v]);
            head = (head + 1) % size;
        }
        self.set_indices(b, client, Way::In, head, tail);
    }
    /// Send one record, with a time record before it if `ticks` is given.
    pub fn send(&self, b: &mut Bus, client: usize, ticks: Option<u64>, kind: u16, data: &[u8]) {
        let mut bytes = vec![];
        if let Some(t) = ticks {
            bytes.extend([0, 0, 12, 0]);
            bytes.extend(t.to_le_bytes());
        }
        bytes.extend(kind.to_le_bytes());
        bytes.extend((4 + data.len() as u16).to_le_bytes());
        bytes.extend(data);
        bytes.resize(bytes.len().next_multiple_of(4), 0);
        self.push(b, client, &bytes);
    }
    /// Take the next record sent to the modem. The modem reads whole words.
    pub fn take(&self, b: &mut Bus, client: usize) -> Option<Record> {
        let (at, size) = self.ring(client, Way::Out);
        let data = self.base.offset(at + 8);
        let (head, mut tail) = self.indices(b, client, Way::Out);
        assert!(head < size && head.is_multiple_of(4), "head {head:#x}");
        if head == tail {
            return None;
        }
        let mut word = || {
            assert_ne!(head, tail, "record cut short");
            let v = b.read_u32_le(data.offset(u64::from(tail)));
            tail = (tail + 4) % size;
            v
        };
        let header = word();
        let length = (header >> 16) as usize - 4;
        let mut bytes = vec![];
        while bytes.len() < length {
            bytes.extend(word().to_le_bytes());
        }
        assert!(bytes[length..].iter().all(|v| *v == 0), "dirty padding");
        bytes.truncate(length);
        self.set_indices(b, client, Way::Out, head, tail);
        Some(Record {
            kind: header as u16,
            data: bytes,
        })
    }
}
