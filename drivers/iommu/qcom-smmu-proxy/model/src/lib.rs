//! Simulated trusted virtual machine behind one message queue.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::{ByteSource, Kind};
use ipc::Packet;
use sim::Presence;
use std::collections::{BTreeMap, VecDeque};
/// Behavior of the next request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Do the work, but keep the response until [`Model::release`].
    Hold,
    /// Refuse with this code.
    Refuse(i32),
    /// Refuse with the generic response.
    Generic(i32),
    /// Cut the response short.
    Short,
    /// Send an answer to nobody first.
    Stale,
    /// Fail the next queue operation.
    Queue(Kind),
}
/// The machine and its context banks.
pub struct Model {
    /// Requests in order.
    pub received: Vec<Vec<u8>>,
    /// Address, length and bank of each mapped parcel.
    pub mapped: BTreeMap<u32, (u64, u32)>,
    /// Machines named in the last map request, with their rights.
    pub access: Vec<(u16, u8)>,
    /// Banks whose stream IDs this machine has.
    pub acquired: [bool; 4],
    /// Attempts that find the queue full.
    pub busy: usize,
    /// Queue operations so far.
    pub accesses: usize,
    queue: VecDeque<Vec<u8>>,
    held: VecDeque<Vec<u8>>,
    fault: Option<Fault>,
    gone_at: Option<usize>,
    present: Presence,
}
impl Default for Model {
    fn default() -> Self {
        Self {
            received: Vec::new(),
            mapped: BTreeMap::new(),
            access: Vec::new(),
            acquired: [false; 4],
            busy: 0,
            accesses: 0,
            queue: VecDeque::new(),
            held: VecDeque::new(),
            fault: None,
            gone_at: None,
            present: Presence::new(0),
        }
    }
}
/// Compose a response.
#[must_use]
pub fn response(id: u32, status: i32, rest: &[u64]) -> Vec<u8> {
    let mut m = vec![];
    m.extend(id.to_le_bytes());
    m.extend((12 + 8 * rest.len() as u32).to_le_bytes());
    m.extend(status.to_le_bytes());
    m.extend(rest.iter().flat_map(|v| v.to_le_bytes()));
    m
}
impl Model {
    /// Length of every parcel.
    pub const LEN: u64 = 0x4000;
    /// Affect the next request.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// Send the held responses now.
    pub fn release(&mut self) {
        self.queue.append(&mut self.held);
    }
    /// Remove the queue at a one-based operation.
    pub fn vanish_at(&mut self, k: usize) {
        self.gone_at = Some(k);
    }
    fn operation(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone_at == Some(self.accesses) {
            self.present.vanish();
        }
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        if let Some(Fault::Queue(k)) = self.fault {
            self.fault = None;
            return Err(k);
        }
        Ok(())
    }
    fn answer(&mut self, raw: &[u8]) -> Vec<u8> {
        assert!(raw.len() >= 12 && raw.u32_at(4) as usize == raw.len());
        let (id, word) = (raw.u32_at(0), raw.u32_at(8));
        match self.fault {
            Some(Fault::Refuse(e)) => return response(id + 1, e, &[]),
            Some(Fault::Generic(e)) => return response(4, e, &[]),
            _ => {}
        }
        match id {
            0 => {
                let bank = raw.u32_at(12);
                let n = raw.u32_at(16) as usize;
                assert_eq!(raw.len(), 20 + 4 * n);
                if bank > 3 {
                    return response(1, -22, &[]);
                }
                self.access = (0..n)
                    .map(|i| raw.u32_at(20 + 4 * i))
                    .map(|v| (v as u16, (v >> 16) as u8))
                    .collect();
                let address = 0x1_0000_0000 + u64::from(word) * 0x10_0000;
                self.mapped.insert(word, (address, bank));
                self.acquired[bank as usize] = true;
                response(1, 0, &[address, Self::LEN])
            }
            2 => {
                assert_eq!(raw.len(), 12);
                let status = if self.mapped.remove(&word).is_some() {
                    0
                } else {
                    -22
                };
                response(3, status, &[])
            }
            5 => {
                assert_eq!(raw.len(), 16);
                match (self.acquired.get_mut(word as usize), raw.u32_at(12)) {
                    (Some(a), d @ 0..=1) => {
                        *a = d == 0;
                        response(6, 0, &[])
                    }
                    _ => response(6, -34, &[]),
                }
            }
            _ => response(4, -22, &[]),
        }
    }
}
impl Packet for Model {
    type Error = Kind;
    fn try_send(&mut self, raw: &[u8]) -> Result<bool, Kind> {
        self.operation()?;
        if self.busy != 0 {
            self.busy -= 1;
            return Ok(false);
        }
        self.received.push(raw.to_vec());
        let mut reply = self.answer(raw);
        match self.fault.take() {
            Some(Fault::Hold) => self.held.push_back(reply),
            f => {
                if f == Some(Fault::Short) {
                    reply.truncate(8);
                }
                if f == Some(Fault::Stale) {
                    self.queue.push_back(response(3, 0, &[]));
                }
                self.queue.push_back(reply);
            }
        }
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.operation()?;
        let Some(front) = self.queue.front() else {
            return Ok(None);
        };
        dst.get_mut(..front.len())
            .ok_or(Kind::Invalid)?
            .copy_from_slice(front);
        Ok(self.queue.pop_front().map(|f| f.len()))
    }
}
