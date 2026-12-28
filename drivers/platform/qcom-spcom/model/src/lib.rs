//! Simulated applications of the Secure Processor behind one channel.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use hw::{ByteSource, Kind};
use ipc::Packet;
use sim::Presence;
use std::collections::VecDeque;
/// Behavior of the next request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Keep the response until [`Model::release`].
    Hold,
    /// Answer without content.
    Empty,
    /// Fail the next link operation.
    Link(Kind),
}
/// One application that returns each request in reverse, or sends its own.
pub struct Model {
    /// Frames of the driver in order.
    pub received: Vec<Vec<u8>>,
    /// Attempts that find no receive buffer.
    pub busy: usize,
    /// Link operations so far.
    pub accesses: usize,
    /// Link generation.
    pub generation: Option<u64>,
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
            busy: 0,
            accesses: 0,
            generation: None,
            queue: VecDeque::new(),
            held: VecDeque::new(),
            fault: None,
            gone_at: None,
            present: Presence::new(0),
        }
    }
}
/// Compose a frame of the application.
#[must_use]
pub fn frame(number: u32, body: &[u8]) -> Vec<u8> {
    let mut f = vec![0; 4];
    f.extend(number.to_le_bytes());
    f.extend(body);
    f
}
/// The answer to one frame, None if it is malformed.
#[must_use]
pub fn answer(raw: &[u8]) -> Option<Vec<u8>> {
    if !(9..=276).contains(&raw.len()) || raw.u32_at(0) != 0 {
        return None;
    }
    let body: Vec<u8> = raw[8..].iter().rev().copied().collect();
    Some(frame(raw.u32_at(4), &body))
}
impl Model {
    /// Send a request of the application, or anything else.
    pub fn post(&mut self, raw: Vec<u8>) {
        self.queue.push_back(raw);
    }
    /// Affect the next request.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// Send the held responses now.
    pub fn release(&mut self) {
        self.queue.append(&mut self.held);
    }
    /// Remove the link at a one-based operation.
    pub fn vanish_at(&mut self, k: usize) {
        self.gone_at = Some(k);
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone_at == Some(self.accesses) {
            self.present.vanish();
        }
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        if let Some(Fault::Link(k)) = self.fault {
            self.fault = None;
            return Err(k);
        }
        Ok(())
    }
}
impl Packet for Model {
    type Error = Kind;
    fn generation(&self) -> Option<u64> {
        self.generation
    }
    fn try_send(&mut self, raw: &[u8]) -> Result<bool, Kind> {
        self.access()?;
        if self.busy != 0 {
            self.busy -= 1;
            return Ok(false);
        }
        self.received.push(raw.to_vec());
        let reply = answer(raw).ok_or(Kind::Invalid)?;
        match self.fault.take() {
            Some(Fault::Hold) => self.held.push_back(reply),
            Some(Fault::Empty) => self.queue.push_back(reply[..8].to_vec()),
            _ => self.queue.push_back(reply),
        }
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        let Some(front) = self.queue.front() else {
            return Ok(None);
        };
        dst.get_mut(..front.len())
            .ok_or(Kind::Invalid)?
            .copy_from_slice(front);
        Ok(self.queue.pop_front().map(|f| f.len()))
    }
}
/// The boot ROM's side of the measurement table: write what was measured.
#[must_use]
pub fn measured(slot: usize, cmac: [u32; 4]) -> [(usize, u32); 4] {
    core::array::from_fn(|i| (slot * 32 + 16 + i * 4, cmac[i]))
}
