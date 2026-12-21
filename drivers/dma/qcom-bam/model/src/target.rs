//! Device-side command port and streaming data endpoints.
use dma::bam::Flags;
use sim::Ctx;
use std::collections::{BTreeMap, VecDeque};

/// Actual length and boundary status of one producer writeback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Produced {
    /// Bytes initialized, no more than the posted capacity.
    pub bytes: usize,
    /// This fragment ends the current peripheral transfer.
    pub eot: bool,
}

/// A peripheral attached to one BAM. Register addresses use the low
/// 24 bits of the command bus. Unknown register operations fail the pipe.
pub trait Target {
    /// Read one peripheral register.
    fn read(&mut self, cx: &mut Ctx, addr: u32) -> Option<u32>;
    /// Masked write, returning false for an unsupported register.
    fn write(&mut self, cx: &mut Ctx, addr: u32, value: u32, mask: u32) -> bool;
    /// Accept an entire fragment from host memory. False signals
    /// backpressure. The transfer will be retried unchanged.
    fn consume(&mut self, cx: &mut Ctx, pipe: u8, data: &[u8], flags: Flags) -> bool;
    /// Supply a data fragment or return None while empty.
    fn produce(&mut self, cx: &mut Ctx, pipe: u8, dst: &mut [u8]) -> Option<Produced>;
}

/// Recorded peripheral input.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Fragment {
    /// Hardware pipe number.
    pub pipe: u8,
    /// Data bytes without command elements.
    pub data: Vec<u8>,
    /// Submitted flags.
    pub flags: Flags,
}
/// In-memory target recording command effects and data fragments.
#[derive(Default)]
pub struct Peripheral {
    /// Masked writes take effect here.
    pub registers: BTreeMap<u32, u32>,
    /// Consumer fragments in transfer order.
    pub received: Vec<Fragment>,
    /// Backpressure on the consumer.
    pub blocked: bool,
    output: VecDeque<VecDeque<u8>>,
}
impl Peripheral {
    /// Supply one output transfer, split among posted buffers as needed.
    pub fn send(&mut self, bytes: &[u8]) {
        self.output.push_back(bytes.iter().copied().collect());
    }
}
impl Target for Peripheral {
    fn read(&mut self, _: &mut Ctx, addr: u32) -> Option<u32> {
        Some(self.registers.get(&addr).copied().unwrap_or(0))
    }
    fn write(&mut self, _: &mut Ctx, addr: u32, value: u32, mask: u32) -> bool {
        let reg = self.registers.entry(addr).or_default();
        *reg = (*reg & !mask) | (value & mask);
        true
    }
    fn consume(&mut self, _: &mut Ctx, pipe: u8, data: &[u8], flags: Flags) -> bool {
        if self.blocked {
            return false;
        }
        self.received.push(Fragment {
            pipe,
            data: data.to_vec(),
            flags,
        });
        true
    }
    fn produce(&mut self, _: &mut Ctx, _: u8, dst: &mut [u8]) -> Option<Produced> {
        let packet = self.output.front_mut()?;
        let bytes = dst.len().min(packet.len());
        for (b, src) in dst.iter_mut().zip(packet.drain(..bytes)) {
            *b = src;
        }
        let eot = packet.is_empty();
        if eot {
            self.output.pop_front();
        }
        Some(Produced { bytes, eot })
    }
}
