//! Standard virtual interface (VII) packets for the TPU.
//!
//! linux: edgetpu.h edgetpu_vii_command, edgetpu_vii_response,
//! edgetpu-vii-packet.c. Firmware and the runtime agree on the
//! opcode, descriptor flags, QoS class and cluster conventions.
use crate::{Error, Result, kci::Dma};
use hw::{ByteSource, Segment};

/// Standard command packet size.
pub const COMMAND: usize = 48;
/// Standard response packet size.
pub const RESPONSE: usize = 24;
/// Number of priority levels. Zero has highest priority.
pub const PRIORITIES: u8 = 12;
/// Maximum input or output fences per host submission.
pub const FENCES: usize = 64;

/// A client operation with routing supplied by the runtime.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Command {
    /// Command opcode.
    pub code: u16,
    /// Scheduling priority.
    pub priority: u8,
    /// Payload already mapped in the client address space.
    pub buffers: Option<Segment>,
    /// Runtime-specific DMA flags.
    pub flags: u32,
    /// Quality of service class.
    pub qos: u8,
    /// Eligible cluster mask.
    pub clusters: u8,
    /// Serialize operations sharing the same client, priority and QoS class.
    pub atomic: bool,
}

impl Command {
    /// Build a command using only the host-supplied identity fields.
    /// The client address space must remain valid through completion.
    #[inline]
    pub fn encode(self, sequence: u64, client: u32) -> Result<[u8; COMMAND]> {
        if sequence == 0 || self.priority >= PRIORITIES {
            return Err(Error::Value);
        }
        let dma = match self.buffers {
            Some(s) => Dma::memory(s, self.flags)?,
            None => Dma::values(0, self.flags),
        };
        let mut b = [0; COMMAND];
        b[..8].copy_from_slice(&sequence.to_le_bytes());
        b[8..10].copy_from_slice(&self.code.to_le_bytes());
        b[10] = self.priority;
        b[16..32].copy_from_slice(&dma.bytes());
        b[40..44].copy_from_slice(&client.to_le_bytes());
        b[44] = self.qos;
        b[45] = self.clusters;
        b[46] = u8::from(self.atomic);
        Ok(b)
    }
}

/// Raw VII completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Response {
    /// Host sequence.
    pub sequence: u64,
    /// Client identifier.
    pub client: u32,
    /// Completion code.
    pub code: u16,
    /// Servicing cluster, or -1 when unavailable.
    pub cluster: i8,
    /// Return value.
    pub value: u64,
}

impl Response {
    /// Extract one result including unknown completion codes.
    #[inline]
    pub fn parse(b: &[u8; RESPONSE]) -> Self {
        Self {
            sequence: b.u64_at(0),
            code: b.u16_at(8),
            cluster: i8::from_le_bytes([b[10]]),
            client: b.u32_at(12),
            value: b.u64_at(16),
        }
    }
}
