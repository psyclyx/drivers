//! DSP user commands, wakelocks and inter-IP fence notifications.
//!
//! linux: gxp-uci.h, gxp_uci_push_cmd, gxp_iif_send_unblock_notification.
//! The runtime owns the opaque payload. Only the host may assign a
//! client, sequence and address for [additional information](crate::extra).
use crate::{Error, Result};
use hw::{ByteSource, Segment};

/// Bytes per command including the common header.
pub const COMMAND: usize = 64;
/// Bytes per response.
pub const RESPONSE: usize = 32;
/// The caller supplies this many runtime-specific command bytes.
pub const OPAQUE: usize = 48;

/// UCI command class.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Submit work to a virtual device.
    Core = 0,
    /// Change power votes without submitting work.
    Null = 1,
    /// Report an inter-IP fence becoming signalled.
    Unblock = 2,
}
impl Kind {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u8) -> Option<Self> {
        Some(match value {
            0 => Self::Core,
            1 => Self::Null,
            2 => Self::Unblock,
            _ => return None,
        })
    }
}

/// Power votes in a DSP or null command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Power {
    /// DSP operating point.
    pub dsp: u8,
    /// Memory operating point.
    pub memory: u8,
}

/// Runtime payload before the host fills in the common header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Command {
    /// Command class.
    pub kind: Kind,
    /// Runtime-defined parameters.
    pub opaque: [u8; OPAQUE],
}

impl Command {
    /// Describe a command already mapped in the client address space.
    /// A separate authority must check the mapping and core grant.
    #[inline]
    pub fn core(descriptor: Segment, cores: u8, power: Power) -> Result<Self> {
        if cores == 0 {
            return Err(Error::Value);
        }
        let dma = crate::kci::Dma::memory(descriptor, 0)?;
        let mut opaque = [0; OPAQUE];
        opaque[..8].copy_from_slice(&dma.address.to_le_bytes());
        opaque[8..12].copy_from_slice(&dma.size.to_le_bytes());
        opaque[12] = cores;
        opaque[13] = power.dsp;
        opaque[14] = power.memory;
        Ok(Self {
            kind: Kind::Core,
            opaque,
        })
    }
    /// A null command requesting power votes only.
    #[inline]
    pub const fn wakelock(power: Power) -> Self {
        let mut opaque = [0; OPAQUE];
        opaque[0] = power.dsp;
        opaque[1] = power.memory;
        Self {
            kind: Kind::Null,
            opaque,
        }
    }
    /// Encode a client command. The supplementary object must fit in
    /// the firmware's 32-bit address space and use `extra::Additional` layout.
    #[inline]
    pub fn encode(
        self,
        sequence: u32,
        client: u32,
        extra: Option<Segment>,
    ) -> Result<[u8; COMMAND]> {
        if sequence == 0 || self.kind == Kind::Unblock {
            return Err(Error::Value);
        }
        let mut b = [0; COMMAND];
        b[..4].copy_from_slice(&sequence.to_le_bytes());
        if let Some(x) = extra {
            let addr = u32::try_from(x.addr.0).map_err(|_| Error::Address)?;
            if addr == 0 || x.end() > 1 << 32 {
                return Err(Error::Address);
            }
            if !x.addr.is_aligned(16) || x.len % 16 != 0 {
                return Err(Error::Alignment);
            }
            let size = u16::try_from(x.len).map_err(|_| Error::Size)?;
            if usize::from(size) < crate::extra::PREFIX {
                return Err(Error::Size);
            }
            b[4..8].copy_from_slice(&addr.to_le_bytes());
            b[14..16].copy_from_slice(&size.to_le_bytes());
        }
        b[8..12].copy_from_slice(&client.to_le_bytes());
        b[12] = self.kind as u8;
        b[16..].copy_from_slice(&self.opaque);
        Ok(b)
    }
}

/// An unblock notification has no client, descriptor or response.
/// Use sequence zero for the dedicated IIF queue. With a shared UCI
/// queue, use that queue's next sequence.
#[inline]
pub fn unblock(sequence: u32, id: u16) -> [u8; COMMAND] {
    let mut b = [0; COMMAND];
    b[..4].copy_from_slice(&sequence.to_le_bytes());
    b[12] = Kind::Unblock as u8;
    b[16..18].copy_from_slice(&id.to_le_bytes());
    b
}

/// DSP command result. The driver must match both identity fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Response {
    /// Echoed sequence in the larger response field.
    pub sequence: u64,
    /// Client identifier.
    pub client: u32,
    /// Raw completion code.
    pub code: u16,
    /// Runtime-defined results.
    pub opaque: [u8; 16],
}

impl Response {
    /// Extract a response while preserving unknown completion codes.
    #[inline]
    pub fn parse(b: &[u8; RESPONSE]) -> Self {
        Self {
            sequence: b.u64_at(0),
            client: b.u32_at(8),
            code: b.u16_at(12),
            opaque: b.array_at(16),
        }
    }
}
