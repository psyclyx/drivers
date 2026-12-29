//! Stimulus packet selection, access sizes and optional OST headers.
use crate::{Invalid, Result, Unsupported};
use coresight::TraceId;
use hw::{AmbaId, Bound, time::us};

/// Bytes per hardware stimulus port.
pub const STRIDE: usize = 256;
/// Stimulus port capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Caps {
    /// Number of hardware stimulus ports.
    pub ports: u32,
    /// Maximum data access in bytes.
    pub width: u8,
}

impl Caps {
    /// linux: stm_fundamental_data_size and stm_num_stimulus_port.
    pub fn decode(id: AmbaId, devid: u32, feature: u32) -> Result<Self> {
        if !matches!(id.0 & 0x000f_ffff, 0x000b_b962 | 0x000b_b963) {
            return Err(Unsupported::Identity.into());
        }
        let ports = match devid & 0x1ffff {
            0 => 32,
            x @ 1..=65536 => x,
            _ => return Err(Unsupported::Ports.into()),
        };
        Ok(Self {
            ports,
            width: if feature & 0xf000 == 0 { 4 } else { 8 },
        })
    }
}
/// Optional hardware event collection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Events {
    /// Hardware event bank selector.
    pub bank: u32,
    /// Enabled event lines in this bank.
    pub enable: u32,
    /// Enabled lines that also generate a trigger.
    pub triggers: u32,
}

/// Integration and session settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Unique source ID on the ATB.
    pub id: TraceId,
    /// Contiguous usable stimulus ports from zero.
    pub mapped_ports: u32,
    /// Repeated 32-port enable mask.
    pub enabled: u32,
    /// The stimulus mapping supports one 64-bit write.
    pub native64: bool,
    /// Hardware event routing.
    pub events: Option<Events>,
    /// Firmware AMBA identity override.
    pub identity: Option<AmbaId>,
    /// Bound for the final packet drain.
    pub idle: Bound,
}

impl Config {
    /// Default Linux stimulus configuration. For a QDSS binding that
    /// exposes only the first 32 channels, pass 32 as the mapped count.
    #[must_use]
    pub const fn new(id: TraceId, mapped_ports: u32) -> Self {
        Self {
            id,
            mapped_ports,
            enabled: u32::MAX,
            native64: false,
            events: None,
            identity: None,
            idle: Bound::new(us(100), us(1)),
        }
    }
    pub(crate) fn validate(self) -> Result<()> {
        if !(1..=65536).contains(&self.mapped_ports)
            || self
                .events
                .is_some_and(|e| e.enable == 0 || e.triggers & !e.enable != 0)
        {
            return Err(Invalid::Config.into());
        }
        Ok(())
    }
    /// Enabled control value, including timestamps.
    #[must_use]
    pub const fn control(self) -> u32 {
        ((self.id.get() as u32) << 16) | 3
    }
}
/// Delivery contract.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Timing {
    /// Bounded bus access with possible trace loss.
    Invariant,
    /// The port may stall to avoid losing trace.
    Guaranteed,
}

/// Trace destination and timing contract.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Port {
    /// Zero-based stimulus channel.
    pub channel: u16,
    /// Guaranteed or invariant delivery.
    pub timing: Timing,
}

impl Port {
    /// Default transaction timing.
    #[must_use]
    pub const fn new(channel: u16) -> Self {
        Self {
            channel,
            timing: Timing::Invariant,
        }
    }
    /// Access offset within the stimulus aperture. linux: stm_channel_off.
    #[must_use]
    pub const fn offset(self, packet: Packet) -> usize {
        let (kind, ts, marked) = match packet {
            Packet::Data {
                timestamped,
                marked,
            } => (0x98, timestamped, marked),
            Packet::Flag { timestamped } => (0xe8, timestamped, false),
            Packet::Trigger { timestamped } => (0xf8, timestamped, false),
        };
        let mask = (if ts { 8 } else { 0 })
            | (if marked { 16 } else { 0 })
            | (if matches!(self.timing, Timing::Guaranteed) {
                128
            } else {
                0
            });
        self.channel as usize * STRIDE + (kind & !mask)
    }
    /// Check the mapped range and the repeated enable mask.
    pub fn validate(self, ports: u32, enabled: u32) -> Result<()> {
        if u32::from(self.channel) >= ports || enabled & (1 << (self.channel & 31)) == 0 {
            return Err(Invalid::Port(self.channel).into());
        }
        Ok(())
    }
}
/// A single STP stimulus write.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Packet {
    /// A data fragment.
    Data {
        /// Request a timestamp on this fragment.
        timestamped: bool,
        /// Mark a record header.
        marked: bool,
    },
    /// End of a logical record.
    Flag {
        /// Request a timestamp.
        timestamped: bool,
    },
    /// Generate a stimulus trigger packet.
    Trigger {
        /// Request a timestamp.
        timestamped: bool,
    },
}
/// Largest whole access no larger than the payload or mapping width.
#[must_use]
pub fn width(len: usize, max: u8) -> usize {
    match len.min(usize::from(max)) {
        0 => 0,
        1 => 1,
        2..=3 => 2,
        4..=7 => 4,
        _ => 8,
    }
}
/// Caller-supplied OST record metadata.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Metadata {
    /// CPU number.
    pub cpu: u32,
    /// Scheduler timestamp.
    pub clock: u64,
    /// Thread group identifier.
    pub task: u64,
    /// Task name with zero padding.
    pub name: [u8; 16],
}

impl Metadata {
    /// linux: stm_trace_data_header, version 0.2 and magic 0x5953.
    #[must_use]
    pub fn bytes(&self) -> [u8; 40] {
        let mut bytes = [0; 40];
        bytes[..4].copy_from_slice(&[2, 0, 0x53, 0x59]);
        bytes[4..8].copy_from_slice(&self.cpu.to_le_bytes());
        bytes[8..16].copy_from_slice(&self.clock.to_le_bytes());
        bytes[16..24].copy_from_slice(&self.task.to_le_bytes());
        bytes[24..].copy_from_slice(&self.name);
        bytes
    }
}
/// Producer of a version 0.3 record. linux: enum ost_entity_type in p_ost.c.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Producer<'a> {
    /// Kernel trace events, preceded by the metadata without the task name.
    Ftrace(&'a Metadata),
    /// Diagnostic packets, which carry no metadata.
    Diag,
}

impl Producer<'_> {
    /// Entity number in the token.
    #[must_use]
    pub const fn entity(self) -> u8 {
        match self {
            Self::Ftrace(_) => 1,
            Self::Diag => 0xee,
        }
    }
    /// Data header, version 0.3 and magic 0x5953.
    #[must_use]
    pub fn bytes(self) -> Option<[u8; 24]> {
        let Self::Ftrace(m) = self else {
            return None;
        };
        let mut bytes = [0; 24];
        bytes[..4].copy_from_slice(&[3, 0, 0x53, 0x59]);
        bytes[4..8].copy_from_slice(&m.cpu.to_le_bytes());
        bytes[8..16].copy_from_slice(&m.clock.to_le_bytes());
        bytes[16..].copy_from_slice(&m.task.to_le_bytes());
        Some(bytes)
    }
}
/// linux: stm_trace_ost_header. Simple token with MIPI version 1.
#[must_use]
pub const fn header(entity: u8, protocol: u8) -> [u8; 4] {
    [16, 16, entity, protocol]
}
