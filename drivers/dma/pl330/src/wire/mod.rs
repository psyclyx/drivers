//! PL330 capabilities, execution state and channel instruction format.
//! linux: `drivers/dma/pl330.c` read_dmac_config, _state and _prepare_ccr.
mod encode;
use crate::{Invalid, Result, Unsupported, regs as r};
#[cfg(kani)]
pub(crate) use encode::{Burst, Writer, nest};
pub use encode::{Encoding, Program};
use hw::AmbaId;

hw::flags! {
    /// Hardware-specific request behavior.
    pub struct Quirks(u8){
        /// Skip DMAFLUSHP on affected peripherals.
        NO_FLUSHP = 0, "arm,pl330-broken-no-flushp";
        /// Issue a burst request even for one transfer.
        PERIPH_BURST = 1, "arm,pl330-periph-burst";
        /// Samsung TX uses DMAST followed by DMAFLUSHP. RX uses
        /// DMALDP without the initial DMAFLUSHP.
        SAMSUNG = 2, "samsung";
    }
}

/// A synthesized controller configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities {
    id: AmbaId,
    channels: u8,
    events: u8,
    requests: u8,
    width: u8,
    depth: u16,
    nonsecure: bool,
    event_mask: u32,
    request_mask: u32,
}
const fn bits(count: u8) -> u32 {
    if count >= 32 {
        u32::MAX
    } else {
        (1u32 << count) - 1
    }
}
impl Capabilities {
    /// Decode identity and configuration registers. CR3 and CR4 are
    /// event and peripheral security masks for a non-secure manager.
    pub fn decode(
        id: AmbaId,
        config: r::Config,
        data: r::Data,
        irq_ns: u32,
        peri_ns: u32,
    ) -> Result<Self> {
        if !id.matches(r::ID, r::ID_MASK) {
            return Err(Unsupported::Identity.into());
        }
        let channels = config.get(r::Config::NUM_CHANS) as u8 + 1;
        let events = config.get(r::Config::NUM_EVENTS) as u8 + 1;
        let requests = if config.is_set(r::Config::PERIPH_REQ_SET) {
            config.get(r::Config::NUM_PERIPH) as u8 + 1
        } else {
            0
        };
        let width = 1 << data.get(r::Data::WIDTH);
        let depth = data.get(r::Data::BUFF) as u16 + 1;
        let nonsecure = config.is_set(r::Config::BOOT_MAN_NS);
        let event_mask = bits(events) & if nonsecure { irq_ns } else { u32::MAX };
        let request_mask = bits(requests) & if nonsecure { peri_ns } else { u32::MAX };
        Ok(Self {
            id,
            channels,
            events,
            requests,
            width,
            depth,
            nonsecure,
            event_mask,
            request_mask,
        })
    }
    /// Peripheral identity including revision.
    #[must_use]
    pub const fn id(self) -> AmbaId {
        self.id
    }
    /// Channel thread count, one through eight.
    #[must_use]
    pub const fn channels(self) -> u8 {
        self.channels
    }
    /// Total event count.
    #[must_use]
    pub const fn events(self) -> u8 {
        self.events
    }
    /// Peripheral request count.
    #[must_use]
    pub const fn requests(self) -> u8 {
        self.requests
    }
    /// Data bus width in bytes.
    #[must_use]
    pub const fn width(self) -> u8 {
        self.width
    }
    /// FIFO depth in beats.
    #[must_use]
    pub const fn depth(self) -> u16 {
        self.depth
    }
    /// Whether new channel threads must be non-secure.
    #[must_use]
    pub const fn nonsecure(self) -> bool {
        self.nonsecure
    }
    /// Available interrupt events after security checks.
    #[must_use]
    pub const fn event_mask(self) -> u32 {
        self.event_mask
    }
    /// Available peripheral requests after security checks.
    #[must_use]
    pub const fn request_mask(self) -> u32 {
        self.request_mask
    }
    /// Available channel indices.
    #[must_use]
    pub const fn channel_mask(self) -> u8 {
        bits(self.channels) as u8
    }
    /// Maximum burst transfers per channel at the requested beat width.
    /// linux: get_burst_len.
    #[must_use]
    pub fn max_burst(self, width: u8) -> u8 {
        if !width.is_power_of_two() || width > self.width {
            return 0;
        }
        let beats = (u32::from(self.depth) / u32::from(self.channels)).max(1);
        (beats * u32::from(self.width) / u32::from(width)).min(16) as u8
    }
    /// Validate the supplied allocation.
    pub fn check(self, b: Binding) -> Result<()> {
        if b.channel >= self.channels {
            return Err(Invalid::Channel.into());
        }
        if b.event >= self.events
            || self.event_mask & (1 << b.event) == 0
            || b.request
                .is_some_and(|v| v >= self.requests || self.request_mask & (1 << v) == 0)
        {
            return Err(Invalid::Binding.into());
        }
        Ok(())
    }
}
/// Hardware resources exclusively assigned to a channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Binding {
    /// Physical channel thread index.
    pub channel: u8,
    /// DMASEV completion signal.
    pub event: u8,
    /// Peripheral request index. Leave empty for memory copies.
    pub request: Option<u8>,
}
/// Software state of a reserved channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Idle and reusable.
    Idle,
    /// Starting or interrupted while starting.
    Starting,
    /// Program published.
    Running,
    /// Finite event observed. Confirm thread stop before reuse.
    Complete,
    /// Waiting for the engine to quiesce.
    Stopping,
    /// Requires a stop.
    Failed,
}
/// Encodings in DS or CS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Thread {
    /// Stopped.
    Stopped = 0,
    /// Executing.
    Executing = 1,
    /// Instruction cache miss.
    CacheMiss = 2,
    /// Program counter update.
    Update = 3,
    /// Waiting for event.
    WaitEvent = 4,
    /// At a barrier.
    Barrier = 5,
    /// Queue busy.
    QueueBusy = 6,
    /// Waiting for a peripheral.
    WaitPeripheral = 7,
    /// Being killed.
    Killing = 8,
    /// Completing DMAEND.
    Completing = 9,
    /// Faulting while completing outstanding transfers.
    FaultCompleting = 14,
    /// Faulted.
    Faulting = 15,
}
impl Thread {
    /// Decode the state nibble.
    #[must_use]
    pub const fn decode(v: u32) -> Option<Self> {
        match v & 15 {
            0 => Some(Self::Stopped),
            1 => Some(Self::Executing),
            2 => Some(Self::CacheMiss),
            3 => Some(Self::Update),
            4 => Some(Self::WaitEvent),
            5 => Some(Self::Barrier),
            6 => Some(Self::QueueBusy),
            7 => Some(Self::WaitPeripheral),
            8 => Some(Self::Killing),
            9 => Some(Self::Completing),
            14 => Some(Self::FaultCompleting),
            15 => Some(Self::Faulting),
            _ => None,
        }
    }
}

/// DBGINST0 for a manager-issued DMAGO.
#[must_use]
pub const fn go(channel: u8, nonsecure: bool) -> r::Instruction {
    r::Instruction(0)
        .with(r::Instruction::OPCODE, 0xa0 | ((nonsecure as u32) << 1))
        .with(r::Instruction::OPERAND, (channel & 7) as u32)
}
/// DBGINST0 for DMAKILL on the manager or an individual channel.
#[must_use]
pub const fn kill(channel: Option<u8>) -> r::Instruction {
    let x = r::Instruction(0).with(r::Instruction::OPCODE, 1);
    match channel {
        Some(id) => x
            .with(r::Instruction::CHANNEL, 1)
            .with(r::Instruction::ID, id as u32),
        None => x,
    }
}
