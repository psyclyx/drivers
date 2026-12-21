//! Per-channel assignment and interrupt moderation. linux: gsi_channel_program,
//! gsi_evt_ring_program, ipa_gsi_setup_transfer_ring.
use crate::{
    Invalid, Result,
    regs::{ChannelContext as C, Qos},
};
/// Transfer direction and descriptor format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChannelKind {
    /// AP producer with GPI buffers and optional inline command chain.
    Transmit,
    /// AP producer reserved for immediate commands and fence traffic.
    Command,
    /// AP consumer with GPI buffers.
    Receive,
    /// AP consumer with GCI cookies and virtual event identifiers.
    Coalescing,
}

impl ChannelKind {
    /// IPA reads these buffers.
    pub const fn producer(self) -> bool {
        matches!(self, Self::Transmit | Self::Command)
    }
    /// Use the GCI descriptor layout.
    pub const fn coalesces(self) -> bool {
        matches!(self, Self::Coalescing)
    }
}
/// CH_C_QOS prefetch policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Prefetch {
    /// Use a prefetch buffer if available.
    Normal = 0,
    /// Use escape buffers only.
    Escape = 1,
    /// Adaptive prefetch.
    Smart = 2,
    /// Free prefetch.
    Free = 3,
}

/// One physical GSI channel assigned by the embedding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel {
    /// AP channel index.
    pub id: u8,
    /// Producer or consumer.
    pub kind: ChannelKind,
    /// Maximum TREs in a single transfer.
    pub tlvs: u8,
    /// Weighted round-robin weight.
    pub weight: u8,
    /// Prefetch policy.
    pub prefetch: Prefetch,
    /// Empty level threshold.
    pub threshold: u8,
    /// Downlink NLO channel.
    pub nlo: bool,
    /// Use explicit scratch limits from gsi_channel_program.
    pub outstanding: bool,
}

impl Channel {
    /// Mainline defaults. Endpoint assignments are external.
    #[must_use]
    pub const fn new(id: u8, kind: ChannelKind, tlvs: u8) -> Self {
        let command = matches!(kind, ChannelKind::Command);
        Self {
            id,
            kind,
            tlvs,
            weight: if command { 15 } else { 0 },
            prefetch: if command {
                Prefetch::Normal
            } else {
                Prefetch::Escape
            },
            threshold: 0,
            nlo: false,
            outstanding: true,
        }
    }
    /// Downstream policy. Firmware derives outstanding limits on GSI 2.x.
    #[must_use]
    pub const fn managed(mut self, prefetch: Prefetch, threshold: u8) -> Self {
        self.outstanding = false;
        if !matches!(self.kind, ChannelKind::Command) {
            self.weight = 1;
        }
        self.prefetch = prefetch;
        self.threshold = threshold;
        self
    }
    /// Check this assignment against a validated ring's descriptor count.
    pub const fn valid(self, count: u32) -> bool {
        self.id < 32
            && self.weight < 16
            && self.tlvs != 0
            && self.tlvs <= 64
            && count >= 2 * self.tlvs as u32 - 1
            && !(self.nlo && self.kind.producer())
    }
    /// Context 0 value for an attached event ring.
    pub fn context(self, event: u8) -> Result<u32> {
        if event >= 32 {
            return Err(Invalid::Index.into());
        }
        Ok(C(0)
            .with(C::PROTOCOL, if self.kind.coalesces() { 5 } else { 2 })
            .with(C::DIRECTION, u32::from(self.kind.producer()))
            .with(C::EVENT, u32::from(event))
            .with(C::SIZE, 16)
            .0)
    }
    /// Scheduling and byte doorbells.
    #[must_use]
    pub const fn qos(self) -> u32 {
        Qos(0)
            .with(Qos::WEIGHT, (self.weight & 15) as u32)
            .with(Qos::PREFETCH, self.prefetch as u32)
            .with(Qos::THRESHOLD, self.threshold as u32)
            .with(Qos::BYTES, 1)
            .0
    }
}
/// A wired AP interrupt and event ring shared by one queue group.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EventRing {
    /// AP event ring index.
    pub id: u8,
    /// Moderation window in 32 kHz ticks.
    pub ticks: u16,
    /// Event threshold.
    pub count: u8,
    /// Unmask IEOB when starting the group.
    pub enabled: bool,
}

impl EventRing {
    /// gsi_evt_ring_program defaults.
    pub const fn new(id: u8) -> Self {
        Self {
            id,
            ticks: 32,
            count: 1,
            enabled: true,
        }
    }
    /// EV_CH_E_CNTXT_8 value.
    pub const fn moderation(self) -> u32 {
        self.ticks as u32 | ((self.count as u32) << 16)
    }
}
