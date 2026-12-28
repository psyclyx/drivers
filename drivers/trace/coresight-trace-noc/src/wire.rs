//! Fields of the control register. linux: coresight-trace-noc.h.
use crate::regs::{FLUSH_REQUEST, PORT_ENABLE};
use core::num::NonZeroU32;
use coresight::TraceId;

/// Where the packet fields are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// First version.
    V1,
    /// `qcom,trace-noc-v2`.
    V2,
}
impl Layout {
    const fn shift(self) -> u32 {
        matches!(self, Self::V2) as u32
    }
    /// Send a frequency packet. linux: TRACE_NOC_CTRL_FREQTSREQ.
    pub const fn frequency_request(self) -> u32 {
        1 << (5 + self.shift())
    }
    /// Flag packets carry a time stamp. linux: TRACE_NOC_CTRL_FLAGTYPE.
    pub const fn flag_type(self) -> u32 {
        1 << (7 + self.shift())
    }
    /// Frequency packets carry a time stamp. linux: TRACE_NOC_CTRL_FREQTYPE.
    pub const fn frequency_type(self) -> u32 {
        1 << (8 + self.shift())
    }
}
/// Packets that an aggregating NoC generates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Packets {
    /// Field positions.
    pub layout: Layout,
    /// Trace ID of these packets, reserved while the link is on.
    pub id: TraceId,
    /// Put time stamps in flag packets.
    pub flag_time: bool,
    /// Put time stamps in frequency packets.
    pub frequency_time: bool,
    /// Frequency to report. `None` leaves the register alone.
    pub frequency: Option<NonZeroU32>,
}
impl Packets {
    /// The settings Linux starts with. linux: trace_noc_init_default_data.
    pub const fn new(layout: Layout, id: TraceId) -> Self {
        Self {
            layout,
            id,
            flag_time: false,
            frequency_time: true,
            frequency: None,
        }
    }
    /// Control register of the open link.
    pub const fn control(&self, old: u32) -> u32 {
        let (flag, frequency) = (self.layout.flag_type(), self.layout.frequency_type());
        let mut v = self.idle(old) & !(flag | frequency) | PORT_ENABLE;
        if self.flag_time {
            v |= flag;
        }
        if self.frequency_time {
            v |= frequency;
        }
        v
    }
    /// Drop requests from a value read back, so that writing it does
    /// not repeat them.
    pub const fn idle(&self, old: u32) -> u32 {
        old & !(FLUSH_REQUEST | self.layout.frequency_request())
    }
    /// Fields that must read back as written.
    pub const fn stable(&self) -> u32 {
        PORT_ENABLE | self.layout.flag_type() | self.layout.frequency_type()
    }
}
/// What kind of trace NoC this is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Variant {
    /// `qcom,interconnect-trace-noc`: only passes trace on.
    Interconnect,
    /// Also generates packets.
    Aggregator(Packets),
}
