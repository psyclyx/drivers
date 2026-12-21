//! Mailbox geometry and DMA ownership.
use crate::{Invalid, Result};
use gcip::{extra, image::Target, kci, ring::Ring, uci, vii};
use hw::{
    BusAddr, Segment,
    time::{ms, us},
    wait::Bound,
};

/// Hardware and wire format of a register window.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(kani, derive(kani::Arbitrary))]
pub enum Port {
    /// DSP kernel control interface.
    DspKci,
    /// DSP user command interface.
    Uci,
    /// Dedicated DSP inter-IP fence notification interface.
    Iif,
    /// TPU kernel control interface.
    TpuKci,
    /// Standard TPU virtual interface.
    Vii,
}
impl Port {
    /// Processor which owns the device side of the queue.
    #[inline]
    pub const fn target(self) -> Target {
        match self {
            Self::DspKci | Self::Iif | Self::Uci => Target::Dsp,
            Self::TpuKci | Self::Vii => Target::Tpu,
        }
    }
    /// Whether this queue accepts kernel control packets.
    #[inline]
    pub const fn control(self) -> bool {
        matches!(self, Self::DspKci | Self::TpuKci)
    }
    /// Whether the device returns responses.
    #[inline]
    pub const fn duplex(self) -> bool {
        !matches!(self, Self::Iif)
    }
    /// Hardware queue wrap marker.
    #[inline]
    pub const fn wrap(self) -> u32 {
        match self.target() {
            Target::Dsp => Ring::DSP,
            Target::Tpu => Ring::TPU,
        }
    }
    /// Size of each command and response in bytes.
    #[inline]
    pub const fn strides(self) -> (usize, usize) {
        match self {
            Self::DspKci | Self::TpuKci => (kci::COMMAND, kci::RESPONSE),
            Self::Uci => (uci::COMMAND, uci::RESPONSE),
            Self::Iif => (uci::COMMAND, 0),
            Self::Vii => (vii::COMMAND, vii::RESPONSE),
        }
    }
    /// Linux waits from gxp-kci.h, gxp-mailbox.c, edgetpu-kci.c and
    /// edgetpu-ikv.h. The 50 microsecond cadence is a polling fallback.
    #[inline]
    pub const fn timeouts(self) -> Timeouts {
        let ms = match self {
            Self::DspKci => 1000,
            Self::Vii => 120_000,
            _ => 2000,
        };
        Timeouts {
            response: Bound::new(hw::time::ms(ms), us(50)),
            space: Bound::new(hw::time::ms(if ms > 2000 { 2000 } else { ms }), us(50)),
        }
    }
}

/// Bounded polling fallback. IRQ service needs no polling loop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Maximum time waiting to enqueue a kernel command.
    pub space: Bound,
    /// Maximum time waiting for a completion.
    pub response: Bound,
}

/// Requested queue configuration. Prefer the named constructors for
/// the firmware defaults. Smaller rings aid testing and restricted hosts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Protocol and hardware layout.
    pub port: Port,
    /// Command queue capacity.
    pub commands: u16,
    /// Response queue capacity, zero only on a simplex port.
    pub responses: u16,
    /// Supplementary UCI bytes reserved per outstanding client slot.
    /// Zero disables this path. Other ports require zero.
    pub extra: u16,
    /// Written to the Rio KCI version register before processor boot.
    pub version: u32,
    /// Polling fallback.
    pub timeouts: Timeouts,
}

impl Config {
    /// Equal command and response capacities, except on a simplex port.
    pub const fn new(port: Port, entries: u16) -> Self {
        Self {
            port,
            commands: entries,
            responses: if port.duplex() { entries } else { 0 },
            extra: 0,
            version: if matches!(port, Port::TpuKci) { 1 } else { 0 },
            timeouts: port.timeouts(),
        }
    }
    /// Default Callisto kernel control interface.
    pub const fn dsp_kci() -> Self {
        Self::new(Port::DspKci, 1024)
    }
    /// Default Callisto UCI with caller-sized supplementary objects.
    pub const fn uci(extra: u16) -> Self {
        Self {
            extra,
            ..Self::new(Port::Uci, 1024)
        }
    }
    /// Dedicated Callisto fence queue.
    pub const fn iif() -> Self {
        Self::new(Port::Iif, 256)
    }
    /// Default Rio kernel control interface.
    pub const fn tpu_kci() -> Self {
        Self::new(Port::TpuKci, 1023)
    }
    /// Standard Rio virtual interface with eight entries per client.
    pub const fn vii(clients: u8) -> Self {
        Self::new(Port::Vii, clients as u16 * 8)
    }

    /// Plan a DMA arena for `slots` concurrent user commands.
    /// Control requests use one serialized scratch area.
    pub fn layout(self, slots: usize) -> Result<Layout> {
        if slots == 0
            || slots > usize::from(self.commands)
            || self.port.duplex() != (self.responses != 0)
        {
            return Err(Invalid::Capacity.into());
        }
        if self.extra != 0
            && (self.port != Port::Uci
                || usize::from(self.extra) < extra::PREFIX
                || !self.extra.is_multiple_of(16))
        {
            return Err(Invalid::Capacity.into());
        }
        if self.version == u32::MAX || (self.port != Port::TpuKci && self.version != 0) {
            return Err(Invalid::Config.into());
        }
        for b in [self.timeouts.space, self.timeouts.response] {
            if b.limit > ms(0) && b.poll.is_zero() {
                return Err(Invalid::Config.into());
            }
        }
        let (cs, rs) = self.port.strides();
        let offset = if self.port.target() == Target::Dsp {
            ALIGN
        } else {
            0
        };
        let command = Queue::new(offset, self.commands, cs, self.port.wrap())?;
        let mut next = command.end();
        let response = if self.responses > 0 {
            let q = Queue::new(next, self.responses, rs, self.port.wrap())?;
            next = q.end();
            Some(q)
        } else {
            None
        };
        let stride = if self.port.control() {
            kci::USAGE
        } else {
            aligned(usize::from(self.extra))
        };
        // At most 32767 slots of at most 64 KiB and two small queues.
        let total = next + stride * if self.port.control() { 1 } else { slots };
        Ok(Layout {
            port: self.port,
            command,
            response,
            workspace: next,
            stride,
            total,
        })
    }
}
/// Shared cache-line granularity. Each ownership boundary starts on
/// a new line. Queue elements include no host-only padding.
pub(crate) const ALIGN: usize = 64;
const fn aligned(n: usize) -> usize {
    (n + ALIGN - 1) & !(ALIGN - 1)
}

/// Immutable location of one ring inside the DMA arena.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Queue {
    pub(crate) ring: Ring,
    pub(crate) offset: usize,
    pub(crate) stride: usize,
}
impl Queue {
    fn new(offset: usize, n: u16, stride: usize, wrap: u32) -> Result<Self> {
        let ring = Ring::new(u32::from(n), wrap).map_err(|_| Invalid::Capacity)?;
        Ok(Self {
            ring,
            offset,
            stride,
        })
    }
    /// Byte offset of the first entry.
    pub const fn offset(self) -> usize {
        self.offset
    }
    /// Number of usable entries.
    pub const fn entries(self) -> u32 {
        self.ring.entries()
    }
    /// Byte size of one entry.
    pub const fn stride(self) -> usize {
        self.stride
    }
    /// Unpadded ring size.
    pub const fn bytes(self) -> usize {
        self.ring.entries() as usize * self.stride
    }
    const fn end(self) -> usize {
        self.offset + aligned(self.bytes())
    }
    #[inline]
    pub(crate) fn slot(self, cursor: u32) -> usize {
        self.offset + (cursor & !self.ring.wrap()) as usize * self.stride
    }
}

/// Derived DMA allocation. Callisto descriptors occupy the first
/// 24 bytes. Rio publishes addresses directly through context registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub(crate) port: Port,
    pub(crate) command: Queue,
    pub(crate) response: Option<Queue>,
    pub(crate) workspace: usize,
    pub(crate) stride: usize,
    total: usize,
}
impl Layout {
    /// Required arena size.
    pub const fn bytes(self) -> usize {
        self.total
    }
    /// Required bus alignment of the arena.
    pub const fn alignment(self) -> usize {
        ALIGN
    }
    /// Command ring.
    pub const fn command(self) -> Queue {
        self.command
    }
    /// Response ring for bidirectional mailboxes.
    pub const fn response(self) -> Option<Queue> {
        self.response
    }
    /// Validate the DMA address and extent before publishing any bytes.
    /// Callisto's descriptor register and UCI object pointer are 32 bit.
    pub fn check(self, base: BusAddr, len: usize) -> Result<Segment> {
        let limit = if self.port.target() == Target::Dsp {
            1 << 32
        } else {
            1 << 36
        };
        if base.0 == 0
            || !base.is_aligned(ALIGN as u64)
            || len < self.total
            || base.0 > limit - self.total as u64
        {
            return Err(Invalid::Mapping.into());
        }
        Ok(Segment::new(base, self.total as u32))
    }
}
