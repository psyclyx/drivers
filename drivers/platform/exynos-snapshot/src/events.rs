//! Layout and cursors for the DSS kevents block. Linux debug-snapshot-log.h,
//! debug-snapshot-log.c and debug-snapshot-built.c.
mod record;
use crate::{Invalid, Result, Unsupported, wire::CPUS};
use hw::{Barrier, DmaBuffer, Fence};
pub use record::Event;
/// Largest log entry (print_log including padding).
pub const MAX_RECORD: usize = 144;
/// Maximum frequency-domain count in the GS ABI.
pub const DOMAINS: usize = 32;
/// One independent cursor per CPU, domain or global queue.
const CURSORS: usize = 5 * CPUS + DOMAINS + 8;

/// DSS_LOG_*_ID in directory order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    /// Task switch.
    Task,
    /// Workqueue callback.
    Work,
    /// Idle state change.
    Idle,
    /// Suspend action.
    Suspend,
    /// Interrupt.
    Irq,
    /// High-resolution timer.
    Timer,
    /// Clock change.
    Clock,
    /// Power domain change.
    Pmu,
    /// Frequency request.
    Frequency,
    /// DVFS manager decision.
    Dm,
    /// Voltage change.
    Regulator,
    /// Thermal response.
    Thermal,
    /// ACPM event.
    Acpm,
    /// Kernel message.
    Print,
}

/// Event arrays in quick-dump directory order.
pub const KINDS: [Kind; 14] = [
    Kind::Task,
    Kind::Work,
    Kind::Idle,
    Kind::Suspend,
    Kind::Irq,
    Kind::Timer,
    Kind::Clock,
    Kind::Pmu,
    Kind::Frequency,
    Kind::Dm,
    Kind::Regulator,
    Kind::Thermal,
    Kind::Acpm,
    Kind::Print,
];
// struct dbg_snapshot_log puts hrtimer after dm.
const ORDER: [Kind; 14] = [
    Kind::Task,
    Kind::Work,
    Kind::Idle,
    Kind::Suspend,
    Kind::Irq,
    Kind::Clock,
    Kind::Pmu,
    Kind::Frequency,
    Kind::Dm,
    Kind::Timer,
    Kind::Regulator,
    Kind::Thermal,
    Kind::Acpm,
    Kind::Print,
];
#[derive(Clone, Copy)]
enum Shape {
    Cpu,
    Irq,
    Double,
    Global,
    Domain,
}
impl Kind {
    const fn spec(self) -> (&'static str, u8, Shape) {
        match self {
            Self::Task => ("task_log", 48, Shape::Cpu),
            Self::Work => ("work_log", 24, Shape::Cpu),
            Self::Idle => ("cpuidle_log", 32, Shape::Cpu),
            Self::Suspend => ("suspend_log", 40, Shape::Double),
            Self::Irq => ("irq_log", 40, Shape::Irq),
            Self::Timer => ("hrtimer_log", 40, Shape::Cpu),
            Self::Clock => ("clk_log", 40, Shape::Global),
            Self::Pmu => ("pmu_log", 32, Shape::Global),
            Self::Frequency => ("freq_log", 48, Shape::Domain),
            Self::Dm => ("dm_log", 40, Shape::Global),
            Self::Regulator => ("regulator_log", 56, Shape::Global),
            Self::Thermal => ("thermal_log", 48, Shape::Global),
            Self::Acpm => ("acpm_log", 32, Shape::Global),
            Self::Print => ("printk_log", 144, Shape::Double),
        }
    }
    /// Firmware type and array name.
    pub const fn name(self) -> &'static str {
        self.spec().0
    }
    /// Byte size of one padded log record.
    pub const fn stride(self) -> usize {
        self.spec().1 as usize
    }
    /// Bit in the event-enable mask.
    pub const fn bit(self) -> u16 {
        1 << (self as u8)
    }
}
/// All event types.
pub const ALL: u16 = (1 << KINDS.len()) - 1;
/// Homogeneous log array in a single reservation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Array {
    /// Byte offset of the first lane.
    pub offset: usize,
    /// CPU count, domain count or one.
    pub lanes: u8,
    /// Records per lane.
    pub depth: u16,
    /// Record size.
    pub stride: u8,
}

impl Array {
    /// Entire array size in bytes.
    pub const fn bytes(self) -> usize {
        self.lanes as usize * self.depth as usize * self.stride as usize
    }
    /// Byte offset of an existing record.
    #[inline]
    pub fn address(self, lane: u8, index: u16) -> Option<usize> {
        if lane >= self.lanes || index >= self.depth || self.stride == 0 {
            return None;
        }
        let n = usize::from(lane) * usize::from(self.depth) + usize::from(index);
        let stride = usize::from(self.stride);
        let start = n * stride;
        let end = start + stride;
        // Array can also be supplied by a client. Require that the full
        // record fits, including on a host with 32-bit offsets.
        if end > self.bytes() {
            return None;
        }
        self.offset.checked_add(end)?;
        Some(self.offset + start)
    }
}
/// Validated Kconfig dimensions. The CPU dimension is always DSS_NR_CPUS_ZUMA,
/// even on silicon with fewer populated cores.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Format {
    depth: u16,
    domains: u8,
    mask: u16,
}
impl Format {
    /// GS Kconfig defaults with all event producers selected.
    pub const ZUMA: Self = Self {
        depth: 1024,
        domains: 32,
        mask: ALL,
    };
    /// Use the firmware build dimensions. Disabled arrays still take space.
    pub fn new(depth: u16, domains: u8, mask: u16) -> Result<Self> {
        if !(256..=1024).contains(&depth) || !(4..=32).contains(&domains) || mask & !ALL != 0 {
            return Err(Unsupported::Layout.into());
        }
        Ok(Self {
            depth,
            domains,
            mask,
        })
    }
    /// Whether this event is enabled for publication.
    #[inline]
    pub const fn enabled(self, kind: Kind) -> bool {
        self.mask & kind.bit() != 0
    }
    fn shape(self, kind: Kind, offset: usize) -> Array {
        let (lanes, depth) = match kind.spec().2 {
            Shape::Cpu => (CPUS as u8, self.depth),
            Shape::Irq => (CPUS as u8, self.depth * 4),
            Shape::Domain => (self.domains, self.depth / 2),
            Shape::Global => (1, self.depth),
            Shape::Double => (1, self.depth * 2),
        };
        Array {
            offset,
            lanes,
            depth,
            stride: kind.spec().1,
        }
    }
    fn locate(self, kind: Kind) -> (Array, usize) {
        let mut cursor = 0;
        let mut offset = 0;
        for k in ORDER {
            if kind == k {
                break;
            }
            let a = self.shape(k, offset);
            offset += a.bytes();
            cursor += usize::from(a.lanes);
        }
        (self.shape(kind, offset), cursor)
    }
    /// Locate the complete structure in the running kernel's layout.
    pub fn array(self, kind: Kind) -> Array {
        self.locate(kind).0
    }
    /// Required reservation size, before any page padding.
    pub fn bytes(self) -> usize {
        let last = self.array(Kind::Print);
        last.offset + last.bytes()
    }
}
/// Host-private indices. Firmware consumes timestamps and records.
pub(crate) struct Cursors([u16; CURSORS]);
impl Cursors {
    pub(crate) const fn new() -> Self {
        Self([0; CURSORS])
    }
    #[inline]
    pub(crate) fn append(
        &mut self,
        h: &(impl Barrier + ?Sized),
        d: &mut impl DmaBuffer,
        format: Format,
        cpu: u8,
        time: u64,
        event: Event<'_>,
    ) -> Result<usize> {
        let kind = event.kind();
        if !format.enabled(kind) {
            return Err(Unsupported::Disabled.into());
        }
        let lane = event.lane(cpu);
        let (a, start) = format.locate(kind);
        if lane >= a.lanes {
            return Err(Invalid::Domain.into());
        }
        let next = &mut self.0[start + usize::from(lane)];
        let at = a.address(lane, *next).ok_or(Invalid::Size)?;
        let mut storage = [0; MAX_RECORD];
        let record = event.encode(cpu, time, &mut storage)?;
        d.write_bytes(at, record);
        d.sync_for_device(at, record.len());
        h.fence(Fence::DmaWrite);
        *next = if *next + 1 == a.depth { 0 } else { *next + 1 };
        Ok(at)
    }
}
