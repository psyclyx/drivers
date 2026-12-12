//! Tracing adapters: wrap an effect, get a record per call.
//!
//! Each adapter is a type the embedder chooses at its construction site
//! (`Traced::new(bar0, "nvme0", &ring)` where it used to pass `bar0`). A
//! driver that is not handed one contains no tracing code at all; a
//! wrapped one costs the sink call per access.

use core::fmt;
use core::time::Duration;

use hw::event::Event;
use hw::hal::{Barrier, Clock, Diag, Sleep};
use hw::regmap::Width;
use hw::{BusAddr, DmaBuffer, Fence, Instant, Level, Mmio, PortIo};

use crate::record::{Dir, Dma, DmaOp, Io, Record, Tag};
use crate::sink::Sink;

/// A clock stuck at zero: the default for adapters that have no time
/// source of their own (records keep their order; give the adapter a
/// clock with `with_clock` to get times).
#[derive(Debug, Clone, Copy, Default)]
pub struct NoClock;

impl Clock for NoClock {
    #[inline(always)]
    fn now(&self) -> Instant {
        Instant::ZERO
    }
}

/// A register block (`Mmio`) or port range (`PortIo`) that records every
/// access into `S` under `tag`.
///
/// ```
/// use hw::{ArrayMmio, Mmio};
/// use probe::{CellRing, Traced, query};
///
/// let ring = CellRing::<16>::new();
/// let regs = ArrayMmio::<64>::new();
/// let m = Traced::new(&regs, "dev0", &ring);
/// m.write32(0x14, 1);
/// assert_eq!(m.read32(0x14), 1);
/// let mut buf = [probe::Stamped::EMPTY; 16];
/// let t = ring.snapshot(&mut buf);
/// assert_eq!(query::find_write(t, 0x14, |v| v == 1), Some(0));
/// ```
#[derive(Clone, Copy)]
pub struct Traced<M, S, C = NoClock> {
    inner: M,
    tag: Tag,
    sink: S,
    clock: C,
}

impl<M, S> Traced<M, S> {
    /// Wrap `inner`, recording into `sink` under `tag`, without timestamps.
    pub const fn new(inner: M, tag: Tag, sink: S) -> Self {
        Self {
            inner,
            tag,
            sink,
            clock: NoClock,
        }
    }
}

impl<M, S, C> Traced<M, S, C> {
    /// Stamp records with `clock`.
    pub fn with_clock<C2: Clock>(self, clock: C2) -> Traced<M, S, C2> {
        Traced {
            inner: self.inner,
            tag: self.tag,
            sink: self.sink,
            clock,
        }
    }
    /// The wrapped region.
    pub const fn inner(&self) -> &M {
        &self.inner
    }
    /// Unwrap.
    pub fn into_inner(self) -> M {
        self.inner
    }
    /// The tag.
    pub const fn tag(&self) -> Tag {
        self.tag
    }
}

impl<M, S: Sink, C: Clock> Traced<M, S, C> {
    #[inline]
    fn emit(&self, port: bool, dir: Dir, offset: usize, width: Width, value: u64) {
        let io = Io {
            tag: self.tag,
            dir,
            offset,
            width,
            value,
        };
        let r = if port {
            Record::Port(io)
        } else {
            Record::Mmio(io)
        };
        self.sink.record(self.clock.now(), &r);
    }
}

macro_rules! traced_mmio {
    ($($r:ident $w:ident $t:ty, $width:ident;)*) => {$(
        #[inline]
        fn $r(&self, offset: usize) -> $t {
            let v = self.inner.$r(offset);
            self.emit(false, Dir::Read, offset, Width::$width, v as u64);
            v
        }
        #[inline]
        fn $w(&self, offset: usize, value: $t) {
            self.emit(false, Dir::Write, offset, Width::$width, value as u64);
            self.inner.$w(offset, value);
        }
    )*};
}

impl<M: Mmio, S: Sink, C: Clock> Mmio for Traced<M, S, C> {
    traced_mmio! {
        read8 write8 u8, W8;
        read16 write16 u16, W16;
        read32 write32 u32, W32;
        read64 write64 u64, W64;
    }
}

macro_rules! traced_port {
    ($($r:ident $w:ident $t:ty, $width:ident;)*) => {$(
        #[inline]
        fn $r(&self, port: u16) -> $t {
            let v = self.inner.$r(port);
            self.emit(true, Dir::Read, port as usize, Width::$width, v as u64);
            v
        }
        #[inline]
        fn $w(&self, port: u16, value: $t) {
            self.emit(true, Dir::Write, port as usize, Width::$width, value as u64);
            self.inner.$w(port, value);
        }
    )*};
}

impl<P: PortIo, S: Sink, C: Clock> PortIo for Traced<P, S, C> {
    traced_port! {
        inb outb u8, W8;
        inw outw u16, W16;
        inl outl u32, W32;
    }
}

macro_rules! traced_config {
    ($($r:ident $w:ident $t:ty, $width:ident;)*) => {$(
        #[inline]
        fn $r(&self, offset: u16) -> $t {
            let v = self.0.inner.$r(offset);
            self.0.emit(false, Dir::Read, usize::from(offset), Width::$width, v as u64);
            v
        }
        #[inline]
        fn $w(&self, offset: u16, value: $t) {
            self.0.emit(false, Dir::Write, usize::from(offset), Width::$width, value as u64);
            self.0.inner.$w(offset, value);
        }
    )*};
}

/// Configuration space, traced: each access is a [`Record::Mmio`] at its
/// configuration-space offset under the wrapper's tag (`"cfg"`, say), so
/// `query`, `decode` and the fault adapters treat it like any register
/// block. Every width is forwarded as itself, so a narrow access stays
/// narrow in the trace. (A separate type from [`Traced`] so a call on it
/// never has to choose between `Mmio` and `PciConfig` methods.)
///
/// ```
/// use hw::PciConfig;
/// use hw::testing::ZeroConfig;
/// use probe::{CellRing, TracedConfig, query};
///
/// let ring = CellRing::<4>::new();
/// let cfg = TracedConfig::new(ZeroConfig, "cfg", &ring);
/// cfg.write16(0x04, 0x6);                 // PCI_COMMAND: memory + master
/// let mut buf = [probe::Stamped::EMPTY; 4];
/// assert_eq!(query::find_write(ring.snapshot(&mut buf), 0x04, |v| v == 6), Some(0));
/// ```
pub struct TracedConfig<P, S, C = NoClock>(Traced<P, S, C>);

impl<P, S> TracedConfig<P, S> {
    /// Wrap `inner`, recording into `sink` under `tag`, without timestamps.
    pub const fn new(inner: P, tag: Tag, sink: S) -> Self {
        Self(Traced::new(inner, tag, sink))
    }
}

impl<P, S, C> TracedConfig<P, S, C> {
    /// Stamp records with `clock`.
    pub fn with_clock<C2: Clock>(self, clock: C2) -> TracedConfig<P, S, C2> {
        TracedConfig(self.0.with_clock(clock))
    }
    /// The wrapped configuration space.
    pub const fn inner(&self) -> &P {
        self.0.inner()
    }
}

impl<P: hw::PciConfig, S: Sink, C: Clock> hw::PciConfig for TracedConfig<P, S, C> {
    traced_config! {
        read8 write8 u8, W8;
        read16 write16 u16, W16;
        read32 write32 u32, W32;
    }
}

/// A DMA buffer that records every CPU read, write and sync of it into
/// `S` under `tag`, with the range's bus address (what the sync and fence
/// auditors match on).
pub struct TracedDma<D, S, C = NoClock> {
    inner: D,
    tag: Tag,
    sink: S,
    clock: C,
}

impl<D, S> TracedDma<D, S> {
    /// Wrap `inner`, recording into `sink` under `tag`, without timestamps.
    pub const fn new(inner: D, tag: Tag, sink: S) -> Self {
        Self {
            inner,
            tag,
            sink,
            clock: NoClock,
        }
    }
}

impl<D, S, C> TracedDma<D, S, C> {
    /// Stamp records with `clock`.
    pub fn with_clock<C2: Clock>(self, clock: C2) -> TracedDma<D, S, C2> {
        TracedDma {
            inner: self.inner,
            tag: self.tag,
            sink: self.sink,
            clock,
        }
    }
    /// The wrapped buffer.
    pub const fn inner(&self) -> &D {
        &self.inner
    }
    /// Unwrap.
    pub fn into_inner(self) -> D {
        self.inner
    }
}

impl<D: DmaBuffer, S: Sink, C: Clock> TracedDma<D, S, C> {
    #[inline]
    fn emit(&self, op: DmaOp, offset: usize, len: usize, value: Option<u64>) {
        let r = Record::Dma(Dma {
            tag: self.tag,
            op,
            base: self.inner.bus_addr(),
            offset,
            len,
            value,
        });
        self.sink.record(self.clock.now(), &r);
    }
}

macro_rules! traced_dma {
    ($($r:ident $w:ident $t:ty;)*) => {$(
        #[inline]
        fn $r(&self, offset: usize) -> $t {
            let v = self.inner.$r(offset);
            self.emit(DmaOp::Read, offset, size_of::<$t>(), Some(v as u64));
            v
        }
        #[inline]
        fn $w(&mut self, offset: usize, v: $t) {
            self.emit(DmaOp::Write, offset, size_of::<$t>(), Some(v as u64));
            self.inner.$w(offset, v);
        }
    )*};
}

impl<D: DmaBuffer, S: Sink, C: Clock> DmaBuffer for TracedDma<D, S, C> {
    #[inline]
    fn bus_addr(&self) -> BusAddr {
        self.inner.bus_addr()
    }
    #[inline]
    fn len(&self) -> usize {
        self.inner.len()
    }
    #[inline]
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        self.inner.read_bytes(offset, dst);
        self.emit(DmaOp::Read, offset, dst.len(), Dma::small_value(dst));
    }
    #[inline]
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        self.emit(DmaOp::Write, offset, src.len(), Dma::small_value(src));
        self.inner.write_bytes(offset, src);
    }
    #[inline]
    fn sync_for_device(&self, offset: usize, len: usize) {
        self.emit(DmaOp::SyncForDevice, offset, len, None);
        self.inner.sync_for_device(offset, len);
    }
    #[inline]
    fn sync_for_cpu(&self, offset: usize, len: usize) {
        self.emit(DmaOp::SyncForCpu, offset, len, None);
        self.inner.sync_for_cpu(offset, len);
    }
    #[inline]
    fn zero(&mut self, offset: usize, len: usize) {
        self.emit(DmaOp::Write, offset, len, (len <= 8).then_some(0));
        self.inner.zero(offset, len);
    }
    traced_dma! {
        read_u8 write_u8 u8;
        read_u16_le write_u16_le u16;
        read_u32_le write_u32_le u32;
        read_u64_le write_u64_le u64;
    }
}

/// A [`Hal`](hw::Hal) that records fences, sleeps, events and log lines into `S`,
/// stamped with the wrapped clock, and forwards everything.
///
/// It turns events on (`events_enabled` is `true`) so every wait and
/// lifecycle transition is recorded; the wrapped `Diag` still sees only
/// what it enabled itself.
pub struct TracedHal<H, S> {
    inner: H,
    sink: S,
}

impl<H, S> TracedHal<H, S> {
    /// Wrap `inner`, recording into `sink`.
    pub const fn new(inner: H, sink: S) -> Self {
        Self { inner, sink }
    }
    /// The wrapped environment.
    pub const fn inner(&self) -> &H {
        &self.inner
    }
    /// Unwrap.
    pub fn into_inner(self) -> H {
        self.inner
    }
}

impl<H: Clock, S: Sink> TracedHal<H, S> {
    #[inline]
    fn emit(&self, r: &Record) {
        self.sink.record(self.inner.now(), r);
    }
}

impl<H: Clock, S> Clock for TracedHal<H, S> {
    #[inline]
    fn now(&self) -> Instant {
        self.inner.now()
    }
}

impl<H: Sleep, S: Sink> Sleep for TracedHal<H, S> {
    type Delay<'a>
        = H::Delay<'a>
    where
        Self: 'a;
    #[inline]
    fn sleep(&self, d: Duration) -> Self::Delay<'_> {
        self.emit(&Record::Sleep(d));
        self.inner.sleep(d)
    }
}

impl<H: Clock + Barrier, S: Sink> Barrier for TracedHal<H, S> {
    #[inline]
    fn fence(&self, fence: Fence) {
        self.emit(&Record::Fence(fence));
        self.inner.fence(fence);
    }
}

impl<H: Clock + Diag, S: Sink> Diag for TracedHal<H, S> {
    #[inline]
    fn log(&self, level: Level, device: &'static str, args: fmt::Arguments<'_>) {
        self.emit(&Record::Log { level, device });
        if self.inner.log_enabled(level) {
            self.inner.log(level, device, args);
        }
    }
    #[inline]
    fn log_enabled(&self, _level: Level) -> bool {
        true
    }
    #[inline]
    fn events_enabled(&self) -> bool {
        true
    }
    #[inline]
    fn event(&self, event: &Event<'_>) {
        if let Some(r) = Record::from_event(event) {
            self.emit(&r);
        }
        if self.inner.events_enabled() {
            self.inner.event(event);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::record::{AsRecord, Stamped};
    use crate::sink::CellRing;
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};

    #[test]
    fn mmio_and_ports_record_in_order() {
        let ring = CellRing::<16>::new();
        let regs = ArrayMmio::<16>::new();
        let m = Traced::new(&regs, "r", &ring);
        m.write16(2, 0xbeef);
        let _ = m.read64(0);
        let mut buf = [Stamped::EMPTY; 16];
        let t = ring.snapshot(&mut buf);
        assert_eq!(t.len(), 2);
        assert_eq!(
            t[0].as_record(),
            Record::Mmio(Io {
                tag: "r",
                dir: Dir::Write,
                offset: 2,
                width: Width::W16,
                value: 0xbeef
            })
        );
        assert_eq!(t[1].record.io().unwrap().value, 0xbeef_0000);
        assert_eq!(std::format!("{}", t[0].record), "wr16 r+0x0002 <- 0xbeef");
    }

    #[test]
    fn dma_records_ranges_and_values() {
        let ring = CellRing::<16>::new();
        let mut d = TracedDma::new(HostDma::new([0u8; 64], BusAddr(0x1000)), "q", &ring);
        d.write_u32_le(8, 7);
        d.sync_for_device(0, 64);
        let mut b = [0u8; 16];
        d.read_bytes(0, &mut b);
        d.zero(0, 64);
        let mut buf = [Stamped::EMPTY; 16];
        let t = ring.snapshot(&mut buf);
        let d0 = *t[0].record.dma().unwrap();
        assert_eq!(
            (d0.op, d0.addr(), d0.len, d0.value),
            (DmaOp::Write, 0x1008, 4, Some(7))
        );
        assert_eq!(t[1].record.dma().unwrap().op, DmaOp::SyncForDevice);
        assert_eq!(t[2].record.dma().unwrap().value, None);
        assert_eq!(t[3].record.dma().unwrap().len, 64);
    }

    #[test]
    fn hal_records_fences_sleeps_events_and_logs() {
        use hw::Label;
        #[derive(Clone, Copy)]
        struct W;
        impl Label for W {
            const DEVICE: &'static str = "t";
            fn name(&self) -> &'static str {
                "W"
            }
        }
        let ring = CellRing::<16>::new();
        let base = NopHal::new();
        let hal = TracedHal::new(base, &ring);
        hal.fence(Fence::DmaWrite);
        hw::hal::block_on(hal.sleep(Duration::from_millis(1)), || {});
        hw::ignore(&hal, W, Err::<(), _>("boom"));
        Diag::log(&hal, Level::Warn, "t", format_args!("x"));
        let recs: std::vec::Vec<_> = ring.iter().map(|s| s.record).collect();
        assert_eq!(
            recs,
            [
                Record::Fence(Fence::DmaWrite),
                Record::Sleep(Duration::from_millis(1)),
                Record::Ignored {
                    device: "t",
                    what: "W"
                },
                Record::Log {
                    level: Level::Warn,
                    device: "t"
                }
            ]
        );
    }
}
