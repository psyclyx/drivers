//! Bounded PL330 instructions for memory copies, scatter lists and
//! repeating peripheral streams. linux: `drivers/dma/pl330.c` _emit_*,
//! _ldst_memtomem, _ldst_peripheral, _setup_req and _loop_infiniteloop.
use super::{Binding, Capabilities, Quirks};
use crate::{Invalid, Result, Unsupported, regs::Control};
use dma::{Cyclic, Direction, Peripheral, Transfer};
use hw::{BusAddr, Segment};

/// Parameters for a channel program.
#[derive(Debug, Clone, Copy)]
pub struct Encoding {
    /// Hardware limits and security settings.
    pub caps: Capabilities,
    /// Allocated thread, completion and peripheral.
    pub binding: Binding,
    /// Peripheral instruction variants.
    pub quirks: Quirks,
    /// External 36-bit address extension words are available.
    pub extended: bool,
}

/// Length and state associated with an assembled program.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Program {
    /// Instruction bytes, including the terminal DMAEND or DMALPFE.
    pub bytes: usize,
    /// High read-address nibble.
    pub read_high: u8,
    /// High write-address nibble.
    pub write_high: u8,
    /// Cyclic stream geometry, if applicable.
    pub ring: Option<Cyclic>,
    /// The memory side uses the destination register.
    pub from_device: bool,
}
impl Program {
    /// Reconstruct the current memory-side pointer from its low word.
    /// Normalize a cyclic cursor exactly at the wrap address.
    #[must_use]
    pub const fn position(self, low: u32) -> BusAddr {
        let top = if self.from_device {
            self.write_high
        } else {
            self.read_high
        };
        let address = BusAddr((top as u64) << 32 | low as u64);
        if let Some(ring) = self.ring
            && (ring.buffer.addr.0 as u32).wrapping_add(ring.buffer.len) == low
        {
            return ring.buffer.addr;
        }
        address
    }
}

// One pass computes exact capacity and validates every jump and range.
// A second pass writes directly to the target without stack scratch space.
pub(crate) struct Writer<F> {
    sink: F,
    pos: usize,
    limit: usize,
}
impl<F: FnMut(usize, &[u8])> Writer<F> {
    fn put(&mut self, b: &[u8]) -> Result<()> {
        if self.limit - self.pos < b.len() {
            return Err(Unsupported::Capacity.into());
        }
        (self.sink)(self.pos, b);
        self.pos += b.len();
        Ok(())
    }
    fn mov(&mut self, dst: u8, value: u32) -> Result<()> {
        let [a, b, c, d] = value.to_le_bytes();
        self.put(&[0xbc, dst, a, b, c, d])
    }
    fn lp(&mut self, index: u8, n: u32) -> Result<usize> {
        if !(1..=256).contains(&n) {
            return Err(Unsupported::Loop.into());
        }
        self.put(&[0x20 | (index << 1), (n - 1) as u8])?;
        Ok(self.pos)
    }
    fn back(&mut self, index: u8, pos: usize, forever: bool) -> Result<()> {
        let jump = u8::try_from(self.pos - pos).map_err(|_| Unsupported::Loop)?;
        self.put(&[0x28 | (index << 2) | (u8::from(!forever) << 4), jump])
    }
    fn signal(&mut self, event: u8) -> Result<()> {
        // Drain posted writes before exposing a completion to the CPU.
        self.put(&[0x13, 0x34, event << 3])
    }
    fn addresses(&mut self, source: BusAddr, destination: BusAddr) -> Result<()> {
        self.mov(0, source.0 as u32)?;
        self.mov(2, destination.0 as u32)
    }
}

/// Outer loop count and bursts per pass for the next of at least 256 bursts,
/// with the inner loop at its full 256. The outer loop fills up first: at
/// most 35 bursts fit in the reach of its jump.
pub(crate) fn nest(n: u32) -> (u32, u32) {
    ((n / 256).min(256), (n / (256 * 256)).clamp(1, 35))
}

/// One transfer unit, repeated under either loop counter.
#[derive(Clone, Copy)]
pub(crate) struct Burst {
    direction: Option<Direction>,
    request: u8,
    width: u8,
    length: u8,
}
impl Burst {
    fn control(self, ns: bool) -> u32 {
        let width = self.width.trailing_zeros();
        let len = u32::from(self.length - 1);
        let control = Control(0)
            .with(
                Control::SRCINC,
                u32::from(self.direction != Some(Direction::FromDevice)),
            )
            .with(
                Control::DSTINC,
                u32::from(self.direction != Some(Direction::ToDevice)),
            )
            .with(Control::SRCNS, u32::from(ns))
            .with(Control::DSTNS, u32::from(ns))
            .with(Control::SRCSIZE, width)
            .with(Control::DSTSIZE, width)
            .with(Control::SRCLEN, len)
            .with(Control::DSTLEN, len);
        control.0
    }
    fn encode(
        self,
        w: &mut Writer<impl FnMut(usize, &[u8])>,
        e: Encoding,
        tail: bool,
    ) -> Result<()> {
        let Some(dir) = self.direction else {
            if e.caps.id().revision() == 0 {
                return w.put(&[0x04, 0x12, 0x08, 0x13]);
            }
            return w.put(&[0x04, 0x08]);
        };
        let samsung = e.quirks.contains(Quirks::SAMSUNG);
        let flush = !e.quirks.contains(Quirks::NO_FLUSHP);
        let burst = self.length > 1 || tail || e.quirks.contains(Quirks::PERIPH_BURST);
        let b = u8::from(burst) << 1;
        let line = self.request << 3;
        if !samsung && flush {
            w.put(&[0x35, line])?;
        }
        w.put(&[0x30 | b, line])?;
        match dir {
            Direction::ToDevice => {
                w.put(&[0x05 | b])?;
                if samsung {
                    w.put(&[0x09 | b])?;
                    if flush {
                        w.put(&[0x35, line])?;
                    }
                } else {
                    w.put(&[0x29 | b, line])?;
                }
            }
            Direction::FromDevice => w.put(&[0x25 | b, line, 0x09 | b])?,
        }
        Ok(())
    }
    // Two loops, as many bursts as they can move of the `n` left.
    fn nested(self, w: &mut Writer<impl FnMut(usize, &[u8])>, e: Encoding, n: u32) -> Result<u32> {
        let (outer, unroll) = nest(n);
        let outer_start = w.lp(0, outer)?;
        self.full(w, e, unroll)?;
        w.back(0, outer_start, false)?;
        Ok(outer * 256 * unroll)
    }
    // One loop of 256 passes. It has a one-byte backward displacement, and
    // a burst takes at most seven instruction bytes.
    fn full(
        self,
        w: &mut Writer<impl FnMut(usize, &[u8])>,
        e: Encoding,
        copies: u32,
    ) -> Result<()> {
        // Bound the generation work even for malformed huge periods.
        if copies > 127 {
            return Err(Unsupported::Loop.into());
        }
        let start = w.lp(1, 256)?;
        for _ in 0..copies {
            self.encode(w, e, false)?;
        }
        w.back(1, start, false)
    }
    fn repeat(
        self,
        w: &mut Writer<impl FnMut(usize, &[u8])>,
        e: Encoding,
        mut n: u32,
        cyclic: bool,
    ) -> Result<()> {
        // A cyclic stream reserves LC0 for the period count.
        while !cyclic && n >= 512 {
            n -= self.nested(w, e, n)?;
        }
        if n >= 256 {
            self.full(w, e, n / 256)?;
            n %= 256;
        }
        if n == 1 {
            return self.encode(w, e, false);
        }
        if n != 0 {
            let start = w.lp(1, n)?;
            self.encode(w, e, false)?;
            w.back(1, start, false)?;
        }
        Ok(())
    }
    fn transfer(
        self,
        w: &mut Writer<impl FnMut(usize, &[u8])>,
        e: Encoding,
        bytes: u32,
        cyclic: bool,
    ) -> Result<()> {
        let units = bytes / u32::from(self.width);
        let n = units / u32::from(self.length);
        let left = (units % u32::from(self.length)) as u8;
        if n != 0 {
            w.mov(1, self.control(e.caps.nonsecure()))?;
            self.repeat(w, e, n, cyclic)?;
        }
        if left != 0 {
            let tail = Self {
                length: left,
                ..self
            };
            w.mov(1, tail.control(e.caps.nonsecure()))?;
            tail.encode(w, e, true)?;
        }
        Ok(())
    }
}

fn addresses(d: Direction, memory: Segment, p: Peripheral) -> (Segment, Segment) {
    let fifo = Segment::new(p.addr, u32::from(p.width));
    match d {
        Direction::ToDevice => (memory, fifo),
        Direction::FromDevice => (fifo, memory),
    }
}
fn window(s: Segment, extended: bool) -> Result<u8> {
    let last = s
        .addr
        .0
        .checked_add(u64::from(s.len) - 1)
        .ok_or(Invalid::Address)?;
    if last >> (if extended { 36 } else { 32 }) != 0 {
        return Err(Invalid::Address.into());
    }
    if s.addr.0 >> 32 != last >> 32 {
        return Err(Unsupported::Window.into());
    }
    Ok((last >> 32) as u8)
}

impl Encoding {
    /// Widest beat on the bus that divides both addresses and the length.
    pub(crate) fn beat(self, source: Segment, destination: BusAddr) -> u8 {
        let alignment = (source.addr.0 | destination.0 | u64::from(source.len)).trailing_zeros();
        1 << alignment.min(self.caps.width().trailing_zeros())
    }
    fn burst(self, dir: Direction, p: Peripheral) -> Result<Burst> {
        let request = self.binding.request.ok_or(Invalid::Binding)?;
        if p.burst > self.caps.max_burst(p.width) {
            return Err(Unsupported::Burst.into());
        }
        Ok(Burst {
            direction: Some(dir),
            request,
            width: p.width,
            length: p.burst,
        })
    }
    fn emit(self, t: Transfer<'_>, w: &mut Writer<impl FnMut(usize, &[u8])>) -> Result<Program> {
        self.caps.check(self.binding)?;
        t.validate().map_err(|e| match e {
            hw::Error::Invalid(v) => Invalid::Transfer(v),
            _ => Invalid::Address,
        })?;
        let event = self.binding.event;
        let mut ring = None;
        let mut from_device = false;
        let (read_high, write_high) = match t {
            Transfer::Copy {
                source,
                destination,
            } => {
                let dest = Segment::new(destination, source.len);
                let hi = (window(source, self.extended)?, window(dest, self.extended)?);
                let width = self.beat(source, destination);
                let b = Burst {
                    direction: None,
                    request: 0,
                    width,
                    length: self.caps.max_burst(width),
                };
                w.addresses(source.addr, destination)?;
                b.transfer(w, self, source.len, false)?;
                hi
            }
            Transfer::Scatter {
                direction,
                peripheral,
                segments,
            } => {
                from_device = direction == Direction::FromDevice;
                let b = self.burst(direction, peripheral)?;
                let mut high = None;
                for &segment in segments {
                    let (src, dst) = addresses(direction, segment, peripheral);
                    let hi = (window(src, self.extended)?, window(dst, self.extended)?);
                    if high.is_some_and(|v| v != hi) {
                        return Err(Unsupported::Window.into());
                    }
                    high = Some(hi);
                    w.addresses(src.addr, dst.addr)?;
                    b.transfer(w, self, segment.len, false)?;
                }
                high.ok_or(Invalid::Binding)?
            }
            Transfer::Cyclic {
                direction,
                peripheral,
                ring: stream,
            } => {
                ring = Some(stream);
                from_device = direction == Direction::FromDevice;
                let b = self.burst(direction, peripheral)?;
                let (src, dst) = addresses(direction, stream.buffer, peripheral);
                let hi = (window(src, self.extended)?, window(dst, self.extended)?);
                let loop_start = w.pos;
                w.addresses(src.addr, dst.addr)?;
                w.put(&[0x18, 0x18])?;
                let period = w.lp(0, stream.buffer.len / stream.period)?;
                b.transfer(w, self, stream.period, true)?;
                w.signal(event)?;
                w.back(0, period, false)?;
                w.back(1, loop_start, true)?;
                hi
            }
        };
        if ring.is_none() {
            w.signal(event)?;
            w.put(&[0])?;
        }
        Ok(Program {
            bytes: w.pos,
            read_high,
            write_high,
            ring,
            from_device,
        })
    }
    /// Determine exact program size without writing anything.
    pub fn measure(self, transfer: Transfer<'_>, capacity: usize) -> Result<Program> {
        self.emit(
            transfer,
            &mut Writer {
                sink: |_, _: &[u8]| {},
                pos: 0,
                limit: capacity,
            },
        )
    }
    /// Validate and assemble instructions into a caller-provided sink.
    /// No bytes are written on invalid input or insufficient capacity.
    pub fn assemble(
        self,
        transfer: Transfer<'_>,
        capacity: usize,
        sink: impl FnMut(usize, &[u8]),
    ) -> Result<Program> {
        let plan = self.measure(transfer, capacity)?;
        self.emit(
            transfer,
            &mut Writer {
                sink,
                pos: 0,
                limit: plan.bytes,
            },
        )
    }
}
