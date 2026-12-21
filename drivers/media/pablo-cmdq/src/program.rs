//! One register program, two destinations. The DMA formatter follows
//! Linux `pmio-cache.c` increment, pair and repeat formatters.
use crate::{
    Invalid, Result,
    wire::{self, Addressing, HEADER, Header, Layout, Mode, PAYLOAD},
};
use hw::{DmaBuffer, Mmio, Reg};

/// Writer for a sequence of IP-local registers. Return each error to
/// the caller. It is unsafe for the image to continue after a lost word.
pub trait Sink {
    /// One dword. The DMA backend packs eight pairs into a payload.
    fn write(&mut self, register: Reg<u32>, value: u32) -> Result<()>;
    /// Consecutive registers beginning at `first`.
    fn consecutive(&mut self, first: Reg<u32>, values: &[u32]) -> Result<()>;
    /// Repeated writes to one register.
    fn repeat(&mut self, register: Reg<u32>, values: &[u32]) -> Result<()>;
}

/// One register image. Validate chip-specific constraints, including
/// image plane bounds and alignment, before calling the queue. Emit
/// twice, once for validation and sizing and once to program hardware
/// or DMA storage. Both passes must produce the same stream.
pub trait Program {
    /// Replay the entire frame description in hardware order.
    fn emit(&self, out: &mut impl Sink) -> Result<()>;
}

/// Register writes for a caller-validated script. Chip drivers can
/// implement [Program] directly without allocating command storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Write<'a> {
    /// One register and value.
    One(Reg<u32>, u32),
    /// Consecutive registers.
    Consecutive(Reg<u32>, &'a [u32]),
    /// FIFO data.
    Repeat(Reg<u32>, &'a [u32]),
}
impl Program for [Write<'_>] {
    fn emit(&self, out: &mut impl Sink) -> Result<()> {
        for &item in self {
            match item {
                Write::One(reg, v) => out.write(reg, v)?,
                Write::Consecutive(reg, v) => out.consecutive(reg, v)?,
                Write::Repeat(reg, v) => out.repeat(reg, v)?,
            }
        }
        Ok(())
    }
}

/// Minimum arena size for a deterministic image. Fails if the header
/// count does not fit the queue. Direct mode also accepts larger images.
pub fn loader_bytes(p: &(impl Program + ?Sized)) -> Result<usize> {
    let count = plan(p, None)?;
    if count > wire::MAX_HEADERS {
        return Err(Invalid::Space.into());
    }
    Ok(count * (HEADER + PAYLOAD))
}

struct Sizing {
    gate: Option<Reg<u32>>,
    headers: usize,
    pairs: u8,
}
impl Sizing {
    #[inline]
    fn check(&self, reg: Reg<u32>, count: usize) -> Result<()> {
        wire::region(reg.offset, count)?;
        if let Some(gate) = self.gate
            && (reg.offset..reg.offset + count * 4).contains(&gate.offset)
        {
            return Err(Invalid::Register(gate.offset).into());
        }
        Ok(())
    }
    fn block(&mut self, len: usize) -> Result<()> {
        if len == 0 {
            return Err(Invalid::Empty.into());
        }
        self.headers = self
            .headers
            .checked_add(len.div_ceil(16))
            .ok_or(Invalid::Space)?;
        self.pairs = 0;
        Ok(())
    }
}
impl Sink for Sizing {
    fn write(&mut self, reg: Reg<u32>, _: u32) -> Result<()> {
        self.check(reg, 1)?;
        if self.pairs == 0 {
            self.headers = self.headers.checked_add(1).ok_or(Invalid::Space)?;
        }
        self.pairs = (self.pairs + 1) % 8;
        Ok(())
    }
    fn consecutive(&mut self, reg: Reg<u32>, values: &[u32]) -> Result<()> {
        self.check(reg, values.len())?;
        self.block(values.len())
    }
    fn repeat(&mut self, reg: Reg<u32>, values: &[u32]) -> Result<()> {
        self.check(reg, 1)?;
        self.block(values.len())
    }
}
pub(crate) fn plan(p: &(impl Program + ?Sized), gate: Option<Reg<u32>>) -> Result<usize> {
    let mut writer = Sizing {
        gate,
        headers: 0,
        pairs: 0,
    };
    p.emit(&mut writer)?;
    if writer.headers == 0 {
        return Err(Invalid::Empty.into());
    }
    Ok(writer.headers)
}

pub(crate) struct Direct<'a, M>(pub(crate) &'a M);
impl<M: Mmio> Sink for Direct<'_, M> {
    fn write(&mut self, reg: Reg<u32>, value: u32) -> Result<()> {
        wire::region(reg.offset, 1)?;
        self.0.write(reg, value);
        Ok(())
    }
    fn consecutive(&mut self, reg: Reg<u32>, values: &[u32]) -> Result<()> {
        wire::region(reg.offset, values.len())?;
        for (i, &v) in values.iter().enumerate() {
            self.0.write(reg.at(i, 4), v);
        }
        Ok(())
    }
    fn repeat(&mut self, reg: Reg<u32>, values: &[u32]) -> Result<()> {
        wire::region(reg.offset, 1)?;
        for &v in values {
            self.0.write(reg, v);
        }
        Ok(())
    }
}

pub(crate) struct Loader<D> {
    pub buf: D,
    pub layout: Layout,
}
impl<D: DmaBuffer> Loader<D> {
    pub(crate) fn new(buf: D, addressing: Addressing, base: u32) -> Result<Self> {
        let layout = Layout::new(addressing, base, buf.bus_addr(), buf.len())?;
        Ok(Self { buf, layout })
    }
    pub(crate) fn prepare<P: Program + ?Sized>(&mut self, frame: u16, p: &P) -> Result<(u32, u16)> {
        let mut writer = Writer {
            buf: &mut self.buf,
            layout: self.layout,
            frame,
            packet: [[0; 4]; PAYLOAD / 4],
            headers: 0,
            pairs: 0,
        };
        p.emit(&mut writer)?;
        writer.flush()?;
        let n = writer.headers;
        if n == 0 {
            return Err(Invalid::Empty.into());
        }
        self.buf.sync_for_device(self.layout.payload(), n * PAYLOAD);
        self.buf.sync_for_device(0, n * HEADER);
        Ok((self.layout.addressing.encode(self.layout.base)?, n as u16))
    }
}

/// Pairs in a partially filled packet never cross a block transfer.
struct Writer<'a, D> {
    buf: &'a mut D,
    layout: Layout,
    frame: u16,
    packet: [[u8; 4]; PAYLOAD / 4],
    headers: usize,
    pairs: u8,
}
impl<D: DmaBuffer> Writer<'_, D> {
    #[inline]
    fn payload(&self) -> Result<usize> {
        if self.headers >= self.layout.capacity {
            return Err(Invalid::Space.into());
        }
        Ok(self.layout.payload() + self.headers * PAYLOAD)
    }
    #[inline]
    fn header(&mut self, mode: Mode, register: u32, words: u8) -> Result<()> {
        let off = self.payload()?;
        let payload = self
            .layout
            .addressing
            .encode(self.layout.base.offset(off as u64))?;
        let h = Header {
            mode,
            frame: self.frame,
            payload,
            register,
            words,
        };
        // One write per payload and header. Sparse images and long
        // grid transfers share the same bounded little-endian packet.
        let encoded = h.encode()?.map(u32::to_le_bytes);
        self.packet[usize::from(words)..].fill([0; 4]);
        self.buf.write_bytes(off, self.packet.as_flattened());
        self.buf
            .write_bytes(self.headers * HEADER, encoded.as_flattened());
        self.headers += 1;
        Ok(())
    }
    #[inline]
    fn flush(&mut self) -> Result<()> {
        if self.pairs > 0 {
            let pairs = core::mem::take(&mut self.pairs);
            self.header(Mode::Pairs, 0, 2 * pairs)?;
        }
        Ok(())
    }
    #[inline]
    fn block(&mut self, reg: Reg<u32>, mode: Mode, vals: &[u32]) -> Result<()> {
        if vals.is_empty() {
            return Err(Invalid::Empty.into());
        }
        let increment = mode == Mode::Increment;
        wire::region(reg.offset, if increment { vals.len() } else { 1 })?;
        self.flush()?;
        let base = self.layout.register_base + reg.offset as u32;
        for (j, chunk) in vals.chunks(PAYLOAD / 4).enumerate() {
            for (word, &value) in self.packet.iter_mut().zip(chunk) {
                *word = value.to_le_bytes();
            }
            let reg = base + if increment { (j * PAYLOAD) as u32 } else { 0 };
            self.header(mode, reg, chunk.len() as u8)?;
        }
        Ok(())
    }
}
impl<D: DmaBuffer> Sink for Writer<'_, D> {
    fn write(&mut self, reg: Reg<u32>, value: u32) -> Result<()> {
        wire::region(reg.offset, 1)?;
        let here = usize::from(self.pairs) * 2;
        self.packet[here] = (self.layout.register_base + reg.offset as u32).to_le_bytes();
        self.packet[here + 1] = value.to_le_bytes();
        self.pairs += 1;
        if self.pairs == 8 {
            self.flush()?;
        }
        Ok(())
    }
    fn consecutive(&mut self, first: Reg<u32>, values: &[u32]) -> Result<()> {
        self.block(first, Mode::Increment, values)
    }
    fn repeat(&mut self, reg: Reg<u32>, values: &[u32]) -> Result<()> {
        self.block(reg, Mode::Repeat, values)
    }
}
