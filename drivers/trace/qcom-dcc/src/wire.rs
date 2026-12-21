//! Read-only AHB and APB counter lists. The peripheral consumes a
//! 16-byte base followed by pairs of relative reads in 32-bit words.
//! linux: dcc_config_add and __dcc_ll_cfg.
use crate::{Error, Invalid, Result};
use hw::Reg;

/// Peripheral fabric.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Bus {
    /// System peripherals.
    Ahb,
    /// Peripheral bridge.
    Apb,
}

/// Authorized set of readable, side-effect-free peripheral registers.
/// Map only the approved counter aperture. Retain the clock, routing
/// and register ownership until the list is stopped.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Counters {
    bus: Bus,
    base: u32,
    bytes: u32,
}
impl Counters {
    /// DCC bus base and size in bytes. Counters are word aligned.
    pub const fn new(bus: Bus, base: u32, bytes: u32) -> Result<Self> {
        if (base | bytes) & 3 != 0 || bytes == 0 || base.checked_add(bytes - 1).is_none() {
            return Err(Error::Invalid(Invalid::Window));
        }
        Ok(Self { bus, base, bytes })
    }
    /// Request a contiguous bank of approved counters starting at `reg`.
    pub fn read(self, reg: Reg<u32>, words: u32) -> Result<Read> {
        let offset = u32::try_from(reg.offset).map_err(|_| Invalid::Span)?;
        if offset & 3 != 0
            || offset >= self.bytes
            || words == 0
            || words > (self.bytes - offset) / 4
        {
            return Err(Invalid::Span.into());
        }
        Ok(Read {
            bus: self.bus,
            word: (self.base + offset) / 4,
            words,
        })
    }
}

/// One validated read. No write or loop descriptors are accepted.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Read {
    bus: Bus,
    word: u32,
    words: u32,
}

const LINK: u32 = 3 << 30;
const PER_READ: u32 = 127;
const STEP: u32 = 255;
const APB: u32 = 1 << 29;

/// Number of 32-bit SRAM words required by one list.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Size {
    /// Descriptor space including the terminator.
    pub descriptors: u32,
    /// Read results, with no padding.
    pub values: u32,
}

/// Validated read program. Its result words follow caller order, even
/// when the encoder joins adjacent requests into one hardware read.
#[derive(Debug, Clone, Copy)]
pub struct List<'a> {
    slot: u8,
    reads: &'a [Read],
    size: Size,
}
impl<'a> List<'a> {
    /// Select an engine slot within the 32-list architectural limit.
    /// Actual slot availability is checked at start.
    pub fn new(slot: u8, reads: &'a [Read]) -> Result<Self> {
        if slot >= 32 || reads.is_empty() {
            return Err(Invalid::List.into());
        }
        let mut values = 0u32;
        for r in reads {
            values = values.checked_add(r.words).ok_or(Invalid::Capacity)?;
            if values > crate::MAX_WORDS {
                return Err(Invalid::Capacity.into());
            }
        }
        let descriptors = compile(reads, |_| {});
        if descriptors > crate::MAX_WORDS - values {
            return Err(Invalid::Capacity.into());
        }
        Ok(Self {
            slot,
            reads,
            size: Size {
                descriptors,
                values,
            },
        })
    }
    /// Hardware list index.
    pub const fn slot(self) -> u8 {
        self.slot
    }
    /// Exact SRAM requirement.
    pub const fn size(self) -> Size {
        self.size
    }
    /// Emit the already checked descriptor stream.
    pub fn encode(self, emit: impl FnMut(u32)) {
        compile(self.reads, emit);
    }
}

#[derive(Default)]
struct Pack {
    // Start and last word of the preceding hardware read.
    previous: Option<Read>,
    half: Option<u32>,
}
impl Pack {
    fn flush(&mut self, emit: &mut impl FnMut(u32)) {
        if let Some(low) = self.half.take() {
            emit(LINK | (1 << 15) | low);
        }
    }
    fn put(&mut self, r: Read, emit: &mut impl FnMut(u32)) {
        let mut delta = None;
        if let Some(p) = self.previous {
            let last = p.word + p.words - 1;
            if r.bus == p.bus && r.word >= last && r.word - p.word <= STEP {
                delta = Some(r.word - last);
            }
        }
        let off = delta.unwrap_or_else(|| {
            self.flush(emit);
            emit((r.word >> 2) | if r.bus == Bus::Apb { APB } else { 0 });
            r.word & 3
        });
        let part = (r.words << 8) | off;
        if let Some(low) = self.half.take() {
            emit(LINK | (part << 15) | low);
        } else {
            self.half = Some(part);
        }
        self.previous = Some(r);
    }
}

// Keep one run pending for coalescing, and at most one 15-bit link
// pending for pairing. No software array proportional to list size.
fn compile(reads: &[Read], mut output: impl FnMut(u32)) -> u32 {
    let mut count = 0;
    let mut emit = |v| {
        count += 1;
        output(v);
    };
    let mut pack = Pack::default();
    let mut run: Option<Read> = None;
    for &r in reads {
        let mut rem = r;
        if let Some(mut p) = run.take() {
            if p.bus == r.bus && p.word + p.words == r.word {
                let add = rem.words.min(PER_READ - p.words);
                p.words += add;
                rem.word += add;
                rem.words -= add;
            }
            if rem.words == 0 {
                run = Some(p);
                continue;
            }
            pack.put(p, &mut emit);
        }
        while rem.words > PER_READ {
            pack.put(
                Read {
                    words: PER_READ,
                    ..rem
                },
                &mut emit,
            );
            rem.word += PER_READ;
            rem.words -= PER_READ;
        }
        run = Some(rem);
    }
    if let Some(r) = run {
        pack.put(r, &mut emit);
    }
    pack.flush(&mut emit);
    emit(LINK);
    count
}
