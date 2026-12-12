//! Scatter gather lists: MPI simple/chain elements (`MPI2_SGE_SIMPLE64`,
//! `MPI2_SGE_CHAIN64`, SAS 2.0) and IEEE elements (`MPI2_IEEE_SGE_SIMPLE64`,
//! `MPI25_IEEE_SGE_CHAIN64`, SAS 3.0), laid out exactly as
//! `_base_build_sg_scmd()` and `_base_build_sg_scmd_ieee()` lay them out:
//! as many elements as fit in the request frame, then a chain element to a
//! chain segment, and so on.
//!
//! Chain segments of one request are contiguous here (`chain_base +
//! k * chain_bytes`), where Linux takes them one by one from its
//! per-SMID `chain_lookup`; the layout inside each segment is the same.

use hw::Segment;
use scsi::Direction;

use super::{get32, get64, put32, put64};

/// `offsetof(Mpi2SCSIIORequest_t, SGL)`: where a SCSI IO request's SGL
/// starts.
pub const SGL_OFFSET: usize = 0x60;
/// `sizeof(Mpi2SGESimple64_t)`.
pub const MPI_SGE_BYTES: usize = 12;
/// `sizeof(Mpi2IeeeSgeSimple64_t)`.
pub const IEEE_SGE_BYTES: usize = 16;
/// `MAX_CHAIN_ELEMT_SZ`: the unit of `IOCMaxChainSegmentSize`.
pub const MAX_CHAIN_ELEMT_SZ: usize = 16;
/// `DEFAULT_NUM_FWCHAIN_ELEMTS`: chain elements per segment when the IOC
/// reports no `IOCMaxChainSegmentSize`.
pub const DEFAULT_NUM_FWCHAIN_ELEMTS: usize = 8;
/// The longest chain segment [`walk`] follows.
pub const MAX_WALK_CHAIN_BYTES: usize = 1024;
/// The most elements [`walk`] reads before it calls the list malformed.
pub const MAX_WALK_ELEMENTS: usize = 4096;

/// MPI SGE flags (`MPI2_SGE_FLAGS_*`, the top byte of `FlagsLength`).
pub mod mpi {
    /// `MPI2_SGE_FLAGS_LAST_ELEMENT`.
    pub const LAST_ELEMENT: u8 = 0x80;
    /// `MPI2_SGE_FLAGS_END_OF_BUFFER`.
    pub const END_OF_BUFFER: u8 = 0x40;
    /// `MPI2_SGE_FLAGS_ELEMENT_TYPE_MASK`.
    pub const ELEMENT_MASK: u8 = 0x30;
    /// `MPI2_SGE_FLAGS_SIMPLE_ELEMENT`.
    pub const SIMPLE_ELEMENT: u8 = 0x10;
    /// `MPI2_SGE_FLAGS_CHAIN_ELEMENT`.
    pub const CHAIN_ELEMENT: u8 = 0x30;
    /// `MPI2_SGE_FLAGS_HOST_TO_IOC`.
    pub const HOST_TO_IOC: u8 = 0x04;
    /// `MPI2_SGE_FLAGS_64_BIT_ADDRESSING`.
    pub const ADDRESS_64: u8 = 0x02;
    /// `MPI2_SGE_FLAGS_END_OF_LIST`.
    pub const END_OF_LIST: u8 = 0x01;
    /// `MPI2_SGE_LENGTH_MASK`.
    pub const LENGTH_MASK: u32 = 0x00ff_ffff;
}

/// IEEE SGE flags (`MPI2_IEEE_SGE_FLAGS_*`, `MPI25_IEEE_SGE_FLAGS_*`).
pub mod ieee {
    /// `MPI2_IEEE_SGE_FLAGS_SIMPLE_ELEMENT | MPI2_IEEE_SGE_FLAGS_SYSTEM_ADDR`.
    pub const SIMPLE: u8 = 0x00;
    /// `MPI2_IEEE_SGE_FLAGS_CHAIN_ELEMENT`.
    pub const CHAIN_ELEMENT: u8 = 0x80;
    /// `MPI25_IEEE_SGE_FLAGS_END_OF_LIST`.
    pub const END_OF_LIST: u8 = 0x40;
}

/// Which element format a request's SGL uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SgeFormat {
    /// MPI simple/chain elements with 64-bit addresses (SAS 2.0,
    /// `_base_build_sg_scmd()`; config pages on every IOC).
    Mpi,
    /// IEEE 64-bit elements (MPI 2.5+, `_base_build_sg_scmd_ieee()`).
    Ieee,
}

impl SgeFormat {
    /// Bytes of one element.
    #[inline]
    #[must_use]
    pub const fn size(self) -> usize {
        match self {
            Self::Mpi => MPI_SGE_BYTES,
            Self::Ieee => IEEE_SGE_BYTES,
        }
    }
}

/// The shape of a request's SGL: element format, frame and chain
/// segment sizes, and how many chain segments one request may use.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SglShape {
    /// Element format.
    pub format: SgeFormat,
    /// `request_sz`.
    pub request_bytes: usize,
    /// `chain_segment_sz`.
    pub chain_bytes: usize,
    /// Chain segments per request (`chains_needed_per_io`, at most
    /// `MaxChainDepth`).
    pub chains: usize,
}

impl SglShape {
    /// Elements that may sit in the request frame when the whole list
    /// fits there (MPI: `max_sges_in_main_message`; IEEE: Linux's first
    /// `sges_in_segment`).
    #[inline]
    #[must_use]
    pub const fn in_main(&self) -> usize {
        let room = self.request_bytes.saturating_sub(SGL_OFFSET);
        match self.format {
            // linux: max_sge_elements = request_sz - (0x60 + sge_size)
            SgeFormat::Mpi => room.saturating_sub(MPI_SGE_BYTES) / MPI_SGE_BYTES,
            SgeFormat::Ieee => room / IEEE_SGE_BYTES,
        }
    }

    /// Simple elements before the chain element in the request frame,
    /// when the list needs a chain.
    #[inline]
    #[must_use]
    pub const fn before_chain(&self) -> usize {
        match self.format {
            SgeFormat::Mpi => self.in_main(),
            SgeFormat::Ieee => self.in_main().saturating_sub(1),
        }
    }

    /// `max_sges_in_chain_message`: simple elements in a chain segment
    /// that is followed by another.
    #[inline]
    #[must_use]
    pub const fn in_chain(&self) -> usize {
        let s = self.format.size();
        self.chain_bytes.saturating_sub(s) / s
    }

    /// The most data segments one request takes.
    #[inline]
    #[must_use]
    pub const fn max_segments(&self) -> usize {
        let chained = if self.chains == 0 {
            0
        } else {
            self.before_chain() + self.chains * self.in_chain()
        };
        if chained > self.in_main() {
            chained
        } else {
            self.in_main()
        }
    }

    /// Bytes of chain memory one request needs.
    #[inline]
    #[must_use]
    pub const fn chain_area(&self) -> usize {
        self.chains * self.chain_bytes
    }

    /// The shape is usable: at least one element in the frame, the chain
    /// element in the frame fits, and a chain segment holds at least one
    /// simple element besides its own chain element.
    #[inline]
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        let s = self.format.size();
        self.request_bytes >= SGL_OFFSET + s
            && self.in_main() >= 1
            && (self.chains == 0
                || (self.in_chain() >= 1 && self.chain_bytes <= MAX_WALK_CHAIN_BYTES))
            && SGL_OFFSET + (self.before_chain() + 1) * s <= self.request_bytes
            && self.chain_bytes.is_multiple_of(4)
    }
}

/// What [`build`] produced.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Built {
    /// The request header's `ChainOffset` (zero when no chain): dwords
    /// for MPI elements, 16-byte units for IEEE.
    pub chain_offset: u8,
    /// Chain segments used.
    pub chains_used: usize,
}

/// Why [`build`] refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SglError {
    /// More segments than the shape takes.
    TooMany,
    /// A segment longer than an MPI element's 24-bit length.
    TooLong,
    /// The frame or chain buffer is shorter than the shape says.
    Buffer,
    /// The shape is not [valid](SglShape::is_valid).
    Shape,
}

/// Where [`build_into`] puts an element.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum At {
    /// At this byte offset of the request frame.
    Frame(usize),
    /// At this byte offset of chain segment `k`.
    Chain(usize, usize),
}

type Loc = At;

/// An MPI simple element with 64-bit addressing (`_base_add_sg_single_64()`).
#[inline]
#[must_use]
pub fn mpi_simple(flags: u8, len: u32, addr: u64) -> [u8; MPI_SGE_BYTES] {
    let mut e = [0u8; MPI_SGE_BYTES];
    let fl = u32::from(flags | mpi::ADDRESS_64) << 24 | (len & mpi::LENGTH_MASK);
    put32(&mut e, 0, fl);
    put64(&mut e, 4, addr);
    e
}

/// An MPI chain element (`chain_flags | chain_offset | chain_length`).
#[inline]
#[must_use]
pub fn mpi_chain(next: u8, len: u16, addr: u64) -> [u8; MPI_SGE_BYTES] {
    let mut e = [0u8; MPI_SGE_BYTES];
    let fl = u32::from(mpi::CHAIN_ELEMENT | mpi::ADDRESS_64) << 24
        | u32::from(next) << 16
        | u32::from(len);
    put32(&mut e, 0, fl);
    put64(&mut e, 4, addr);
    e
}

/// An IEEE element (`_base_add_sg_single_ieee()`).
#[inline]
#[must_use]
pub fn ieee_element(flags: u8, next: u8, len: u32, addr: u64) -> [u8; IEEE_SGE_BYTES] {
    let mut e = [0u8; IEEE_SGE_BYTES];
    put64(&mut e, 0, addr);
    put32(&mut e, 8, len);
    e[14] = next;
    e[15] = flags;
    e
}

/// The zero-length element a request with no data carries
/// (`_base_build_zero_len_sge()`, `_base_build_zero_len_sge_ieee()`).
pub fn zero_len(format: SgeFormat, at: &mut [u8]) {
    match format {
        SgeFormat::Mpi => at[..MPI_SGE_BYTES].copy_from_slice(&mpi_simple(
            mpi::LAST_ELEMENT | mpi::END_OF_BUFFER | mpi::END_OF_LIST | mpi::SIMPLE_ELEMENT,
            0,
            u64::MAX,
        )),
        SgeFormat::Ieee => {
            at[..IEEE_SGE_BYTES].copy_from_slice(&ieee_element(ieee::END_OF_LIST, 0, 0, u64::MAX));
        }
    }
}

/// Write `segs` as the SGL of a request: elements into `frame` from
/// [`SGL_OFFSET`], chain segments into `chain` (whose bus address is
/// `chain_base`). An empty list is one zero-length element. The header's
/// `ChainOffset` comes back in [`Built`].
pub fn build(
    shape: &SglShape,
    dir: Direction,
    segs: &[Segment],
    frame: &mut [u8],
    chain: &mut [u8],
    chain_base: u64,
) -> Result<Built, SglError> {
    if frame.len() < shape.request_bytes || chain.len() < shape.chain_area() {
        return Err(SglError::Buffer);
    }
    let cb = shape.chain_bytes;
    build_into(shape, dir, segs, chain_base, &mut |at, e: &[u8]| {
        let (buf, off): (&mut [u8], usize) = match at {
            At::Frame(o) => (&mut *frame, o),
            At::Chain(k, o) => (&mut *chain, k * cb + o),
        };
        buf[off..off + e.len()].copy_from_slice(e);
    })
}

/// [`build`] through a sink: `put(at, element)` for every element, in
/// order. The sink never sees a location outside the shape: frame
/// offsets below `request_bytes`, chain offsets below `chain_bytes` of a
/// segment below `chains`.
pub fn build_into(
    shape: &SglShape,
    dir: Direction,
    segs: &[Segment],
    chain_base: u64,
    put: &mut impl FnMut(At, &[u8]),
) -> Result<Built, SglError> {
    if !shape.is_valid() {
        return Err(SglError::Shape);
    }
    if segs.len() > shape.max_segments() {
        return Err(SglError::TooMany);
    }
    if segs.is_empty() {
        let mut e = [0u8; IEEE_SGE_BYTES];
        zero_len(shape.format, &mut e);
        put(At::Frame(SGL_OFFSET), &e[..shape.format.size()]);
        return Ok(Built {
            chain_offset: 0,
            chains_used: 0,
        });
    }
    match shape.format {
        SgeFormat::Mpi => build_mpi(shape, dir, segs, chain_base, put),
        SgeFormat::Ieee => Ok(build_ieee(shape, segs, chain_base, put)),
    }
}

fn build_mpi(
    shape: &SglShape,
    dir: Direction,
    segs: &[Segment],
    chain_base: u64,
    put: &mut impl FnMut(At, &[u8]),
) -> Result<Built, SglError> {
    let s = MPI_SGE_BYTES;
    if segs.iter().any(|g| g.len > mpi::LENGTH_MASK) {
        return Err(SglError::TooLong);
    }
    // linux: sgl_flags = SIMPLE | (DMA_TO_DEVICE ? HOST_TO_IOC : 0)
    let simple = mpi::SIMPLE_ELEMENT
        | if matches!(dir, Direction::Out) {
            mpi::HOST_TO_IOC
        } else {
            0
        };
    let last_in_segment = simple | mpi::LAST_ELEMENT;
    let end = simple | mpi::LAST_ELEMENT | mpi::END_OF_BUFFER | mpi::END_OF_LIST;
    let mut left = segs.len();
    let mut i = 0;
    let mut at = Loc::Frame(SGL_OFFSET);
    let mut built = Built {
        chain_offset: 0,
        chains_used: 0,
    };
    if left > shape.in_main() {
        let n = shape.in_main();
        built.chain_offset = ((SGL_OFFSET + n * s) / 4) as u8;
        for k in 0..n {
            let fl = if k + 1 == n { last_in_segment } else { simple };
            put(
                at_plus(at, k * s),
                &mpi_simple(fl, segs[i].len, segs[i].addr.0),
            );
            i += 1;
        }
        left -= n;
        at = at_plus(at, n * s);
        loop {
            let k = built.chains_used;
            let in_seg = left.min(shape.in_chain());
            let next = if left == in_seg {
                0
            } else {
                (in_seg * s / 4) as u8
            };
            let len = in_seg * s + if next != 0 { s } else { 0 };
            let addr = chain_base + (k * shape.chain_bytes) as u64;
            put(at, &mpi_chain(next, len as u16, addr));
            built.chains_used += 1;
            at = Loc::Chain(k, 0);
            if next == 0 {
                break;
            }
            for j in 0..in_seg {
                let fl = if j + 1 == in_seg {
                    last_in_segment
                } else {
                    simple
                };
                put(
                    at_plus(at, j * s),
                    &mpi_simple(fl, segs[i].len, segs[i].addr.0),
                );
                i += 1;
            }
            left -= in_seg;
            at = at_plus(at, in_seg * s);
        }
    }
    for j in 0..left {
        let fl = if j + 1 == left { end } else { simple };
        put(
            at_plus(at, j * s),
            &mpi_simple(fl, segs[i].len, segs[i].addr.0),
        );
        i += 1;
    }
    Ok(built)
}

fn build_ieee(
    shape: &SglShape,
    segs: &[Segment],
    chain_base: u64,
    put: &mut impl FnMut(At, &[u8]),
) -> Built {
    let s = IEEE_SGE_BYTES;
    let mut left = segs.len();
    let mut i = 0;
    let mut at = Loc::Frame(SGL_OFFSET);
    let mut built = Built {
        chain_offset: 0,
        chains_used: 0,
    };
    if left > shape.in_main() {
        let n = shape.before_chain();
        // linux: ChainOffset = (sges_in_segment - 1) + offsetof(SGL) / sge_size_ieee
        built.chain_offset = (n + SGL_OFFSET / s) as u8;
        for k in 0..n {
            put(
                at_plus(at, k * s),
                &ieee_element(ieee::SIMPLE, 0, segs[i].len, segs[i].addr.0),
            );
            i += 1;
        }
        left -= n;
        at = at_plus(at, n * s);
        loop {
            let k = built.chains_used;
            let in_seg = left.min(shape.in_chain());
            let next = if left == in_seg { 0 } else { in_seg as u8 };
            let len = in_seg * s + if next != 0 { s } else { 0 };
            let addr = chain_base + (k * shape.chain_bytes) as u64;
            put(
                at,
                &ieee_element(ieee::CHAIN_ELEMENT, next, len as u32, addr),
            );
            built.chains_used += 1;
            at = Loc::Chain(k, 0);
            if next == 0 {
                break;
            }
            for j in 0..in_seg {
                put(
                    at_plus(at, j * s),
                    &ieee_element(ieee::SIMPLE, 0, segs[i].len, segs[i].addr.0),
                );
                i += 1;
            }
            left -= in_seg;
            at = at_plus(at, in_seg * s);
        }
    }
    for j in 0..left {
        let fl = if j + 1 == left {
            ieee::END_OF_LIST
        } else {
            ieee::SIMPLE
        };
        put(
            at_plus(at, j * s),
            &ieee_element(fl, 0, segs[i].len, segs[i].addr.0),
        );
        i += 1;
    }
    built
}

const fn at_plus(at: Loc, by: usize) -> Loc {
    match at {
        Loc::Frame(o) => Loc::Frame(o + by),
        Loc::Chain(k, o) => Loc::Chain(k, o + by),
    }
}

/// Why [`walk`] stopped early.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WalkError {
    /// An element ran past its buffer, a chain segment is longer than
    /// [`MAX_WALK_CHAIN_BYTES`], or the list has more than
    /// [`MAX_WALK_ELEMENTS`] elements without ending.
    Malformed,
}

/// Read an SGL as an IOC does: from [`SGL_OFFSET`] of `frame`, following
/// chain elements through `fetch(bus address, buffer)`, handing every
/// non-empty data segment to `out` in order. Used by models and tests.
pub fn walk(
    format: SgeFormat,
    frame: &[u8],
    mut fetch: impl FnMut(u64, &mut [u8]),
    mut out: impl FnMut(Segment),
) -> Result<(), WalkError> {
    let s = format.size();
    let mut seg = [0u8; MAX_WALK_CHAIN_BYTES];
    let mut in_frame = true;
    let mut seg_len = 0usize;
    let mut off = SGL_OFFSET;
    for _ in 0..MAX_WALK_ELEMENTS {
        let buf: &[u8] = if in_frame { frame } else { &seg[..seg_len] };
        if off + s > buf.len() {
            return Err(WalkError::Malformed);
        }
        let e = &buf[off..off + s];
        let (chain, len, addr, end) = match format {
            SgeFormat::Mpi => {
                let fl = get32(e, 0);
                let flags = (fl >> 24) as u8;
                if flags & mpi::ELEMENT_MASK == mpi::CHAIN_ELEMENT {
                    (true, fl & 0xffff, get64(e, 4), false)
                } else {
                    (
                        false,
                        fl & mpi::LENGTH_MASK,
                        get64(e, 4),
                        flags & mpi::END_OF_LIST != 0,
                    )
                }
            }
            SgeFormat::Ieee => {
                let flags = e[15];
                (
                    flags & ieee::CHAIN_ELEMENT != 0,
                    get32(e, 8),
                    get64(e, 0),
                    flags & ieee::END_OF_LIST != 0,
                )
            }
        };
        if chain {
            let n = len as usize;
            if n > MAX_WALK_CHAIN_BYTES || n < s {
                return Err(WalkError::Malformed);
            }
            fetch(addr, &mut seg[..n]);
            seg_len = n;
            in_frame = false;
            off = 0;
            continue;
        }
        if len != 0 {
            out(Segment::new(hw::BusAddr(addr), len));
        }
        if end {
            return Ok(());
        }
        off += s;
    }
    Err(WalkError::Malformed)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn mpi128() -> SglShape {
        SglShape {
            format: SgeFormat::Mpi,
            request_bytes: 128,
            chain_bytes: 128,
            chains: 4,
        }
    }
    fn ieee128() -> SglShape {
        SglShape {
            format: SgeFormat::Ieee,
            request_bytes: 128,
            chain_bytes: 128,
            chains: 4,
        }
    }

    #[test]
    fn linux_capacities() {
        // SAS2, 128-byte frames: (128 - (96 + 12)) / 12 = 1 element in the
        // frame, (128 - 12) / 12 = 9 per chain segment.
        assert_eq!(mpi128().in_main(), 1);
        assert_eq!(mpi128().in_chain(), 9);
        assert_eq!(mpi128().max_segments(), 1 + 4 * 9);
        // SAS3: (128 - 96) / 16 = 2 in the frame (one if chained), 7 per chain.
        assert_eq!(ieee128().in_main(), 2);
        assert_eq!(ieee128().before_chain(), 1);
        assert_eq!(ieee128().in_chain(), 7);
        assert_eq!(ieee128().max_segments(), 1 + 4 * 7);
        assert_eq!(
            SglShape {
                chains: 0,
                ..ieee128()
            }
            .max_segments(),
            2
        );
        assert!(mpi128().is_valid() && ieee128().is_valid());
    }

    fn segs(n: usize) -> Vec<Segment> {
        (0..n)
            .map(|i| Segment::new(BusAddr(0x1_0000_0000 + 0x1000 * i as u64), 512 + i as u32))
            .collect()
    }

    #[test]
    fn ieee_three_segments_chain_once() {
        let sh = ieee128();
        let mut frame = [0u8; 128];
        let mut chain = [0u8; 512];
        let s = segs(3);
        let b = build(&sh, Direction::In, &s, &mut frame, &mut chain, 0xc000).unwrap();
        // linux: ChainOffset = (2 - 1) + 0x60 / 16 = 7.
        assert_eq!(
            b,
            Built {
                chain_offset: 7,
                chains_used: 1
            }
        );
        // The frame: one simple element, then the chain element at 0x70.
        assert_eq!(frame[0x70 + 15], ieee::CHAIN_ELEMENT);
        assert_eq!(get32(&frame[..], 0x70 + 8), 2 * 16);
        assert_eq!(get64(&frame[..], 0x70), 0xc000);
        // The chain segment: two simples, the last with END_OF_LIST.
        assert_eq!(chain[15], ieee::SIMPLE);
        assert_eq!(chain[16 + 15], ieee::END_OF_LIST);
    }

    #[test]
    fn mpi_two_segments_chain_once() {
        let sh = mpi128();
        let mut frame = [0u8; 128];
        let mut chain = [0u8; 512];
        let s = segs(2);
        let b = build(&sh, Direction::Out, &s, &mut frame, &mut chain, 0xc000).unwrap();
        // linux: ChainOffset = (0x60 + 1 * 12) / 4 = 27.
        assert_eq!(
            b,
            Built {
                chain_offset: 27,
                chains_used: 1
            }
        );
        let fl = get32(&frame[..], 0x60);
        assert_eq!(
            (fl >> 24) as u8,
            mpi::SIMPLE_ELEMENT | mpi::HOST_TO_IOC | mpi::LAST_ELEMENT | mpi::ADDRESS_64
        );
        let ch = get32(&frame[..], 0x6c);
        assert_eq!((ch >> 24) as u8, mpi::CHAIN_ELEMENT | mpi::ADDRESS_64);
        assert_eq!((ch >> 16) as u8, 0, "last chain: no next offset");
        assert_eq!(ch & 0xffff, 12);
        let last = get32(&chain[..], 0);
        assert_eq!(
            (last >> 24) as u8,
            mpi::SIMPLE_ELEMENT
                | mpi::HOST_TO_IOC
                | mpi::LAST_ELEMENT
                | mpi::END_OF_BUFFER
                | mpi::END_OF_LIST
                | mpi::ADDRESS_64
        );
    }

    #[test]
    fn empty_is_a_zero_length_element() {
        let mut frame = [0u8; 128];
        let mut chain = [];
        let sh = SglShape {
            chains: 0,
            ..mpi128()
        };
        build(&sh, Direction::None, &[], &mut frame, &mut chain, 0).unwrap();
        assert_eq!(get32(&frame[..], 0x60), 0xd300_0000);
        assert_eq!(get64(&frame[..], 0x64), u64::MAX);
        let mut n = 0;
        walk(SgeFormat::Mpi, &frame, |_, _| {}, |_| n += 1).unwrap();
        assert_eq!(n, 0);
        build(
            &SglShape {
                chains: 0,
                ..ieee128()
            },
            Direction::None,
            &[],
            &mut frame,
            &mut chain,
            0,
        )
        .unwrap();
        assert_eq!(frame[0x60 + 15], ieee::END_OF_LIST);
    }

    #[test]
    fn refuses() {
        let mut frame = [0u8; 128];
        let mut chain = [0u8; 512];
        assert_eq!(
            build(
                &ieee128(),
                Direction::In,
                &segs(30),
                &mut frame,
                &mut chain,
                0
            ),
            Err(SglError::TooMany)
        );
        let long = [Segment::new(BusAddr(0), 1 << 24)];
        assert_eq!(
            build(&mpi128(), Direction::In, &long, &mut frame, &mut chain, 0),
            Err(SglError::TooLong)
        );
        let mut short = [0u8; 64];
        assert_eq!(
            build(
                &mpi128(),
                Direction::In,
                &segs(1),
                &mut short,
                &mut chain,
                0
            ),
            Err(SglError::Buffer)
        );
    }

    fn any_shape() -> impl Strategy<Value = SglShape> {
        (
            any::<bool>(),
            prop::sample::select(vec![128usize, 256]),
            prop::sample::select(vec![64usize, 128, 256, 512]),
            0usize..5,
        )
            .prop_map(|(ieee, request_bytes, chain_bytes, chains)| SglShape {
                format: if ieee {
                    SgeFormat::Ieee
                } else {
                    SgeFormat::Mpi
                },
                request_bytes,
                chain_bytes,
                chains,
            })
    }

    proptest! {
        #[test]
        fn build_then_walk_round_trips(
            shape in any_shape(),
            lens in prop::collection::vec(1u32..0x10_0000, 0..60),
            out in any::<bool>(),
        ) {
            prop_assume!(lens.len() <= shape.max_segments());
            let s: Vec<Segment> = lens
                .iter()
                .enumerate()
                .map(|(i, &l)| Segment::new(BusAddr(0x10_0000_0000 + 0x10_0000 * i as u64), l))
                .collect();
            let mut frame = vec![0u8; shape.request_bytes];
            let mut chain = vec![0u8; shape.chain_area()];
            let base = 0x7000_0000u64;
            let dir = if out { Direction::Out } else { Direction::In };
            let b = build(&shape, dir, &s, &mut frame, &mut chain, base).unwrap();
            prop_assert!(b.chains_used <= shape.chains);
            prop_assert_eq!(b.chain_offset == 0, b.chains_used == 0);
            let mut got = Vec::new();
            walk(shape.format, &frame, |addr, buf| {
                let off = (addr - base) as usize;
                buf.copy_from_slice(&chain[off..off + buf.len()]);
            }, |g| got.push(g)).unwrap();
            prop_assert_eq!(got, s);
            // The header's ChainOffset points at the chain element.
            if b.chains_used > 0 {
                let unit = match shape.format { SgeFormat::Mpi => 4, SgeFormat::Ieee => 16 };
                let at = b.chain_offset as usize * unit;
                let is_chain = match shape.format {
                    SgeFormat::Mpi => frame[at + 3] & mpi::ELEMENT_MASK == mpi::CHAIN_ELEMENT,
                    SgeFormat::Ieee => frame[at + 15] & ieee::CHAIN_ELEMENT != 0,
                };
                prop_assert!(is_chain);
            }
        }

        #[test]
        fn walk_never_panics(frame in prop::collection::vec(any::<u8>(), 96..256), ieee in any::<bool>()) {
            let fmt = if ieee { SgeFormat::Ieee } else { SgeFormat::Mpi };
            let _ = walk(fmt, &frame, |_, buf| buf.fill(0xff), |_| {});
        }
    }
}
