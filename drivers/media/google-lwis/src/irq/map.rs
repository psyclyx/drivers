//! Dynamic LWIS interrupt layouts. Linux `lwis_interrupt_set_basic_info`,
//! `lwis_interrupt_set_event_info` and `lwis_interrupt_add_leaf`.
use crate::{Block, Invalid, Register, Result, regs::block};

/// Interrupt topology within one device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Direct hardware interrupt.
    Regular,
    /// Parent whose asserted bits select one or more leaf banks.
    Aggregate,
    /// Cascaded registers without an independent handler.
    Leaf {
        /// Aggregate bank index.
        parent: usize,
        /// Source bit in the parent.
        bit: u8,
    },
    /// An external GPIO interrupt, with no register access.
    Gpio,
}

/// Hardware offsets within the source register's block, all using the
/// same access width. Each bank owns only the specified event bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Registers {
    /// Source register.
    pub source: Register,
    /// W1C register or alias. `None` selects read-to-clear.
    pub reset: Option<usize>,
    /// Mask register.
    pub mask: usize,
    /// Optional W1C overflow status.
    pub overflow: Option<usize>,
    /// Set bits disable delivery when true.
    pub inverted: bool,
}
impl Registers {
    /// The source itself is W1C, with one active-high enable register.
    #[must_use]
    pub const fn w1c(source: Register, mask: usize) -> Self {
        Self {
            source,
            reset: Some(source.offset),
            mask,
            overflow: None,
            inverted: false,
        }
    }
    /// Register with the same access width and block.
    #[must_use]
    pub const fn at(self, offset: usize) -> Register {
        Register {
            offset,
            ..self.source
        }
    }

    /// Convert an enable bitmap into physical mask bits.
    #[inline]
    #[must_use]
    pub const fn physical(self, enabled: u64, bits: u64) -> u64 {
        if self.inverted {
            !enabled & bits
        } else {
            enabled & bits
        }
    }
    fn offsets(self) -> [Option<usize>; 4] {
        [
            Some(self.source.offset),
            Some(self.mask),
            self.reset,
            self.overflow,
        ]
    }
    fn validate<M>(self, index: usize, blocks: &[Block<M>]) -> Result<()> {
        let b = block(blocks, self.source.block)?;
        let word = |off| off & !(b.width().bytes() - 1);
        let offsets = self.offsets();
        for (j, value) in offsets.iter().enumerate() {
            if let Some(off) = *value {
                b.field(self.at(off), j != 0)?;
                if b.probe_offset() == Some(word(off)) {
                    return Err(Invalid::Bank(index).into());
                }
                for (k, prev) in offsets[..j].iter().enumerate() {
                    if let Some(old) = *prev
                        && word(off) == word(old)
                        && !(j == 2 && k == 0 && off == old)
                    {
                        return Err(Invalid::Bank(index).into());
                    }
                }
            }
        }
        Ok(())
    }
    /// Detect raw commands overlapping registers managed by IRQ service.
    pub(crate) fn protected(self, native: usize, start: usize, end: usize, writing: bool) -> bool {
        let overlaps = |offset| {
            let off = offset & !(native - 1);
            start <= off && off < end
        };
        if writing {
            self.offsets().into_iter().flatten().any(overlaps)
        } else {
            self.reset.is_none() && overlaps(self.source.offset)
        }
    }
}

/// One entry in a sparse event table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// Source bit.
    pub bit: u8,
    /// Hardware event code before adding the device and flags.
    pub code: u32,
    /// Report a critical condition to the caller.
    pub critical: bool,
}

/// Map hardware status bits to LWIS hardware event codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mapping<'a> {
    /// A fixed stride of one code per bit, with optional gaps.
    Linear {
        /// Code assigned to bit zero.
        base: u32,
        /// Bits implemented by the bank.
        bits: u64,
        /// Critical subset.
        critical: u64,
    },
    /// Explicit non-contiguous event codes.
    Sparse(&'a [Route]),
}
impl Mapping<'_> {
    /// Dense event assignment with no critical bits.
    #[must_use]
    pub const fn linear(base: u32, bits: u64) -> Self {
        Self::Linear {
            base,
            bits,
            critical: 0,
        }
    }
    /// Assigned source bits.
    #[must_use]
    pub fn bits(self) -> u64 {
        match self {
            Self::Linear { bits, .. } => bits,
            Self::Sparse(routes) => routes.iter().fold(0, |mask, r| {
                mask | 1u64.checked_shl(u32::from(r.bit)).unwrap_or(0)
            }),
        }
    }
    /// Resolve a code to a hardware bit.
    #[inline]
    #[must_use]
    pub fn bit(self, code: u32) -> Option<u8> {
        match self {
            Self::Linear { base, bits, .. } => {
                let i = code.checked_sub(base)?;
                (bits & 1u64.checked_shl(i)? != 0).then_some(i as u8)
            }
            Self::Sparse(routes) => routes
                .iter()
                .find(|r| r.code == code && r.bit < 64)
                .map(|r| r.bit),
        }
    }
    /// Resolve one asserted status bit.
    #[inline]
    #[must_use]
    pub fn route(self, bit: u8) -> Option<Route> {
        let mask = 1u64.checked_shl(u32::from(bit))?;
        match self {
            Self::Linear {
                base,
                bits,
                critical,
            } if bits & mask != 0 => Some(Route {
                bit,
                code: base.checked_add(u32::from(bit))?,
                critical: critical & mask != 0,
            }),
            Self::Sparse(routes) => routes.iter().find(|r| r.bit == bit).copied(),
            Self::Linear { .. } => None,
        }
    }
    fn validate(self, index: usize) -> Result<()> {
        match self {
            Self::Linear {
                base,
                bits,
                critical,
            } => {
                if critical & !bits != 0 || bits != 0 && base.checked_add(bits.ilog2()).is_none() {
                    return Err(Invalid::Bank(index).into());
                }
            }
            Self::Sparse(routes) => {
                if routes.len() > 64 {
                    return Err(Invalid::Bank(index).into());
                }
                for (i, r) in routes.iter().enumerate() {
                    if r.bit >= 64
                        || routes[..i]
                            .iter()
                            .any(|p| p.bit == r.bit || p.code == r.code)
                    {
                        return Err(Invalid::Event(r.code).into());
                    }
                }
            }
        }
        Ok(())
    }
}

/// One bank and its event assignment, indexed by position in the
/// caller-provided bank table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bank<'a> {
    /// Interrupt topology.
    pub kind: Kind,
    /// Required for every bank except a GPIO.
    pub registers: Option<Registers>,
    /// Direct event routes. An aggregate may have only cascades.
    pub mapping: Mapping<'a>,
}
impl<'a> Bank<'a> {
    /// Placeholder for bank-construction storage. The controller rejects
    /// this value until it has been replaced by a real descriptor.
    pub const EMPTY: Self = Self::gpio(Mapping::Sparse(&[]));
    /// A directly serviced register bank.
    #[must_use]
    pub const fn regular(registers: Registers, mapping: Mapping<'a>) -> Self {
        Self {
            kind: Kind::Regular,
            registers: Some(registers),
            mapping,
        }
    }
    /// A GPIO interrupt supplied by the caller.
    #[must_use]
    pub const fn gpio(mapping: Mapping<'a>) -> Self {
        Self {
            kind: Kind::Gpio,
            registers: None,
            mapping,
        }
    }
}

/// All owned hardware bits, including child selectors for an aggregate.
pub(crate) fn managed(banks: &[Bank<'_>], index: usize) -> u64 {
    let b = banks[index];
    let mut bits = b.mapping.bits();
    if b.kind == Kind::Aggregate {
        for leaf in banks {
            if let Kind::Leaf { parent, bit } = leaf.kind
                && parent == index
                && bit < 64
            {
                bits |= 1 << bit;
            }
        }
    }
    bits
}

pub(crate) fn validate<M>(blocks: &[Block<M>], banks: &[Bank<'_>]) -> Result<()> {
    for (i, &b) in banks.iter().enumerate() {
        b.mapping.validate(i)?;
        let mut bits = b.mapping.bits();
        while bits != 0 {
            let bit = bits.trailing_zeros() as u8;
            let route = b.mapping.route(bit).ok_or(Invalid::Bank(i))?;
            if banks[..i]
                .iter()
                .any(|prior| prior.mapping.bit(route.code).is_some())
            {
                return Err(Invalid::Event(route.code).into());
            }
            bits &= bits - 1;
        }
        match b.kind {
            Kind::Leaf { parent, bit } => {
                let p = banks.get(parent).ok_or(Invalid::Bank(i))?;
                if p.kind != Kind::Aggregate || bit >= 64 {
                    return Err(Invalid::Bank(i).into());
                }
            }
            Kind::Gpio if b.registers.is_some() => return Err(Invalid::Bank(i).into()),
            _ => {}
        }
        let owned = managed(banks, i);
        if owned == 0 {
            return Err(Invalid::Bank(i).into());
        }
        if b.kind == Kind::Gpio {
            continue;
        }
        let r = b.registers.ok_or(Invalid::Bank(i))?;
        r.validate(i, blocks)?;
        if owned & !r.source.mask() != 0 {
            return Err(Invalid::Bank(i).into());
        }
        // Shared mask or source words are safe only with disjoint fields
        // of the same role. A read-to-clear source needs a single owner.
        let native = block(blocks, r.source.block)?.width().bytes();
        let word = |offset| offset & !(native - 1);
        for (j, prev) in banks[..i].iter().enumerate() {
            let Some(p) = prev.registers else {
                continue;
            };
            if p.source.block != r.source.block {
                continue;
            }
            for (a, off) in r.offsets().iter().enumerate() {
                let Some(x) = *off else {
                    continue;
                };
                for (k, old) in p.offsets().iter().enumerate() {
                    let Some(y) = *old else {
                        continue;
                    };
                    if word(x) != word(y) {
                        continue;
                    }
                    let same_role = a == k || x == r.source.offset && y == p.source.offset;
                    let left = owned << ((x - word(x)) * 8);
                    let right = managed(banks, j) << ((y - word(y)) * 8);
                    if !same_role
                        || left & right != 0
                        || a == 0 && (r.reset.is_none() || p.reset.is_none())
                    {
                        return Err(Invalid::Bank(i).into());
                    }
                }
            }
        }
    }
    Ok(())
}
