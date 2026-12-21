//! Hardware equation byte and word streams.
use super::{Error, Ip, Result};
use hw::ByteSource;
/// 32-bit comparison against a masked packet word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Masked {
    /// Significant bits.
    pub mask: u32,
    /// Expected value.
    pub value: u32,
}

/// 128-bit comparison, four host words in packet order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wide {
    /// Signed byte offset from IP header.
    pub offset: i8,
    /// Significant bits.
    pub mask: [u32; 4],
    /// Expected words.
    pub value: [u32; 4],
}

/// Transport word between two inclusive limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Range {
    /// Byte offset after the IP header.
    pub offset: i8,
    /// Minimum value.
    pub low: u16,
    /// Maximum value.
    pub high: u16,
}

impl Range {
    /// Match an exact transport source or destination port.
    pub const fn port(destination: bool, port: u16) -> Self {
        Self {
            offset: if destination { 2 } else { 0 },
            low: port,
            high: port,
        }
    }
}
/// Hardware match equation in IPA 4.11 bit order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Equation {
    /// TCP pure ACK.
    PureAck,
    /// IP protocol or IPv6 next header.
    Protocol(u8),
    /// IPv6 traffic class.
    Traffic(u8),
    /// Masked absolute 128-bit word.
    Wide(Wide),
    /// Masked absolute 32-bit word.
    Absolute(i8, Masked),
    /// Masked 32-bit word after the IP header.
    Transport(i8, Masked),
    /// Masked metadata value.
    Metadata(Masked),
    /// 16-bit inclusive range after the IP header.
    Range(Range),
    /// Exact transport dword.
    Exact32(i8, u32),
    /// Exact transport word.
    Exact16(i8, u16),
    /// IPv6 flow label.
    Flow(u32),
    /// IP fragment.
    Fragment,
}

const ANY: Equation = Equation::Absolute(0, Masked { mask: 0, value: 0 });
impl Equation {
    /// IPv4 address comparison at the standard source or destination offset.
    pub const fn ipv4(destination: bool, address: u32, mask: u32) -> Self {
        Self::Absolute(
            if destination { 16 } else { 12 },
            Masked {
                mask,
                value: address,
            },
        )
    }
    /// IPv6 address comparison at the standard source or destination offset.
    pub const fn ipv6(destination: bool, address: [u32; 4], mask: [u32; 4]) -> Self {
        Self::Wide(Wide {
            offset: if destination { 24 } else { 8 },
            mask,
            value: address,
        })
    }
    fn select(self, ip: Ip) -> Result<usize> {
        Ok(match self {
            Self::PureAck => 0,
            Self::Protocol(_) => 1,
            Self::Traffic(_) if ip == Ip::V6 => 2,
            Self::Wide(_) => 3,
            Self::Absolute(..) => 5,
            Self::Transport(..) => 7,
            Self::Metadata(_) => 9,
            Self::Range(r) if r.low <= r.high => 10,
            Self::Exact32(..) => 12,
            Self::Exact16(..) => 13,
            Self::Flow(v) if ip == Ip::V6 && v <= 0xf_ffff => 14,
            Self::Fragment => 15,
            _ => return Err(Error::Equation),
        })
    }
    fn write(self, extra: &mut [u8], rest: &mut [u8]) {
        match self {
            Self::PureAck | Self::Fragment => {}
            Self::Protocol(v) | Self::Traffic(v) => extra[0] = v,
            Self::Wide(w) => {
                extra[0] = w.offset.cast_unsigned();
                for (chunk, n) in rest.as_chunks_mut::<4>().0.iter_mut().zip([
                    w.mask[3], w.mask[2], w.value[3], w.value[2], w.mask[1], w.mask[0], w.value[1],
                    w.value[0],
                ]) {
                    chunk.copy_from_slice(&n.to_le_bytes());
                }
            }
            Self::Absolute(_, m) | Self::Transport(_, m) | Self::Metadata(m) => {
                if let Self::Absolute(offset, _) | Self::Transport(offset, _) = self {
                    extra[0] = offset.cast_unsigned();
                }
                rest[..4].copy_from_slice(&m.mask.to_le_bytes());
                rest[4..].copy_from_slice(&m.value.to_le_bytes());
            }
            Self::Range(r) => {
                extra[0] = r.offset.cast_unsigned();
                rest[..2].copy_from_slice(&r.high.to_le_bytes());
                rest[2..].copy_from_slice(&r.low.to_le_bytes());
            }
            Self::Exact32(at, v) => {
                extra[0] = at.cast_unsigned();
                rest.copy_from_slice(&v.to_le_bytes());
            }
            Self::Exact16(at, v) => {
                extra[0] = at.cast_unsigned();
                rest[..2].copy_from_slice(&v.to_le_bytes());
            }
            Self::Flow(v) => rest.copy_from_slice(&v.to_le_bytes()),
        }
    }
}
const fn sizes(index: usize) -> (usize, usize) {
    match index {
        0..=2 => (1, 0),
        3 | 4 => (1, 32),
        5..=8 => (1, 8),
        9 => (0, 8),
        10..=13 => (1, 4),
        14 => (0, 4),
        _ => (0, 0),
    }
}
const fn aligned(n: usize) -> usize {
    (n + 7) & !7
}
#[derive(Clone, Copy, Debug)]
pub(super) struct Plan {
    pub(super) mask: u16,
    selection: [u8; 16],
    extra: usize,
    rest: usize,
}
impl Plan {
    fn layout(mask: u16) -> Result<Self> {
        if mask == 0
            || mask & 0x10 != 0 && mask & 8 == 0
            || mask & 0x40 != 0 && mask & 0x20 == 0
            || mask & 0x100 != 0 && mask & 0x80 == 0
            || mask & 0x800 != 0 && mask & 0x400 == 0
        {
            return Err(Error::Equation);
        }
        let extra = (mask & 0x3dff).count_ones() as usize;
        let rest = (mask & 0x18).count_ones() as usize * 32
            + (mask & 0x3e0).count_ones() as usize * 8
            + (mask & 0x7c00).count_ones() as usize * 4;
        Ok(Self {
            mask,
            selection: [u8::MAX; 16],
            extra,
            rest,
        })
    }
    pub(super) fn new(ip: Ip, equations: &[Equation]) -> Result<Self> {
        if equations.len() > 16 {
            return Err(Error::Equation);
        }
        if equations.is_empty() {
            return Self::layout(1 << 5);
        }
        let mut mask = 0u16;
        let mut selection = [u8::MAX; 16];
        for (i, &eq) in equations.iter().enumerate() {
            let mut ix = eq.select(ip)?;
            if mask & (1 << ix) != 0 {
                if !matches!(ix, 3 | 5 | 7 | 10) || mask & (2 << ix) != 0 {
                    return Err(Error::Equation);
                }
                ix += 1;
            }
            selection[ix] = i as u8;
            mask |= 1 << ix;
        }
        let mut plan = Self::layout(mask)?;
        plan.selection = selection;
        Ok(plan)
    }
    pub(super) const fn bytes(&self) -> usize {
        aligned(self.extra) + aligned(self.rest)
    }
    pub(super) fn write(self, eqs: &[Equation], out: &mut [u8]) {
        out.fill(0);
        let (mut extra, mut rest) = out.split_at_mut(aligned(self.extra));
        for i in slots(self.mask) {
            let eq = eqs.get(self.selection[i] as usize).copied().unwrap_or(ANY);
            let (x, n) = sizes(i);
            eq.write(&mut extra[..x], &mut rest[..n]);
            extra = &mut extra[x..];
            rest = &mut rest[n..];
        }
    }
}
fn slots(mask: u16) -> impl Iterator<Item = usize> {
    (0..16).filter(move |i| mask & (1 << i) != 0)
}
/// Iterator over validated match equations.
#[derive(Clone, Debug)]
pub struct Equations<'a> {
    mask: u16,
    extra: &'a [u8],
    rest: &'a [u8],
}
impl<'a> Equations<'a> {
    pub(super) fn read(ip: Ip, mask: u16, src: &'a [u8]) -> Result<(Self, &'a [u8])> {
        let plan = Plan::layout(mask)?;
        let (body, tail) = src.split_at_checked(plan.bytes()).ok_or(Error::Length)?;
        let (extra, rest) = body.split_at(aligned(plan.extra));
        if extra[plan.extra..]
            .iter()
            .chain(&rest[plan.rest..])
            .any(|&b| b != 0)
            || mask & 1 != 0 && extra[0] != 0
        {
            return Err(Error::Reserved);
        }
        if mask & (1 << 13) != 0
            && rest.u16_at(plan.rest - 2 - if mask & (1 << 14) != 0 { 4 } else { 0 }) != 0
        {
            return Err(Error::Reserved);
        }
        let eqs = Self { mask, extra, rest };
        for eq in eqs.clone() {
            eq.select(ip)?;
        }
        Ok((eqs, tail))
    }
}
impl Iterator for Equations<'_> {
    type Item = Equation;
    fn next(&mut self) -> Option<Self::Item> {
        if self.mask == 0 {
            return None;
        }
        let i = self.mask.trailing_zeros() as usize;
        self.mask &= self.mask - 1;
        let (x, n) = sizes(i);
        let at = if x == 1 { self.extra[0] } else { 0 };
        self.extra = &self.extra[x..];
        let bytes = &self.rest[..n];
        self.rest = &self.rest[n..];
        let word = |j: usize| bytes.u32_at(j * 4);
        let masked = || Masked {
            mask: word(0),
            value: word(1),
        };
        Some(match i {
            0 => Equation::PureAck,
            1 => Equation::Protocol(at),
            2 => Equation::Traffic(at),
            3 | 4 => Equation::Wide(Wide {
                offset: at.cast_signed(),
                mask: [word(5), word(4), word(1), word(0)],
                value: [word(7), word(6), word(3), word(2)],
            }),
            5 | 6 => Equation::Absolute(at.cast_signed(), masked()),
            7 | 8 => Equation::Transport(at.cast_signed(), masked()),
            9 => Equation::Metadata(masked()),
            10 | 11 => Equation::Range(Range {
                offset: at.cast_signed(),
                low: bytes.u16_at(2),
                high: bytes.u16_at(0),
            }),
            12 => Equation::Exact32(at.cast_signed(), word(0)),
            13 => Equation::Exact16(at.cast_signed(), bytes.u16_at(0)),
            14 => Equation::Flow(word(0)),
            _ => Equation::Fragment,
        })
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(17)]
fn equation_layout_covers_all_slots() {
    let mask: u16 = kani::any();
    if let Ok(p) = Plan::layout(mask) {
        let (mut x, mut n) = (0, 0);
        for i in 0..16 {
            if mask & (1 << i) != 0 {
                let (a, b) = sizes(i);
                x += a;
                n += b;
            }
        }
        assert_eq!(x, p.extra);
        assert_eq!(n, p.rest);
        assert!(p.bytes() <= 144);
    }
}
